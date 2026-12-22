"""Kit lifecycle adapter. Simulation must be stopped when enabling the extension.

Timeline POP subscription handles PLAY/PAUSE/STOP events from the Isaac Sim UI.
STOP plans without writes. PLAY resets existing actors through live PhysX.
"""

import importlib
import site
import sys
from pathlib import Path

import carb
import omni.ext
import omni.kit.app
import omni.timeline
import omni.usd

from .scene_randomizer import (
    CollectionLifecycle,
    SceneRandomizer,
    load_configuration,
)


_active = None


def get_status():
    """Optional diagnostics only; enabling/using the extension needs no script."""
    if _active is None or _active.lifecycle is None:
        return {"attached": False}

    lifecycle = _active.lifecycle
    sampler = getattr(
        getattr(lifecycle.handle, "node", None),
        "sampler",
        None,
    )

    return {
        "attached": True,
        "state": lifecycle.state,
        "physics_phase": getattr(lifecycle.handle, "phase", None),
        "episode": lifecycle.randomizer.last_episode,
        "resolved_body_counts": getattr(
            sampler,
            "resolved_body_counts",
            {},
        ),
    }


class CollectionExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        global _active

        self.lifecycle = None
        self.episode_channel = None
        self.stage = None
        self.failed_stage = None
        self.closing = False

        # Repository root:
        # .../Synthetic_data_collection_with_ExoSuit
        self.repository = Path(__file__).resolve().parents[3]

        # Make ROS/colcon Python packages visible to Kit embedded Python.
        self._bootstrap_ros_python_paths()

        print(
            "[BFM] Extension loaded successfully.",
            flush=True,
        )

        self.timeline = omni.timeline.get_timeline_interface()
        self.usd = omni.usd.get_context()

        self.stage_subscription = (
            self.usd.get_stage_event_stream().create_subscription_to_pop(
                self._stage_event,
                name="bfm_collection_stage",
            )
        )

        # IMPORTANT:
        # UI PLAY/PAUSE/STOP events are received through POP subscription
        # in the current Isaac Sim 6.1 runtime.
        self.timeline_subscription = (
            self.timeline.get_timeline_event_stream().create_subscription_to_pop(
                self._timeline_event,
                order=-10000,
                name="bfm_collection_timeline",
            )
        )

        self.update_subscription = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(
                self._update,
                name="bfm_collection_stage_ready",
            )
        )

        self.shutdown_subscription = (
            omni.kit.app.get_app()
            .get_shutdown_event_stream()
            .create_subscription_to_pop(
                lambda event: self._detach(),
                name="bfm_collection_shutdown",
            )
        )

        _active = self

        carb.log_info(
            "BFM collection loaded; "
            "open a registered sorting scene with simulation stopped"
        )

        print(
            "[BFM] Open the selected sorting scene and keep simulation stopped.",
            flush=True,
        )

        self._attach()

    def _bootstrap_ros_python_paths(self):
        """Add colcon-built ROS Python packages to Kit's active sys.path."""
        python_dir = (
            f"python{sys.version_info.major}.{sys.version_info.minor}"
        )

        workspace = self.repository / "exo2isaacsim"

        roots = [
            workspace / "build/isaac_eff_control",
            workspace
            / "install/dynamic_biped/lib"
            / python_dir
            / "site-packages",
        ]

        for root in roots:
            if not root.is_dir():
                raise RuntimeError(
                    f"Missing ROS Python package directory: {root}"
                )

            site.addsitedir(str(root))

            carb.log_info(
                f"BFM collection added Python path: {root}"
            )

        importlib.invalidate_caches()

        # Validate immediately so failure is explicit during extension startup.
        try:
            import isaac_eff_control
            import dynamic_biped
            import rclpy
        except Exception as error:
            raise RuntimeError(
                f"ROS Python bootstrap failed: {error}"
            ) from error

        carb.log_info(
            "BFM collection ROS Python bootstrap OK: "
            f"isaac_eff_control={isaac_eff_control.__file__}, "
            f"dynamic_biped={dynamic_biped.__file__}, "
            f"rclpy={rclpy.__file__}"
        )

        print(
            "[BFM] ROS Python bootstrap OK.",
            flush=True,
        )

    def _attach(self):
        stage = self.usd.get_stage()

        if (
            self.closing
            or stage is None
            or stage == self.stage
            or stage == self.failed_stage
        ):
            return

        # Resolve scene and configuration together from the shared registry.
        from isaac_eff_control.scenarios import scenario_for_stage
        root_real_path = stage.GetRootLayer().realPath
        if not root_real_path:
            return
        try:
            selected = scenario_for_stage(root_real_path, self.repository)
            if selected is None:
                return
            if not self.timeline.is_stopped():
                raise RuntimeError(
                    "Stop simulation before enabling BFM collection "
                    "or opening the sorting stage"
                )

            from isaac_eff_control.bfm_contract import (
                state_defaults,
            )

            path = str(selected["config"])

            data = load_configuration(
                path,
                self.repository,
            )

            self.parameters = state_defaults(path)

            if (
                self.parameters["object_prim_path"]
                != data["parameters"]["object_prim_path"]
            ):
                raise ValueError(
                    "Remove BFM_OBJECT_PRIM_PATH override; "
                    "collection owns the episode-selected pool path"
                )

            from isaac_eff_control.collection_graph import configure_collection_graph
            configure_collection_graph(stage)

            self.config_path = path

            randomizer = SceneRandomizer(
                stage,
                data,
                self.repository,
            )

            self.lifecycle = CollectionLifecycle(
                randomizer,
                self._start_publisher,
                self.timeline.is_stopped,
            )

            from isaac_eff_control.bfm_episode import EpisodeChannel
            self.episode_channel = EpisodeChannel()
            self.stage = stage

            self._prepare_episode()

        except Exception as error:
            self.failed_stage = stage
            self._detach()

            carb.log_error(
                f"BFM collection setup disabled: {error}. "
                "Fix setup and reload the extension."
            )

            print(
                f"[BFM ERROR] Collection setup failed: {error}",
                flush=True,
            )

    def _prepare_episode(self):
        """Called on attach or a stopped update, never from a timeline event."""
        if not self.episode_channel.quiescent:
            return  # Do not advance episode identity until recorders finalize.
        print("[BFM] Planning next episode while simulation is stopped...", flush=True)
        episode = self.lifecycle.prepare()
        if episode is None:
            return
        scene = Path(self.stage.GetRootLayer().realPath).resolve()
        if scene == (self.repository / "models/stages/sorting_experimental/stage_sorting_v2.usda").resolve():
            import hashlib
            # Existing episode serialization carries this into MCAP/episode.json.
            # Keep the base V1 configuration provenance and identify its override.
            episode["physics_scene_override"] = {
                "layer": str(scene.relative_to(self.repository.resolve())),
                "sha256": hashlib.sha256(scene.read_bytes()).hexdigest(),
                "self_collisions": True,
            }
        from isaac_eff_control.bfm_contract import scene_configuration
        import os
        mode = os.environ.get("OBSERVATION_SYNC", "0")
        if mode not in ("0", "1"):
            raise ValueError("OBSERVATION_SYNC must be 0 or 1")
        if mode == "1":
            from isaac_eff_control.observation_sync import contract
            episode["observation_sync"] = contract()
        if "scene_generation" in episode:
            generation = episode["scene_generation"]
            generation["observation_mode"] = "source_synchronized" if mode == "1" else "legacy"
            print(f"[BFM SCENE] episode={episode['episode_id']} seed={generation['seed']} "
                  f"spawn={generation['spawn_mode']} reset={generation['reset_mode']} "
                  f"point={generation['point_id']} container_table_outer_region="
                  f"{generation['container_table_outer_region_m']}", flush=True)
        episode["scene_configuration"] = scene_configuration(self.config_path)
        episode["state_parameters"] = dict(self.parameters, object_prim_path=episode["object_prim_path"])
        self.episode_channel.publish("prepared", episode)
        print(
            "[BFM] Episode plan prepared:\n"
            f"      asset={episode['asset']}\n"
            f"      position={episode['position']}\n"
            f"      yaw={episode['yaw']}\n"
            f"      container_position={episode['container_position']}\n"
            f"      container_offset={episode['container_offset']}\n\n"
            "============================================\n"
            "[BFM PLAN READY] Episode planned; live reset will be applied after PLAY.\n"
            "[BFM PLAN READY] You can press PLAY now.\n"
            "============================================", flush=True)

    def _start_publisher(self):
        from isaac_eff_control.bfm_task_state import (
            start_task_state_publisher,
        )

        print(
            "[BFM] Waiting for PhysX state...",
            flush=True,
        )

        parameters = dict(self.parameters, object_prim_path=self.lifecycle.randomizer.current_object_path)
        return start_task_state_publisher(
            episode=self.lifecycle.randomizer.last_episode,
            bfm_collection_mode=True,
            scene_config_path=self.config_path,
            **parameters,
        )

    def _detach(self):
        try:
            if self.lifecycle is not None:
                self.lifecycle.close()

        except Exception as error:
            carb.log_error(
                f"BFM collection cleanup failed: {error}"
            )

            print(
                f"[BFM ERROR] Cleanup failed: {error}",
                flush=True,
            )

        finally:
            if self.episode_channel is not None:
                self.episode_channel.close()
                self.episode_channel = None
            self.lifecycle = None
            self.stage = None

    def _stage_event(self, event):
        if event.type in (
            int(omni.usd.StageEventType.CLOSING),
            int(omni.usd.StageEventType.CLOSED),
        ):
            # Do not reattach old stage during asynchronous close.
            self.closing = True
            self._detach()
            self.failed_stage = None

        elif event.type == int(
            omni.usd.StageEventType.OPENED
        ):
            self.closing = False
            self._attach()

    def _update(self, event):
        if (
            self.stage is not None
            and self.usd.get_stage() != self.stage
        ):
            self._detach()

        self._attach()
        if self.episode_channel is not None:
            self.episode_channel.poll()
            life = self.lifecycle
            if life is not None:
                life.sync()
            if life is not None and life.state != "paused" and life.handle is not None:
                if not life.handle.node.enabled:
                    self.episode_channel.publish("failed", life.randomizer.last_episode)
                    self.episode_channel.begin_stop()
                    life.stop()
                    self.timeline.stop()
                elif not life.handle.reported_ready and self.episode_channel.status.get("phase") == "playing":
                    self.episode_channel.publish("waiting", life.randomizer.last_episode)
                elif life.handle.reported_ready and self.episode_channel.status.get("phase") != "playing":
                    self.episode_channel.publish("playing", life.randomizer.last_episode)
        # STOP's event can arrive while PhysX is unwinding. Defer planning
        # to a later Kit update with an explicitly stopped, still-active stage.
        if (not self.closing and self.lifecycle is not None
                and self.usd.get_stage() == self.stage
                and self.lifecycle.pending_prepare and self.timeline.is_stopped()):
            try:
                self._prepare_episode()
            except Exception as error:
                carb.log_error(f"BFM episode preparation failed: {error}")
                print(f"[BFM ERROR] Episode preparation failed: {error}", flush=True)
                # prepare() marks failed and clears pending; no per-frame retry.

    def _timeline_event(self, event):
        types = omni.timeline.TimelineEventType

        play_type = int(types.PLAY)
        pause_type = int(types.PAUSE)
        stop_type = int(types.STOP)

        # Ignore high-frequency timeline events such as type=4.
        if event.type not in (
            play_type,
            pause_type,
            stop_type,
        ):
            return

        print(
            f"[BFM DEBUG] timeline event: type={event.type}",
            flush=True,
        )

        if self.lifecycle is None:
            return

        if self.usd.get_stage() != self.stage:
            self._detach()
            return

        try:
            if event.type == play_type:
                if self.lifecycle.state == "paused":
                    print("[BFM] PLAY received. Resuming prepared episode.", flush=True)
                elif self.lifecycle.state == "prepared":
                    print("[BFM] PLAY received. Starting prepared episode...", flush=True)
                self.lifecycle.play()

            elif event.type == pause_type:
                print(
                    "[BFM] PAUSE received.",
                    flush=True,
                )

                self.episode_channel.publish("paused", self.lifecycle.randomizer.last_episode)
                self.lifecycle.pause()

            elif event.type == stop_type:
                print(
                    "[BFM] STOP received.",
                    flush=True,
                )

                if self.lifecycle.state not in ("prepared", "stopped", "closed"):
                    self.episode_channel.begin_stop()
                self.lifecycle.stop()

        except Exception as error:
            carb.log_error(
                f"BFM collection Play cancelled: {error}"
            )

            print(
                f"[BFM ERROR] PLAY cancelled: {error}",
                flush=True,
            )

            try:
                self.episode_channel.begin_stop()
                self.lifecycle.stop()

            finally:
                self.timeline.stop()

    def on_shutdown(self):
        global _active

        self.stage_subscription = None
        self.timeline_subscription = None
        self.update_subscription = None
        self.shutdown_subscription = None

        self._detach()

        if _active is self:
            _active = None
