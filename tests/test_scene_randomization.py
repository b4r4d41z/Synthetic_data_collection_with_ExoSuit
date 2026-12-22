"""Local USD and deterministic planning with a modeled support table and mocked live actors."""

from copy import deepcopy
from importlib import import_module
from io import BytesIO
import json
import os
from pathlib import Path
import random
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

import test_recording_pipeline as harness
from test_physics_object_pool import LiveBody, module as physics
from test_v1_manipulation_scenes import compare_prims
from isaac_eff_control.bfm_contract import scene_configuration, state_defaults
from isaac_eff_control.scene_options import ENV_KEYS, SCENE, launch_options
from isaac_eff_control.scenarios import scenario

ROOT = harness.ROOT
SPEC = scenario(SCENE, ROOT)
OLD = scenario("v1_2_manipulation_orange_left", ROOT)
# Import extension modules without also importing the Kit entry point.
package = ModuleType("test_orange_planner")
package.__path__ = [str(ROOT/"exts/bfm_collection/bfm_collection")]
with patch.dict(sys.modules, {package.__name__: package}):
    runtime = import_module(package.__name__ + ".scene_randomizer")
    planner_module = import_module(package.__name__ + ".orange_scene")
# The test-only package must remain importable for SceneRandomizer's lazy import.
sys.modules[package.__name__] = package
sys.modules[planner_module.__name__] = planner_module
sys.modules[runtime.__name__] = runtime
O, C = planner_module.ORANGE_PATH, runtime.CONTAINER_PATH
TABLE_X = .7938711231706725  # Modeled 0.40 m half-depth from authored desk translation.


def table(x0=TABLE_X):
    return [[(x0, 3.8, .75), (1.6, 3.8, .75), (1.6, 5.28, .75)],
            [(x0, 3.8, .75), (1.6, 5.28, .75), (x0, 5.28, .75)]]


def clean_env(**kwargs):
    return {**{k: v for k, v in os.environ.items() if k not in (*ENV_KEYS, "SCENE_RESET_MODE")}, **kwargs}


def applied_episode(stage, episode, synchronized=False):
    bodies = {path: LiveBody() for path in episode["body_poses"]}
    pool = physics.PhysicsObjectPool(stage, episode, Mock())
    pool.bind(SimpleNamespace(create_rigid_body_view=bodies.__getitem__))
    pool.apply_episode()
    pool.verify_episode()
    episode["state_parameters"] = state_defaults(SPEC["config"])
    episode["scene_configuration"] = scene_configuration(SPEC["config"])
    episode["scene_generation"]["observation_mode"] = "legacy"
    if synchronized:
        from isaac_eff_control.observation_sync import contract
        episode["scene_generation"]["observation_mode"] = "source_synchronized"
        episode["observation_sync"] = contract()
    return bodies


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.Open(str(SPEC["stage"]))
        self.config = runtime.load_configuration(SPEC["config"], ROOT)
        self.settings = self.config["randomization"]
        support = patch.object(planner_module, "tabletop_triangles", return_value=table())
        self.support = support.start()
        self.addCleanup(support.stop)

    def planner(self, **env):
        planner = runtime.SceneRandomizer(self.stage, self.config, ROOT)
        with patch.dict(os.environ, clean_env(**env), clear=True):
            planner.orange_scene = planner_module.OrangeScene(planner)
        return planner

    def test_stage_inherits_world_and_region_directions(self):
        old = Usd.Stage.Open(str(OLD["stage"]))
        compare_prims(self, old, self.stage)
        cache = UsdGeom.XformCache()
        root = "/World/s40_sharpa_two_cameras/Geometry/base_link"
        robot = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(root))
        self.assertEqual(robot.TransformDir(Gf.Vec3d(-.1, -.1, 0)), Gf.Vec3d(-.1, -.1, 0))
        left = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(root+"/zarm_l1_link"))
        right = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(root+"/zarm_r1_link"))
        self.assertGreater(left.ExtractTranslation()[1], right.ExtractTranslation()[1])
        old_plan = runtime.SceneRandomizer(old, runtime.load_configuration(OLD["config"], ROOT), ROOT)
        centre = (np.array(old_plan.container_bounds[0])+old_plan.container_bounds[1])/2
        np.testing.assert_allclose(centre[:2] - robot.ExtractTranslation()[:2],
                                   [.382449468970328, .226757049560547], atol=1e-8)
        region = self.settings["object_spawn_region"]
        for index, axis in enumerate("xy"):
            for end, offset in (("min", -.06), ("max", .06)):
                self.assertAlmostEqual(region[f"{axis}_{end}"], centre[index]+offset-.1, places=14)
            self.assertAlmostEqual(region[axis+"_max"]-region[axis+"_min"], .12, places=14)
        points = planner_module.points(region)
        self.assertEqual(set(points.values()) - {points["center"]},
                         {(region["x_"+x], region["y_"+y]) for x in ("min", "max") for y in ("min", "max")})

    def test_five_points_all_selectable_and_no_intermediates(self):
        points = planner_module.points(self.settings["object_spawn_region"])
        planner = self.planner(ORANGE_SPAWN_MODE="five_points", SCENE_SEED="42")
        placement = planner.orange_scene
        placement._geometry()
        selected = set()
        # Record actual preflight and selection for independent seeds, while
        # avoiding repeated USD stage creation.
        for seed in range(24):
            placement.options["seed"] = seed
            placement.previous = None
            episode = planner.randomize()
            point = episode["scene_generation"]["point_id"]
            selected.add(point)
            self.assertEqual(tuple(episode["position"][:2]), points[point])
        self.assertEqual(selected, set(points))

    def test_center_exact_and_orientation_independent(self):
        planner = self.planner(ORANGE_SPAWN_MODE="center")
        with patch.object(planner_module.secrets, "randbits", side_effect=[6, 7]):
            a, b = planner.randomize(), planner.randomize()
        self.assertEqual(a["position"], b["position"])
        self.assertEqual(a["position"][:2], list(planner_module.points(self.settings["object_spawn_region"])["center"]))
        self.assertNotEqual(a["yaw"], b["yaw"])
        self.settings["yaw_min"] = self.settings["yaw_max"] = 0.
        self.assertEqual(planner.randomize()["orientation_xyzw"], [0., 0., 0., 1.])

    def test_fixed_seed_restart_is_independent_of_global_rng(self):
        planner = self.planner(SCENE_SEED="42")
        first = planner.randomize()
        # Perturb global RNG state without leaving the test suite in a different state.
        state = random.getstate()
        try:
            random.seed(1234)
            other = self.planner(SCENE_SEED="42").randomize()
        finally:
            random.setstate(state)
        self.assertEqual(first["body_poses"], other["body_poses"])
        self.assertNotEqual(first["episode_id"], other["episode_id"])

    def test_random_seeds_exist_before_sampling_and_change_on_stop(self):
        for env, configured_seed in (({}, None), ({"SCENE_SEED": "random"}, 42)):
            with self.subTest(env=env):
                self.settings["seed"] = configured_seed
                planner = self.planner(**env)
                stopped = SimpleNamespace(value=True)
                handle = SimpleNamespace(stop=Mock(), phase="playing")
                life = runtime.CollectionLifecycle(planner, lambda: handle, lambda: stopped.value)
                largest_seed = 2**64 - 1
                expected = [largest_seed, 0, 9]
                plans = []
                stream = planner_module.stream

                def check_seed(seed, purpose):
                    draw.assert_called_with(64)
                    self.assertEqual(draw.call_count, len(plans) + 1)
                    self.assertEqual(seed, expected[len(plans)])
                    return stream(seed, purpose)

                # A repeated maximum draw exercises duplicate avoidance and wraparound.
                with patch.object(planner_module.secrets, "randbits", side_effect=[largest_seed, largest_seed, 9]) as draw, \
                     patch.object(planner_module, "stream", side_effect=check_seed):
                    for _ in range(3):
                        plans.append(life.prepare())
                        stopped.value = False
                        life.play()
                        stopped.value = True
                        life.stop()
                self.assertEqual([p["scene_generation"]["seed"] for p in plans], expected)
                self.assertEqual(len({p["episode_id"] for p in plans}), 3)
                self.assertNotEqual(plans[0]["body_poses"], plans[1]["body_poses"])
                for episode in plans:
                    self.assertEqual(episode["scene_generation"]["reset_mode"], "new")
                    for axis, value in zip("xy", episode["position"]):
                        region = self.settings["object_spawn_region"]
                        self.assertTrue(region[axis+"_min"] <= value <= region[axis+"_max"])

    def test_fixed_seed_stop_and_live_readback(self):
        planner = self.planner(SCENE_SEED="42", ORANGE_SPAWN_MODE="five_points")
        stopped = SimpleNamespace(value=True)
        handle = SimpleNamespace(stop=Mock(), phase="playing")
        life = runtime.CollectionLifecycle(planner, lambda: handle, lambda: stopped.value)
        first = life.prepare()
        bodies = applied_episode(self.stage, first)
        self.assertEqual(set(first["scene_generation"]["applied_body_poses"]), {O, C})
        for body in bodies.values():
            np.testing.assert_allclose(body.velocity, 0.)
        stopped.value = False
        life.play()
        life.pause()
        life.play()
        self.assertIs(planner.last_episode, first)
        self.assertEqual(first["scene_generation"]["reset_mode"], "repeat")
        attempts = {first["episode_id"]}
        for _ in range(2):
            stopped.value = True
            life.stop()
            second = life.prepare()
            self.assertEqual(first["body_poses"], second["body_poses"])
            self.assertEqual(second["scene_generation"]["point_id"], first["scene_generation"]["point_id"])
            self.assertEqual(second["scene_generation"]["seed"], 42)
            self.assertNotIn("applied_body_poses", second["scene_generation"])
            attempts.add(second["episode_id"])
            stopped.value = False
            life.play()
        self.assertEqual(len(attempts), 3)
        life.close()

    def test_numeric_json_seed_remains_fixed_with_center_mode(self):
        self.settings["seed"] = 0
        planner = self.planner(ORANGE_SPAWN_MODE="center")
        with patch.object(planner_module.secrets, "randbits") as draw:
            first, second = planner.randomize(), planner.randomize()
        draw.assert_not_called()
        self.assertEqual(first["body_poses"], second["body_poses"])
        self.assertEqual(second["scene_generation"]["seed"], 0)
        self.assertEqual(second["scene_generation"]["spawn_mode"], "center")
        self.assertNotEqual(first["episode_id"], second["episode_id"])

    def test_restore_both_methods_and_reject_incompatible_or_outside(self):
        original = self.planner(SCENE_SEED="42", ORANGE_SPAWN_MODE="five_points").randomize()
        with TemporaryDirectory() as directory:
            file = Path(directory)/"episode.json"

            def restore(method, episode):
                file.write_text(json.dumps({"bfm": {"episode": episode}}))
                return self.planner(SCENE_RESTORE_FILE=str(file), SCENE_RESTORE_MODE=method)

            original["scene_generation"]["reset_mode"] = "new"  # Old recording metadata.
            adjusted = deepcopy(original)
            # A valid recorded pose deliberately different from the seed's sampled pose.
            adjusted["body_poses"][C][1] = 4.05
            for method, recorded in (("seed", original), ("transforms", adjusted)):
                planner = restore(method, recorded)
                first = planner.randomize()
                file.write_text("{}")  # Subsequent resets reuse the validated plan.
                with patch.object(planner.orange_scene, "_sample", side_effect=AssertionError("resampled")):
                    second = planner.randomize()
                for episode in (first, second):
                    self.assertEqual(episode["body_poses"], recorded["body_poses"])
                    self.assertEqual(episode["scene_generation"]["seed"], 42)
                    self.assertEqual(episode["scene_generation"]["point_id"], recorded["scene_generation"]["point_id"])
                    self.assertEqual(episode["scene_generation"]["reset_mode"], "repeat")
                    self.assertEqual(episode["scene_generation"]["restored_from_episode"], original["episode_id"])
                self.assertEqual(len({first["episode_id"], second["episode_id"], original["episode_id"]}), 3)
            moved = deepcopy(original)
            moved["body_poses"][O][0] -= .1
            with self.assertRaisesRegex(ValueError, "point"):
                restore("transforms", moved).randomize()
            moved = deepcopy(original)
            moved["scene_generation"]["scene"] = "other"
            with self.assertRaisesRegex(ValueError, "assets differ"):
                restore("seed", moved).randomize()

    def test_rejection_diagnostics_bounded_and_previous_plan_unchanged(self):
        planner = self.planner(SCENE_SEED="random", ORANGE_SPAWN_MODE="five_points")
        draws = patch.object(planner_module.secrets, "randbits", return_value=42)
        draws.start()
        self.addCleanup(draws.stop)
        self.settings["max_attempts"] = 4
        first = planner.randomize()
        before = self.stage.ExportToString()
        self.settings["orange_edge_margin_m"] = .025
        with self.assertRaisesRegex(ValueError, "xmin_ymin.*4 attempts.*tabletop"):
            planner.randomize()
        self.assertIs(planner.last_episode, first)
        self.assertEqual(self.stage.ExportToString(), before)
        self.settings["orange_edge_margin_m"] = .005
        self.settings["left_arm_workspace"]["orange"] = {"min": [0,0,0], "max": [.5,5,1]}
        with self.assertRaisesRegex(ValueError, "left-arm workspace"):
            planner.randomize()
        self.settings["left_arm_workspace"]["orange"] = None
        self.support.return_value = table(.9)
        with self.assertRaisesRegex(ValueError, "no supported X interval"):
            planner.randomize()

    def test_environment_and_object_overlap(self):
        self.settings["obstacle_margin_m"] = .03
        planner = self.planner(SCENE_SEED="42", ORANGE_SPAWN_MODE="center")
        episode = planner.randomize()
        placement = planner.orange_scene
        orange = list(episode["body_poses"][O])
        orange[:2] = [1.04, 4.18]
        placement.orange = dict(x_min=1., x_max=1.05, y_min=4.15, y_max=4.25)
        with self.assertRaisesRegex(ValueError, "intersects container"):
            placement._validate_pair(orange, episode["body_poses"][C])
        placement.orange = self.settings["object_spawn_region"]
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            prim = UsdGeom.Cube.Define(self.stage, "/World/TestObstacle")
            prim.CreateSizeAttr(.08)
            prim.AddTranslateOp().Set(Gf.Vec3d(*episode["position"]))
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        self.settings["max_attempts"] = 2
        with self.assertRaisesRegex(ValueError, "/World/TestObstacle"):
            planner.randomize()

    def test_container_effective_region_offset_and_rotated_extents(self):
        planner = self.planner(SCENE_SEED="42")
        episode = planner.randomize()
        info = episode["scene_generation"]
        box = info["container_table_outer_region_m"]
        self.assertAlmostEqual(box["x_max"]-box["x_min"], .0047664606811, places=10)
        self.assertAlmostEqual(box["y_max"]-box["y_min"], .13)
        self.assertAlmostEqual(episode["container_position"][0] - .08494214117424082,
                               (box["x_max"] + box["x_min"])/2, delta=.0024)
        orientation = planner_module.yaw_quaternion(.3)
        low, high = planner_module.rotated_bounds(planner.orange_scene.box_vertices, orientation)
        self.assertGreater(high[0]-low[0], .4027)
        with self.assertRaisesRegex(ValueError, "no supported X interval"):
            planner.orange_scene._effective_box_region((low, high))
        # Verify center is not the origin for a feasible small nonzero yaw.
        self.settings["container_yaw_min"] = self.settings["container_yaw_max"] = .015
        rotated = self.planner(SCENE_SEED="42").randomize()
        self.assertNotEqual(rotated["body_poses"][C][3:], [0., 0., 0., 1.])

    def test_full_support_rejects_hole_between_probes(self):
        from test_orange_planner.orange_support import covers_rectangle
        flat = [tuple(p[:2] for p in triangle) for triangle in table()]
        self.assertTrue(covers_rectangle(flat, (.80,4.,.75), (.9,4.1,.75), .005))
        self.assertFalse(covers_rectangle(flat[:1], (.80,4.,.75), (.9,4.1,.75), .005))


class LaunchOptionsTests(unittest.TestCase):
    def test_invalid_inputs(self):
        for value in ("-1", "42.0", "auto", "Random", "", " 42", "+42", str(2**64)):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "SCENE_SEED.*random.*64-bit"):
                launch_options(SCENE, env={"SCENE_SEED": value})
        for env, error in (({"ORANGE_SPAWN_MODE": "corners"}, "SPAWN_MODE"),
                           ({"SCENE_RESTORE_MODE": "transforms"}, "RESTORE_FILE")):
            with self.subTest(env=env), self.assertRaisesRegex(ValueError, error):
                launch_options(SCENE, env=env)
        for obsolete in ("new", "repeat", ""):
            with self.subTest(obsolete=obsolete), self.assertRaisesRegex(
                    ValueError, "SCENE_RESET_MODE has been removed.*SCENE_SEED=random"):
                launch_options(SCENE, env={"SCENE_RESET_MODE": obsolete})

    def test_seed_precedence_and_unsigned_boundaries(self):
        cases = (
            ({}, {}, None),
            ({"seed": None}, {}, None),
            ({"seed": 17}, {}, 17),
            ({"seed": 17}, {"SCENE_SEED": "random"}, None),
            ({"seed": 17}, {"SCENE_SEED": "0"}, 0),
            ({}, {"SCENE_SEED": "0"*25 + "42", "OBSERVATION_SYNC": "1"}, 42),
            ({}, {"SCENE_SEED": str(2**64-1)}, 2**64-1),
        )
        for defaults, env, expected in cases:
            with self.subTest(defaults=defaults, env=env):
                self.assertEqual(launch_options(SCENE, defaults, env)["seed"], expected)
        self.assertEqual(launch_options(OLD["name"], env={}), {})

    def test_restore_rejects_seed_and_spawn_overrides(self):
        with TemporaryDirectory() as directory:
            file = Path(directory)/"episode.json"
            file.write_text("{}")
            for override in ({"SCENE_SEED": "random"}, {"SCENE_SEED": "42"}, {"ORANGE_SPAWN_MODE": "center"}):
                with self.subTest(override=override), self.assertRaisesRegex(ValueError, "Remove their launch overrides"):
                    launch_options(SCENE, env={"SCENE_RESTORE_FILE": str(file), **override})


class RecordingTests(unittest.TestCase):
    setUp = harness.RecordingPipelineTests.setUp

    def test_recording_persists_seed_pose_and_boundary_in_both_modes(self):
        from mcap.reader import make_reader
        from mcap_ros2.decoder import DecoderFactory
        from mcap_ros2.writer import Writer
        from unittest.mock import patch
        self.overrides["bfm_collection_mode"] = True
        self.modules["dynamic_biped.msg"].ObservationSnapshot = SimpleNamespace
        stage = Usd.Stage.Open(str(SPEC["stage"]))
        cfg = runtime.load_configuration(SPEC["config"], ROOT)
        with patch.dict(os.environ, clean_env(SCENE_SEED="42"), clear=True), \
             patch.object(planner_module.subprocess, "check_output", return_value="fixture-commit"):
            planner = runtime.SceneRandomizer(stage, cfg, ROOT)
            planner.orange_scene = planner_module.OrangeScene(planner)
        with patch.object(planner_module, "tabletop_triangles", return_value=table()):
            for sync in (False, True):
                plan = planner.randomize()
                bodies = applied_episode(stage, plan, sync)
                # The orange may have moved before the operator toggles recording.
                bodies[O].pose[0, 0] += .05
                node = self.recorder.SimRecorder()
                node.destroy_subscription = Mock()
                boundary = "boundary-" + plan["episode_id"]

                def send(phase, episode=None):
                    node.episode_callback(SimpleNamespace(data=json.dumps(
                        dict(phase=phase, episode=episode, boundary_id=boundary))))

                old = deepcopy(plan)
                old["scene_generation"].pop("applied_body_poses")
                send("playing", old)
                with self.assertRaisesRegex(ValueError, "verified initial scene"):
                    node.episode_metadata()
                send("playing", plan)
                def open_bag(*args, **kwargs):
                    before_open = json.loads(node._episode_pub.publish.call_args.args[0].data)
                    self.assertEqual(before_open["event_type"], "recording_prepared")
                    self.assertEqual(before_open["episode"], plan)
                    return self.process

                self.popen.side_effect = open_bag
                node.recording_callback(harness.Bool(True))
                path = node._episode_path
                self.assertIn("_seed_42_", path.name)
                recorded = json.loads((path/"episode.json").read_text())["bfm"]["episode"]
                self.assertEqual(recorded, plan)
                self.assertEqual("/bfm/observation" in node.topics, sync)
                harness.finalized_bag(node._bag_path)
                counts = {"/bfm/observation": 2, "/bfm/observation/diagnostics": 1} if sync else {}

                def persist_counts():
                    (node._bag_path/"metadata.yaml").write_text(json.dumps(dict(
                        rosbag2_bagfile_information=dict(topics_with_message_count=[
                            dict(topic_metadata=dict(name=topic), message_count=count)
                            for topic, count in counts.items()]))))

                persist_counts()
                self.assertFalse(node._bag_finalized())
                counts["/bfm/episode"] = 1
                persist_counts()
                self.assertTrue(node._bag_finalized())
                node._publish_recording_event("recording_ready")
                message = node._episode_pub.publish.call_args.args[0]
                data = BytesIO()
                with Writer(data) as writer:
                    schema = writer.register_msgdef("std_msgs/String", "string data\n")
                    writer.write_message("/bfm/episode", schema, message, log_time=1)
                data.seek(0)
                [(_, _, _, decoded)] = make_reader(data, decoder_factories=[DecoderFactory()]).iter_decoded_messages()
                self.assertEqual(json.loads(decoded.data)["episode"], recorded)
                stop = Mock(return_value=True)
                node.stop_recording = stop
                send("stopped")
                stop.assert_called_with("user_stop")
                with self.assertRaisesRegex(ValueError, "playing|measurements"):
                    node.episode_metadata()
                if not sync:
                    first = path
                else:
                    self.assertNotEqual(path, first)
