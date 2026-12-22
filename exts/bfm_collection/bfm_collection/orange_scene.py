"""Episode-seeded planning for v1.3. All geometry is read while stopped."""

from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import random
import secrets
import subprocess
from uuid import uuid4

import numpy as np
from pxr import Gf, Usd, UsdGeom

from isaac_eff_control.scene_options import MAX_SEED, MODES, SCENE, VERSION, launch_options, valid_seed

from .orange_support import covers_rectangle, EPS
from .scene_randomizer import CONTAINER_PATH, collision_shapes, overlaps, tabletop_triangles

AXES = ("x", "y")
ORANGE_PATH = "/World/Task/Things/orange2"


def validate_configuration(cfg):
    def finite(v):
        return type(v) in (int, float) and math.isfinite(v)

    if type(cfg.get("version")) is not int or cfg["version"] != VERSION:
        raise ValueError("Unsupported orange scene randomization version")
    if cfg.get("spawn_mode") not in MODES:
        raise ValueError("Invalid configured orange spawn_mode")
    if cfg["seed"] is not None and not valid_seed(cfg["seed"]):
        raise ValueError("Configured seed must be an unsigned 64-bit integer or null")
    margin = cfg.get("orange_edge_margin_m")
    if not finite(margin) or margin < 0:
        raise ValueError("orange_edge_margin_m must be finite and nonnegative")
    yaw = [cfg.get("container_yaw_" + key) for key in ("min", "max")]
    if not all(map(finite, yaw)) or yaw[0] > yaw[1] or max(map(abs, yaw)) > math.pi:
        raise ValueError("Container yaw interval must be ordered within [-pi, pi]")
    if max(abs(cfg["yaw_min"]), abs(cfg["yaw_max"])) > math.pi:
        raise ValueError("Orange yaw interval must be within [-pi, pi]")
    workspace = cfg.get("left_arm_workspace")
    if not isinstance(workspace, dict) or set(workspace) != {"orange", "placement"}:
        raise ValueError("left_arm_workspace requires orange and placement entries")
    for role, box in workspace.items():
        if box is None:
            continue
        if (not isinstance(box, dict) or set(box) != {"min", "max"}
                or any(not isinstance(box[key], list) or len(box[key]) != 3 for key in box)
                or not all(map(finite, box["min"] + box["max"]))
                or not all(a < b for a, b in zip(box["min"], box["max"]))):
            raise ValueError(f"Invalid Cartesian workspace for {role}")


def points(region):
    x0, x1, y0, y1 = (region[key] for key in ("x_min", "x_max", "y_min", "y_max"))
    return {"center": ((x0 + x1)*.5, (y0 + y1)*.5),
            "xmin_ymin": (x0, y0), "xmin_ymax": (x0, y1),
            "xmax_ymin": (x1, y0), "xmax_ymax": (x1, y1)}


def stream(seed, purpose):
    # SHA-256 domains keep draws stable if a different sampler gains a draw.
    return random.Random(int.from_bytes(hashlib.sha256(f"{seed}:{purpose}".encode()).digest(), "big"))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def mesh_vertices(stage, path, collision_only):
    """Read composed collision meshes, and visuals when checking orange support."""
    prim = stage.GetPrimAtPath(path)
    root_inverse = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
    shapes = (collision_shapes(prim) if collision_only else
              Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
    vertices = []
    for shape in shapes:
        if shape.IsA(UsdGeom.Mesh):
            points = UsdGeom.Mesh(shape).GetPointsAttr().Get()
        elif shape.IsA(UsdGeom.Cube):
            half = UsdGeom.Cube(shape).GetSizeAttr().Get() / 2
            points = [(x, y, z) for x in (-half, half) for y in (-half, half) for z in (-half, half)]
        elif collision_only:
            raise ValueError(f"Unsupported container collider {shape.GetPath()}")
        else:
            continue
        matrix = UsdGeom.Xformable(shape).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * root_inverse
        vertices.extend(tuple(matrix.Transform(Gf.Vec3d(*p))) for p in points)
    if not vertices or not np.isfinite(vertices).all():
        raise ValueError(f"Missing or nonfinite footprint vertices for {path}")
    return np.asarray(vertices)


def rotated_bounds(vertices, quat):
    rotation = np.asarray(Gf.Matrix3d(quat))
    vertices = vertices @ rotation
    return vertices.min(axis=0), vertices.max(axis=0)


def pose_quaternion(pose):
    return Gf.Quatd(pose[6], Gf.Vec3d(*pose[3:6]))


def quaternion_values(q):
    return [*q.GetImaginary(), q.GetReal()]


def yaw_quaternion(yaw):
    return Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat().GetNormalized()


def shifted_bounds(bounds, xyz):
    return tuple(bound + xyz for bound in bounds)


class OrangeScene:
    def __init__(self, planner):
        self.planner = planner
        self.cfg = planner.config
        self.options = launch_options(SCENE, self.cfg)
        self.orange = self.cfg["object_spawn_region"]
        self.container = self.cfg["container_spawn_region"]
        self.orange_vertices = mesh_vertices(planner.stage, ORANGE_PATH, collision_only=False)
        self.box_vertices = mesh_vertices(planner.stage, CONTAINER_PATH, collision_only=True)
        self.box_rotation = planner.container_transform.ExtractRotationQuat().GetNormalized()
        self.box_origin = np.asarray(planner.container_transform.ExtractTranslation())
        self.level = float(planner.container_bounds[0][2])
        self.previous = None
        self.asset_ids = self._asset_ids()
        self.config_id = digest(json.dumps(planner.data, sort_keys=True, allow_nan=False).encode())
        try:
            self.commit = subprocess.check_output(
                ["git", "-C", str(planner.repository), "rev-parse", "HEAD"],
                text=True, stderr=subprocess.DEVNULL, timeout=3).strip()
        except (OSError, subprocess.SubprocessError):
            self.commit = None

    def _asset_ids(self):
        repo = self.planner.repository.resolve()
        assets = {repo / self.cfg["object_assets"][0]}
        for layer in self.planner.stage.GetUsedLayers():
            if layer.realPath and Path(layer.realPath).is_file():
                path = Path(layer.realPath).resolve()
                if path.is_relative_to(repo):
                    assets.add(path)
        return {str(p.relative_to(repo)): digest(p.read_bytes()) for p in sorted(assets)}

    def _geometry(self):
        stage = self.planner.stage
        table = self.cfg["table_prim_path"]
        triangles = tabletop_triangles(stage, table)
        tolerance = self.cfg["surface_tolerance_m"]
        self.support = [tuple(tuple(p[:2]) for p in t) for t in triangles
                        if all(abs(p[2] - self.level) <= tolerance for p in t)]
        if not self.support:
            raise ValueError(f"No tabletop collision faces at container support Z={self.level:.9f}")
        vertices = [p for triangle in self.support for p in triangle]
        self.table_outer = (np.min(vertices, axis=0), np.max(vertices, axis=0))
        exclusions = (table, CONTAINER_PATH, self.cfg["pool_path"], self.cfg["parking_path"])
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
        self.obstacles = []
        robot_root = self.planner.data["provenance"]["robot_root"]
        for shape in collision_shapes(stage.GetPseudoRoot()):
            path = str(shape.GetPath())
            if any(path == prefix or path.startswith(prefix + "/") for prefix in exclusions):
                continue
            bound = cache.ComputeWorldBound(shape).ComputeAlignedRange()
            if not bound.IsEmpty():
                self.obstacles.append((path, tuple(bound.GetMin()), tuple(bound.GetMax())))
        if not any(path.startswith(robot_root + "/") for path, _, _ in self.obstacles):
            raise ValueError(f"Missing robot collision bounds under {robot_root}")
        self.support_id = digest(json.dumps(sorted(tuple(sorted(tuple(p) for p in t)) for t in triangles),
                                            allow_nan=False).encode())
        # Higher horizontal faces on the table are obstacles at this support
        # level, even though the tabletop's collider participates in support.
        for triangle in triangles:
            if min(p[2] for p in triangle) > self.level + tolerance:
                self.obstacles.append((table + " (above tabletop)",
                                       np.min(triangle, axis=0), np.max(triangle, axis=0)))

    def _check_workspace(self, role, point):
        box = self.cfg["left_arm_workspace"][role]
        if box is not None and any(v < a - EPS or v > b + EPS
                                   for v, a, b in zip(point, box["min"], box["max"])):
            raise ValueError(f"{role} at {list(point)} is outside the configured left-arm workspace")

    def _check_footprint(self, label, bounds, margin):
        lo, hi = bounds
        if not covers_rectangle(self.support, lo, hi, margin):
            raise ValueError(f"{label} footprint {lo.tolist()}..{hi.tolist()} with {margin} m "
                             f"edge margin is outside the supported tabletop at Z={self.level:.9f}")
        for prim_path, other_lo, other_hi in self.obstacles:
            # Above-table faces with no width in Z are already separated by
            # other scene margins unless the spawn intersects their vicinity.
            if overlaps(lo, hi, other_lo, other_hi, self.cfg["obstacle_margin_m"]):
                raise ValueError(f"{label} intersects clearance bounds of {prim_path}")

    def _effective_box_region(self, bounds):
        half = (bounds[1][:2] - bounds[0][:2])/2 + self.cfg["edge_margin_m"]
        lo, hi = self.table_outer
        region = {}
        for i, axis in enumerate(AXES):
            region[axis+"_min"] = max(self.container[axis+"_min"], float(lo[i]+half[i]))
            region[axis+"_max"] = min(self.container[axis+"_max"], float(hi[i]-half[i]))
            if region[axis+"_min"] > region[axis+"_max"]:
                raise ValueError(f"Container yaw has no supported {axis.upper()} interval within its region")
        return region

    def _validate_pair(self, orange, container):
        orange_rot, box_rot = pose_quaternion(orange), pose_quaternion(container)
        orange_bounds = shifted_bounds(rotated_bounds(self.orange_vertices, orange_rot), orange[:3])
        local_box = rotated_bounds(self.box_vertices, box_rot)
        box_bounds = shifted_bounds(local_box, container[:3])
        box_center = (box_bounds[0]+box_bounds[1])/2
        if any(abs(lo[2] - self.level - clearance) > 1e-7 for lo, clearance in (
                (orange_bounds[0], self.cfg["clearance_m"]), (box_bounds[0], 0.))):
            raise ValueError("Object poses do not have the configured tabletop support heights")
        for label, xy, region in (("Orange", orange, self.orange), ("Container", box_center, self.container)):
            if any(not region[a+"_min"]-EPS <= xy[i] <= region[a+"_max"]+EPS for i, a in enumerate(AXES)):
                raise ValueError(f"{label} centre {list(xy[:2])} is outside its configured region")
        self._check_workspace("orange", orange[:3])
        goal = self.planner.data["parameters"]["goal_local_center"]
        placement = Gf.Vec3d(*container[:3]) + box_rot.Transform(Gf.Vec3d(*goal))
        self._check_workspace("placement", placement)
        self._check_footprint("Orange", orange_bounds, self.cfg["orange_edge_margin_m"])
        self._check_footprint("Container", box_bounds, self.cfg["edge_margin_m"])
        if overlaps(*orange_bounds, *box_bounds, self.cfg["obstacle_margin_m"]):
            raise ValueError("Orange intersects container clearance bounds")
        return self._effective_box_region(local_box)

    def _sample(self, seed, point_id=None):
        name = point_id or "random"
        xy_rng, orange_yaw, box_xy, box_yaw = [stream(seed, name + "/" + k) for k in
                                              ("orange_xy", "orange_yaw", "box_xy", "box_yaw")]
        error = None
        for _ in range(self.cfg["max_attempts"]):
            try:
                xy = points(self.orange)[point_id] if point_id else tuple(
                    xy_rng.uniform(self.orange[a+"_min"], self.orange[a+"_max"]) for a in AXES)
                yaw = orange_yaw.uniform(self.cfg["yaw_min"], self.cfg["yaw_max"])
                rotation = yaw_quaternion(yaw)
                orange_lo, _ = rotated_bounds(self.orange_vertices, rotation)
                orange = [*xy, self.level - float(orange_lo[2]) + self.cfg["clearance_m"],
                          *quaternion_values(rotation)]
                box_rotation = yaw_quaternion(box_yaw.uniform(
                    self.cfg["container_yaw_min"], self.cfg["container_yaw_max"])) * self.box_rotation
                bounds = rotated_bounds(self.box_vertices, box_rotation)
                region = self._effective_box_region(bounds)
                center = np.array([box_xy.uniform(region[a+"_min"], region[a+"_max"]) for a in AXES])
                origin = center - (bounds[0][:2]+bounds[1][:2])/2
                container = [*origin.tolist(), self.level - float(bounds[0][2]),
                             *quaternion_values(box_rotation)]
                self._validate_pair(orange, container)
                return orange, container, yaw
            except ValueError as candidate_error:
                error = candidate_error
        raise ValueError(f"No valid {name} placement at last orange XY {xy} after {self.cfg['max_attempts']} attempts. "
                         f"Last rejection: {error}") from error

    def _read_restore(self):
        path = Path(self.options["restore"]).expanduser()
        try:
            episode = json.loads(path.read_text())["bfm"]["episode"]
            scene = episode["scene_generation"]
            if (scene["scene"] != SCENE or scene["config_sha256"] != self.config_id
                    or scene["assets_sha256"] != self.asset_ids
                    or scene["support_sha256"] != self.support_id):
                raise ValueError("scene, configuration or local assets differ")
            if self.options["method"] == "seed" and scene["randomization_version"] != VERSION:
                raise ValueError("randomization version differs. Use transforms with compatible assets")
            if not valid_seed(scene["seed"]) or scene["spawn_mode"] not in MODES:
                raise ValueError("invalid recorded seed or spawn mode")
            return episode, scene
        except (OSError, KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Cannot restore {path}: {error}") from error

    def _direct(self, episode, mode, point):
        try:
            transforms = episode["body_poses"]
            if set(transforms) != {ORANGE_PATH, CONTAINER_PATH}:
                raise ValueError("recorded body roles do not match scene")
            orange, box = transforms[ORANGE_PATH], transforms[CONTAINER_PATH]
            for pose in (orange, box):
                if (not isinstance(pose, list) or len(pose) != 7
                        or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)
                        or not math.isclose(math.hypot(*pose[3:]), 1., abs_tol=1e-6)):
                    raise ValueError("invalid recorded pose")
            expected = "center" if mode == "center" else point if mode == "five_points" else None
            if mode == "five_points" and expected not in points(self.orange):
                raise ValueError("missing recorded five-point identity")
            if expected is not None and orange[:2] != list(points(self.orange)[expected]):
                raise ValueError("recorded orange XY does not match its point")
            yaw = self._check_yaw(orange, Gf.Quatd(1), "yaw_")
            self._check_yaw(box, self.box_rotation, "container_yaw_")
            self._validate_pair(orange, box)
            return orange, box, yaw
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Invalid recorded transformations: {error}") from error

    def _check_yaw(self, pose, base, prefix):
        rotation = pose_quaternion(pose) * base.GetInverse()
        if math.hypot(*rotation.GetImaginary()[:2]) > 1e-7:
            raise ValueError("recorded orientation tips the object off its base")
        direction = rotation.Transform(Gf.Vec3d(1, 0, 0))
        yaw = math.atan2(direction[1], direction[0])
        lower, upper = self.cfg[prefix+"min"], self.cfg[prefix+"max"]
        for equivalent in (yaw, yaw + math.tau, yaw - math.tau):
            if lower - EPS <= equivalent <= upper + EPS:
                return equivalent
        raise ValueError("recorded orientation is outside configured yaw interval")

    def prepare(self):
        self._geometry()
        option = self.options
        if self.previous is not None and option["reset"] == "repeat":
            result = deepcopy(self.previous)
            self._validate_pair(result["body_poses"][ORANGE_PATH], result["body_poses"][CONTAINER_PATH])
            result["episode_id"] = uuid4().hex
            result["scene_generation"]["seed_source"] = "repeat"
            return result

        restore_episode, restored = (self._read_restore() if self.previous is None and option["restore"]
                                     else (None, None))
        if restored:
            seed, mode, source = restored["seed"], restored["spawn_mode"], "restore_" + option["method"]
        elif self.previous is None and option["seed"] is not None:
            seed, mode, source = option["seed"], option["mode"], "explicit_or_configured"
        else:
            mode = self.previous["scene_generation"]["spawn_mode"] if self.previous else option["mode"]
            seed, source = secrets.randbits(64), "automatic"
            if self.previous and seed == self.previous["scene_generation"]["seed"]:
                seed = (seed + 1) & MAX_SEED
        point = None
        if restored and option["method"] == "transforms":
            point = restored.get("point_id")
            orange, box, yaw = self._direct(restore_episode, mode, point)
        elif mode == "five_points":
            # Fail closed when the configuration cannot support all five.
            # Independent per-point streams make the uniform draw independent
            # of the number of rejections used to find each valid pair.
            candidates = {key: self._sample(seed, key) for key in points(self.orange)}
            point = stream(seed, "five_point_selection").choice(tuple(candidates))
            orange, box, yaw = candidates[point]
        else:
            orange, box, yaw = self._sample(seed, "center" if mode == "center" else None)
        if restored and option["method"] == "seed":
            if (point != restored.get("point_id")
                    or restore_episode.get("body_poses") != {ORANGE_PATH: orange, CONTAINER_PATH: box}):
                raise ValueError("Recorded seed generated different poses. Check compatibility or use transforms")

        effective = self._validate_pair(orange, box)
        for path in (ORANGE_PATH, CONTAINER_PATH):
            self.planner._validate_body(path)
        transform = Gf.Matrix4d(1).SetRotate(pose_quaternion(box))
        transform.SetTranslateOnly(Gf.Vec3d(*box[:3]))
        asset = self.cfg["object_assets"][0]
        metadata = dict(scene=SCENE, randomization_version=VERSION, seed=seed, seed_source=source,
                        spawn_mode=mode, reset_mode=option["reset"], point_id=point,
                        selected_xy_m=orange[:2], orange_region_m=dict(self.orange),
                        container_region_m=dict(self.container), container_table_outer_region_m=effective,
                        ready_pose="v1_2_manipulation_orange_left:authored_READY",
                        config_sha256=self.config_id, assets_sha256=self.asset_ids,
                        support_sha256=self.support_id, repository_commit=self.commit,
                        restored_from_episode=restore_episode["episode_id"] if restored else None)
        result = dict(episode_id=uuid4().hex, asset=Path(asset).name, asset_path=asset,
                      object_prim_path=ORANGE_PATH, container_prim_path=CONTAINER_PATH, parking_positions={},
                      scenario=self.cfg["scenario"], layout=self.cfg["fixed_layout"], position=orange[:3], yaw=yaw,
                      orientation_xyzw=orange[3:], container_position=box[:3],
                      container_offset=(box[:3]-self.box_origin).tolist(),
                      container_transform=[list(row) for row in transform],
                      body_poses={ORANGE_PATH: orange, CONTAINER_PATH: box},
                      placement_regions={"left": dict(self.orange), "right": dict(self.container)},
                      scene_generation=metadata)
        self.previous = deepcopy(result)
        return result
