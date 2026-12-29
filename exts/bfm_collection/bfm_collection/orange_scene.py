"""Episode-seeded planning for v1.3. All geometry is read while stopped."""

from copy import deepcopy
from decimal import Decimal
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

from isaac_eff_control.scene_options import (
    MAX_SEED, MODES, SCENE, VERSION, launch_options, valid_seed, validate_spawn_mode,
)

from .orange_support import covers_rectangle, EPS
from .scene_randomizer import CONTAINER_PATH, collision_shapes, overlaps, surface_height, tabletop_triangles

AXES = ("x", "y")
ORANGE_PATH = "/World/Task/Things/orange2"


def validate_configuration(cfg):
    def finite(v):
        return type(v) in (int, float) and math.isfinite(v)

    if type(cfg.get("version")) is not int or cfg["version"] != VERSION:
        raise ValueError("Unsupported orange scene randomization version")
    validate_spawn_mode(cfg.get("spawn_mode"))
    if cfg["seed"] is not None and not valid_seed(cfg["seed"]):
        raise ValueError("Configured seed must be an unsigned 64-bit integer or null")
    margin = cfg.get("orange_edge_margin_m")
    if not finite(margin) or margin < 0:
        raise ValueError("orange_edge_margin_m must be finite and nonnegative")
    center = cfg.get("container_fixed_center")
    if not isinstance(center, dict) or set(center) != set(AXES) or not all(map(finite, center.values())):
        raise ValueError("container_fixed_center requires finite world x and y coordinates")
    region = cfg["container_spawn_region"]
    if any(not region[axis+"_min"] <= center[axis] <= region[axis+"_max"] for axis in AXES):
        raise ValueError(f"Fixed container centre {center} is outside the configured container region")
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
    def axis_values(axis):
        low, high = region[axis+"_min"], region[axis+"_max"]
        # Bisect the configured decimal values before converting back to metres.
        midpoint = float((Decimal(str(low)) + Decimal(str(high))) / 2)
        return (("min", low), ("mid", midpoint), ("max", high))

    return {"center" if x_id == y_id == "mid" else f"x{x_id}_y{y_id}": (x, y)
            for x_id, x in axis_values("x")
            for y_id, y in axis_values("y")}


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
        self.container_center = tuple(self.cfg["container_fixed_center"][axis] for axis in AXES)
        self.orange_vertices = mesh_vertices(planner.stage, ORANGE_PATH, collision_only=False)
        self.box_vertices = mesh_vertices(planner.stage, CONTAINER_PATH, collision_only=True)
        self.box_rotation = planner.container_transform.ExtractRotationQuat().GetNormalized()
        self.box_origin = np.asarray(planner.container_transform.ExtractTranslation())
        self.authored_level = float(planner.container_bounds[0][2])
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
        support_faces = [t for t in triangles if all(abs(p[2] - self.authored_level) <= tolerance for p in t)]
        self.level = surface_height(support_faces, *self.container_center)
        if self.level is None:
            raise ValueError(f"Fixed container centre {self.container_center} has no tabletop collision "
                             f"surface near authored support Z={self.authored_level:.9f}")
        self.support = [tuple(tuple(p[:2]) for p in t) for t in support_faces
                        if all(abs(p[2] - self.level) <= tolerance for p in t)]
        if not self.support:
            raise ValueError(f"No tabletop collision faces within tolerance of fixed container support Z={self.level}")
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
                raise ValueError(f"Fixed container centre {self.container_center}: no supported {axis.upper()} interval")
        return region

    def _fixed_container(self):
        lo, hi = rotated_bounds(self.box_vertices, self.box_rotation)
        region = self._effective_box_region((lo, hi))
        if any(not region[axis+"_min"]-EPS <= xy <= region[axis+"_max"]+EPS
               for axis, xy in zip(AXES, self.container_center)):
            raise ValueError(f"Fixed container centre {self.container_center} is outside the "
                             f"table-supported centre region {region}")
        origin_xy = self.container_center - (lo[:2]+hi[:2])/2
        position = [*origin_xy.tolist(), self.level - float(lo[2])]
        bounds = shifted_bounds((lo, hi), position)
        goal = self.planner.data["parameters"]["goal_local_center"]
        placement = Gf.Vec3d(*position) + self.box_rotation.Transform(Gf.Vec3d(*goal))
        self._check_workspace("placement", placement)
        self._check_footprint(f"Fixed container centre {self.container_center}", bounds, self.cfg["edge_margin_m"])
        return [*position, *quaternion_values(self.box_rotation)], bounds, region

    def _validate_orange(self, orange, box_bounds):
        rotation = pose_quaternion(orange)
        bounds = shifted_bounds(rotated_bounds(self.orange_vertices, rotation), orange[:3])
        if abs(bounds[0][2] - self.level - self.cfg["clearance_m"]) > 1e-7:
            raise ValueError("Orange pose does not have the configured tabletop support height")
        if any(not self.orange[axis+"_min"]-EPS <= xy <= self.orange[axis+"_max"]+EPS
               for axis, xy in zip(AXES, orange[:2])):
            raise ValueError(f"Orange centre {orange[:2]} is outside its configured region")
        self._check_workspace("orange", orange[:3])
        self._check_footprint("Orange", bounds, self.cfg["orange_edge_margin_m"])
        if overlaps(*bounds, *box_bounds, self.cfg["obstacle_margin_m"]):
            raise ValueError("Orange intersects container clearance bounds")

    def _sample(self, seed, box_bounds, point_id=None):
        name = point_id or "random"
        xy_rng = stream(seed, name + "/orange_xy")
        orange_yaw = stream(seed, name + "/orange_yaw")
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
                self._validate_orange(orange, box_bounds)
                return orange, yaw
            except ValueError as candidate_error:
                error = candidate_error
        raise ValueError(f"No valid {name} placement at last orange XY {xy} after {self.cfg['max_attempts']} attempts. "
                         f"Last rejection: {error}") from error

    def _read_restore(self):
        path = Path(self.options["restore"]).expanduser()
        try:
            episode = json.loads(path.read_text())["bfm"]["episode"]
            scene = episode["scene_generation"]
            revision = scene.get("repository_commit")
            reproduce = "Use the original repository revision and scene configuration"
            if revision:
                reproduce += f" (recorded commit {revision!r})"
            version = scene["randomization_version"]
            if type(version) is not int or version != VERSION:
                raise ValueError(f"Incompatible randomization version {version!r}; "
                                 f"expected {VERSION}. {reproduce}")
            if (scene["scene"] != SCENE or scene["config_sha256"] != self.config_id
                    or scene["assets_sha256"] != self.asset_ids
                    or scene["support_sha256"] != self.support_id):
                raise ValueError(f"Scene, configuration fingerprint, local assets or tabletop support differ. {reproduce}")
            if not valid_seed(scene["seed"]) or scene["spawn_mode"] not in MODES:
                raise ValueError("invalid recorded seed or spawn mode")
            return episode, scene
        except (OSError, KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Cannot restore {path}: {error}") from error

    def _direct(self, episode, mode, point, fixed_box, box_bounds):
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
            expected = "center" if mode == "center" else point if mode == "grid_3x3" else None
            if mode == "grid_3x3" and expected not in points(self.orange):
                raise ValueError("missing recorded grid point identity")
            if expected is not None and orange[:2] != list(points(self.orange)[expected]):
                raise ValueError("recorded orange XY does not match its point")
            if box != fixed_box:
                raise ValueError("recorded container pose differs from the configured fixed pose")
            yaw = self._check_orange_yaw(orange)
            self._validate_orange(orange, box_bounds)
            return orange, yaw
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Invalid recorded transformations: {error}") from error

    def _check_orange_yaw(self, pose):
        rotation = pose_quaternion(pose)
        if math.hypot(*rotation.GetImaginary()[:2]) > 1e-7:
            raise ValueError("recorded orientation tips the object off its base")
        direction = rotation.Transform(Gf.Vec3d(1, 0, 0))
        yaw = math.atan2(direction[1], direction[0])
        lower, upper = self.cfg["yaw_min"], self.cfg["yaw_max"]
        for equivalent in (yaw, yaw + math.tau, yaw - math.tau):
            if lower - EPS <= equivalent <= upper + EPS:
                return equivalent
        raise ValueError("recorded orientation is outside configured yaw interval")

    def prepare(self):
        self._geometry()
        box, box_bounds, effective = self._fixed_container()
        option = self.options
        reuse_initial_scene = option["seed"] is not None or option["restore"] is not None
        if self.previous is not None and reuse_initial_scene:
            result = deepcopy(self.previous)
            if result["body_poses"][CONTAINER_PATH] != box:
                raise ValueError("Tabletop support changed the fixed container pose since the initial episode")
            self._validate_orange(result["body_poses"][ORANGE_PATH], box_bounds)
            result["episode_id"] = uuid4().hex
            result["scene_generation"]["seed_source"] = "repeat"
            return result

        restore_episode, restored = self._read_restore() if option["restore"] else (None, None)
        if restored:
            seed, mode, source = restored["seed"], restored["spawn_mode"], "restore_" + option["method"]
        elif option["seed"] is not None:
            seed, mode, source = option["seed"], option["mode"], "explicit_or_configured"
        else:
            mode = option["mode"]
            seed, source = secrets.randbits(64), "automatic"
            if self.previous and seed == self.previous["scene_generation"]["seed"]:
                seed = (seed + 1) & MAX_SEED
        point = None
        if restored and option["method"] == "transforms":
            point = restored.get("point_id")
            orange, yaw = self._direct(restore_episode, mode, point, box, box_bounds)
        elif mode == "grid_3x3":
            # Preflight all nine before drawing, independently of any retries.
            candidates = {key: self._sample(seed, box_bounds, key) for key in points(self.orange)}
            point = stream(seed, "grid_point_selection").choice(tuple(candidates))
            orange, yaw = candidates[point]
        else:
            orange, yaw = self._sample(seed, box_bounds, "center" if mode == "center" else None)
        if restored and option["method"] == "seed":
            if (point != restored.get("point_id")
                    or restore_episode.get("body_poses") != {ORANGE_PATH: orange, CONTAINER_PATH: box}):
                raise ValueError("Recorded seed generated different poses. Check compatibility or use transforms")

        for path in (ORANGE_PATH, CONTAINER_PATH):
            self.planner._validate_body(path)
        transform = Gf.Matrix4d(1).SetRotate(pose_quaternion(box))
        transform.SetTranslateOnly(Gf.Vec3d(*box[:3]))
        asset = self.cfg["object_assets"][0]
        metadata = dict(scene=SCENE, randomization_version=VERSION, seed=seed, seed_source=source,
                        spawn_mode=mode, reset_mode="repeat" if reuse_initial_scene else "new", point_id=point,
                        selected_xy_m=orange[:2], orange_region_m=dict(self.orange),
                        container_fixed_center_m=dict(zip(AXES, self.container_center)),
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
