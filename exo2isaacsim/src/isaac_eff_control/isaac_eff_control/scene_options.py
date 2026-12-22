"""Launch settings and metadata identity for the reproducible orange-left scene."""

import os
from pathlib import Path
import re

SCENE = "v1_3_manipulation_orange_left"
VERSION = 1
MAX_SEED = (1 << 64) - 1
MODES = ("random", "center", "five_points")
ENV_KEYS = ("ORANGE_SPAWN_MODE", "SCENE_SEED", "SCENE_RESET_MODE",
            "SCENE_RESTORE_FILE", "SCENE_RESTORE_MODE")


def valid_seed(seed):
    return type(seed) is int and 0 <= seed <= MAX_SEED


def launch_options(scene, defaults=None, env=None):
    env = os.environ if env is None else env
    if scene != SCENE:
        if any(key in env for key in ENV_KEYS):
            raise ValueError(f"Scene randomization options require {SCENE}")
        return {}
    defaults = defaults or {}
    mode = env.get("ORANGE_SPAWN_MODE", defaults.get("spawn_mode", "random"))
    if mode not in MODES:
        raise ValueError(f"ORANGE_SPAWN_MODE must be one of {', '.join(MODES)}")
    reset = env.get("SCENE_RESET_MODE", "new")
    if reset not in ("new", "repeat"):
        raise ValueError("SCENE_RESET_MODE must be new or repeat")
    seed = defaults.get("seed")
    if "SCENE_SEED" in env:
        raw = env["SCENE_SEED"]
        if not re.fullmatch(r"[0-9]{1,20}", raw) or not valid_seed(int(raw)):
            raise ValueError("SCENE_SEED must be a decimal unsigned 64-bit integer")
        seed = int(raw)
    if seed is not None and not valid_seed(seed):
        raise ValueError("Configured seed must be an unsigned 64-bit integer or null")
    restore = env.get("SCENE_RESTORE_FILE")
    method = env.get("SCENE_RESTORE_MODE", "seed")
    if method not in ("seed", "transforms"):
        raise ValueError("SCENE_RESTORE_MODE must be seed or transforms")
    if restore is not None:
        if (not restore or not Path(restore).expanduser().is_file()
                or not os.access(Path(restore).expanduser(), os.R_OK)):
            raise ValueError("SCENE_RESTORE_FILE must name a readable episode.json")
        restore = str(Path(restore).expanduser().resolve())
        if "SCENE_SEED" in env or "ORANGE_SPAWN_MODE" in env:
            raise ValueError("Restore supplies the seed and spawn mode. Remove their launch overrides")
    elif "SCENE_RESTORE_MODE" in env:
        raise ValueError("SCENE_RESTORE_MODE requires SCENE_RESTORE_FILE")
    return dict(mode=mode, reset=reset, seed=seed, restore=restore, method=method)
