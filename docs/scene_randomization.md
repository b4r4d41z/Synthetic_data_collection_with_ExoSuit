# Reproducible orange-left collection

`v1_3_manipulation_orange_left` inherits the complete v1.2 USD stage,
including the robot, authored READY state, table, orange, container, collision
geometry and camera graphs. It supplies a separate placement configuration.
Launch v1.2 by name to use its original placement workflow.

## World coordinates and support

The v1.2 planner computes its orange region from the composed container
collision bounds plus ±0.06 m offsets. The underlying container at that
template pose has footprint centre XY
`(1.0048664420853417, 4.441446304321289)`. The robot base rotation is
identity in world coordinates. The left shoulder has positive lateral
offset and the right shoulder has negative lateral offset. The desk and
orange area lie along world +X from the base. Moving right and toward
the robot therefore subtracts 0.10 m from world Y and world X respectively.

| Metres | v1.2 | v1.3 |
|---|---|---|
| X minimum | 0.9448664420853417 | 0.8448664420853417 |
| X maximum | 1.0648664420853418 | 0.9648664420853417 |
| Y minimum | 4.3814463043212895 | 4.281446304321289 |
| Y maximum | 4.501446304321289 | 4.401446304321289 |
| v1.3 centre | | (0.9048664420853417, 4.341446304321289) |

The square is 0.12 × 0.12 m. v1.3 uses the orange body's centreline at its
USD origin as the XY anchor. Its nominal v1.2 bounding-box anchor differs
from this by only a few nanometres at zero yaw. The planner rotates the actual
composed orange mesh vertices, including the stem, around the centreline.
The maximum horizontal distance from that anchor to any measured mesh
vertex is 0.035911794 m. Rotating the bounding rectangle of the unrotated
mesh would overestimate the required support at some angles.

The orange-specific edge margin in v1.3 is 0.005 m, compared with the
0.025 m margin retained for the container. On a modeled desk with its
near X edge at 0.7938711231706725 m, the physical orange footprint leaves
at least 0.01508 m to that edge at the nearest X corner for any yaw.
The old margin would exclude that corner on the modeled support.
The new margin still requires the complete rotated footprint envelope plus
5 mm of support, the original object and obstacle clearances, and the
original 5 mm vertical drop clearance. The runtime computes coverage from
the actual loaded tabletop collider faces. It rejects unsupported points.

The container starts at the world collision-footprint centre
**(1.023, 4.055) m**, configured under `container_fixed_center`. The nominal
centre region remains X `[0.95, 1.025]` and Y `[3.99, 4.12]` m for validation.
The planner preserves the composed authored orientation with zero additional
yaw. At that rotation the collision footprint measures approximately
0.4027248323 × 0.3006490171 m. The centre lies 0.08494214117424082 m in
negative X from the body origin. The planned body-origin XY is
**(1.1079421411742407, 4.055) m**.

The planner reads the tabletop collider surface at the configured centre
near the authored support height. It subtracts the rotated collision
mesh's lowest body-local Z, **−8.940696516468449 × 10⁻¹⁰ m**, to calculate
body-origin Z. For the modeled 0.75 m tabletop, the full body pose is
XYZ **(1.1079421411742407, 4.055, 0.7500000008940697) m** and XYZW
**(0, 0, 0, 1)**. Runtime Z comes from the loaded collision surface. The
existing 0.025 m container edge margin, full footprint coverage, workspace
and collision-clearance checks all apply to this fixed pose. Failure
reports the configured coordinates and the rejected constraint.

For the modeled support, the container centre outer bounds are
X `[1.0202335393188582, 1.025]` and Y `[3.99, 4.12]` m. This uses the
authored desk X translation of 1.1938711231706725 m and a modeled
0.40 m half-depth. The fixed X has about 2.77 mm of additional clearance
beyond the required near-edge margin on that model. The NVIDIA tabletop
payload was unavailable in the host environment. Check the real bounds,
height and support at the fixed centre in Isaac Sim.

Fixed placement applies at episode initialization. During simulation the
container remains a dynamic rigid body and can be moved by contact.
STOP/PLAY restores its pose and zeros its linear and angular velocities.

## Spawn configuration

Edit the v1.3 `sorting_scene.json` before launching. Rebuild the installed
configuration if the recorder uses a copied install. The recorder checks the
configuration identity against the active simulator.

| Setting | Behaviour |
|---|---|
| `object_spawn_region` | Orange centreline XY rectangle in world metres |
| `container_fixed_center` | Fixed collision-footprint-centre world X and Y in metres |
| `container_spawn_region` | Nominal container centre bounds for validation |
| `yaw_min`, `yaw_max` | Orange yaw in radians, uniform proposal. Set equal to fix orientation |
| `orange_edge_margin_m`, `edge_margin_m` | Orange and container support margins respectively |
| `max_attempts` | Maximum proposals per continuous placement or per required discrete point |
| `left_arm_workspace` | Optional world XYZ boxes with `min` and `max` vectors. `orange` checks the orange body origin and `placement` checks the transformed goal centre. Default null disables each test |

The existing collision settings are kept. Placement is checked while
stopped. The planner checks rectangular support coverage, pre-placement
robot and environment collider bounds, orange/container exclusion and
the optional workspace. A Cartesian workspace is a configurable filter.
The task has no integrated left-arm IK validator. Approaching, grasping,
transferring and placing the orange require separate lab verification with
the real robot model, joint limits and operating poses.

| `ORANGE_SPAWN_MODE` | Orange position |
|---|---|
| `random` | Default. Uniform XY proposals in the orange rectangle, conditioned on support and clearance |
| `center` | Fixed geometric centre. Yaw is independently sampled within the existing bounds |
| `grid_3x3` | One of the nine points below, drawn uniformly after preflight |

All three modes use the fixed container. The grid is the Cartesian product
of the configured minima, midpoints and maxima. The square is unchanged
and adjacent coordinates are 0.06 m apart on each axis.

| Point ID | World X (m) | World Y (m) |
|---|---:|---:|
| `xmin_ymin` | 0.8448664420853417 | 4.281446304321289 |
| `xmin_ymid` | 0.8448664420853417 | 4.341446304321289 |
| `xmin_ymax` | 0.8448664420853417 | 4.401446304321289 |
| `xmid_ymin` | 0.9048664420853417 | 4.281446304321289 |
| `center` | 0.9048664420853417 | 4.341446304321289 |
| `xmid_ymax` | 0.9048664420853417 | 4.401446304321289 |
| `xmax_ymin` | 0.9648664420853417 | 4.281446304321289 |
| `xmax_ymid` | 0.9648664420853417 | 4.341446304321289 |
| `xmax_ymax` | 0.9648664420853417 | 4.401446304321289 |

The planner preflights every grid point with its own seeded orange yaw
stream and the existing retry limit. If preflight fails, episode preparation
stops with the point ID, coordinates and last rejection. Successful
preflight keeps the full grid for the independent seeded uniform draw.
Consecutive automatic seeds can select the same point. Replace
`ORANGE_SPAWN_MODE=five_points` with `ORANGE_SPAWN_MODE=grid_3x3`.
The launcher reports a migration error for the obsolete value.

## Launch and reset

In the Jazzy/Isaac container with the normal assets and ExoSuit bridge:

```bash
source /opt/ros/jazzy/setup.bash
cd exo2isaacsim
colcon build --symlink-install --packages-select dynamic_biped isaac_eff_control
source install/setup.bash
cd ..
bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
# In a separate terminal in the same repository
bash start_isaac_control.sh
```

Use one of the following instead of the simulator launch above.

```bash
OBSERVATION_SYNC=0 ORANGE_SPAWN_MODE=center SCENE_SEED=42 \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
OBSERVATION_SYNC=0 ORANGE_SPAWN_MODE=grid_3x3 SCENE_SEED=random \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
OBSERVATION_SYNC=0 ORANGE_SPAWN_MODE=random SCENE_SEED=random \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
OBSERVATION_SYNC=1 ORANGE_SPAWN_MODE=grid_3x3 SCENE_SEED=random \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
bash launch_bfm_isaac.sh v1_2_manipulation_orange_left
```

| `SCENE_SEED` | Initial plan and subsequent STOP/PLAY |
|---|---|
| `random` | Draw a new unsigned 64-bit seed before each plan. Consecutive episodes have different seeds |
| Decimal integer from 0 through 18446744073709551615 | Use this seed on launch and repeat the validated initial poses after every STOP |
| Unset | Use the JSON `randomization.seed`. A number is fixed and `null` (the shipped default) draws a new seed per episode |

An explicit `SCENE_SEED` takes precedence over the JSON default, including
when `random` overrides a configured number. Orange spawn mode is independent.
For example, a random seed with `center` fixes the orange position while
its yaw can vary. A fixed seed repeats the complete initial plan on
restart with compatible configuration, assets, geometry and generator
version. The container pose is independent of the seed.

Each STOP/PLAY attempt gets a new episode ID and fresh readback. PAUSE/PLAY
resumes the same episode. The existing timeline reset restores the inherited
READY pose and the live pool applies the planned transforms, zeros object
velocities and verifies readback before recording becomes available.

Remove `SCENE_RESET_MODE` from shell environments and launcher scripts.
Use `SCENE_SEED=random` for the previous new-scene behaviour or a numeric
`SCENE_SEED` to repeat an initial scene. Launch rejects the obsolete
variable with a migration message.

`OBSERVATION_SYNC=1` enables the existing observation synchronizer. The
default zero uses legacy collection. The mode is passed to Isaac alongside
the scene options. The control launcher reads the active episode over ROS 2
through the existing workflow.

Wait for PLAN READY before pressing PLAY. The simulator logs the scene seed,
episode ID and selected point at planning. Start recording through the
existing operator control after PLAY and wait for RECORDING. STOP closes
the current bag before the recorder acknowledges the boundary. Start the
next recording with the normal false/true toggle.

## Reproduce a recording

Use the adjacent `episode.json` from a v1.3 recording. Both commands support
`OBSERVATION_SYNC=1`.

```bash
SCENE_RESTORE_FILE=/absolute/path/to/episode.json SCENE_RESTORE_MODE=seed \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left

SCENE_RESTORE_FILE=/absolute/path/to/episode.json SCENE_RESTORE_MODE=transforms \
  bash launch_bfm_isaac.sh v1_3_manipulation_orange_left
```

Restore uses the recorded spawn mode and seed. Omit their environment
overrides. Seed restore regenerates and checks the recorded plan. Transform
restore uses the recorded poses and revalidates the fixed container pose,
grid identity when applicable, support, workspace and clearance. Both
methods require randomization generator version 2 and matching scene,
configuration fingerprint, local USD asset hashes and tabletop support
geometry. Later resets reuse the validated plan with new episode IDs.

Historical bags and datasets retain their existing format. A generator
version 1 recording or a mismatched configuration requires its original
revision and configuration for scene restoration. Read
`bfm.episode.scene_generation.repository_commit` from the sidecar, check
that revision out in a separate worktree, and use the original scene JSON
and assets. Rebuild the ROS workspace there and launch with
`SCENE_RESTORE_FILE` and the desired restore mode. When the commit is
missing or the recording came from an uncommitted checkout, recover the
original checkout or patch and its configuration first. Keep old bags
and sidecars intact. Reproducibility applies to initialization. Later
contacts, controller timing and physics trajectories may vary.

## Recording provenance

The recorder saves `episode.json` next to `bag/`. Inspect
`bfm.episode.scene_generation` for the seed, scene, mode, point, XY regions,
`container_fixed_center_m`, supported container outer bounds, reset policy,
READY pose, sync mode, randomization generator version 2, asset and
configuration fingerprints, and source commit
if available. `bfm.episode.body_poses` has the initial planned world
XYZ plus XYZW for both objects, keyed by USD prim path. The existing
observation and dataset contracts are unchanged.
`scene_generation.applied_body_poses` records the live reset readback at
the time of application. Positions observed after the operator starts
collecting do not replace these values. The active episode is delivered
over the existing transient-local control channel, including to a late
recorder. Existing `/bfm/episode` recording events carry the same episode
payload in MCAP. The recorder publishes the new recording identity before
the bag process starts to refresh its transient-local sample. Finalization
requires an episode metadata count in the bag. Join recording events by
recording_id and episode_id. Filenames retain
`record_<timestamp>_seed_<seed>_<unique_suffix>`. Filenames, logs, JSON and
MCAP store the actual numeric seed for the attempt. The metadata field
`reset_mode` remains for compatibility. Its derived value is `new` for
automatic seeds and `repeat` for fixed seeds or restored scenes. UUIDs
distinguish attempts even when poses and seeds repeat.

## Lab acceptance

1. Open v1.2 and v1.3 with the NVIDIA assets resolved. Compare READY,
   table and environment collision geometry against the inherited stage.
   Check STOP/PLAY after moving both the robot and the object. Verify
   initial joint state before operator input and zero object velocities at
   reset readback.
2. Inspect the measured tabletop outer bounds and the supported footprint
   for all nine grid points, including edge midpoints and different orange
   yaws. Confirm the fixed container height, prim-origin offset and clearance
   against the loaded collision surfaces. Push the container during PLAY,
   then verify its fixed pose, authored rotation and zero velocities at reset.
3. For the left arm, validate IK or teleoperation at each point, including
   approach, grip, lift, transfer and release at the container. Use those
   measurements to set workspace boxes if needed.
4. Repeat a fixed-seed run, restore it using the seed and using the
   transforms, then launch with `SCENE_SEED=random`. Compare planned and
   applied poses across STOP/PLAY, verify seeds and distinct episode IDs,
   and check invalid grid-point diagnostics with a temporarily increased margin.
   Confirm that generator version 1 restore requests identify the incompatibility.
5. Record in legacy and synchronized modes, including a late recorder and
   STOP mid-recording. Compare the JSON to the matching `/bfm/episode`
   payload in MCAP, then run the checks in `docs/observation_sync.md` for
   the synchronized stream.
