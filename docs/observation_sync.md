# Experimental source observations v1

## Build and run

Use the existing Isaac 6.1 container, Jazzy, bridge and MCAP plugin. From the
patched repository root, with the simulator stopped, rebuild both packages.

```bash
source /opt/ros/jazzy/setup.bash
cd exo2isaacsim
colcon build --symlink-install --packages-select dynamic_biped isaac_eff_control
source install/setup.bash
ros2 interface show dynamic_biped/msg/ObservationSnapshot
cd ..
OBSERVATION_SYNC=1 bash launch_bfm_isaac.sh
```

In a second terminal in the same checkout run `bash start_isaac_control.sh`.
Wait for PLAN READY, press PLAY, supply normal operator inputs and follow
the existing recording workflow. Wait for RECORDING before demonstrating.
Use `OBSERVATION_SYNC=0 bash launch_bfm_isaac.sh` or omit the variable for
legacy collection. The extension reads this variable at episode preparation.
The recorder selects the contract from episode control so no tmux variable
propagation is required. Update both processes together. Unsupported modes
fail setup. Historical recordings retain their original interpretation.

## Architecture and timing

At pre-sync, OnPhysicsStep drives the ONDEMAND /clock graph. The Gateway
uses SimPolicyClock on delivered clock samples. The saved joint publisher
reports measured joints with its own sensor timing. Kit post-update reads
live body and articulation tensors for /bfm/state and success. Each of the
three playback graphs initializes an IsaacCreateRenderProduct feeding a
ROS2CameraHelper. OmniSensorAPI tickRate is 15 Hz at 640 × 480. Neither
equal cadence nor equal headers prove frame association. Legacy conversion
uses bag receipt time. All those publishers remain active.

```text
verified live reset -> settling -> existing task publisher ready
                                      |
PhysX POST_PHYSICS_STEP -> rational deadline -> retained tensors + Fabric key
                                                       |
head, left wrist, right wrist -> NEW_FRAME -> exact sample table join
                                                       |
                                     validate -> atomic /bfm/observation
                                                       |
legacy sensors + control + provenance + outcome ------> MCAP
```

1. After the pool reset, parking checks and first measured state, bind the
   validated creators' actual output paths. Check camera relationships and
   attach CPU RGB and ReferenceTime annotators to each distinct product.
2. Learn phase from the first eligible head frame. At each completed physics
   callback (order 100 after SimulationManager at order 0), read step count,
   simulation time, continuous simulation time and current Fabric rational
   key. Use the existing integer scheduler at POLICY_HZ, currently 15.
   Deadline k is origin + k/15 seconds, with the existing 1 ns floor
   allowance. Select the first crossing, skip expired deadlines and take at
   most one sample. At 100 Hz, for example, intervals alternate between six
   and seven steps. The Gateway has its own origin.
3. On a crossing read the existing sampler. Retain the full DOF vectors used
   to derive the arm slices and the measured 56D message. Recheck identity
   around the read. Success evaluation remains on its original path.
4. On a product-specific NEW_FRAME run the existing SDG pipeline evaluation
   for that event. Require an exact, unique, valid SimulationManager history
   entry for the annotator reference. Require both simulation clocks and
   the exact physics-callback key to agree. Reject stale references per
   product, duplicate components, altered camera bindings and malformed
   buffers. Copy packed RGB before the next callback. Static scenes can
   legitimately have byte-identical pixels. Never infer freshness from
   pixel differences. Never interpolate, restamp a legacy message, or
   substitute the latest image.
5. Publish once all three products agree. Later physics may already have
   completed. This is intentional. The retained measurement is immutable
   during assembly. A newer complete set retires older holes. At most 16
   measurements await frames for up to one monotonic wall second, checked
   on updates and callbacks. Misses produce no observation. PAUSE discards
   pending work but retains sequence and phase. STOP detaches observers.
   A new plan has a new episode ID. Clock rollback or view replacement
   invalidates the run and requires STOP and a fresh plan.

## API evidence and limits

Source review targets [NVIDIA Isaac Sim 6.1.0](https://github.com/isaac-sim/IsaacSim/tree/7c206f75bdadd9e05fc457f19863ca4c3f0cb693/source).
Under that revision see the following implementation paths.

- `deprecated/isaacsim.core.api/python/impl/simulation_context/simulation_context.py`
  implements render-only updates with playSimulations disabled. It warns
  against use in extensions where Kit owns updates. Nested app.update(),
  blocking waits, timeline toggles and controller holds are avoided here.
- `deprecated/isaacsim.sensors.camera/isaacsim/sensors/camera/camera.py`
  pairs NEW_FRAME, SDGPipeline evaluation, ReferenceTime and annotator data.
- `extensions/isaacsim.core.simulation_manager/plugins/isaacsim.core.simulation_manager/`
  contains PluginInterface.cpp and TimeSampleStorage.cpp. Storage may replace
  a shared frame key across substeps. Ordinary lookups can interpolate or
  fall back to current time. The adapter instead checks get_all_samples()
  plus the scheduled key and both clocks.

This is an experimental conditional guarantee. It depends on the installed
build delivering coherent RGB and ReferenceTime for each product event,
serialized callbacks, and rendered transforms representing that Fabric
sample. The private manager binding and graph outputs need live verification.
A frame ID cannot independently prove pixel content, temporal filtering or
absence of motion blur. No camera exposure or render-only barrier is claimed.
If the product phase, substep rendering or history does not permit exact
joins, throughput may be below 15 Hz or zero. No approximate mode is used.
Extra tensor transfers, graph evaluation, image copies and DDS traffic may
reduce real-time factor and change wall-driven response per simulation second.

## Wire and storage contract

- `/bfm/observation` carries dynamic_biped/msg/ObservationSnapshot, volatile
  best effort KEEP_LAST 2. One CDR record contains all components. The key
  is (simulation_session_id, episode_id, step_id). Session is a UUID per
  module lifetime. Sequence starts at one per episode and advances on publish.
  A recording may start mid-episode. physics_step_id is the manager count.
  All clocks with suffix ns are integer nanoseconds. simulation_timestamp_ns
  and monotonic_simulation_ns are the completed measurement and continuous
  manager times. completed_simulation_ns and completed_unix_ns describe
  assembly before DDS publication. No action ID is assigned.
- JointState names follow the live articulation. Effort is empty. BfmState
  preserves its measured fields, frame and units. Native state headers derive
  from the measured simulation time. Image headers derive from the render
  history sample. Images are 640 × 480 rgb8 with stride 1920. Parallel arrays
  use head, left_wrist, right_wrist order, with corresponding _camera frame
  IDs, product paths and original Fabric numerator/denominator pairs.
  Only valid=true is emitted. Invalid sets are counted and discarded.
- `/bfm/observation/diagnostics` carries std_msgs/String JSON, volatile
  reliable KEEP_LAST 2 at most once per wall second while updating.
  observation_sync_skew_ns is simulation skew for the last accepted set.
  camera_capture_latency_ns and observation_assembly_latency_ns are monotonic
  wall intervals from state capture through individual RGB copies and message
  construction. Values before success are empty or null. published, pending,
  incomplete_snapshots, invalid_snapshots, dropped_snapshots and missed_deadlines
  are episode counters or gauges. Invalid includes rejected evidence events,
  so counters can overlap. effective_observation_hz uses elapsed simulation
  time. real_time_factor uses elapsed wall time including any pauses.
- episode.json at bfm.episode.observation_sync and the episode events carry
  mode=source_synchronized, version=1, frequency_hz, simulation_session_id and
  topic. time.synchronization_source selects the atomic stream. Absence of
  the contract denotes legacy. Recorder startup requires its own matched
  bag endpoints, unpaused service, fresh diagnostics, two advancing validated
  observations and the existing input handshake. Stale streams revoke the
  recording lease through the error path. Shutdown requires metadata counts
  of at least two observations and one diagnostic plus normal closure checks.
  These checks cannot guarantee lossless storage. Payload alone adds about
  41.5 MB/s at 15 Hz alongside the raw streams.

## Laboratory acceptance and future converter

1. Compare separate clean baseline and enabled runs on the same hardware,
   scene, physics rate and operator motion. Record static poses, fast arm
   reversals and a moving object visible in all cameras. Independently
   instrument post-step transforms and Fabric references. Project known
   landmarks with verified camera calibration and compare against pixels
   at the selected step and adjacent steps. Reject ambiguous timing, stale
   motion, temporal blending or any disagreement. Check callback order,
   stage bindings and view identity in the installed build.
2. Exercise PLAY, PAUSE, resume, STOP, RESET, time rollback and repeated
   recording. Disable a render product during startup and mid-run. Check
   bounded expiry, continuing physics, gate failure, recovery with fresh
   evidence, finalization before reset and absence of foreign IDs.
3. In a sourced terminal run the independent reader for each episode.

```bash
ros2 topic echo /bfm/observation/diagnostics
# After recording, set EPISODE to the record_* directory.
ros2 bag info "$EPISODE/bag"
python3 tools/collection/inspect_observations.py "$EPISODE"
```

4. Compare clock RTF, per-topic counts, receipt gaps, observation rate,
   assembly p95, diagnostic drops and interior sequence gaps. Use Kit's
   profiler for render time. Compare operator input, arm and hand command
   rates and measured motion onset in both modes. Receipt gaps measure
   transport plus scheduling. They do not establish physical response.
   Inspect raw and processed inputs, action digests, success and final outcome.
5. Future BFM_for_humonoid work should dispatch by contract version, validate
   IDs and components, sort by observation sequence within session and episode,
   reject duplicates, flag gaps and keep the legacy reader separate. Reconcile
   /clock and measurement epochs before comparing with Action.header.stamp.
   Preserve producer_session_id, action_id and the exact input trace digest.
   A decision before snapshot completion cannot be attributed to consuming
   that snapshot. Even a later decision does not prove consumption. Equal
   simulation times need independent ordering evidence. Controller publication
   and measured execution remain separate. No converter is changed here.
