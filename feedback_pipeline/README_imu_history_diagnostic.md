# IMU history diagnostic at a real event boundary

This is an experimental component reconstruction, not a replayable checkpoint or
training-data acceptance. A newly spawned CARLA IMU starts with no location
history. Its second sample can contain a very large acceleration even when the
restored vehicle is nearly stationary. The diagnostic CARLA RPC
`seed_imu_location_history_probe` seeds two observed source sensor positions and
the fixed timestep before the sensor's first physics tick. It does not restore
sensor noise RNG, callback queues, or arbitrary sensor state. The probe requires
an attached IMU, a synchronous fixed-step world at zero origin, plausible input
positions, and a single call before the first physics tick.

On 2026-12-15 the moving-vehicle controlled probe compared a seeded IMU with a
continuously running colocated IMU for three frames. The vehicle was moving at
0.636 m/s before sampling and the maximum absolute difference across reported
components was 0.00000954. This is one controlled case, not a general sensor
checkpoint validation. Results are in
`outputs/feedback_closed_loop/carla_speed_limit_checkpoint_20261215/imu_history_moving.json`.

The diagnostic Town02 collision source in
`outputs/feedback_closed_loop/town02_v3_imu_history_20261215` has candidate
frame 36915 and collision trigger frame 36950. It contains complete native
payloads for seven vehicles and two aligned IMU position observations at the
candidate. The source deliberately disabled TM hybrid physics and its event
bundle remains ineligible because walker control and complete scenario state
are not reconstructed. The selected-file build fingerprint is recorded in the
source directory; source and target used the same local build.

For `recorded_control_imu_audit.json`, a fresh world restored the captured
vehicle payloads, used recorded spawn attributes, reenacted walker native motion,
initialized a fresh TM with observed settings, seeded the IMU, and replayed the
ego controls. Across 37 aligned samples, acceleration differences from the source
had median 0.0121 and maximum 0.0572 m/s². Before impact the walker position
error was at most 0.0074 m; a collision callback mapped to source frame 36951,
one frame after the criterion trigger. Noise RNG and full TM/scenario state are
not restored, so these results do not prove general deterministic reconstruction.

`pdm_seeded_imu_multisensor.json` records a separate PDM continuation after one
recorded-control warm-up tick. The first IMU acceleration differed from the
source by 0.0105 m/s²; subsequent samples are not directly comparable because
PDM controls differ. Sixty PDM decisions were recorded, along with 30 frames
from each of six cameras and 61 LiDAR and navigation samples. The video
`vad_pdm_seeded_imu_comparison.mp4` shows one second of shared VAD history,
then the original VAD and partial-reconstruction PDM views for three seconds.
It uses real offscreen simulator footage, but the PDM scenario context is empty,
the scenario tree is partial, and the fresh TM is not a restored source TM.
No collision callback arrived in that run; asynchronous callback absence does
not establish that a collision could not have occurred.

For a normal-hybrid source, `probe_crossing_candidate_components.py` also
offers `--diagnostic-hybrid-partial-vehicles`. It requires the fresh-TM and
recorded-ego-control modes and checks that every observed source vehicle has
either a native payload or an explicit failed-save entry. The ego must have a
native payload. Failed actors must have been observed alive, active and
non-dormant; the probe disables their physics and places them at their observed
poses before the last setup tick, then runs a fresh hybrid TM. The setup tick
allows the client snapshot to reflect those poses. The report lists them under
`approximate_pose_only_actor_ids`. A failed native save does not itself prove
that the actor had hybrid physics disabled. Its velocity, controller, TM
history and any other native state are not restored. This path is for measuring
the consequences of missing payloads and remains explicitly non-training-ready.

The normal-hybrid source `town02_v3_hybrid_source_20261215` completed without
a collision trigger or event bundle. Its retained running-crossing boundary at
frame 36800 had six saved vehicle payloads and one rejected active,
non-dormant Ford Mustang (actor 306). With recorded ego controls, a fresh
hybrid TM, and the Mustang placed at its observed boundary pose with physics
disabled, `partial_hybrid_recorded_control_v2.json` compares 37 subsequent
ticks. Ego position remained aligned to within one micrometre, and walker
position differed by at most 0.0115 m. The Mustang's first reconstructed tick
stayed at its boundary location, while the source moved approximately 0.75 m;
its largest position error was 1.197 m. Another vehicle reached 0.409 m position
error. The source's active TM may already have route buffers and kinematic
history for the Mustang, whereas the target uses a freshly initialized TM.
That is a plausible explanation to test, not a proven cause. CARLA's existing
TM checkpoint retains these structures in memory but rejects restoration in a
different episode or with different actor IDs; its existence does not make this
cross-process partial restore complete. `partial_hybrid_recorded_control.json`
is an earlier variant which placed the approximate actor after the last setup
tick and should not be used as evidence that its streamed boundary pose was
aligned. Both reports are diagnostic and neither represents an event pair.

An opt-in `--diagnostic-tm-warmup-ticks 2` repeat initializes the failed-save
actor from its observed frame 36799 pose and runs a fresh hybrid TM for two
setup ticks before the boundary. The other vehicles are initialized from their
boundary poses; source TM state, actor history, and scenario behavior during
warmup are not reproduced. In `partial_hybrid_tm_warmup_2.json`, the Mustang
starts 0.869 m from its source boundary, so this is not an acceptable common
start. Its first continuation error is 0.386 m and its maximum is 1.140 m.
Two fully captured background vehicles that previously diverged by 0.409 m and
0.136 m stayed within 0.001 m over the same samples. Multiple setup details
changed, so this does not isolate a cause or establish a general fix. A
three-tick attempt was rejected before world mutation because this actor was
not present in the required earlier source frame. No future source positions
are used for initialization.

Two further variants investigated TM/world ordering. In
`partial_hybrid_tm_warmup_boundary_tick.json`, after the two warmup ticks the
probe teleported the Mustang to its observed candidate pose and advanced one
server tick through `diagnostic_server_tick.cpp` without ticking the client-side
TM. Its boundary position error was zero, but its first continuation still
missed by 0.749 m and its maximum error was 4.839 m. In
`partial_hybrid_tm_warmup_boundary_prime.json`, the probe additionally issued one
TM synchronous tick at that boundary via `diagnostic_tm_tick.cpp`, before the
first continuation tick. The Mustang's observed positions matched exactly for
all 37 samples; another vehicle still differed by up to 0.386 m. A fresh TM
with the boundary prime but without pre-boundary warmup
(`partial_hybrid_tm_prime_only.json`) started the Mustang within 0.000002 m,
but its maximum continuation error was 4.702 m. These results identify a useful
timing and initialization experiment for this actor; they do not prove a
general reconstruction. The direct server and TM ticks deliberately alter
normal synchronous tick ordering, and the TM retains approximate warmup state
rather than a captured source checkpoint. Physics and scenario state on the
extra server tick, subsequent traffic evolution, and other events remain
unvalidated. Do not use these diagnostic ticks for accepted rollout data.

In `partial_hybrid_tm_prime_then_restore.json`, the six available native
vehicle payloads were imported again after the TM prime. This prevents the
prime's vehicle-control changes from replacing their saved boundary state;
the failed-save Mustang is not included in that restore. Across 37 frames,
the maximum position difference of the seven boundary vehicles was under
0.0001 m, and the walker differed by at most 0.0115 m. The later
`partial_hybrid_actor_motion_coverage_61.json` repeats this for 61 frames:
the largest boundary-vehicle position difference was 0.0047 m and the walker
maximum remained 0.0115 m. Two source actors spawned after the boundary, at
offsets 7 and 57. At each appearance there was a unique target actor of the
same type; their sampled positions and velocities matched exactly for 55 and
5 frames respectively. Type, timing and motion do not establish identity.
No mapped actor was missing or observed after its source counterpart vanished.
These are observed actor positions and velocities only, not validation of the
full scenario tree, TM state, traffic lights, sensors, hidden physics, or a
collision. The source run produced no event, and all tick-order and partial
checkpoint limitations above still apply.

## Instrumented normal-hybrid collision

`town02_tm_decisions_retry_20261215` contains a real VAD pedestrian-collision
event at frame 36883. Its selected pre-trigger boundary is frame 36847; the
envelope includes eight complete vehicle payloads and an aligned portable
traffic-light sample. The exported event remains ineligible because the
walker/scenario state is not fully restored. The source and target used the
same selected tracing-client/server build; the TM decision logging itself can
affect wall-clock scheduling and is not a checkpoint.

The source TM trace shows actor 299 acquired a collision hazard on ego actor
285 at frame 36837 and retained it through the boundary. In the initial target
reconstruction, the same actor and ego were observed at essentially the same
positions and velocities, and the same 10 m following setting was applied,
but the fresh TM did not report the collision hazard. The source's target
speed was 6.37 m/s and its brake was 0.7; the target's was 25 m/s and it
accelerated. A collision lock is created when that source hazard is negotiated
and remains while the hazard persists; the fresh target lacks that history.
See `tm_decision_comparison.json`. Positions and velocities alone do not
establish identical internal waypoint buffers or negotiation geometry.

`collision_source_history_warmup.json` instead initializes all vehicles from
observed poses and velocities at frame 36837, runs 11 diagnostic TM warmup
ticks with recorded ego controls, restores the candidate vehicle and light
payloads, and uses the experimental raw-server-tick and TM-prime sequence.
It does not replay the full source prefix or restore source TM state. Over 61
samples, the first two following vehicles had maximum position errors below
0.000001 m, versus 2.57 m and 2.33 m in the shorter warmup. Two others still
reached 0.252 m and 0.664 m; the walker reached 0.053 m. Light states and
elapsed times matched at every sample. The raw collision callback mapped to
source frame 36884, one frame after the criterion trigger. The comparison of
the TM decisions is `tm_source_history_comparison.json`. These results do not
validate the full scene, scenario lifecycle, TM state, or unobserved actors.

`collision_pdm_source_history.json` and `collision_pdm_sensor_data/` contain
a separate PDM-Lite continuation from the same boundary. It records 60 policy
decisions, 30 frames from each of six cameras, and 61 LiDAR/GPS/IMU samples.
The first IMU acceleration differs from the original by 0.0153 m/s². The H.264
`collision_vad_pdm_comparison.mp4` shows one second of shared VAD history and
three seconds of original VAD versus PDM footage. PDM begins after one recorded
control warmup tick and receives an empty diagnostic scenario list; the
scenario and TM remain partial. No collision callback arrived in that PDM
run, but asynchronous callback absence does not prove a collision-free run.
Neither the pair nor the video is accepted training data.

`collision_pdm_walker_forecast.json` repeats the PDM continuation with an
observer around Garage's `forecast_walkers` method. The mapped pedestrian was
present in the world actor input and included in the forecast for all 60
decisions, with 40 forecast boxes per decision. PDM reported a walker hazard
on 24 decisions; its reported `walker_affecting_id` was unset, so the hazard
flag alone does not establish an actor attribution. The observer did not
change the 60 submitted controls relative to the preceding diagnostic run
(`collision_pdm_observer_control_comparison.json`). This is one sampled case,
not a proof of PDM safety or complete scenario semantics. The pinned Garage
crossing source has no `active_scenarios` entry for this scenario and forecasts
walkers from world actors; other scenario types can require nonempty context.

For future source runs, `FEEDBACK_CAPTURE_PDM_CONTEXT=1` records the live
crossing context inspection alongside each rolling sample. It requires rolling
preflight and checks the configured and initialized scenario, actor presence,
and pinned benchmark/Garage source digests. The observation is associated with
the sampled frame but is not atomic with the scenario worker; it is not a
restored scenario or permission to train. Unsupported scenario types and
inspection errors remain visible in the sample rather than being treated as an
empty-context approval.

In the separate live Town02 run `town02_pdm_context_20261215`, the retained
running-crossing sample at frame 36876 reports one initialized crossing, a
live pedestrian (source actor 288), its static prop, and the expected source
digests. The inspector reports an empty-context candidate, while explicitly
leaving scenario validation false and checkpoint capture disallowed. The
pedestrian and prop were subsequently destroyed as the crossing ended; no
collision was observed during that crossing. This observation is from a
different source run than the collision/PDM pair above, so it cannot establish
that pair's source context or validate a same-event takeover.
The route completed and exported zero configured events.

`scripts/audit_event_pdm_crossing_context.py` checks the event bundle's trace
digest and selected frame against the PDM report, then checks the frame-bound
source context, worker provenance, actor mapping and consecutive pedestrian
forecast observations. For example:

```bash
python3 scripts/audit_event_pdm_crossing_context.py \
  --event EVENT.json --rollout PDM_REPORT.json --source-walker-id 288 \
  --output CONTEXT_AUDIT.json
```

The audit remains diagnostic and always reports `training_ready: false`. On
the earlier collision pair it reports `source_context_missing`: its source
run predates context capture. The later sample must not be substituted, even
though its pedestrian has the same numerical actor ID and its scenario looks
similar. A passing result would still not validate restored scenario state,
forecast correctness or safety.

A subsequent source run, `town02_pdm_context_retry_engine_20261215`, captured
a pedestrian collision at frame 36120 and exported a complete window with a
frame 36088 candidate. The selected preflight includes the live crossing
context, all eight vehicle samples and a light sample at that frame. Its
recorded-control diagnostic `collision_recorded_control.json` reproduced a
pedestrian collision callback corresponding to source frame 36121. Across 61
samples, maximum position errors were 0.044 m for ego, 0.625 m for the walker
and up to 1.25 m for a background vehicle. The reconstruction remains partial
and the event is not training-ready. The source window was persisted, but the
route then stopped with a writer backpressure timeout: its save took 99.858 s
against a 90 s configured timeout. The export and trace through the complete
window were verified; the remainder of the route did not finish normally.
Before the source collision trigger (through frame 36119), maximum pedestrian
error was 0.0074 m; it grew after contact. The 1.25 m background-vehicle error
was a one-frame spike for actor 306: at frame 36115 the source had moved to
its next observed pose while the target remained at its preceding pose; at
frame 36116 the position error was 0.005 m. That actor was about 70 m from
ego. Another background vehicle reached 0.218 m before the trigger and 0.546 m
over the full comparison. These observations describe timing and distance,
not proof that the remaining differences are harmless.
That second vehicle (actor 299) was approximately 13.8 m from ego at the
last pre-trigger frame and 17.4 m away at the end of the comparison. Its
velocity error at those frames was approximately 0.28 m/s and 0.46 m/s,
respectively, so the discrepancy concerns nearby moving traffic rather than
only a distant hybrid-mode transition.
For actor 299, source and reconstructed longitudinal speeds agree to three
decimal places through frame 36102. At frame 36103 the reconstructed speed is
about 0.030 m/s lower and its observed throttle is 0.232, between surrounding
samples at 0.85. The source collection did not enable background control or TM
decision observations, so it cannot establish the source command, frame-level
command application or cause of the reconstructed throttle change.

In the separate no-trigger source `town02_tm_context_controls_20261215`,
background controls and instrumented Traffic Manager decisions were captured.
The recorded-control reconstruction of the complete frame 192 crossing sample
uses the same 11-tick approximate warmup, manual server tick, TM prime and
post-prime vehicle restore. Across 61 ticks, actor 299 stayed within 0.001 m;
actors 304 and 306 reached 0.481 m and 2.209 m respectively. The pedestrian
stayed within 0.0074 m while observed. This run is not an event pair.

For actor 304, the first comparable decision after the boundary had equal
source/target speed (8.696 m/s), hazard actor and target speed (9.181 m/s),
but its previous PID velocity deviation was 0.0354 in the source versus
0.6716 in the target. The resulting throttle commands were 0.642 versus
0.389. At offset 15 the source reported a collision hazard and the target did
not; the target reported the same mapped hazard again at offset 16. Actor
306 follows actor 304, and its later trajectory also diverged. The decision at
offset zero precedes the post-prime native restore, so its kinematics are not
an aligned boundary comparison. These results identify a concrete missing TM
PID history and a later hazard mismatch, but do not prove which internal state
caused the later mismatch or that PID history alone fixes reconstruction.

For that first decision, evaluating CARLA's urban longitudinal PID equation
with the logged target current deviation and target previous deviation gives
throttle 0.388711; substituting the source previous deviation gives 0.641606,
matching the logged target and source throttles respectively to within
0.000001. This confirms the previous deviation explains that individual
longitudinal command difference under the logged inputs. It does not show
that the later hazard discrepancy would disappear.

CARLA's `MotionPlanStage::Checkpoint` includes its `pid_state_map`, including
each actor's timestamp, angular deviation, velocity deviation and previous
steer. The existing TM checkpoint retains much more state but is an in-memory
slot with strict same-episode, map and actor-set checks. It is not a portable
cross-process checkpoint. The current diagnostic trace records velocity
deviation and output steer but not the complete prior PID state, so it cannot
faithfully reconstruct the whole state entry from this source trace. A
portable implementation needs a consistent source capture, actor-ID mapping,
timestamp handling and restoration synchronized with TM processing; it must
also address the separate hazard/localization state before being accepted.

The opt-in TM decision trace on the CARLA branch now additionally records
current angular deviation and the complete previous PID entry (timestamp,
angular and velocity deviations, and steer). A rebuilt diagnostic Python
client is retained in `outputs/feedback_closed_loop/tm_full_pid_trace_20261215`
(egg SHA-256 `223477208cde45860e05f2792e2b3786ed26437c74c29a1256f5b330328b6bf1`).
In a 20-tick synchronous single-vehicle smoke run, all records contained
the new fields and each consecutive previous entry matched the prior logged
decision's frame, angular deviation, velocity deviation and steer. The trace
still records only observed physical-vehicle decisions; it is not an atomic
whole-TM checkpoint or a cross-process restore interface. It needs validation
in a benchmark source and a corresponding controlled restore experiment.

A separate experimental `diagnostic_restore_pid` TM RPC has been added on the
CARLA branch. It is designed to replace mapped target PID values only while
the TM is synchronously waiting at an explicitly supplied world frame; it
checks registration, duplicate IDs and finite values before applying the
group. It rebases each entry's timestamp to that target frame, and does not
restore route buffers, collision locks, random state or any other TM state.
`scripts/diagnostic_tm_pid_restore_rpc.cpp` is its bounded local file bridge.
The client library and helper compile, but this RPC has not yet been tested
in a running TM and cannot authorize reconstruction or training.
The subsequent `collision_pdm_context.json` continuation uses that event and
the same experimental reconstruction procedure. Its context audit ties the
source trace and candidate frame to the rollout, checks the source crossing
observation and PDM provenance, and finds the mapped pedestrian present and
forecast in all 60 decisions (40 forecast boxes each). A walker hazard was
reported in 25 decisions; this alone does not attribute the hazard to that
pedestrian. No collision callback arrived, which does not prove a safe rollout.
The continuation recorded 30 images from each of six cameras and 61 LiDAR
samples. `collision_vad_pdm_comparison.mp4` shows one second of shared source
history and three seconds of original VAD versus PDM front-camera footage.
The audit does not validate restored scenario state, background traffic,
forecast correctness or training readiness; the recorded-control errors and
the writer timeout above still apply.

Window persistence now groups artifact directory syncs, while each file is
still synced individually and the directory is synced before the SQLite
transaction can reference its artifacts. On the same filesystem, a local
test writing 150 artifacts (240.4 MiB) from this event took 21.654 s with
individual directory syncs and 8.225 s with the grouped sync. This is not a
full-window or live-route timing guarantee. A separate grouped-sync copy of
all 889 retained artifacts (1365.5 MiB) took 52.592 s, excluding image encoding
and SQLite validation. The 90 s backpressure timeout can still be exceeded on
a slow filesystem, and the changed path needs a real event collection
validation.

A further offline test fed the actual 111 encoded frames from that collision
window (888 camera/LiDAR artifacts, 1431807964 bytes) through the recorder's
`_persist` path into a fresh store. It saved and validated a complete window
in 52.84 s on the same filesystem. This test omitted the diagnostic preflight
artifact and did not run camera encoding or the simulator concurrently. A
fresh live Town02 repetition completed without a configured event, so it did
not exercise persistence during an active run.

A later boundary from that same source, frame 36820, had all eight vehicle
payloads but was a counterexample to generalizing the preceding result.
`complete_hybrid_traffic_light_audit.json` compares 61 ticks after the same
warmup, synchronization, TM prime, and post-prime native restore. The ego
position differed by at most 0.012 m and the walker by at most 0.0074 m,
while three background vehicles reached 2.26–2.79 m position error. One
walker remained in the target after it disappeared from the source for the
last three observations. All 24 traffic lights could be matched by location;
their observed states agreed for the first 20 samples, and eight lights had
different states for the following 41. At least one vehicle's observed control
differed by the second sample, before those observed light-state differences,
so the light mismatch cannot alone explain the first divergence. Timing within
a frame and unobserved light/TM state remain uncertain.

Two non-counterfactual diagnostics override target TM commands with source
background controls sampled after either the current or the preceding source
frame (`complete_hybrid_observed_controls.json` and
`complete_hybrid_previous_controls.json`). They leave maximum position errors
of 2.84 m and 2.95 m respectively. The observed `get_control` values are not
proven to be the commands applied at the corresponding physics step, and
hybrid actors can move through TM transforms rather than vehicle controls.
Neither override is suitable for PDM continuation or proves the root cause.
The separate fresh normal-hybrid collection
`town02_v3_hybrid_event_20261215` completed without a collision or outside-route
trigger and exported no event bundles.

## Portable traffic-light samples

CARLA's existing `export_traffic_lights_checkpoint` and
`import_traffic_lights_checkpoint` RPCs retain controller stages, phase,
elapsed time and frozen state. `scripts/diagnostic_traffic_lights_rpc.cpp` is a
bounded file bridge for those RPCs. It must be compiled against the same CARLA
and rpclib headers and library as the local server. An example for this local
checkout is:

```bash
g++ -std=c++14 -O2 -pthread -DBOOST_ERROR_CODE_HEADER_ONLY \
  -I/home/casko/phd-code/carla-casko/deterministic-cpt/LibCarla/source \
  -I/home/casko/phd-code/carla-casko/Build/rpclib-v2.2.1_c5-c10-libstdcxx-install/include \
  -I/home/casko/phd-code/carla-casko/Build/boost-1.80.0-c10-install/include \
  scripts/diagnostic_traffic_lights_rpc.cpp \
  /home/casko/phd-code/carla-casko/Build/rpclib-v2.2.1_c5-c10-libstdcxx-install/lib/librpc.a \
  -o /tmp/diagnostic_traffic_lights_rpc
```

Set `FEEDBACK_DIAGNOSTIC_LIGHTS_BUILD_ID` to the 64-character selected-file
build fingerprint and `FEEDBACK_DIAGNOSTIC_LIGHTS_RPC` to the executable to
include a bounded, hashed portable light sample in each rolling preflight
envelope. Both options require rolling preflight. The helper connects to the
evaluator-selected local port. A sample is tied to the observed frame, and the
restore wrapper checks payload digest, build identifier and timestep; CARLA
also validates its map and controller topology. A failed or partial restore
requires discarding the target world. These checks do not prove an atomic
whole-simulator checkpoint or change event/training acceptance.

In `portable_traffic_lights_cross_episode.json`, 24 lights in Town02 matched
state, frozen status and elapsed time for 80 ticks after import into a fresh
episode on the same server build. `portable_traffic_lights_rolling_smoke.json`
used a synthetic trigger to select a pre-trigger rolling sample and verified
that restore followed by recapture returned identical payload bytes. These
controlled tests do not establish benchmark event reconstruction or restore
Traffic Manager and scenario state. For a source envelope containing both the
vehicle and light samples, the crossing probe can restore the latter with
`--diagnostic-traffic-lights-rpc`.

In the real normal-hybrid Town02 VAD collection
`town02_v3_lights_capture_20261215`, the retained running-crossing candidate
at frame 35939 contains all eight vehicle payloads and a traffic-light payload
from that same observed frame. The route produced no configured event. A fresh
CARLA process imported these samples in `complete_hybrid_restored_lights.json`;
all 24 matched lights had identical states, frozen status and elapsed time
across 61 sampled ticks. The maximum mapped vehicle position error was 0.070 m
and the walker position error was 0.0074 m. One source/target pair of same-type
new vehicles was not identity-verified, and the target retained the walker for
the final three samples after its source counterpart disappeared.

The paired control `complete_hybrid_unrestored_lights.json` used the same
source and reconstruction settings without importing the light payload. Eight
lights differed in displayed state during the last 41 samples, and the maximum
elapsed-time difference was 8.8 seconds. The sampled maxima for the mapped
vehicles were unchanged in this particular comparison, so the results prove
light phase restoration here but do not establish that it caused the earlier
vehicle-motion divergence. Both continuations use the diagnostic TM warmup and
nonstandard tick ordering above; neither is an accepted event reconstruction.
