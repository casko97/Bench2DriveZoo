# Fresh benchmark replay with recorded ego controls

For the 2026-12-14 Town02 static-collision event, a fresh full benchmark
replay submitted all 176 source controls through source frame 20927. Across
12,206 sampled actors with matching episode-local ID, type and role, observed
pose and motion fields matched exactly. The source and replay collision logs
each contain one matching static collision. The anchor inventory comparison
reported only a coverage difference: the source did not observe the lane
criterion state, while the newer replay observed it partially. Many other
scenario nodes remain partial or unsupported, so this is not an accepted
scenario restoration. Camera and LiDAR hashes differ; the front-camera mean
absolute BGR difference at the anchor was 0.99 on a 0–255 scale. Reports and
side-by-side camera images are under
`outputs/feedback_closed_loop/town02_auto_collision_full_benchmark_retry_20261214/`
in the main workspace. These are observations from this one event, not a
general reconstruction guarantee. The trace also reports different observed
wall-clock scenario-worker event ordering from the start of the compared
interval; matching sampled actor motion does not show that the worker's
unobserved state or later behavior is identical. Worker totals cover each
entire trace and are not directly comparable because the source ran longer.
Restricting the observation to the 176 frame-aligned controls gives 936 source
and 148 replay worker begin/end observations. These count Python wrapper
observations during asynchronous worker activity, not server-side mutations;
the difference can matter even though sampled actor motion matched in this
window. See `scenario_worker_window_comparison.json` in the same replay output.

This opt-in experiment runs the normal Bench2Drive scenario in a fresh CARLA
process and feeds the source trace's recorded wrapper-returned ego controls to
the agent wrapper. It does not initialize from a simulator checkpoint, restore
ScenarioRunner/TM state, or run the original VAD policy again. It requires a
closed, loss-free trace with a complete submitted-control audit over the
requested prefix, matching route,
map, repetition, seeds, synchronous fixed-step and physics settings. Controls
are mapped by consecutive relative frames, and the run stops after the selected
last source frame. Window collection is disabled so diagnostic replay output
cannot be mistaken for original training data. The source digest and
source-to-target frame markers are recorded in the target trace.
When a last source frame is specified, observations and commands after that
frame are not required to be complete; the closed trace and every observation
and submitted command through the selected frame are still checked. Without a
selected last frame, the complete trace is audited. This allows investigation
of a sound prefix from a run interrupted after the event without treating its
incomplete suffix as valid.

Set `FEEDBACK_DETERMINISM_TRACE=1 FEEDBACK_CAPTURE_WINDOWS=0`,
`FEEDBACK_CONTROL_REPLAY_TRACE=/path/to/source.jsonl` and optionally
`FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME=SOURCE_FRAME`. Use the same route, seeds,
CARLA build and relevant trace settings as the source. The optional
`FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME=SOURCE_FRAME` saves synchronized camera
inputs for that one source-aligned frame in `replay_candidate_images/`; it
copies images before an asynchronous PNG write and can affect timing. This is
diagnostic evidence, not an event window or training data.

`scripts/audit_benchmark_control_replay.py SOURCE TARGET --output REPORT`
checks the planned stream and submitted commands and compares source/target
frames, sensors, actors, lights and observed controls. Its additional actor
summary compares matching episode-local IDs, types and roles; those IDs alone
are not proof of identity. Camera hashes require exact byte equality. Scenario
worker event ordering is reported separately from first per-frame differences.
No result from this script marks an anchor accepted.

A 2026-12-10 Town02 vehicle-collision run was interrupted after capture and
had an incomplete final policy frame, but its control prefix through frame
160 passed the prefix audit. A fresh replay of frames 29–160 with the same
LiDAR configuration completed all 132 controls. At retained candidate frame
149, the observed tree fields matched, with 31 nodes unobserved. Across the
replay, 9,226 same-ID/type/role actor observations had identical sampled
motion and pose; matching episode-local IDs does not establish identity.
Camera hashes differed at the first frame and LiDAR hashes from the second.
The original event window failed its memory limit and does not have the
required continuation. These observations do not validate restoration or make
the event suitable for training.

A longer same-sensor replay of this source covered frames 29–220: 192
submitted controls, including more than three seconds after candidate 149.
All 13,651 same-ID/type/role sampled actor observations matched in the
reported pose and motion fields. Both benchmark logs reported one vehicle
collision at frame 178 at the same location. Event logs are not
cryptographically bound to traces, and missing callbacks cannot be ruled out.
At frame 149, the source and an earlier replay's verified LiDAR half-sweeps
had identical XYZ points (28,111 each), although LiDAR hashes differed at
other frames. This is a recorded-control rerun from route start, not a restored
checkpoint or a PDM continuation; the original window remains incomplete.

`scripts/compare_replay_candidate_images.py --candidate-frame FRAME` also
supports a digest-checked retained candidate from a trace-bound event. It
reports image differences and writes side-by-side images for inspection.

`scripts/compare_benchmark_collision_events.py` additionally compares
recorded collision events over the mapped control interval. It first audits
the source/target control stream and requires a consecutive one-to-one frame
mapping, then compares event frame, change, collision type, other actor type
and location. Actor IDs are reported but not treated as identity proof. Event
logs are not bound to their traces and may omit callbacks; matching logged
events therefore does not prove complete collision equivalence or validate
hidden scenario state. The final control's effect may be outside the interval.

For the 2026-12-10 Town02 static-collision source and its recorded-control
replay, this comparison audited 216 controls and found one logged collision
in each run at mapped frame 205, with matching type and location (zero measured
location difference). The report is `collision_event_comparison.json` under
`outputs/feedback_closed_loop/lidar_control_replay_28048_20261210/` in the main
workspace. The same replay's recorded actor poses and motion matched across
15,470 same-ID/type/role observations. These observations support similar
evolution for this event under the recorded ego controls, within the coverage
and identity limitations above; they do not establish checkpoint restoration,
scenario-state equivalence, or PDM safety. Exact camera bytes are not needed
to establish this limited behavior comparison; deciding sensor tolerances for
the eventual dataset remains separate from that comparison.

The same comparison on the separate 2026-12-09 vehicle-collision source and
recorded-control replay audited 191 controls. Both logs recorded a collision
with `vehicle.audi.tt` at mapped frame 183 and the same location. Its report
is `scenario_observer_pair_replay_28048_20261209/collision_event_comparison.json`
under the main workspace's feedback outputs. It has the same limitations and
does not establish performance across other routes or scenario types.

## Observed spawns before the frame-175 PDM diagnostic

`scripts/compare_pdm_prefix_spawns.py` checks the trace-linked recorded-control
prefix and compares observed provider single-spawn requests, typed resolved
blueprints and results, including frame offsets. It also compares nonempty
observed batch calls and responses, normalizing the Traffic Manager port in
`SetAutopilot` commands. It counts empty calls separately because the unchanged
scenario worker is scheduled on wall-clock time. This is observational coverage,
not an executable replay journal or proof that all mutation paths are captured.

For `lidar_source_retry_28048_20261210` and the earlier-boundary PDM
diagnostic, all nine observed single-spawn records matched, including the ego
spawn before the first recorded-control frame. Each of the one initially
observed dynamic actors and eight later observed appearances had a prior
same-episode single-spawn result with matching ID/type in each trace. Each
trace also contained three batch-associated or unlinked blueprint observations.
The two nonempty batch calls matched after normalizing TM ports; their three
spawn commands all returned collision errors in each run. The source recorded
153 empty batch calls and the target 36; those calls were not asserted equal.
The report is `prefix_spawn_comparison_v4.json` in
`outputs/feedback_closed_loop/lidar_pdm_earlier_boundary_retry_20261210/`.

This accounts for observed dynamic actors in this prefix, not every possible
actor or mutation: initial map props, sensors, unobserved short-lived actors,
direct actor/world RPCs and hidden TM or scenario state remain outside that
coverage. Same-episode association does not establish cross-episode identity,
and the observed calls and frame snapshots are not an atomic server journal.

New traces also contain one `dense_route` record with the benchmark's paired
GPS/world route and road options before the agent downsamples it. Export it
with `scripts/export_benchmark_dense_route.py --trace TRACE --output ROUTE`;
the output is compatible with the isolated PDM worker's route reader. The
export checks a closed loss-free trace and validates the route structure. Old
traces have no dense route and are rejected by this exporter. Capturing a route
does not validate the scenario context or allow a PDM takeover by itself.
In a short 2026-12-09 Town02 recorded-control replay, the trace captured 70
route points. All four downsampled world points retained by the source agent
matched points in the replay route exactly, and the PDM Python environment
deserialized all 70 points and their `LANEFOLLOW`/`LEFT` commands. This is a
route captured during replay, not a dense route saved by the earlier source;
the sparse comparison does not prove that the two dense routes are identical.
Artifacts are in `outputs/feedback_closed_loop/dense_route_replay_28048_20261209/`
in the main workspace.

## Real-event PDM diagnostic (not accepted data)

A new 2026-12-09 collision source recorded its dense 70-point route; a fresh
recorded-control replay exported an identical route hash. At source candidate
159, an additional diagnostic replay ran 130 recorded source controls followed
by 60 PDM controls, using the experimental route reanchor and context rules
described below. The sampled source/replay actor poses and motion at handoff
matched for 72 same-ID/type/role actors. The selected partial scenario fields
also matched, but the worker was unlocked and full scenario state was not
validated. PDM initially requested full brake and steer -1; no safety or
collision acceptance has been performed.

This diagnostic saved 20 pre-handoff and 60 PDM frames, with all six model
cameras and overhead; all 560 PNGs were verified against their manifest and
trace. The H.264 `original_vad_vs_pdm.mp4` compares the original VAD source
on the left to the recorded-control prefix and PDM continuation on the right.
It and the audit reports are in
`outputs/feedback_closed_loop/scenario_observer_pdm_28048_20261209/`; the
original collision window is in `scenario_observer_source_28048_20261209/`.
The pair is diagnostic, not accepted or training-ready.

`scripts/analyze_diagnostic_pdm_geometry.py` compares the source and PDM
states against the source's recorded dense route, and validates PDM control
submission and trace linkage first. In this example PDM initially identified
vehicle 296 as a hazard, set target speed to zero, and requested full brake;
its reported aim point `[1.95, -2.91]` and normalized angle -0.625 coincided
with full left steering. All 28 saturated steering frames were left. Across
the 60 observed states, the largest XY distance to the nearest route segment
was 2.10 m for PDM and 3.10 m for the source. The maximum source/PDM position
separation was 8.10 m; PDM's maximum observed speed was 10.29 m/s. These are
center-point projections onto route segments, not lane-boundary or safety
checks; the state after the last requested control is absent. The report and
trajectory plot are alongside the diagnostic video. Actor-center distances
do not establish vehicle clearance or prove absence of collision.

The source window also retained CARLA bounding boxes. A separate sampled 2D
rectangle analysis uses these source boxes with source and PDM trace poses,
under same-ID/type/role pairing. It identified planar overlap with the Audi
on 11 source frames after the collision. Among 233 evaluable nearby PDM actor
observations it found no planar overlap, but seven PDM frames had nearby
actors for which the corresponding source-frame box or actor was unavailable.
It ignores height, pitch and roll, static obstacles, between-frame contacts,
and the state after the last requested control. Its separating-axis gap is not
Euclidean clearance. It is not a collision or safety verdict. The detailed
report is `planar_box_analysis_v2.json` beside the diagnostic video.

`FEEDBACK_DIAGNOSTIC_PHYSICAL=1` additionally records live CARLA actor boxes
and the ego's nearest projected driving waypoint for each diagnostic frame.
It requires PDM diagnostic replay with an explicit end frame and does not
authorize training. A 2026-12-10 rerun collected 81 physical observations,
including 61 PDM frames 159–219: frame 219 observes the effect of the first
60 requested PDM controls, but the effect of the additional 61st control is
not observed. The first 60 controls matched the preceding PDM diagnostic.

Among 258 nearby vehicle/pedestrian observations across those 61 PDM frames,
no box was missing and no sampled planar overlap was observed. The ego
footprint projection exceeded the nearest waypoint's lane width on 41 frames;
all 61 waypoints were in a junction. This is not a lane departure result: a
nearest projected lane is not the junction's drivable-area boundary. Nor is
the footprint test complete collision detection: it omits static geometry,
height, between-frame contact and the last control's effect. Actor and map
reads are not atomic. The trace and `physical_audit.json` are in
`outputs/feedback_closed_loop/scenario_observer_pdm_physical_28048_20261209/`.

`FEEDBACK_DIAGNOSTIC_PDM_FRAME` and `FEEDBACK_DIAGNOSTIC_PDM_PYTHON` enable a
separate diagnostic when recorded-control replay and tracing are enabled and
feedback window collection is disabled. A PDM worker connects before replay;
at the chosen source frame the evaluator checks the narrow T-junction context,
saves the live dense route, and sends synchronized IMU inputs to that worker.
It captures an 800×450 front-camera video with up to 20 prior source-control
frames and labels the PDM trace records `training_ready: false`. The worker
uses an explicitly experimental 3 m nearest-point bound, requires a heading
within 45 degrees and 20 remaining points, and overrides Garage's inferred
parking-exit branch. These bounds and override are not validated for production.
The actual source scenario worker runs throughout, but is not locked or fully
validated. No feedback training windows or accepted reruns are created.

On 2026-12-09 a Town02 vehicle-collision source was replayed for 130 recorded
controls, then PDM submitted 60 consecutive controls starting at original
frame 24251. Wrapper-submitted controls matched those 60 requests. At the
candidate, all 72 same-ID/type/role actors had identical observed position,
rotation, velocity, angular velocity and acceleration; this does not prove
identity or hidden state. All seven camera hashes differed, and scenario
validation remained false. The PDM worker used the 49-point route suffix at
2.187 m from the ego; the ordinary controlled-route guard rejected this start.
Its first request was steer -1 and throttle 1, which requires investigation;
there is no safety or collision acceptance. The source and continuation video
shows four seconds of actual VAD source footage on the left and, on the right,
one second of recorded-control replay followed by three seconds of PDM. It is
at `outputs/feedback_closed_loop/diagnostic_real_collision_pdm_v2_20261209/original_vad_vs_pdm_diagnostic.mp4`
in the main workspace, with the diagnostic trace and audit alongside it.
The first attempt in `diagnostic_real_collision_pdm_20261209/` failed because
the worker joined at the paused boundary and saw a frame-zero snapshot; the
second worker connected before replay and reached the candidate successfully.

A ten-step repeat captured PDM's existing per-step policy output without
changing its control calculation. The first aim point was approximately
`[6.55, -8.53]` in the policy's ego-relative coordinates; PDM reported a
normalized angle of -0.583 (about -52.5 degrees), steer -1 and throttle 1.
It reported an ego speed of 8.12 m/s, target speed 9.19 m/s, no vehicle hazard
and no braking on that first step. Vehicle hazard became true on later steps,
where the policy requested braking. The pinned controller uses a lateral PID
and clips steering to [-1, 1]; the aim angle is consistent with saturation,
but this single run does not establish whether the route suffix, planner
smoothing or policy initialization produced the aim point. The ten control
requests matched the first ten requests in the preceding three-second
diagnostic. Its trace and audit are in
`outputs/feedback_closed_loop/diagnostic_real_collision_pdm_explain_20261209/`
in the main workspace. These observations do not validate safety or the
reconstructed start.

A further one-control diagnostic recorded the Garage planner's selected index
at the same candidate: 550 versus globally nearest sampled index 480. The
selected point was 7.77 m from the ego in XY, while the nearest sampled point
was 2.13 m away. The route suffix start mapped to index 475. Garage's forward
search begins at the initialized index and does not search backward, so this
measurement identifies a concrete initialization mismatch to test. The
captured first control matched the earlier diagnostic. The trace closed
without recorded drops, but the evaluator timed out during shutdown and exited
with status 250; this is not a successful full run or accepted reconstruction.
Its artifacts are in `diagnostic_real_collision_pdm_alignment_20261209/`.

A later 60-control replay used the explicit diagnostic reanchor. It limited the
search to five metres of planner samples around the saved suffix start and
rejected an ambiguous source route; initialization moved from index 550 to
480. The first aim point changed from `[6.55, -8.53]` to `[1.98, -3.35]` in
PDM ego-relative coordinates, while its normalized angle changed from -0.583
to -0.660. The first request remained steer -1, throttle 1; the first 11
requests matched the previous diagnostic, and the final sampled ego positions
were 1.67 m apart. The source/replay candidate's same-ID/type/role actor poses
and motion matched exactly in the recorded comparison, but all seven camera
hashes still differed and scenario state remained unvalidated. Both runs are
diagnostic and the reanchor is not a production policy or safety judgment.
The audit and two H.264 comparison videos are in
`diagnostic_real_collision_pdm_reanchor_v2_20261209/` under the main workspace
feedback output directory. Each video has one second before the handoff and
three seconds afterward. The first compares original VAD with recorded-control
replay followed by reanchored PDM; the second compares recorded-control replay
followed by the original diagnostic PDM and the reanchored PDM.
The 70-point dense route captured by a second fresh replay of the same source
was identical in all serialized GPS coordinates, transforms and road options.
Both traces name the same source digest. This establishes agreement between
those two reconstructed routes only; the original dense route remains unknown.

The existing PDM worker's controlled-route suffix guard is not yet a
benchmark-route alignment policy. When assessed against the 70-point route
from the separate replay, the earlier collision candidate is 2.19 m from its
nearest point and fails the current strict 2 m distance guard; the later lane
candidate has only 13 points remaining and fails the 20-point guard. The route
was not saved by either original source, so these are diagnostic comparisons,
not proof that either candidate has the correct saved source route. The guard
now reports its individual rejection reasons; its limits have not been relaxed.
Garage's pinned PDM implementation treats an initial route point over 2 m from
the ego as a parking exit and inserts a lane-change command; increasing the
guard alone would therefore change initialization behavior. A diagnostic XY
segment projection against the replay's route gives 2.13 m lateral distance
and 49.52 m remaining for the collision candidate, and 1.38 m lateral
distance and 12.04 m remaining for the lane candidate. The diagnostic reports
nearby segments at distant route progress as ambiguous; it does not select a
route suffix, validate three seconds of continuation, or accept a common start.
The original sources did not save the dense route used in this comparison.
An isolated invocation of the pinned Garage `PrivilegedRoutePlanner.setup_route`
with a stub map confirmed the branch difference: with an ego 2.2 m from the
first route point, the parking-exit branch prepended the ego waypoint and a
`CHANGELANELEFT` command, while the normal branch retained `LANEFOLLOW` only.
Smoothing and route-info collection were stubbed in this experiment; it was
not a live PDM rollout or a test of driving safety. The reproducible probe is
`scripts/probe_pdm_parking_start.py`; its report is in the dense-route replay
artifact directory.

`scripts/probe_pdm_offcenter_live.py` is a separate synthetic Town01 driving
probe. It repositions the ego 2.2 m from a locally generated route and gives
it an initial forward velocity; it does not restore a benchmark event. In one
2026-12-09 comparison, both 60-tick runs measured a 2.207 m initial distance
and 2.906 m/s initial speed. The unmodified Garage branch inferred and used a
parking exit; the experimental branch explicitly overrode that decision for
the planner initialization only. Their maximum steering-request difference was
0.297 and their final recorded positions were 0.321 m apart. Both produced real
front-camera footage, combined as
`outputs/feedback_closed_loop/pdm_offcenter_garage_vs_normal_20261209.mp4`
(Garage left, experimental normal-driving branch right). The run reports and
individual videos are under `pdm_offcenter_garage_20261209/` and
`pdm_offcenter_force_normal_v3_20261209/` in the main workspace. These are
single synthetic runs without collision sensor validation, route adherence
validation or source-checkpoint comparison. The override is local to the probe,
not used by the production worker, and the result does not justify relaxing
the route or common-start guards.

A repeat added a CARLA collision sensor and per-frame XY route projection. At
the last of 60 recorded control frames, Garage and the experimental branch
were respectively 0.004 m and 0.003 m from the synthetic route centerline;
their projected progress was 22.43 m and 22.75 m. No collision callbacks were
received through the final tick and a 0.5 s drain. Callbacks are asynchronous,
so this is not proof of no contact, and centerline distance alone does not
establish lane compliance or safety. Reports and new footage are under
`pdm_offcenter_garage_collision_20261209/` and
`pdm_offcenter_normal_collision_20261209/`; their H.264 side-by-side video is
`outputs/feedback_closed_loop/pdm_offcenter_collision_comparison_20261209.mp4`
(Garage left). These are independent synthetic runs, not a benchmark anchor.

When a replay captures a candidate tree, it also records a diagnostic
`replay_pdm_scenario_context`. The inspection recognizes only the pinned
Bench2Drive `T_Junction` source, a single matching initialized configuration,
no pending scenarios and no scenario-owned actors. It records all observed
configured and initialized scenarios and rejects other cases. This narrow
classification proposes an empty Garage-specific active-scenario list; it
does not validate the live scenario, background, worker synchronization or
authorize a PDM takeover. The worker is not locked during inspection, and
other scenario types require explicit mapping.
In a 2026-12-09 fresh Town02 replay, the observation at source frame 314 found
one configured and initialized `T_Junction_1`, no pending configurations and
no scenario-owned actors. Bench2Drive dynamically loaded the class as
`t_junction`; the observer verified that its module file resolves to the same
pinned source file. The result was an empty-context candidate, not an accepted
scenario. The replay submitted all 286 controls through that frame; camera
hashes still differed and the live worker remained unlocked. Its trace and
control audit are in `outputs/feedback_closed_loop/pdm_context_replay_v2_28048_20261209/`
in the main workspace.

On 2026-12-09, a Town02 source VAD run recorded a vehicle collision at frame
24273 and candidate 24251. Its source window has 91 consecutive frames,
1.4 seconds of history and 3.1 seconds of continuation; artifact hashes
verified. In a separate fresh benchmark, all 191 recorded controls from source
frames 24121–24311 were submitted and audited without trace errors or dropped
records. The collision was recorded at target frame 23765, corresponding to
the same relative source frame. Across 13,574 same-ID/type/role actor pairs,
the observed position, rotation, velocity, angular velocity and acceleration
matched exactly for all 191 frames; no actor-ID set differences were observed.
This includes static props and does not prove hidden state or actor identity.
The six camera hashes and overhead hash differed from the first compared frame;
numeric navigation observations, weather and observed traffic-light state did
not exceed the comparison thresholds. The scenario worker's observed event
order differed. At the candidate, the common-start gate rejects the six camera
hash differences and unvalidated scenario state. The source and target trace,
source event bundle and reports are in the main workspace under
`outputs/feedback_closed_loop/weather_event_28048_20261209/` and
`outputs/feedback_closed_loop/control_replay_weather_28048_20261209/`.

A second fresh recorded-control replay saved the seven actual camera inputs at
source candidate 24251 (target frame 159) and completed the same 191-control
stream. Its observed same-ID/type/role actor poses and motion again matched
exactly across the compared frames, and the same vehicle collision occurred at
the aligned frame. The candidate PNGs were decoded and their raw bytes checked
against both source and target trace hashes before comparison. Across the six
model cameras, mean absolute BGR differences ranged from 1.32 to 11.83 on the
0–255 scale; 74.1%–86.1% of pixels had at least one differing channel. The
overhead mean BGR difference was 2.19, with 59.1% of pixels differing. These
figures describe one frame and do not establish training equivalence. The
side-by-side images show the same layout with differences in rain and surface
rendering; they do not prove the cause of those differences. Images, metrics,
trace and reports are under
`outputs/feedback_closed_loop/control_replay_images_28048_20261209/` in the
main workspace. The exact-camera and unvalidated-scenario gates still reject
the candidate.

An additional fresh replay on 2026-12-09 sampled the ScenarioRunner tree at the
source candidate using `FEEDBACK_CONTROL_REPLAY_TREE_FRAME=24251`. Its 33-node
topology, names and statuses matched the source sample. The observed running
ScenarioTriggerer and DriveDistance fields, and the coupled ScenarioTimeout /
ActorBlockedTest fields, also matched within the report's numeric tolerance.
Thirty-one nodes lack individual state observations, including background,
criteria, weather and light behaviors; the worker was unlocked in both reads.
The report therefore leaves scenario-state validation false. In the same
191-frame replay, 191 background speed observations and 66 observed Traffic
Manager calls matched by frame and order under the same-ID/type/role assumption.
Neither observation covers all background or TM internal state. The tree and
background reports, source-aligned candidate images and replay trace are under
`outputs/feedback_closed_loop/control_replay_tree_28048_20261209/` in the main
workspace. `scripts/compare_benchmark_scenario_inventory.py` verifies the
source preflight artifact before comparing, and
`scripts/compare_replay_background_trace.py` compares paired observed calls.
