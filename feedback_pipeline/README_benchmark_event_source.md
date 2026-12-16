# Real benchmark event source bundle

`export_benchmark_event_source.py` joins a closed, loss-free trace to a complete
feedback event window. It verifies artifact digests and checks that every stored
window frame matches the trace's frame time, policy command and submitted
command. The control audit covers the prefix through the window end; later
trace events remain observations and need not form a complete control stream.
It exports the consecutive trace ticks from the first observed frame
through the end of the window, all other trace records in their observed
sequence, the diagnostic candidate, and event/window/frame records with artifact
references. Image bytes remain in the separately retained feedback store. The
export refuses missing commands, gaps, mismatched records and invalid candidate
links. Its `replayable` flag is always false: observed trace events are neither
complete nor an atomic RPC ordering.

After a traced run has closed, `scripts/export_benchmark_event_sources.py`
can export all matching anchors from its feedback store in one operation. It
validates the trace-to-collection-run binding before export, verifies each
window and its artifacts, and writes a batch manifest with an individual result
for each matching anchor. Existing output directories are never overwritten.
Unbound older traces require the explicit `--allow-legacy-unbound` diagnostic
option. The manifest and every exported bundle remain non-replayable; the
feedback store must be retained for the referenced sensor artifacts.

```bash
python scripts/export_benchmark_event_sources.py --trace /path/to/determinism_trace.jsonl \
  --feedback-data /path/to/feedback_data --output-dir /path/to/new_event_sources
```

On the retained Town02 run with a recorded run binding, a batch export produced
two verified-link bundles with no rejected anchors; the collision bundle was
byte-identical to a fresh single-anchor export using the shared implementation.
The batch manifest is in `retained_candidates_town02_24944_20261210/` under
the main workspace's `outputs/feedback_closed_loop/`. An older unbound Town02
trace also exported two events only after enabling the legacy diagnostic option.

For a new feedback launcher run, set `FEEDBACK_AUTO_EXPORT_EVENT_SOURCES=1`
to run this export after the evaluator succeeds and closes the trace. It
requires determinism tracing, triggers, event windows, startup and rolling
preflight, and preflight anchor alignment. The current trace exporter supports
one route per trace, so the launcher checks for exactly one selected route
before starting the evaluator. It refuses to overwrite an existing
`SAVE_PATH/event_sources` directory. The launcher fails if the export fails or
any matching anchor is rejected; the batch manifest records individual
rejections. An empty, successfully checked event set is allowed. Simulator
checkpoint capture remains disabled and exported bundles remain diagnostic.

For focused single-event collection, `FEEDBACK_STOP_AFTER_COMPLETE_WINDOW=1`
ends the route after the asynchronous recorder has successfully persisted a
complete window. It requires trigger configuration `global.mode: "once"`,
enabled triggers and windows, and `SUSTAINED_COLLISION_FRAMES=0` so a collision
does not stop the route before the requested continuation is recorded. If no
complete window is saved, the route continues normally. This intentionally
ends benchmark evaluation early and its score should not be treated as a full
route evaluation. The stop may occur after the window's final frame while the
writer catches up; the trace records the stop when tracing is enabled. This
option is tested with the recorder and launcher but has not yet been exercised
in a live CARLA run. With global mode `once`, whichever enabled trigger fires
first suppresses later ones. Use `feedback_pipeline/trigger_config_collision_once.json`
as `FEEDBACK_TRIGGER_CONFIG` to collect only the first collision.

```bash
FEEDBACK_DETERMINISM_TRACE=1 FEEDBACK_CHECKPOINT_PREFLIGHT=1 \
  FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT=1 FEEDBACK_ALIGN_PREFLIGHT_ANCHOR=1 \
  FEEDBACK_AUTO_EXPORT_EVENT_SOURCES=1 \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --routes /path/to/one_route.xml
```

When tracing and event-window capture are both enabled, new runs emit a
`feedback_collection_run` trace record containing the generated collection
run and round IDs, route index and repetition. After the trace is closed, the
exporter verifies that this record matches the stored collection run and its
route, scenario, map and fixed timestep. A matching record yields
`trace_run_link.status: verified` in the bundle; a conflicting or duplicated
binding is rejected. This is a same-run association in the recorded artifacts,
not an authenticity guarantee or proof of complete simulator state.

Older traces have no such record and export as `legacy_unbound`. Their frame,
time, command and artifact checks still run, but those checks cannot prove the
trace and event originated in the same execution. The existing 2026-12-10
Town02 collision source is a legacy case; its re-export with the explicit
status is `lidar_source_retry_28048_20261210/event_source_bundle_runlink_legacy_v2.json`.
The new link is recorded only for future captures and does not retroactively
make an old event replayable.

`scripts/audit_benchmark_trace_binding.py` checks this association against a
closed trace and stored collection run even when no event was recorded. It
also reports the submitted-control audit; it does not validate an event or a
reconstruction. On 2026-12-10 a fresh Town02 VAD run completed the route with
313 trace frames, no qualifying trigger and no recorded windows. Its trace
closed without drops or trace errors, the stored run binding verified, and the
submitted-control audit passed. See
`outputs/feedback_closed_loop/run_binding_source_20261210/trace_binding_audit.json`
in the main workspace. The no-event run verifies the live association path,
but it cannot validate an event-source bundle with the new binding.

A Town02 validation-route run on 2026-12-10 produced a complete static
collision window with 91 consecutive frames and a verified trace binding.
Candidate frame 144 has 1.45 seconds of recorded history and 3.05 seconds
of continuation; its six model cameras, overhead camera and LiDAR artifacts
were retained. The trace prefix through that candidate has 116 submitted
controls, 183 observed background Traffic Manager calls and one nonempty
batch call. Its observed tree has 23 unsupported and seven partial nodes;
the distance and timeout nodes were `INVALID` and their running-state
observers returned errors. The event remains non-replayable until scenario,
actor lifecycle and hidden simulator state are addressed. The source bundle,
prefix report, sensor audits and front video are in
`outputs/feedback_closed_loop/retained_candidates_town02_24944_20261210/`.

A fresh recorded-control repetition on 2026-12-10 reproduced all 177 submitted
controls through source frame 205 and logged the same static collision at
frame 165 and the same location. Across the mapped interval, 12,265
same-ID/type/role actor observations had identical sampled pose and motion;
episode-local identity is not proven. At candidate 144, GPS, IMU, speed,
weather and the 24 mapped traffic lights passed the common-start checks.
Six camera hashes differed, with mean color differences of 0.24–0.65/255;
the candidate LiDAR comparison found about 98.4% of points within 1 cm in
each direction, with larger outliers. The stored source observer reported two
inactive nodes as errors, while the newer replay observer recorded partial
fields; the missing source fields cannot be recovered from that report. The
common-start gate rejected the pair due to exact camera hashes and unvalidated
scenario state. This is a rerun from route start, not a restored checkpoint.
Reports and side-by-side candidate images are under
`outputs/feedback_closed_loop/town02_24944_collision_control_replay_20261210/`.

A later source run with the improved inactive-node observer captured another
complete collision window. Candidate 24717 includes partial observations for
both previously errored nodes. A fresh recorded-control repetition through
the window end matched all 176 submitted controls and reported the same static
collision at the mapped frame and location. The 12,204 same-ID/type/role
sampled actor observations had identical pose and motion. The inventory
comparison found no differences among fields it compared, but did not claim a
match: 32 nodes remained unobserved, and the coupled timeout/blocked-test
observer did not apply because the timeout was inactive. Six camera hashes
differed (mean color differences 0.25–0.70/255); candidate LiDAR had about
98.4% of points within 1 cm in both directions. The common-start gate still
rejects exact camera differences and unvalidated scenario state. The source
and replay are in `town02_24944_new_observer_source_20261210/` and
`town02_24944_new_observer_replay_20261210/` under the main workspace's
`outputs/feedback_closed_loop/` directory. These remain diagnostics, not a
checkpoint or accepted PDM start.

A separate 2026-12-10 Town02 diagnostic switched to PDM at source candidate
24788 after 110 recorded source controls and collected 65 PDM control requests.
The saved source and diagnostic camera/navigation pair contains 43 samples at
10 Hz from -1.0 to +3.2 seconds, with 516 camera images and 86 LiDAR
half-sweeps verified. Its side-by-side video and audits are in
`town02_24944_blocked_observer_pdm_diagnostic_20261210/` under the main
workspace's `outputs/feedback_closed_loop/`. The common start remains rejected:
camera hashes differ and complete scenario state is not validated. The first
PDM request was full steering and throttle; 12 of 65 requests had full steer.
Seventeen sampled projected footprints exceeded the nearest waypoint's lane
width, which is not itself a lane-boundary test. The sampled 2D actor boxes did
not overlap, but static geometry, vertical separation and between-frame
collisions were not covered. Neither the start nor the PDM outcome is accepted
or training-ready, and the final control's effect is not observed.

The common-start script optionally accepts `--camera-pair-manifest` together
with `--camera-mean-limit` and `--camera-tile-limit`. It verifies each PNG and
its decoded pixels against the trace, then compares mean BGR differences over
the image and its worst tile in an 8-by-8 grid. Exact hashes remain the default.
`--weather-tolerance` optionally changes the per-field weather limit. These
are caller-chosen diagnostic thresholds, not calibrated acceptance criteria:
small objects and policy-sensitive changes may be missed even by tile means.
At this candidate, exploratory limits of 2/255 overall and 10/255 per tile
pass all six cameras (largest overall mean 0.653, largest tile mean 3.687).
The report `common_start_pixel_experiment.json` still rejects the start because
scenario state is not validated. Pixel comparison does not establish that the
scene evolves similarly or that the policy sees equivalent inputs.

The recorded-control replay audit also checks that target control frames are
consecutive and that each control marker maps to the world-trace offsets used
by the trajectory comparison. It excludes raced or incomplete snapshots from
its same-ID actor summary. Reauditing the Town02 replay found 175 mapped
controls, no mapping errors, and 12,135 same-ID/type/role actor observations
with zero sampled pose and motion differences; no sampled traffic-light state
differences were reported. The report is `control_replay_alignment_audit.json`
in the Town02 replay output directory. The corresponding collision logs show
the same static collision at the mapped frame and location. Actor IDs are not
identity proof, collision callbacks may be missing, and these observations do
not establish complete scenario state or restore a checkpoint.

New scenario-tree samples can also observe selected `CollisionTest` fields:
the actor and optional filter, collision sensor ID, last collision ID, time and
location, criterion result, count and termination flag. These observations are
partial: callback execution and the scenario worker are not locked, events
themselves and sensor callback state are not captured, IDs are episode-local,
and the criterion is not restored. Older saved inventories do not contain
these fields. A fresh capture and comparison is needed to evaluate them on the
Town02 event.

A fresh recorded-control replay of that event sampled the live collision node
one source frame after the collision. It reported one event, failure status,
and the collision location matching the replay's static-collision log. The
replay completed 175 audited controls; its observed collision matched the
source at the mapped frame and exact location. The trace and audits are under
`town02_collision_criterion_live_20261210/` in the main output directory. This
checks the observer against a live post-collision node, not against source
criterion state: the old source inventory predates this observer. It is not a
checkpoint, and event callback and worker state remain unvalidated.

A later VAD source run captured both a lane-departure event and a static
collision, with the collision criterion observer enabled. Both selected
candidate frame 14026. The collision window's selected anchor failed its
one-second pre-candidate history requirement (only 0.75 seconds available);
the lane-departure window, which also includes the collision, has 1.25 seconds
of candidate history and over three seconds of continuation. The lane event's
source bundle and 41 verified 10 Hz samples are stored as
`lane_source_bundle.json` and `lane_source_10hz.json` under
`town02_collision_criterion_source_20261210/`. At the candidate, the
criterion was running with zero events, no previous collision and test status
`INIT`. This is a partial observation, not an accepted anchor or checkpoint.
The recorded controls still need a fresh replay and a source/replay criterion
comparison. Larger trigger-relative history is needed if the collision event's
own anchor must retain the full pre-candidate second. A fresh recorded-control
replay is in `town02_collision_criterion_replay_retry_20261214/`. All 166
controls passed the replay audit; at candidate frame 14026, the source and
target collision criterion's sampled fields matched, as did the other compared
partial fields. The observed collision occurred at the mapped frame and exact
location. Across 11,483 same-ID/type/role actor observations, sampled pose and
motion matched exactly. ID equality is not identity proof. The tree comparison
still reports unobserved or partial nodes and does not validate scenario state.
This replay starts from a fresh benchmark run, not a restored checkpoint. An
earlier replay attempt timed out before its first control frame while an old
orphaned CARLA process still held GPU memory; it is retained separately as a
failed attempt.

With aligned-window extension enabled, an offline simulation using this run's
saved frame timestamps selects collision-window frames 14006–14101, giving
one second of candidate history and 3.75 seconds of continuation. The report
`collision_window_extension_timing.json` is in the source output directory.
This test omits image bytes and live writer memory pressure; it does not change
the already saved window or demonstrate that a live capture will fit its byte
budget.

A PDM diagnostic was also run from candidate 14026 of this newer source. Its
saved pair contains 43 samples at 10 Hz with 516 verified six-camera images
and 86 verified LiDAR half-sweeps. `original_vs_pdm.mp4`, the pair manifest,
and the replay, scenario, geometry and physical audits are in
`town02_collision_criterion_pdm_20261214/`. The right-hand video shows replayed
source controls before the boundary and PDM afterward. One hundred source
controls precede the handoff and 66 PDM requests were saved. All sampled
same-ID actor motion at the handoff and all compared scenario fields matched,
but actor identity and full scenario state remain unvalidated. No full-steer
requests or sampled 2D vehicle/pedestrian overlaps were found. Waypoint-width
and box checks are not lane-boundary or safety tests; static obstacles,
between-frame collisions and the final control's effect are not covered.
This is a fresh replay from route start, not a restored checkpoint, and its
pair remains diagnostic and not training-ready.

`FEEDBACK_SCENARIO_OBSERVATION_GUARD=1` is an experimental option requiring
determinism tracing. It excludes the known `build_scenarios` and
`spawn_parked_vehicles` worker operations while reading a scenario inventory.
The tick owner does not wait for a worker already in one of those calls: it
records a failed or skipped sample instead, because the worker may itself be
waiting for a world tick. The guard can delay the worker during a read and
therefore can change wall-clock scheduling. It does not lock collision sensor
callbacks, other Python threads or CARLA server state, and is not a checkpoint.
On 2026-12-14 a guarded recorded-control replay of the newer Town02 event
captured candidate 14026 while the guard was held and completed all 166
controls. Its compared partial scenario fields matched the earlier unguarded
source; the actor audit again reported zero sampled same-ID pose or motion
differences. The source observation was not guarded, actor ID equality is not
identity proof, and full scenario state remains unvalidated. Reports are in
`town02_guarded_inventory_replay_20261214/` under the main output directory.

The newer source's prefix audit found one frame-advancing ego spawn and a
four-command background spawn batch at frame 13926. All four batch responses
reported spawn failure. `benchmark_failed_spawn_batch.py` can project this
narrow case into a controlled plan, rebuild its exact observed blueprints and
transforms with a target TM port, and require the target responses and frame to
match. The trace-bound plan is `failed_spawn_batch_envelope.json` in the source
output directory. Successful batches, other chained commands and frame-spanning
batch calls are rejected. In a separate headless Town02 world, the recorded
batch returned the same four failures with no frame advance. Attempts to spawn
explicit blockers at those exact transforms also failed, so that probe did not
actually place any blockers. Raising all four transforms by 0.2 m, 0.5 m, or
1.0 m produced four successful spawns at each height; the probe destroyed the
successful test actors. The benchmark provider's single-actor spawn path adds
0.2 m for vehicles, while its batch path passes the provided transform through.
This makes spawn-height overlap a plausible contributor, but does not identify
the actual collision geometry or prove the cause of the source failures. Reports
are `failed_spawn_batch_live_probe.json` and `failed_spawn_batch_height_probe.json`
in the source output directory. This is not integrated into a full prefix
reconstruction and does not restore RNG, provider, scenario, TM or unobserved
state; it is not a replayable benchmark journal.

A subsequent isolated bootstrap probe combined the actual recorded ego spawn,
the 14-frame gap to the first recorded batch, its first submitted ego control,
and the four failed spawn requests. At the sampled batch frame, ego pose,
velocity, angular velocity and acceleration matched the source exactly, and
the batch responses matched. The report and digest-bound ego comparison are
`bootstrap_sequence_probe.json` and `bootstrap_sequence_ego_comparison.json`
in the source output directory. This is a useful partial sequencing check: it
does not recreate source sensors, background actors, scenario-worker behavior,
RNG or hidden simulator state, and observed source frame labels do not establish
which actor caused each intervening world tick.

An extended probe also replayed the two same-frame background spawns and ten
observed TM settings. At the next sampled frame, one background vehicle matched
the source pose and motion; the other differed by 0.00728 m in position and
0.14555 m/s in velocity, with a 2.911 m/s² acceleration difference. The report
is `bootstrap_background_probe.json` in the source output directory. The
source's first observed `set_desired_speed` call occurs at the next frame, but
the existing trace did not record background vehicle controls; these facts do
not establish what caused the difference. Background actor mappings are based
on the recorded spawn recipes, not shared episode IDs. The probe still omits
the full scenario, sensors and hidden TM state.

ScenarioRunner's `_update_road_sources` contains an initial target-velocity
call based on ego speed and the spawn waypoint's forward direction. For the
first background vehicle, using that calculation in the controlled bootstrap
removed the next-frame sampled pose and motion differences; see
`bootstrap_background_velocity_hypothesis.json`. This was initially an
inference because the source trace had not recorded that RPC. A subsequent
full-benchmark recorded-control replay, with target-velocity tracing enabled,
observed `_update_road_sources` issue the same vector to same-ID actor 296 at
the corresponding source frame, and the sampled actor-motion audit matched the
original replay. See `town02_target_velocity_replay_20261214/` under the main
output directory. Actor IDs are episode-local, the observed RPC is from the
replay rather than the original source, and the call's successful Python return
does not prove complete hidden state. The partial background bootstrap
projector now accepts supported, paired target-velocity observations; it still
does not cover a complete benchmark journal.

`FEEDBACK_TARGET_VELOCITY_TRACE=1` enables the actor RPC instrumentation and
requires determinism tracing. It records Python-visible arguments, caller,
frame brackets and return or error; it is not an authoritative server-side
mutation log, and its overhead can alter scheduling.

A later full-benchmark replay recorded spawn recipes, batch RPCs, TM calls and
target-velocity calls together. Its recorded controls and sampled actor motion
matched the original source trace, while camera and LiDAR hashes differed. An
isolated bootstrap replayed the observed spawn, failed batch, two background
spawns, target velocity and TM settings in their recorded order; no velocity
was inferred in this replay. Over 50 further frames it replayed ego controls
and observed supported TM updates. The two mapped background vehicles matched
sampled source pose and motion exactly at all 50 frames, as did their sampled
controls; maximum ego position and velocity differences were 0.00038 m and
0.00205 m/s. `observed_bootstrap_follow50.json` and the full-benchmark trace
and audit are in `town02_complete_observed_bootstrap_20261214/` under the main
output directory. Despite the directory name, these observations are not a
complete mutation log. The controlled probe omits the benchmark scenario tree,
sensors, other actors, concurrent worker and hidden state; it ends before the
next background spawn and does not reconstruct the selected event boundary.

An extended partial probe continued the same recorded operations to the event
candidate, including the next observed background spawn and its target
velocity. Over 99 continuation frames, all three explicitly mapped background
vehicles matched sampled source poses and motion exactly when present. At the
candidate, ego position differed by 0.00395 m, orientation by 0.03672 degrees
and velocity by 0.00464 m/s; over the interval the largest ego velocity
difference was 0.01439 m/s. One of 237 sampled background-control comparisons
differed by 0.00029 brake; these control reads are not atomic with the world
snapshot. The report is `observed_bootstrap_to_candidate.json` in the same
directory. This remains a partial controlled reconstruction: it omits the
scenario tree, sensors, unprojected operations, other actors and hidden state,
and therefore does not accept the common start or authorize PDM training data.

A later controlled continuation replayed the same observed operations and ego
controls through the saved window, including subsequent background spawns.
Across 164 continuation frames, the sampled ego and all six mapped background
vehicles matched the instrumented full-benchmark replay's sampled pose and
motion exactly; 525 sampled background controls also matched. The attached
ego collision sensor reported a static collision at target frame 101999, which
maps by the probe's fixed-step offset to source replay frame 165. The benchmark
criterion logged its collision at frame 164; these are different callback/frame
conventions and have not been independently reconciled. The probe report is
`observed_bootstrap_through_event.json`. Attaching the sensor and replaying
observed calls still does not restore the scenario tree, remaining sensors,
unobserved operations, worker state or hidden simulator state, nor prove that
the full event is suitable for PDM takeover or training.

A follow-up controlled run applied the recorded initial weather and compared
weather and traffic lights at every available sampled frame through the window.
Across 166 samples, all 24 location-keyed traffic lights matched state and
frozen flags; maximum elapsed-time difference was 0.050001 seconds. All
recorded weather fields matched, and sampled ego and mapped background motion
again matched the benchmark replay. The report is
`observed_bootstrap_environment.json` in the same output directory. Light
mapping uses rounded positions and type, not proven identity; reads are not
atomic, and setting one weather snapshot does not recreate a general dynamic
weather behavior. Scenario and sensor reconstruction remain unresolved.

A rendered controlled bootstrap now captures the six source-configured model
cameras at the candidate. Their PNGs and verified side-by-side comparisons are
under `town02_complete_observed_bootstrap_20261214/controlled_candidate_cameras/`
and `controlled_candidate_camera_comparison/`. At the candidate, ego and mapped
background pose and motion matched the benchmark replay, but per-camera mean
absolute BGR image differences were 4.69–15.54/255. The front-left image shows
a visibly lit streetlamp and building in the controlled scene where the source
is much darker. This is a visual observation, not proof of the underlying
lighting cause. Directly running the benchmark `RouteLightsBehavior` with the
recorded weather in a second controlled run did not remove the difference
(front-left mean 15.55/255). Its comparison is in
`controlled_candidate_camera_comparison_route_lights/`. The source's full
benchmark replay/PDM diagnostic candidate had much smaller means, about
0.28–0.81/255 across the six cameras, but that is a different rendering run.
The controlled probe has not restored the full route scenario, camera render
state or all light-manager state. These pixel measurements do not establish
model-input equivalence or justify accepting a start.

A subsequent diagnostic replay of the full benchmark consumed all 166 source
controls and matched pose and motion in 11,483 same-ID actor observations. A
separate controlled reconstruction matched the sampled source ego and 525
mapped background actor observations across 164 continuation frames, and its
collision sensor reported a static collision. These observations cover only
the sampled actors and controlled operations, not the complete scenario.
Exact image hashes are not required for this diagnostic: the intended criterion
is similar evolution of the relevant scene under similar ego behavior.

An attempted light inventory comparison was inconclusive: the benchmark client
started in Town01 and then loaded Town02, and its inventory did not match the
controlled Town02 inventory. The local CARLA `LightManager.cpp` retains cached
light locations for IDs already seen when it queries a subsequent episode. A
fresh client on the controlled Town02 server found the same 76 nearby light
locations as the controlled capture (72 uniquely matched and one group of four
co-located lights); this read was taken later, so light states are not directly
comparable. The benchmark inventory may therefore contain stale locations and
must not be interpreted as a scene difference. The diagnostic reports are
`town02_street_lights_replay_20261214/control_replay_audit.json` and
`town02_complete_observed_bootstrap_20261214/observed_bootstrap_street_lights.json`
under `outputs/feedback_closed_loop/` in the main workspace. These observations
do not establish full benchmark reconstruction or training readiness.

For further scenario-evolution diagnostics, set `FEEDBACK_CONTROL_REPLAY_TREE_FRAME`
to the source-frame start, `FEEDBACK_REPLAY_TREE_THROUGH_FRAME` to an inclusive
end no later than `FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME`, and optionally
`FEEDBACK_REPLAY_TREE_STRIDE` (default 10 frames). The replay records partial
tree inventories on those mapped frames. Compare two completed runs using
`scripts/compare_replay_scenario_evolution.py` with their traces, the source
trace and the same start, end and stride. It checks the source digest, complete
sample series and alignment with each control marker. Differences after PDM
takeover can be legitimate responses to different ego behavior; equal samples
do not establish full scenario state or rule out changes between samples. The
observation guard remains optional and may affect worker scheduling.

In a 2026-12-14 Town02 diagnostic, seven guarded samples at 0.5-second
intervals were collected from a recorded-control replay and from a PDM
continuation, both mapped to candidate 14026. The sampled tree fields matched
at the handoff. At +1.5 seconds the PDM sample had the T-junction trigger's
blackboard flag set, one active background junction and seven background
actors, while the recorded-control sample had the flag unset, no active
junction and five actors. The runs use different ego controls, so these
differences are not by themselves a failure or proof of their cause. The
existing T-junction behavior creates no scenario-specific actors, but the
background manager and scenario tree still evolve after takeover. The PDM
audit counted 100 recorded prefix controls and 66 PDM requests; at handoff
69 same-ID actor observations had matching sampled pose and motion. Full
scenario and actor identity remain unvalidated. Reports are in
`town02_scenario_series_pdm_20261214/` under the main workspace's
`outputs/feedback_closed_loop/` directory. This is a replay from route start,
not a checkpoint restoration or training-ready event pair.

A follow-up instrumented PDM replay recorded the actual vehicle list passed
to Garage's route-obstacle method at each policy step. The list is freshly
obtained from the world by Garage; the separate provider's cached actor pool is
not that input. Four vehicles first appeared after the handoff (two at source
frame 14047 and two at 14054). All four appeared in the policy input, and all
66 sampled policy input lists matched the separately sampled world vehicle
IDs and types. The reads are not atomic and the lists do not establish that
any particular vehicle influenced a control. This check also does not cover
pedestrians or dynamically changing scenario-specific context. The source
prefix audit recorded 100 source controls and 66 PDM requests; sampled actor
pose and motion at handoff matched by same ID and type. Reports are in
`town02_pdm_live_vehicle_inputs_20261214/` under the main workspace's
`outputs/feedback_closed_loop/`. This remains a diagnostic route-start replay.
Run `scripts/audit_pdm_vehicle_inputs.py` against a newly instrumented replay
and its source trace to repeat the vehicle-list check.

The source-derived bootstrap probe can now optionally connect a PDM worker
before replay, initialize it at the mapped candidate using the recorded dense
route and frame-matched IMU, and release the already reconstructed TM vehicles
without applying subsequent source lifecycle or TM commands. In a Town02
diagnostic, the sampled ego and three mapped traffic vehicles matched their
source pose and motion at the boundary. The release produced 65 PDM requests;
all matched a separate full-benchmark PDM replay. At the 65 subsequent sampled
frames, the two runs also had identical magnitudes of ego pose and motion
errors relative to the recorded-control source. The earlier probe report
retained only error magnitudes, which do not prove equal poses or directions;
new probe reports retain full sampled target ego and actor state as well.
The first attempt failed because the worker connected to a paused world and
saw frame zero; the retry connected it before prefix replay. Reports and
candidate camera captures are in `town02_complete_observed_bootstrap_20261214/`
under the main workspace's `outputs/feedback_closed_loop/`. This partial
release does not restore the scenario tree or later background spawning, has
not produced a training pair, and does not generalize to other events.

An experimental `--restore-background-candidate` mode on that probe also
recreates the observed inactive-junction `BackgroundBehavior` subset at the
candidate, checks the reconstructed observations and map topology, then ticks
the behavior after PDM takeover. It restores observed road and opposite
sources, actor references, selected scalars and the provider RNG state; it
rejects active junctions at the starting boundary. It does not restore the
full tree, blackboard, unobserved background fields, TM internals or worker
scheduling. It is intended only for a disposable world and is not an approval
gate. The Town02 attempt initially failed because CARLA's OpenDRIVE lookup did
not resolve a saved waypoint; a retry used a location lookup guarded by road,
lane, section, longitudinal position and spatial checks.

In that retry, the restored background behavior's compared partial fields
matched a full benchmark PDM replay at seven samples over three seconds. Both
observations showed four additional vehicles, paired here by first observed
frame and unique type; that pairing does not prove identity. The two runs had
identical sampled ego position, rotation, velocity, angular velocity and
acceleration after each of 65 matched PDM requests. The comparison reports are
`restored_background_comparison.json` and `background_vs_benchmark_pdm_direct.json`
in `town02_complete_observed_bootstrap_20261214/` under the main workspace's
`outputs/feedback_closed_loop/`. This supports the narrow experiment, not
complete simulator or ScenarioRunner restoration, safety or training readiness.

A denser comparison, `auto_phase_pdm_actor_motion.json`, examines dynamic
actor observations at every recorded frame during the partial and full
benchmark PDM continuations. Across 61 frames and 329 mapped observations,
five vehicles match in position exactly, but two vehicles that spawned at
source frame 14054 immediately diverge: their maximum separations are 8.32 m
and 7.78 m. Their first observed poses and velocities matched, and their
distinct vehicle types support the mapping but do not prove identity. At first
observation they were approximately 97 m and 73 m from the ego. There are no
unmatched dynamic actors in the sampled frames. Matching ego controls and
the previously compared partial background-manager fields therefore do not
establish matching actor motion.

One relevant configuration difference is that the benchmark enables Traffic
Manager hybrid physics, while that reconstruction did not. The local CARLA
source defaults its hybrid radius to 70 m, and disables vehicle physics outside
the radius when a hero is present. This is a plausible explanation to test,
not an established cause. The bootstrap probe has a `--tm-hybrid-physics`
experimental switch for a controlled repeat. The comparison covers sampled
dynamic actor state, not the complete scenario or a general acceptance gate.

A subsequent hybrid-enabled repeat completed and is recorded in
`observed_bootstrap_pdm_hybrid_retry.json`, with the frame-by-frame comparison
in `hybrid_pdm_actor_motion.json`. All 329 mapped dynamic-actor observations
over 61 frames had zero measured pose and motion difference from the full
benchmark PDM replay, including the two previously divergent vehicles. The
61 sampled ego states and all 65 PDM control requests also matched; there were
no unmatched observed dynamic actors. These are sample-level results, and
pairing newly spawned actors by unique type is not proof of identity. The
repeat recorded cameras only, while the earlier comparison also attached
LiDAR, so the two experiments did not isolate hybrid mode as their only
changed condition. The result supports hybrid physics as an explanation but
does not establish the full scenario, unobserved states or training readiness.

A full-sensor hybrid repeat then recorded six cameras, navigation and LiDAR
using the same experimental phase-selection method as the earlier non-hybrid
capture. Its `hybrid_full_actor_motion.json` again reports zero sampled pose
and motion differences for the 329 mapped actor observations and 61 ego
states, with identical 65 PDM control requests and no unmatched dynamic
actors. This addresses the camera-only limitation of the preceding repeat,
although it remains one event and the new actor mapping is observational.
The paired recording is `hybrid_full_pair_merged.json`; its 41 samples cover
-1 to +3 seconds at 10 Hz with merged LiDAR half-sweeps. The H.264 side-by-side
video is `hybrid_full_original_vs_pdm.mp4`, and the estimated actor and VAD
temporal sidecars are `hybrid_full_actor_annotations.json` and
`hybrid_full_temporal_targets.json`. All are under
`town02_complete_observed_bootstrap_20261214/` in the main output workspace.
They remain diagnostic: the reconstructed scenario and full annotation set
are incomplete and this is not accepted training data.

For future instrumented runs, `FEEDBACK_ACTOR_MUTATION_TRACE=1` observes
Python calls to `Actor.set_transform`, `set_simulate_physics` and
`set_target_angular_velocity`. Each call records arguments, actor ID, caller,
thread and before/after frame observations, including exceptions; the prefix
audit summarizes the methods and calls spanning the candidate. The option
requires determinism tracing and defaults off. It does not intercept batch
commands, all actor APIs, C++ mutations or hidden simulator state, and reading
the frame context can affect scheduling. A begin/end frame is not proof of the
server mutation tick. These records are diagnostic, not an executable or
complete replay journal; the current live Town02 run did not enable this new
observer.

Future scenario-tree inventories also observe selected
`OutsideRouteLanesTest` fields: route index and distance, active lane flags,
last waypoint and lane, wrong-direction switch, and the criterion's existing
infraction event if present. It also hashes the ordered route transforms used
by the criterion, so an eventual reconstruction can detect a different route
even when its length matches. A test constructs the actual Bench2Drive
criterion and checks the observer before and after creating an infraction
event. This is a partial, unlocked observation; it does
not restore the criterion or prove its event history complete. The current live
run started before this observer was added, so its retained candidate still
marks that criterion unsupported.

New inventories also record selected `RouteCompletionTest` state, including
the route fingerprint, progress index, reported percentage and completion
event. A test exercises the actual benchmark criterion before and after a
route update. This is a partial observation; older captures do not contain
these fields. A guarded controlled restore in
`feedback_pipeline/route_completion_restore.py` supports a fresh criterion and
consistent in-progress state when the source, actor mapping, route and
completion event match. An isolated test exercises subsequent updates on the
actual criterion. Terminal states and full scenario restoration remain
unsupported; the helper is not a production checkpoint path. The controlled
bootstrap can optionally consume a separate matching benchmark PDM trace for
this state, after checking the common source trace, frame and sampled ego pose
and motion. That state is evidence from the replay, not an observation of an
older source capture that lacked the observer.
In the 2026-12-14 Town02 event, the replay-observed criterion started at
route index 15 and 16.02% completion. Its guarded reconstruction matched the
full benchmark PDM run at six sampled times, and all 60 compared PDM controls
and sampled ego motion also matched. See
`town02_auto_collision_completion_restore_20261214/route_completion_comparison.json`
in the main feedback output directory. The original source criterion fields
and the rest of the benchmark scenario remain unvalidated.

`feedback_pipeline/outside_route_lanes_restore.py` adds a guarded controlled
restore for the narrower case with no prior lane-infraction event. It checks
the pinned criterion source, mapped ego, fresh target criterion, exact route
transform digest, matching wrong-direction blackboard value and a resolved
map waypoint before modifying selected fields. An isolated test constructs the
actual benchmark criterion, restores a progressed state and verifies that the
source and restored criteria advance identically and create the same later lane
infraction in a controlled test. Different routes and prior events are rejected.
This is not yet connected to the live
reconstruction; synchronized scenario ownership, actor/map identity, and
cases with an existing infraction remain unresolved.

For the 2026-12-14 Town02 collision, an opt-in partial reconstruction also
restored this criterion from a full recorded-control replay's anchor state;
the original capture did not contain these fields. In a PDM continuation,
the criterion's observed fields at the first sample differed in four waypoint
coordinates (at most about 5.5 mm and 0.027 degrees); all compared fields
matched at the next five sampled times. All 60 compared PDM controls and
sampled ego motion matched a separate full-benchmark PDM run. These are
partial, unlocked observations of one event, not validation of the missing
original criterion state or the complete scenario. See
`town02_auto_collision_lane_restore_20261214/lane_criterion_comparison.json`
in the main feedback output directory.

New inventories also observe selected `InRouteTest` fields, including route
progress, accumulated off-route distance, thresholds and the `InRoute`
blackboard value. `feedback_pipeline/in_route_restore.py` supports a guarded
controlled restore only when there is no prior deviation event and the
blackboard is true. Its constructor writes that blackboard key, so exclusive
ownership is required. A test exercises the actual benchmark criterion and
rejects prior deviation; a fresh benchmark PDM replay is collecting a real
event observation for a subsequent restoration experiment. This is not a
complete scenario checkpoint.

`feedback_pipeline/collision_criterion_restore.py` can attach a fresh
benchmark collision callback in an exclusively owned, non-advancing world
when the observed criterion has no prior collision history. It verifies the
pinned criterion, ego mapping, source settings and attached listening sensor.
An isolated test invokes the actual criterion callback and rejects previous
collision state. Pending or unobserved earlier contacts cannot be recovered;
this helper has not yet been validated in a live event reconstruction.

For early experiments while a benchmark is still running,
`probe_benchmark_bootstrap_sequence.py --provisional-trace-snapshot` accepts an
immutable, complete-line snapshot of an unfinished trace. It checks observed
sequence and frame structure and marks the result provisional; the producer's
final dropped-record count is unknown. The normal probe mode still requires a
cleanly closed trace, and a provisional report is not an accepted event source.
The partial bootstrap also checks that observed spawn, background TM and
target-velocity begins before its stopping boundary fall within its selected
replay windows, and rejects other observed nonempty batches. This is coverage
of instrumented calls only; it does not establish a complete mutation journal.

In this same hybrid full-sensor run, comparisons against the full benchmark
PDM replay found no differences at seven half-second samples in the available
partial background-manager, triggerer, and T-junction/criterion/blocked-test
observations. The reports are `hybrid_full_background_comparison.json`,
`hybrid_full_triggerer_comparison.json` and
`hybrid_full_t_junction_comparison.json`. They cover selected observable
fields; they do not establish complete tree or hidden-state reconstruction.

`scripts/audit_partial_pair_common_history.py` independently compares the
original and reconstructed dynamic actors and ego through the handoff. For
the hybrid full-sensor pair, `hybrid_full_common_history.json` records 11
samples over the preceding second and the boundary, with 33 mapped vehicle
observations and no unmatched nearby dynamic actors. All sampled position,
orientation, velocity, angular velocity and acceleration differences are
zero. The source actor inventory was already radius-limited; matching IDs are
observational and reads are not atomic. The handoff sample is before the first
PDM control's effect. This check covers neither hidden scenario state nor
static geometry and does not accept the event.

The paired navigation audit `hybrid_full_navigation_audit.json` shows a
maximum horizontal GNSS difference of 2.38 m across these 11 samples, even
though sampled physical ego motion matches; the maximum IMU acceleration
difference is 0.038 m/s² and sampled forward speed agrees within numerical
precision. The two GNSS sensors use independent noisy sequences, which can
contribute to the difference, but this comparison does not establish its
cause or a suitable acceptance threshold.

`scripts/audit_partial_pair_gnss_noise.py` compares those readings to CARLA's
zero-origin georeference conversion, using the Town02 OpenDRIVE origin, the
reconstructed GNSS snapshot location, and the original ego's estimated rigid
sensor mount. The current benchmark wrapper and reconstruction both specify
horizontal GNSS noise standard deviations of 0.000005 degrees. In the 11
sampled history frames, source latitude/longitude residual RMS values were
0.82/0.82 of that standard deviation; target values were 0.93/1.36. The largest
target horizontal residual was 2.95 standard deviations. The estimated source
and observed target sensor positions differed by at most 0.000023 m. See
`hybrid_full_gnss_residuals.json` beside the pair.

These observations are consistent with noise at the configured scale, and do
not show a large fixed GNSS offset in this small sample. They do not prove the
cause of each difference or calibrate an acceptance threshold. The source
sensor position is inferred, snapshot pose may differ from sample-time pose,
and the sensor settings are inferred from the current source rather than a
runtime attribute log.

`scripts/audit_partial_pair_pdm_geometry.py` measures the hybrid pair's PDM
continuation against the recorded dense route and observed dynamic-actor
boxes. In `hybrid_full_pdm_geometry_v2.json`, 31 sampled states over three
seconds project at most 0.605 m from the route, with progress from 15.67 m to
54.68 m and no ambiguous projections. All 60 controls covering that interval
were within nominal numeric bounds and none saturated steering. Among 62
nearby vehicle/pedestrian rectangle comparisons there were no sampled planar
overlaps or missing boxes; the smallest separating-axis gap was 2.08 m. This
gap is not Euclidean clearance. The audit does not assess static geometry,
between-sample contacts, lane compliance, complete collision callbacks or
dynamic feasibility, and it does not accept the reconstruction or rollout.
The PDM continuation used the documented experimental route reanchor.

## Non-empty Garage scenario context

The actor-free `T_Junction` has no corresponding Garage obstacle registration
in its pinned Bench2Drive implementation; the empty Garage list is a narrow
candidate for this event, not a general scenario mapping. Garage's pinned
`InvadingTurn`, by contrast, adds an entry containing the last and first
`other_actors` cones, in that order, and `_true_offset`; its PDM policy uses
those values for route modification. The pinned Bench2Drive `InvadingTurn`
creates the same cones and offset but does not add that Garage entry.

`feedback_pipeline/pdm_invading_turn_context.py` now projects that specific
live scenario into a version-pinned descriptor, remaps cone IDs into another
episode, and resolves them into Garage-compatible actor references. It rejects
unknown source versions, class identity changes, missing or dead cones,
duplicate mappings and invalid offsets. This helper is not connected to the
worker and does not authorize takeover: a caller still needs a stable snapshot,
proven actor mapping, and synchronization of activation and destruction with
PDM's own mutable scenario list. It has not been exercised on a live
InvadingTurn reconstruction. Other scenario types remain unsupported.

With `--restore-triggerer-candidate` as well, the probe reconstructs the
running `ScenarioTriggerer` from the saved route, trigger registry, cursor and
registered blackboard values, and ticks it before the restored background
behavior. Its existing source and lifecycle compatibility checks apply. In a
Town02 PDM continuation the triggerer state matched the full benchmark at all
seven half-second samples, including the T-junction flag changing to true;
the compared partial background state also matched. All 65 PDM requests and
their sampled subsequent ego poses and motion matched. Reports are
`restored_triggerer_comparison.json`, `triggerer_background_comparison.json`
and `triggerer_pdm_comparison.json` in the same output directory. This does
not restore the activated T-junction subtree, other blackboard values, criteria,
scenario worker or hidden simulator state, and does not authorize training.

`--restore-t-junction-candidate` additionally constructs the native
T-junction behavior and criterion from the pinned local ScenarioRunner source,
and resumes the sampled blocked-vehicle test that consumes its timeout switch.
It accepts only the observed inactive starting subtree and advances the game
clock from the first observed control frame. In the Town02 diagnostic, seven
samples of the behavior subtree, criterion subtree and blocked test matched
the full benchmark PDM replay, including after scenario activation. The
compared background observations and all 65 PDM controls and subsequent
sampled ego poses and motion also matched. See
`restored_t_junction_comparison.json`, `t_junction_background_comparison.json`
and `t_junction_pdm_comparison.json` in the same output directory. This is a
limited, source-specific reconstruction; other route criteria, complete
blackboard, scenario worker and hidden simulator state are not restored.

With `--event-sensor-output`, the controlled probe also records the original
six configured cameras at 10 Hz from one second before through three seconds
after the candidate, plus 82 consecutive 20 Hz LiDAR half-sweeps (including
one before the first camera sample for later merging). Callback writes are
nonblocking; the synchronous tick owner waits for bounded writer capacity.
Missing or duplicate frames and writer failures invalidate capture. Two
earlier attempts timed out in a CARLA tick while sensor callbacks blocked on a
full writer queue. A retry with tick-owner backpressure completed all 246
camera images and 82 LiDAR half-sweeps without reported capture errors.

`scripts/export_partial_reconstruction_pair.py` checks the source bundle and
trace links, source artifact digests, reconstructed sensor file and decoded
pixel digests, frame mapping and target ego samples. It exports 41 diagnostic
10 Hz paired samples and a browser-compatible H.264 side-by-side video. For
the Town02 event these are `partial_reconstruction_pair.json` and
`original_vad_vs_reconstructed_pdm.mp4` in the same output directory. The
reconstructed side uses recorded source controls before the boundary and PDM
afterward. The sensor-recording run's compared partial T-junction and
background observations matched the full benchmark at seven samples, and its
65 PDM controls and subsequent sampled ego poses and motion matched. This is
not a validated training representation: target GPS and complete actor
annotations are missing, its LiDAR references are unmerged half-sweeps, and
complete scenario and simulator state remain unverified.

`scripts/export_partial_pair_merged_lidar.py` now verifies and merges the two
consecutive half-sweeps in each branch into the later sampled CARLA ego frame.
It produced 41 clouds per branch. Original clouds contain 57,734–58,591 returns;
reconstructed clouds contain 57,613–59,171, with returns in every 30-degree
azimuth bin. The maximum difference between reconstructed sensor position and
the ego-pose-plus-mount prediction was 0.000038 m. At -1.0, -0.5 and 0.0 s,
where sampled ego poses matched, 98.5–98.7% of original points had a
reconstructed nearest neighbor within 10 cm; the reverse fractions were
similar. These are scene-dependent nearest-neighbor measures, not ray
correspondences or acceptance thresholds. Two-sweep ego-motion compensation
does not compensate moving actors or per-ray acquisition time.

The verified merged references are attached in
`partial_reconstruction_pair_merged.json`; the clouds, report and alignment
audit are in `partial_pair_merged_lidar/` in the same main-workspace output
directory. This still lacks reconstructed GPS and complete actor annotations,
and is not an accepted dataset representation or validated reconstruction.

A later source-derived PDM run adds live GNSS and IMU callbacks and samples all
enumerated vehicles, pedestrians and static props, including snapshot motion
and raw bounding boxes, on 82 consecutive frames. All 492 expected sensor
observations arrived, and the 82 actor snapshots had no reported read failures
or frame changes. The 41-sample
`partial_reconstruction_pair_full_observations_merged.json` includes these
observations, predicted mini-world actor transforms and the merged LiDAR
references; `original_vad_vs_pdm_full_observations.mp4` shows its front views.
The target speed is projected from the synchronous snapshot rather than read
from the benchmark's threaded speedometer. The actor records are not complete
minisplit annotations: class mapping, visibility, point counts and temporal
targets are still absent.

At the 11 samples from -1.0 seconds through the boundary, the maximum source
versus reconstructed horizontal GNSS separation was 2.38 m, acceleration
difference was 0.0381 m/s², gyroscope difference was 0.00234 rad/s, compass
difference was zero, and sampled speed agreed within floating-point precision.
These are observed differences, not acceptance thresholds; sensor noise and
the different callback histories are possible contributors. PDM receives the
captured IMU but not GPS in this diagnostic. The report is
`full_observations_navigation_audit.json` in the same output directory.
Compared partial T-junction and background fields, 65 PDM controls and
subsequent sampled ego motion matched the full benchmark diagnostic. Full
scenario and simulator state, sensor equivalence and training readiness remain
unverified.

`scripts/export_partial_pair_actor_annotations.py` derives diagnostic dynamic
actor boxes, VAD classes using the configuration's `NameMapping`, and the
collector's yaw-only actor-origin LiDAR counts. It reports current half-sweep
counts separately from counts on the motion-compensated merged cloud; the
collector uses the former. Static mesh assets, traffic controls, visibility
and temporal labels remain unassigned. On the first expanded recording,
33 matched pre-handoff actor samples had a maximum current-sweep count
difference of 59 points (maximum merged-cloud difference 10). At the boundary,
the source and reconstructed half-sweeps covered opposite angular sectors.

Simply attaching the LiDAR one tick later did not correct that event. A
separate stationary two-sensor test showed opposite return sectors for sensors
started at different times, while both reported a horizontal angle of zero in
this build. The experimental `--lidar-auto-phase` mode therefore starts two
sensors during the setup prefix and compares their observed angular-return
histograms with a verified source sweep 1.1 seconds before the boundary. It
rejects ambiguous or poor matches; this is a scene-dependent diagnostic, not
a general sensor-state restore. In a successful Town02 retry, all 33 matched
pre-handoff actor samples had identical current-sweep and merged-cloud counts.
Across all 82 half-sweeps, the minimum source/target return-histogram cosine
similarity was 0.991. These histograms are affected by scene returns and do not
prove ray-level equivalence. The partial background and T-junction comparisons
still matched at seven samples, as did 65 PDM controls and subsequent sampled
ego poses and motion.

The resulting `partial_pair_auto_phase_merged.json`,
`auto_phase_actor_annotations.json`, `auto_phase_actor_count_audit.json` and
`auto_phase_all_sweeps_audit.json` are in the same main-workspace output
directory. `original_vad_vs_pdm_auto_phase.mp4` is the corresponding front-view
video. The pair still lacks complete dataset labels and validated full scenario
and simulator state; no training acceptance follows from this experiment.

For new diagnostic runs, `FEEDBACK_TRACE_BACKGROUND_CONTROLS=1` adds sampled
vehicle controls and cached vehicle speed limits (km/h) to trace actor rows.
It requires determinism tracing and can affect scheduling. The reads are not
an atomic capture with the selected world snapshot and do not expose internal
TM state. Existing traces do not gain these observations; the run setting
`background_vehicle_speed_limit_observation` records whether the newer
speed-limit observer was enabled.

`scripts/audit_benchmark_event_prefix.py` summarizes observed operations up
to a bundle's candidate, checks its trace digest and audits the submitted
controls. It does not independently authenticate the bundle's run binding or
establish that the observed operations form a complete replay journal.
It also reports recorded spawn and batch wrapper spans that cross simulation
frames. In this collision prefix, the first observed ego spawn requests a
tick and spans frames 14–15. The existing controlled journal requires its
operations to remain within one frame, so it cannot directly represent this
span. The observations bracket a call and do not prove which thread or RPC
advanced the simulator. Supporting that case requires a separately validated
tick-ordering design, not an inference from this trace alone.

For the 2026-12-14 Town02 collision event, the controlled PDM reconstruction
also restores the observed `InRouteTest` when it has no prior deviation and
the `InRoute` blackboard is exclusively owned. In this benchmark revision,
the criterion constructor's explicit `offroad_min` branch is broken, so the
probe accepts only the case where the observed minimum equals half the maximum
and constructs it using the benchmark's default. The retry report is
`outputs/feedback_closed_loop/town02_auto_collision_in_route_restore_20261214/in_route_restore_probe_retry.json`;
its `in_route_comparison.json` has no differences in six sampled partial
criterion states against the full benchmark PDM replay. The accompanying
`pdm_release_comparison.json` records 60 matching PDM requests and matching ego
motion. The criterion state came from a separate replay, not the original run;
this result does not establish full scenario restoration or training readiness.
Small weather or rendering differences remain diagnostic: the intended
acceptance question is whether relevant scene behavior stays sufficiently
similar under comparable ego controls, with tolerances still to be validated.

The opt-in `--restore-collision-candidate` diagnostic restores a fresh
`CollisionTest` at the original event candidate after checking the source and
replay ego observations. It rejects prior collision history and does not
recover pending callbacks. With recorded controls in the same Town02 event,
`outputs/feedback_closed_loop/town02_auto_collision_in_route_restore_20261214/collision_criterion_probe_retry.json`
records one `COLLISION_STATIC` event with the same message and rounded location
as the original trigger. Its ScenarioRunner event frame maps to original frame
20887; an independent raw collision sensor's first callback maps to 20888.
Across the 174 recorded-control continuation frames, ego position and
velocity match the benchmark replay. Callback delivery and provider-cache
timing are asynchronous, and this one event does not validate previous
collisions, arbitrary scenarios, or complete scenario restoration. CARLA
builds expose sensor `is_listening` as either a method or a property; the
guard checks both forms without treating missing status as success.
With PDM instead of recorded controls, `collision_criterion_pdm_probe.json` in
the same directory recorded no criterion event and no raw collision callback.
Its 60 PDM controls and ego states matched the full benchmark PDM replay, and
the six sampled in-route states still matched. This is a result for this
continuation, not a general collision-safety determination.

`--scenario-recorded-controls` releases the partial scenario and background
behavior at the mapped candidate while applying the recorded ego controls;
later source traffic mutations are not replayed. For the Town02 collision,
`scenario_recorded_scene_probe.json` in the same output directory reproduced
the static collision. Its `scenario_recorded_scene_comparison.json` compares
six sampled scenes with the full recorded-control benchmark replay: seven
vehicle identities were associated, none were unmatched, and sampled position
and velocity errors were zero. New actors are associated only when same-type
nearby correspondence is unambiguous; this does not prove identity. The
separate `scenario_recorded_t_junction_comparison.json` found no differences
in the six sampled partial T-junction and blocked-test states. The lane
comparison showed small initial waypoint differences and differing
episode-local event-frame numbers after the lane event. These observations
do not establish full scenario restoration or training readiness.

`controlled_ticking_spawn.py` is a narrow, opt-in component for investigating
that order. It projects only a paired, non-random hero spawn with one observed
frame of advancement and validates the recorded blueprint and result. Its
callback-driven execution checks blueprint and actor attributes, applies the
provider's non-prop height adjustment, ticks once, then registers the actor.
Unit tests exercise ordering and failures. The caller must exclusively own the world and ticks, and must
discard the test world after a failure that occurs after spawning. This is
not integrated into the benchmark journal and does not restore other state.

`scripts/probe_controlled_ticking_spawn.py` prepares the live comparison on a
dedicated disposable server. It reloads Town02 separately for a provider spawn
and the controlled spawn, fixes the same observed blueprint in both, then
compares sampled actor and provider state. It validates the source trace digest,
map and timestep and requires `--confirm-dedicated-server`. The probe does not
run the scenario worker, background traffic or sensors; it must not be pointed
at an active benchmark server. On 2026-12-10, a headless local CARLA probe
using the Town02 collision source blueprint observed identical actor pose,
velocity, angular velocity, acceleration, controls, attributes and provider
cache after both spawns. Both advanced one frame. The report is
`outputs/feedback_closed_loop/retained_candidates_town02_24944_20261210/ticking_spawn_probe.json`.
This verifies one isolated spawn ordering, not a complete benchmark replay.
The probe's full two-world control flow is also exercised with test doubles,
including the spawn, tick and registration order. That test does not measure
CARLA physics, provider timing or actual blueprint behavior.

For the 2026-12-09 Town02 vehicle collision, the exported bundle is
`outputs/feedback_closed_loop/submitted_controls_28048_20261209/event_source_bundle_with_frames.json`
under the main workspace. Its 194 ticks cover frames 29–222, including candidate
159 and collision 182. The original trace includes earlier lifecycle records:
the ego spawn attempt/result span frames 14–15. The first sampled world frame
and submitted command are frame 29. The ego spawn trace records a requested
location and resulting actor type, but not the requested rotation, resolved
blueprint attributes or exact server-side mutation boundary. Consequently it
cannot be used as a complete initial actor recipe; this is an early concrete
blocker before attempting to reproduce the collision. Later provider and TM
trace records likewise cover selected wrappers rather than every mutation.

For a different event, retain its feedback store and run:

```sh
python scripts/export_benchmark_event_source.py --trace /path/to/determinism_trace.jsonl \
  --feedback-data /path/to/feedback_data --anchor ANCHOR_ID --output /path/to/new-bundle.json
```
