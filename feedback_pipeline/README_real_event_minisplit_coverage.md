# Real-event source and minisplit coverage

For the 2026-12-14 Town02 static collision, the closed, loss-free trace exported
a verified event source at anchor frame 20867. The source-only diagnostic
`town02_auto_event_export_20261214/collision_source_10hz.json` contains 41
samples from one second before through three seconds after that anchor. All 41
adjacent LiDAR sweep pairs were also merged in the later ego frame under
`collision_source_merged_lidar/`; ego-motion compensation does not compensate
moving actors or individual ray times. The source motion audit records a
maximum sampled non-ego actor-origin displacement of 0.516 m between paired
sweeps. All six camera intrinsics and camera-to-ego transforms match the
first local mini info sample exactly in
`collision_minisplit_camera_calibration.json`. This compares only static
calibration: it does not validate world poses, all dataset fields, or a PDM
continuation, and neither export is training-ready.

The paired diagnostic PDM capture for this event retained 81 sensor frames
from one second before through three seconds after the anchor. Its verified
10 Hz pair has 41 samples, but only 40 paired two-sweep LiDAR merges: the
target capture did not retain the half-sweep before its first sample. Future
LiDAR-enabled diagnostic captures retain that additional pre-history frame;
sampling stays aligned to the anchor and the extra frame is used only for the
merge. A subsequent real-event PDM run under
`town02_auto_collision_pdm_extra_sweep_20261214/` verified 82 captured frames,
exported the same 41 aligned pair samples and produced all 41 paired merges
without omissions. It cannot repair the earlier capture. Neither capture is
accepted training data.
For this new run, `lidar_minisplit_mount_comparison.json` reports that the
modeled static LiDAR-to-ego matrix exactly matches local mini sample 0. This
does not validate world-to-sensor poses or individual ray timing.

For that earlier pair, `actor_sidecar.json` and `predicted_vehicle_boxes.json`
in `town02_auto_collision_pdm_full_benchmark_20261214/` contain 41 diagnostic
samples. They include 187 source and 215 PDM-branch observed vehicle boxes,
with no conversion omissions in those samples. Their transforms and LiDAR
mount are modeled, the source actor selection is radius-limited, and live box
reads are not atomic. They are not complete ground-truth annotations and do
not include validated classes, point counts, visibility or temporal targets.
`half_sweep_vehicle_point_counts.json` separately estimates counts for those
same 41 frames and vehicle observations, with no reported unsupported actors.
It uses individual 20 Hz half-sweeps and the collector's yaw-only actor-origin
test, so these estimates are not validated minisplit `num_points` values.
The newer capture's `merged_actor_annotations.json` adds estimated classes,
boxes and both half-sweep and merged-cloud counts for all 41 samples. Its 187
source and 215 diagnostic vehicle observations have no reported unmatched or
unmapped actors. These remain modeled estimates with the same coverage,
motion-compensation and ground-truth limitations described above.

For the 2026-12-10 Town02 validation-route static collision,
`scripts/export_event_source_10hz.py` produced 41 source-only samples from
one second before through three seconds after candidate frame 144. It checked
the six camera and LiDAR artifact bytes and frame alignment against the source
bundle's observations, along with navigation and submitted controls. The
source manifest is `outputs/feedback_closed_loop/retained_candidates_town02_24944_20261210/collision_source_10hz_v2.json`.
Its LiDAR samples are individual 20 Hz half-sweeps, not minisplit merged
clouds. This is diagnostic source data, not a paired rollout or an open-loop
training export. For this event, the six static camera intrinsics and
camera-to-ego matrices match one minisplit sample exactly; world poses and
the remaining training fields have not been accepted by that comparison.

`scripts/export_source_merged_lidar.py` also merges each selected source
half-sweep with its immediately preceding sweep into the later sampled CARLA
ego frame. All 41 diagnostic clouds were created and independently checked;
they contain 57,816–58,528 points. The sampled ego moved up to 0.461 m and
rotated up to 2.95 degrees between paired sweeps. The accompanying source
motion audit found a maximum sampled non-ego actor-origin displacement of
0.520 m. The transform compensates ego motion only, not moving actors or
individual ray cast times. A separately inspected set of 20 minisplit scans
had 57,863–58,076 returns; similar counts across different scenes do not
establish matching geometry, timing, coordinates or training compatibility.

This is an inventory of one local minisplit validation sample and the original
Town02 collision candidate captured on 2026-12-09. It does not assert loader
compatibility, conversion correctness or an accepted source/PDM pair. The
minisplit sample is `/home/casko/phd-code/Bench2DriveZoo/data/infos/b2d_infos_val.pkl`
sample 0; the event source is
`outputs/feedback_closed_loop/weather_event_28048_20261209/feedback_data/`,
anchor `8310584497bf4216af19c97a8aa964fb`, in the main workspace.

The mini sample has `sensors` entries for six named cameras and `LIDAR_TOP`.
Each camera entry contains `cam2ego`, `world2cam`, `intrinsic` and `data_path`.
It also has ego pose and motion, near/far navigation commands and targets,
controls, ground-truth boxes, actor IDs and names, `npc2world`, and
`num_points`. This is the raw mini info schema; the VAD dataset loader and
converter derive additional history and future targets from samples.

The event candidate contains seven image artifacts (six cameras and overhead),
GPS, IMU and speed values, ego and nearby actor world poses, velocities,
accelerations, angular velocities, bounding boxes and IDs, traffic-light
observations, policy and wrapper-submitted commands, and planned trajectories.
The collection configuration records camera positions, orientations, sizes and
fields of view; the run also records map and fixed timestep. The anchor is
pending and `replay_verified` is false.

Work needed to bridge these representations includes:

1. Construct and validate per-frame camera intrinsics and extrinsics in the
   mini loader's coordinate conventions, including `world2cam`; sensor
   configuration alone is not a loader-ready matrix. Produce image paths and
   encoding compatible with the dataset reader.
2. Derive and verify the mini ego-frame transforms, yaw, motion, controls,
   near/far commands and targets. A downsampled global plan is stored, but
   must not be assumed equivalent to every mini navigation field.
3. Map observed actors to the mini classes and box conventions, construct
   `npc2world`, and handle visibility and point-count semantics. The recorded
   nearby-actor selection is radius-limited; no LiDAR point cloud is recorded,
   so mini `num_points` cannot simply be copied from the capture.
4. Build temporal histories, future trajectories and masks at the dataset's
   expected sampling rate. The event capture is 20 Hz while the mini metadata
   uses 10 Hz; route boundaries, incomplete horizons and actor appearance or
   disappearance must be handled explicitly.
5. Capture and validate the corresponding full-resolution six-camera PDM
   continuation and metadata. The real-event PDM experiment currently has
   diagnostic trace observations and a resized front-camera video only.

The image calibration and preprocessing study is documented separately in
[README_vad_minisplit_comparison.md](README_vad_minisplit_comparison.md).
The reconstruction, scenario-state, camera-consistency and PDM-safety gates
remain prerequisites; schema conversion alone cannot accept a pair.

For the newer Town02 collision source and PDM diagnostic,
`scripts/export_diagnostic_event_pair.py` exports a diagnostic 10 Hz paired
manifest. It verifies source and target image bytes, trace association,
navigation, submitted controls and frame alignment; references the existing
PNG files; and supplies static camera calibration and separately labeled
predicted and snapshot-derived transforms. In the 2026-12-09 example, 40
paired samples span -1.0 through +2.9 seconds around the handoff. All 480
six-camera image references and all 480 snapshot pose statuses were verified.
The original is VAD throughout; the diagnostic side has recorded source
controls before the boundary and PDM afterwards. The sample at +3.0 seconds
is missing because this camera capture ended at +2.95 seconds. Its manifest
is `scenario_observer_pdm_28048_20261209/diagnostic_pair_10hz_v3.json` in the
main output directory. It references files in the original locations and is
not a self-contained export.

The manifest is not a Bench2Drive info file: LiDAR and `num_points`, actor
annotations, `npc2world`, dataset navigation and temporal targets/masks remain
missing. The configured mounts are assumed for replay; snapshot poses do not
prove render-time poses. Reconstruction and safety remain unvalidated.

A fresh 2026-12-10 PDM replay retained the additional terminal camera frame.
Its paired manifest at
`scenario_observer_pdm_terminal_28048_20261210/diagnostic_pair_10hz.json`
contains 41 samples from -1.0 through +3.0 seconds; all 492 paired model-camera
images were checked. The separate multicamera audit verified all 567 PNGs
including overhead at 20 Hz. All 61 PDM control requests matched the prior
physical diagnostic. The +3.0-second state follows the first 60 requests;
the 61st request is present but its effect is not observed. Source and
diagnostic sampled scenario fields matched, while the full scenario, camera
render timing and safety remain unvalidated. The manifest still lacks the
dataset annotations listed above and is not training-ready.

`scripts/export_diagnostic_actor_sidecar.py` adds observed dynamic actor poses,
raw CARLA bounding boxes and predicted mini-convention actor-to-world matrices
for the 41 paired samples. The newer event produced 282 original and 306
diagnostic actor observations with no unsupported actor/box associations in
this export. The source window is radius-limited; the diagnostic list covers
the trace's observed actors, so these counts do not imply identity matching or
the same actor selection. Files are in
`scenario_observer_pdm_terminal_28048_20261210/diagnostic_actor_sidecar.json`.

For three dynamic vehicles in mini sample 0, conversion of the recorded raw
inverse transform matched `npc2world` exactly, and conversion from recorded
location and rotation differed by at most 0.000123 in an individual matrix
element. The corresponding `minisplit_actor_transform_audit.json` accompanies
the sidecar. This is a one-sample transform check, not a GT box, class,
visibility or LiDAR point-count validation. Static objects, lights and future
targets are also missing from the sidecar; no training acceptance follows.

A dynamic-vehicle box formula was checked against 125 matching actors across
20 consecutive mini samples, using their recorded world transforms, box
centers, extents and scalar forward speeds. Position, dimensions and yaw
(modulo 2π) matched the mini info values in that comparison; the maximum
velocity-component difference was 0.000723 m/s. The check is limited to this
dataset segment and does not validate class or visibility handling. Its report
is `minisplit_dynamic_box_audit.json` beside the pair.

`scripts/export_diagnostic_predicted_boxes.py` applies that formula to the
event sidecar, using a modeled LiDAR mount taken from the mini configuration.
It produced 282 source and 306 diagnostic vehicle-box observations in
`predicted_vehicle_boxes.json`. No LiDAR was captured, and the actual event
poses rather than the mini's recorded matrices are used; these are estimates,
not verified GT. Point counts and visibility remain `null`, rather than a
fabricated zero, and class mapping, static objects and temporal labels remain
unresolved. The pair is not training-ready.

For dynamic vehicles the benchmark collector counts LiDAR points using a
yaw-only box centered on the actor origin, rather than the bounding-box offset.
On 20 saved mini frames, recomputing from the quantized LAZ files matched 133
of 136 recorded counts exactly; the largest difference was three points. The
LAZ coordinates are stored at 1 mm precision, while original counts were made
before saving. This is a plausible source of boundary differences, not a
proven explanation for each mismatch. The report is
`minisplit_lidar_count_audit.json` beside the pair.

The mini collector configures a 64-channel, 10 Hz, 600,000 point/s LiDAR at
(-0.39, 0, 1.84) with zero dropoff. The standard leaderboard wrapper instead
sets nonzero dropoff. `FEEDBACK_LIDAR_CAPTURE=1` attaches a sensor using the
collector settings. To store it in source event windows, also include
`LIDAR_TOP` in `record.sensors` of the window configuration. With diagnostic
multicamera capture enabled, it saves synchronized sweeps alongside images.
The encoding is a bounded lossless float32 XYZ/intensity NumPy array; source
windows store it as an `application/x-npy` artifact. This is opt-in and not a
benchmark-standard sensor setup. Existing event point counts remain unknown;
no LiDAR data can be recovered retroactively from those recordings.

A short 2026-12-10 PDM diagnostic against the older no-LiDAR source saved and
verified 23 synchronized sweeps and 161 camera images; sweep sizes ranged from
27,822 to 28,795 points. Adding the sensor changed actor IDs and the same-ID
actor inventory, so the old source is not an appropriate matched LiDAR pair.
The report is `scenario_observer_pdm_lidar_smoke_28048_20261210/capture_audit.json`.
The short smoke output is not training-ready.

A later 2026-12-10 Town02 source recorded a static collision and a complete
91-frame LiDAR/camera window, with 1.45 seconds before candidate frame 184
and 3.05 seconds after it. All 91 LiDAR artifacts matched the source trace.
The source was stopped after the window completed; its trace closed without
trace drops. A fresh LiDAR-equipped recorded-control replay submitted all 216
controls through source frame 244. The 15,470 same-ID/type/role actor
observations had zero pose and motion differences, the selected partial
scenario fields matched at the candidate, and 216 speed calls and 36 TM calls
matched. Same-ID pairing and unlocked scenario observations do not establish
full state identity.

Only 70 of 216 paired LiDAR input hashes matched; the first difference was
source frame 30, and candidate frame 184 differed (28,904 versus 28,879
points). Hash comparison alone does not quantify spatial differences. The
source files are in `lidar_source_retry_28048_20261210/` and replay reports in
`lidar_control_replay_28048_20261210/` under the main output directory.

A second recorded-control replay saved the candidate LiDAR sweep itself.
Its candidate had 28,859 points versus 28,904 in the original. In each
direction roughly 87.4% of points had a nearest XYZ neighbor within 1 cm;
the 95th-percentile nearest-neighbor distance was 0.95–0.96 m. The fraction
over 10 cm varied by azimuth from approximately 0% to 20% in populated
30-degree sectors. This is a one-frame, sensor-coordinate comparison without
registration, ray correspondence or intensity comparison; it does not
identify the cause or establish sensor equivalence. The observed
same-ID/type/role actor motion matched in that replay. The report is
`lidar_candidate_replay_28048_20261210/lidar_cloud_comparison_v2.json`.

At that frame, 3,340 source points had no replay neighbor within 10 cm.
Using the source ego pose, configured rigid LiDAR mount and recorded actor
boxes, none of those points fell within 30 cm of an observed nearby vehicle,
pedestrian or static-prop box. The source window is radius-limited and does
not include all map geometry or traffic-light boxes, and proximity does not
identify the object hit. This narrows the next investigation but does not
establish a cause. The region audit is `lidar_difference_regions_v2.json`
in the candidate replay directory. Local CARLA code performs LiDAR casts in
parallel using complex collision queries; map collision geometry, sensor
pose and scan-state differences remain possible explanations to test.

For 97.1% of the 3,340 source points more than 10 cm from a replay XYZ point,
the replay has a point within 0.01 degrees of its direction. Among those
near-direction matches, the median absolute range difference is 3.70 m; the
replay point is closer in 48.8% of cases. This makes a broad direction shift
less likely for this one frame, but nearest directions are not verified ray
correspondences and sensor pose was not independently measured. The report is
`lidar_cloud_comparison_v4.json` in the candidate replay directory.

A separate PDM attempt at that candidate was rejected by the experimental
route-alignment guard, leaving its requested camera/LiDAR continuation
incomplete. The source boundary is 3.065 m from the nearest route waypoint,
beyond the diagnostic 3 m bound, although the failed run did not record its
own boundary pose. No threshold was relaxed. The first attempt also exposed a
worker port bug when the evaluator changed ports; the worker now uses the
agent's actual CARLA port and the provider's actual Traffic Manager port. The
candidate remains pending, not accepted or training-ready.

### Earlier experimental handoff for the same collision source

The saved source route equals the route written by the failed PDM attempt.
At source frame 184 the nearest segment is 3.058 m away in XY, so the 3.065 m
nearest-waypoint distance is not primarily a vertical or waypoint-spacing
artifact. For an investigative run only, frame 175 was selected instead: its
nearest waypoint is 2.768 m away, and the original window contains the 20
preceding frames. This is 1.5 seconds before the original frame-205 trigger,
not the stored frame-184 anchor. No original anchor was modified or accepted.

A fresh replay on 2026-12-10 submitted 146 source controls, then 61 PDM
requests through source-relative frame 235. Its diagnostic 3 m route guard
passed, while the normal 2 m controlled guard would reject the 2.768 m start;
the experimental planner reanchor and parking-branch override were used. At
handoff all 74 same-ID/type/role actors had identical recorded pose and motion;
the episode-local ID association does not establish identity. The scenario
context is the existing narrow, unlocked T-junction observation and remains
unvalidated.

All 81 frames from 155 through 235 were saved with seven cameras, navigation,
controls and LiDAR. The capture audit verified 567 images and 81 sweeps. The
H.264 `original_vs_pdm_earlier_boundary.mp4` in
`outputs/feedback_closed_loop/lidar_pdm_earlier_boundary_retry_20261210/`
shows original VAD left and recorded-control replay followed by PDM right:
one second of history and three seconds to the final observed state. Frame
235 observes the effects of the first 60 PDM requests; the last request's
effect is not observed. The rendering script accepts an explicit experimental
boundary within the original window and does not change the stored anchor.

The first PDM request was full brake and full left steer. Over 61 sampled PDM
states, nearest-route-segment distance reached 2.94 m, route progress increased
from 34.83 m to 51.99 m, and 15 steering requests saturated. No collision was
logged in the target interval, and 272 sampled vehicle/pedestrian box checks
found no planar overlap. These are not a safety verdict: there is no complete
static-obstacle or between-frame collision check, lane compliance check, or
proof of callback completeness. The source static collision occurs at frame
205. Source and PDM ego trajectories and controls differ after takeover.

`scripts/compare_pdm_background_evolution.py` reports same-ID/type/role
non-ego actor motion over the PDM interval. The sampled actor sets differed in
the last nine frames: five IDs appeared only in the source. Of the matched
actors, one reached 4.42 m position separation and another 1.23 m; this does
not establish what caused the differences. See `background_evolution.json`,
`geometry.json`, `physical_audit.json`, `capture_audit.json` and
`pdm_replay_audit.json` beside the video. This pair remains diagnostic, not
an accepted checkpoint reconstruction or training dataset.

The five actors absent from the target observations starting at mapped source
frame 227 were explicitly destroyed by `BackgroundBehavior._destroy_actor`
at the preceding target frame; each recorded destroy call returned `true`.
The target ego's projected driving waypoint had just changed from junction to
non-junction, and the sampled junction's recorded route-exit waypoint is behind
the ego at that frame. Bench2Drive's background behavior has a grouped cleanup
when its route index passes the junction exit, which is consistent with this
observation. The original trace did not record the Python caller or a background
route-index sample at the removal frame, so the exact call path is not proven
by that run. Different PDM and VAD motion can legitimately lead to different
background behavior; forced equality after takeover is not the objective.

A fresh repeat added the immediate Python destruction callsite to the opt-in
background RPC trace. It submitted the same 146 source and 61 PDM controls;
the 61 PDM control requests matched the preceding diagnostic. Across those 61
frames, the two diagnostics had identical sampled positions for 4,507
same-ID/type/role actor pairs and no differing observed actor-ID sets. Same-ID
matching still does not prove identity. In the repeat, the five removals at
mapped source frame 226 were called from `_end_junction_behavior` at the
behind-ego cleanup branch; each `destroy()` returned true. Four other removals
at frame 235 came from `terminate` after replay completion and are shutdown
cleanup. The trace ordering and callsites are in
`lidar_pdm_caller_probe_20261210/background_evolution_v2.json` under the main
feedback output directory. This confirms the call path in the repeat; the
earlier run did not record its callsites, and neither run validates hidden
scenario state or proves safety.

`scripts/export_diagnostic_event_pair.py` can explicitly export a different
experimental handoff inside the source window and, when both captures include
LiDAR, verifies and references the original and diagnostic sweeps. The new
version-2 manifest records the original stored candidate and actual diagnostic
boundary separately; relative times are measured from the diagnostic boundary.
It does not move or validate the original anchor. Earlier version-1 consumers
reject this version until explicitly updated.

For the frame-175 handoff, `diagnostic_pair_with_lidar_10hz_v3.json` in
`lidar_pdm_earlier_boundary_retry_20261210/` contains 41 samples from -1.0 to
+3.0 seconds at 10 Hz. Its 492 six-camera images and 82 original/diagnostic
LiDAR sweeps were verified against artifacts and trace hashes. The manifest
also includes navigation, controls and derived camera calibration. It is not a
minisplit training file: LiDAR calibration and point counts, actor labels,
route targets and temporal annotations remain missing. LiDAR sweep timing and
coverage have not been established as equivalent to minisplit collection,
and the common-start, route and safety checks remain unresolved.

Two diagnostic sidecars now accompany that pair. The LiDAR calibration
sidecar derives the minisplit `lidar2ego` convention from the recorded sensor
configuration and predicts `world2lidar` for each branch from ego pose and a
rigid mount. In a separate audit of 20 mini samples, the derived static
`lidar2ego` and the converted measured `world2lidar` matched mini info matrices
exactly; the predicted world transform differed by at most 0.000947 in an
element. The source sensor configuration is assumed for the diagnostic sensor,
and the predicted world transforms are not measured cast-time poses.

The vehicle-count sidecar verifies the saved source and diagnostic LiDAR
artifacts and applies the collector's yaw-only, actor-origin point test to the
available vehicle observations. It contains 331 source and 306 diagnostic
vehicle observations across 41 samples, with no reported unsupported box
associations. Source actor selection is radius-limited; diagnostic selection
uses the traced actors, so those totals are not directly comparable. Counts
remain estimates from the captured half-sweeps and sampled, non-atomic actor
poses; they are not visibility labels or proof of minisplit equivalence.
Walkers and static objects are not counted. The calibration audit and
`diagnostic_lidar_calibration.json` and `diagnostic_lidar_vehicle_counts_v2.json`
are in `lidar_pdm_earlier_boundary_retry_20261210/`. Neither sidecar changes
the pair's pending status or makes it a loader-compatible training file.

At the experimental frame-175 handoff, the conservative common-start
comparison checked the ego and eight nearby actors within 60 m, all 24 observed
traffic lights, weather, the ego's observed control, and synchronized GPS, IMU
and speed. The mapped physical values matched within the comparator's recorded
tolerances; positions, rotations and velocities had zero measured difference
for those actors. The mappings used same episode-local ID/type/role, which is
not proof of identity. The comparison still rejects the boundary: the six
camera bytes differ and full scenario state is not validated. The optional
source-frame override requires a trace-linked PDM handoff and does not change
the stored frame-184 candidate.

For source frames 155–175, including the handoff sensor frame, 1,522 same-ID
actor observations matched pose and motion exactly, and observed traffic-light
state/frozen flags and weather had no differences. At frame 175, mean absolute
BGR differences for the six model cameras were 1.24–10.01 on a 0–255 scale;
overhead was 1.85. These pixel metrics do not establish model-input equivalence
or cause. At the same handoff, 99.71% of source LiDAR returns had a diagnostic
neighbor within 1 cm, and 99.66% in the opposite direction; nearest points
are not verified corresponding rays and this covers one frame only.

The 146-frame source-control prefix also had 146 matching observed background
speed calls and 32 matching observed TM calls, in frame and order. The worker
was not locked, and those calls do not cover all scenario or TM state. Reports
`diagnostic_common_start_175.json`, `history_and_boundary_comparison.json`,
`handoff_lidar_comparison.json` and `prefix_background_comparison.json` are in
`lidar_pdm_earlier_boundary_retry_20261210/`. They support similar observed
evolution under the same controls for this example, without authorizing the
experimental PDM handoff or accepting the original anchor.

## Adjacent LiDAR sweep approximation

`scripts/export_diagnostic_merged_lidar.py` verifies consecutive source and
diagnostic sweeps and transforms both into the later frame's CARLA ego
coordinates using sampled ego poses and the recorded rigid mount. It writes
XYZ/intensity NumPy arrays with hashes, point counts and angular-bin counts.
This is an experimental data product: the two half-sweeps were captured
0.05 seconds apart, moving objects are not compensated, and sampled poses are
not verified cast-time poses. The target mount is assumed to match the source
configuration. It is not a substitute for validating a simultaneous sweep.

For the frame-175 pair, 40 paired approximations span -0.9 to +3.0 seconds.
The -1.0-second sample is omitted because the preceding frame was not saved.
The original clouds contain 56,473–56,945 points and the diagnostic clouds
56,402–57,469 points; every 30-degree azimuth bin contains returns. At the
handoff, the raw source sweeps at frames 174 and 175 occupy mostly opposite
halves of the scan. As a limited reference, 20 saved mini LAZ frames from one
route segment contain 57,863–58,076 points, also with returns in every such
bin. Different scenes affect the counts; return coverage does not prove equal
ray timing, directions or dataset equivalence. The collector class declares
10 Hz, but that declaration alone does not establish the timestep of every
dataset run.

Across the paired half-sweeps, maximum ego translation was 0.425 m in the
original and 0.495 m in the diagnostic; maximum ego rotation was 3.87 and
4.52 degrees. The largest sampled non-ego actor-origin displacement was
0.440 m in each branch. The ego compensation handles the sampled rigid ego
motion only; dynamic actor displacement, rotation and spawn/destruction can
still produce inconsistent geometry. See `merged_lidar_diagnostic/report.json`,
`motion_audit.json` and `mini_coverage_audit.json` alongside the pair. These
artifacts are not training-ready and do not accept the common start.

`openloop_camera_calibration.py` now derives static `cam2ego` and `intrinsic`
from recorded RGB sensor configuration using CARLA's transform conventions
and the mini camera axes. On the event candidate and mini sample 0, all six
derived matrices matched the mini values exactly in this comparison. The
reproducible `scripts/audit_openloop_camera_calibration.py` wrote
`weather_event_28048_20261209/camera_calibration_audit.json` under the main
workspace's feedback output directory. This checks one configuration and
sample only; the static check does not validate `world2cam`, verify that a sensor
pose was applied at a particular frame, or create a dataset info record.

The utility additionally converts a CARLA `world2ego` matrix to mini axes and
predicts `world2cam` under a rigid sensor mount. The optional `--mini-annotation`
audit checks this against the supplied mini sample's original CARLA annotations.
For mini sample 0, direct conversion of each measured raw camera `world2cam`
and the measured ego `world2ego` matched the mini values exactly. Predicting
camera pose from the measured ego pose and static mount instead differed by up
to 0.00191 in an individual matrix element. The report is
`weather_event_28048_20261209/camera_world_transform_audit.json` under the
main workspace's feedback output directory. This is a one-sample numeric
check, not a physical error bound. Event recordings do not currently prove a
camera's measured pose at the image frame, so the derived camera matrix must
remain marked predicted until that synchronization is verified.

`scripts/export_event_camera_calibration.py` now exports those predicted
matrices for a stored anchor, verifies each referenced camera image digest,
and labels the artifact `training_ready: false`. The collision candidate's
output is `weather_event_28048_20261209/predicted_camera_calibration.json`.
It uses the recorded ego transform and configured rigid mounts; it is not a
measurement of the camera transforms at the image frame. For the mini raw
annotation used above, reconstructing CARLA `world2ego` from its recorded
location and rotation differed from the annotation matrix by up to 0.000190
per element, before the camera-mount calculation. This single comparison
does not bound error for other poses or establish camera synchronization.

New original event-window captures also include `camera_pose_observations` in
each frame's policy context. For a registered RGB camera whose image frame
matches the current world snapshot, this records the camera actor's transform
from that snapshot. Missing registrations, frame mismatches, missing snapshot
actors and lookup errors are explicitly marked unavailable. This is not yet a
verified capture-time renderer pose; old recordings do not gain these fields.
It has unit and capture-integration coverage but has not yet been verified in
a live event capture.

When a matching snapshot camera pose is present, the diagnostic export also
provides a separately labeled `snapshot_world2cam`, alongside the rigid-mount
prediction. For the one mini raw annotation, reconstructing `world2cam` from
each recorded camera location and rotation differed from the mini matrix by
at most 0.000604 per matrix element; direct conversion of its recorded matrix
matched exactly. The report is `weather_event_28048_20261209/camera_snapshot_pose_audit.json`.
This verifies the numerical convention on one sample, not the synchronization
of future CARLA snapshot observations with rendered images.

## Full-resolution PDM diagnostic capture

The recorded-control/PDM diagnostic can optionally set
`FEEDBACK_DIAGNOSTIC_MULTICAMERA=1` with an explicit replay end. A bounded
writer saves the seven synchronized camera inputs as lossless PNGs, navigation,
wrapper-submitted controls and snapshot camera poses. It records source and
target frame mapping, blocks rather than silently dropping frames when its
queue is full, and creates a complete summary only if the expected sequence
was written. This is diagnostic output outside the feedback training store;
it is never accepted data. Backpressure and encoding can alter wall-clock
scenario-worker scheduling.

On 2026-12-09 the Town02 collision diagnostic captured 80 frames: 20 replay
history frames and 60 reanchored-PDM frames. All six model cameras were
1600×900, plus a 512×512 overhead view. The audit decoded and verified all
560 PNGs against both manifest and trace hashes, and verified frame mapping,
navigation and wrapper-submitted commands. The 60 PDM requests matched the
preceding reanchored diagnostic. All 560 registered camera snapshot poses
were present. Against the source-run camera configuration and target ego
snapshot, maximum mount translation disagreement was 0.000022 m; maximum
rotation disagreement was 0.000062 degrees for the six cameras and 0.081
degrees for overhead. These comparisons do not verify render-time pose,
and the source-run sensor configuration is assumed for the diagnostic replay.

Files and reports are under
`outputs/feedback_closed_loop/diagnostic_real_collision_pdm_multicamera_20261209/`
in the main workspace. The source/PDM pair still fails common-start camera and
scenario validation, the PDM start uses experimental route reanchoring, and the
capture does not yet supply the mini training annotations or a safety judgment.

`scripts/compare_diagnostic_camera_history.py` compares the original source
with the diagnostic's recorded-control history, checking both PNGs against
their trace hashes. Across the 20 frames immediately before the handoff, all
1,440 same-ID actor observations matched position, rotation, velocity, angular
velocity and acceleration; observed traffic-light state/frozen flags and
weather parameters also matched. Same-ID pairing is not proof of identity.
None of the 140 camera pairs had identical raw bytes. Per-frame mean absolute
BGR differences ranged from 1.22 to 14.57 on the 0–255 scale across the six
model cameras, and from 2.09 to 2.24 for overhead. The report is
`diagnostic_real_collision_pdm_multicamera_20261209/history_comparison.json`
in the main workspace's feedback outputs. It covers one event's pre-handoff
second only; the numerical differences do not establish training equivalence,
render-time pose equality or a camera acceptance threshold.
# Controlled rendering repeatability probe (2026-12-09)

`scripts/probe_camera_render_repeatability.py` compares a fixed RGB camera in
an otherwise static Town02 scene across fresh synchronous reloads. It is an
investigative probe, not a reconstruction acceptance test. Each condition used
20 warmup ticks followed by 10 paired frames at 0.05 seconds per tick. The two
repetitions within each condition had identical observed camera snapshot poses
and traffic-light state/frozen observations. Camera snapshot pose does not
establish the exact pose at render time; other renderer state is not captured.

The saved report under `outputs/feedback_closed_loop/camera_repeatability_live_20261209/`
shows mean absolute BGR differences averaged over the 10 paired frames of 3.70
for dry weather with post-processing enabled, 4.95 for rain with post-processing
enabled, and 1.76 for rain with post-processing disabled (on a 0–255 scale).
The mean fractions of pixels with at least one differing channel were 60.9%,
67.3%, and 12.4%, respectively. None of the 30 pairs was byte-identical.
Conditions have different weather and camera settings; these numbers do not
isolate rain or any individual rendering effect. A side-by-side image and the
individual lossless frames are saved with the report.

Thus exact pixel equality is too strong for this controlled renderer setup.
This does not explain the earlier real-event image differences or establish
that the reconstructed inputs are equivalent for VAD. Further work must test
which differences affect model inputs and validate real-event scenario state.

## Offline VAD sensitivity to the real-event camera histories

`scripts/compare_vad_camera_histories.py` runs the recorded VAD checkpoint on
the 20 frames immediately preceding the real collision candidate, with the
original and reconstructed six-camera histories. Both branches use the same
recorded source GPS, IMU, speed, route targets and previous controls, and start
from an empty temporal BEV and fresh PID state. The geographic reference was
supplied as `(0, 0)` rather than recovered from the original agent. Source and
diagnostic images are verified against their traces. A second original-image
pass measures within-process repeatability.

The report at `outputs/feedback_closed_loop/vad_camera_history_probe_20261209/`
shows the original-image repeat produced identical plans and controls. With
reconstructed images, the maximum coordinate difference was 1.99 m across all
predicted trajectories and 1.49 m in the selected trajectory; both maxima
occurred on the first cold-start frame. The largest control difference was
0.55 throttle at frame 24235 (0.55 versus 0). These values are not acceptance
thresholds, and they do not prove what the original live VAD policy would have
done: the original temporal BEV and PID state were not saved. They do show that
the observed image variation can affect VAD predictions under the shared-input
probe conditions. Reproducing the original VAD rollout is not a requirement
for PDM takeover; the unresolved common-start and scenario-state checks remain.

## Fixed-scene LiDAR repeatability (2026-12-10)

`scripts/probe_lidar_repeatability.py` captures a stationary, unattached LiDAR
in Town02 with no spawned traffic, after fresh synchronous world reloads. It
uses the collector's LiDAR attributes, a 0.05-second fixed step, 20 warmup
ticks and 10 sampled sweeps per repetition. Two repetitions were made for
each of dry and rainy weather; these are within-condition comparisons, not
an isolated test of weather. Town map actors such as traffic lights remain.

In each condition, five corresponding sweeps were byte-identical across
reloads. For the other five alternating sweeps, 81.23% of dry and 81.85% of
rain source points had a reconstructed point within 1 cm; respectively 16.18%
and 16.29% were over 10 cm from their nearest point. The 95th-percentile
nearest-point distances were 0.937 m and 0.939 m. Snapshot sensor poses and
reported horizontal angles matched, but those observations do not establish
cast-time pose, identical individual ray directions, or identical map actor
and collision state. The first client attempt timed out before retrieving the
world; the retry completed on the same server. Its report and all raw sweeps
are at `outputs/feedback_closed_loop/lidar_repeatability_retry_20261210/` in
the main workspace.

`scripts/analyze_lidar_repeatability_directions.py` verifies those saved sweeps
against their hashes and analyzes their point directions. Of the source points
over 10 cm from the nearest target point, 98.60% in the differing dry sweep
and 97.25% in the differing rain sweep had a target point within 0.01 degrees
of their direction. For those close directions, the median absolute difference
in range was 2.71 m and 1.84 m respectively. The same results repeated across
the five differing sweeps per condition. This suggests different hit distances
along similar directions, but nearest directions are not verified ray identities
and rays with no return cannot be compared. See `directions.json` in the same
output directory.

In this CARLA source, the simulation advances the horizontal angle in
`SemanticLidarData`, whereas an ordinary ray-cast LiDAR sends `LidarData`.
Consequently, equality of the ordinary LiDAR's reported horizontal angle in
this probe is not reliable evidence of equal scan phase. The measured point
directions provide a more useful, still indirect comparison.

This shows that a sizeable LiDAR mismatch can occur even without spawned
traffic; it does not identify the cause of the real-event mismatch or justify
an acceptance threshold. The next probe should identify the hit geometry and
compare individual ray directions and hit distances across reloads, including
map actor and collision state. Benchmark scenario validation and the PDM
route-alignment rejection remain unresolved.

## Diagnostic boundary temporal targets (2026-12-14)

`scripts/export_partial_pair_temporal.py` builds dataset-style observations
from the paired recording and its predicted actor annotations, then calls the
actual VAD dataset loader to derive the boundary's ego history, future offsets,
and actor attributes. It uses two history and six future steps at half-second
intervals, with offsets in the boundary LiDAR frame. The export retains the
loader's actor future mask and also supplies a consecutive-observation mask:
the former only checks whether the next sample exists, so it can mark an
offset after a missing intermediate observation as valid. Route commands are
not inferred. Pair, annotations, configuration and loader hashes are recorded.

For `town02_complete_observed_bootstrap_20261214`, the diagnostic export
`auto_phase_vad_temporal_targets.json` contains three mapped actors per branch.
All six ego future steps and all six consecutive actor steps are observed for
each actor at the boundary, with no actor annotation omissions across the
window. These are episode-local actor IDs, not matching IDs across branches.
The recorded original actor set is radius-limited; observations and rigid-mount
transforms are estimated, and PDM's preceding history is reconstructed source
control history. Scenario restoration, full annotations and acceptance checks
remain incomplete. The file is explicitly not training-ready.

## Recorded-control scenario sensor comparison (2026-12-14)

The partial Town02 scenario can also continue under recorded ego controls,
with live reconstructed traffic, while recording the six cameras, LiDAR, GNSS
and IMU. The 41-frame diagnostic pair and H.264 side-by-side video are
`town02_auto_collision_in_route_restore_20261214/scenario_recorded_pair_merged.json`
and `scenario_recorded_comparison.mp4`. The pair includes 41 two-sweep merged
LiDAR samples in each branch. The five sampled source-to-reconstruction
nearest-neighbor fractions within 10 cm range from 98.16% to 98.66%; these are
not ray correspondences. Across 41 navigation samples the maximum horizontal
GNSS difference is 1.905 m, acceleration difference 0.0476 m/s², and
gyroscope difference 0.00455 rad/s; speed agrees to numerical precision.
Independent sensor noise is present, and no acceptance threshold is implied.

The five-frame camera audit shows front-camera mean absolute BGR differences
of 5.90, 8.90, 32.32, 31.80 and 32.18 out of 255 at -1, 0, +1, +2 and
+3 seconds. The saved reconstructed PNGs themselves have conspicuous bright
colored artifacts after the collision, also visible in the video; this is not
introduced by video encoding. Their cause has not been established. These
artifacts and GNSS differences require investigation before these images can
be considered suitable model inputs. Even with similar physical evolution,
the pair remains diagnostic and is not training-ready.

Two subsequent reconstructions did not reproduce the conspicuous artifacts in
the five sampled camera frames: one captured cameras without LiDAR; the other
used the two-sensor LiDAR phase-selection procedure again. At +1 second their
front-camera mean absolute differences from the original were 6.33 and 6.35
respectively, compared with 32.32 in the earlier capture. Across five samples,
the two repeats differed from each other by 0.21–0.71 on average per channel
across the six cameras. Both repeats additionally read the environment at
each step; their 176 sampled weather comparisons and traffic-light states
matched the recorded-control replay, while ego position matched throughout.
World reload and environment observation differ from the first capture, so
the evidence does not establish a cause or rule out an intermittent renderer
problem. The verified image comparison reports and montages are
`scenario_camera_repeat_verified.json/.png` and
`scenario_lidar_repeat_verified.json/.png`; the latter repeat has a full
side-by-side video `scenario_lidar_repeat_comparison.mp4` in the same output
directory. These are diagnostic results, not an image-quality acceptance gate.

## Combined PDM continuation (2026-12-14)

The Town02 collision source was reconstructed with the supported background,
triggerer, inactive T-junction, lane, route-completion, in-route and fresh
collision-criterion subsets, then released to PDM. The capture contains all
six cameras, 82 LiDAR half-sweeps and aligned GNSS and IMU samples. The
41-sample original/PDM pair, H.264 video, merged LiDAR and estimated actor
annotations are `pdm_all_criteria_pair_merged.json`,
`pdm_all_criteria_comparison.mp4`, `pdm_all_criteria_merged_lidar/` and
`pdm_all_criteria_actor_annotations.json` under
`town02_auto_collision_in_route_restore_20261214/`. The VAD loader produced
six valid ego-future offsets for each branch in
`pdm_all_criteria_vad_temporal.json`. These annotations are estimates, not
complete Bench2Drive ground truth.

The controlled PDM run's 60 requests and ego motion matched the corresponding
full-benchmark PDM replay; six sampled in-route and T-junction states matched.
Its collision criterion and the separate raw sensor reported no collision.
The 31 sampled PDM states stayed within 1.14 m of the nearest route geometry,
with no observed dynamic actor footprint overlap. This does not establish
collision safety or traffic-rule compliance. Common-history ego and 33 mapped
actor observations matched the original physical observations; three sampled
merged source clouds had 98.12–98.41% of points within 10 cm of a reconstructed
point. Full scenario and Traffic Manager state, scenario-specific PDM context,
training annotations, sensor acceptance and support for other events remain
unresolved, so the production guard remains in place and the pair is not
training-ready.

## Camera header timing finding (2026-12-14)

Frame IDs alone did not establish camera synchronization in the combined PDM
capture. `pdm_all_criteria_camera_transforms_timing.json` records per-frame
camera matrices and flags 190 of 246 reconstructed camera timestamps as
different from the same-frame LiDAR timestamp by one 0.05-second tick. The
five side/rear cameras each had 36 mismatches; the front had 10. For the
side/rear cases where the next ego frame is the closest position match, the
camera header pose matches that next frame's rigid mount within 0.000033 m and
0.000040 degrees. This does not establish when the pixels were exposed.

In the local CARLA `PixelReader.h`, the capture frame is fixed on the game
thread but the stream header's timestamp and actor transform are constructed
later in the asynchronous render callback. A candidate CARLA branch change
snapshots the full header at enqueue; it requires a rebuilt-server moving
camera test before being trusted. The event sensor manifest and paired export
now explicitly report camera timestamp mismatches instead of treating matching
frame IDs as sufficient. Existing capture artifacts remain diagnostic and
must not be treated as aligned training inputs.

After rebuilding CARLA with the candidate header fix, a moving six-camera
probe recorded 73 samples per camera with zero timestamp difference from the
matching world snapshot, maximum rigid-mount position error 0.000019 m, and
maximum rotation error 0.000062 degrees. The real-event PDM capture was then
repeated with all sensors: all 246 camera timestamps match the corresponding
LiDAR timestamp within 1e-5 seconds, and all 246 reported poses are closest
to the same ego frame. The maximum measured rigid-mount position error was
0.000041 m. All 60 PDM requests and ego motion matched the previous
full-benchmark PDM replay. Reports and artifacts are in
`town02_auto_collision_in_route_restore_20261214/`:
`camera_header_fix_moving_probe.json`, `pdm_fixed_camera_header_pose_timing.json`,
`pdm_fixed_camera_header_pair_merged.json`, and
`pdm_fixed_camera_header_comparison.mp4`. The original VAD recording predates
the fix, and agreement of the reconstructed camera header and ego snapshot
does not independently prove pixel exposure timing. Full scenario restoration,
annotations and acceptance remain incomplete.

## Fresh source recording with camera headers (2026-12-14)

The opt-in `FEEDBACK_CAPTURE_SENSOR_HEADERS=1` observes physical sensor
callback metadata before the benchmark interface converts it to the agent's
usual input. It keeps a bounded per-interface buffer and does not change the
agent input. For the fresh Town02 VAD collision under
`town02_vad_fixed_camera_headers_20261214/`, the candidate is frame 34466,
one second before the frame 34486 static collision. All 82 frames needed for
the 10 Hz window and its preceding LiDAR half-sweep have matching frame and
timestamp headers for the six cameras, LiDAR, GNSS and IMU. The 492 camera
header poses match their same-frame actor snapshots; see
`source_sensor_header_audit_20hz.json`. The source-only six-camera footage is
`source_six_camera.mp4`; `source_10hz.json` contains 41 source samples.
Matching headers and snapshots do not independently establish exposure
timing, and the event export is explicitly not a complete replay journal or
training-ready pair.

A fresh full-benchmark recorded-control replay of this source used 177
commands with no control errors. Its collision event matched the source, and
12,274 same-ID/type/role actor observations matched pose and motion exactly;
sensor bytes differed from the first observed frame. At the candidate, the
front-camera mean absolute BGR difference was 0.663/255, which is not an
acceptance threshold. The partial scenario reconstruction was also released
under recorded ego controls: it reproduced the static collision and matched
all seven associated vehicles in six sampled scenes, as well as the sampled
partial T-junction state. Actor correspondence is based on unique nearby
same-type observations; hidden scenario and simulator state remain unverified.
The replay and partial reports are under
`town02_vad_fixed_headers_control_replay_20261214/` and
`town02_vad_fixed_camera_headers_20261214/`, respectively.

PDM was then released from this new boundary in the partial reconstruction.
`vad_pdm_comparison.mp4` is the H.264 side-by-side video and
`vad_pdm_pair_merged.json` references 41 six-camera, merged-LiDAR and
navigation samples. Both branches use the rebuilt camera-header code: source
headers matched for all 82 required 20 Hz frames, and the reconstructed
capture has no 10 Hz camera timestamp mismatches; all reconstructed camera
poses were closest to the same ego frame. Source and reconstructed ego and
33 associated actor observations matched across the common history. The PDM
continuation issued 60 controls and neither collision sensor reported a
collision. Three sampled merged clouds had 98.24–98.57% of source points
within 10 cm of a reconstructed neighbor. `vad_pdm_actor_annotations.json` and
`vad_pdm_vad_temporal.json` contain estimated annotations and diagnostic VAD
loader targets; they are not complete benchmark ground truth. The scenario and
Traffic Manager are only partially restored, image exposure timing is not
independently proven, and no training or safety acceptance is implied.

## Six-camera visual marker check (2026-12-14)

The rebuilt server was also tested with the VAD six-camera rig in a synthetic
scene. A moving, turning camera parent observes a vehicle marker commanded
to one of two positions each tick. With a bounded two-frame capture backlog,
31 callbacks per camera arrived after the following tick completed, as measured
at callback entry using the client monotonic clock. The front camera classified
all 48 scored images as showing their own frame's commanded marker state; a
one-frame-late association matched 24 of 47 comparable frames. All six camera
timestamps and sampled transforms matched their corresponding world frames.
See `camera_vad_turning_visual_marker_async_timing_20261214/report.json` and
`marker_observations.mp4`. Two additional waited-callback runs turned in
opposite directions and each scored 48 of 48 front images.

This checks front-camera pixels in one scripted setup, not every camera's
exposure or the benchmark recording itself. An aggressive initial turning run
became occluded by a wall and was inconclusive; an unbounded async attempt
stalled and was replaced by the bounded test. The tests do not establish full
scenario reconstruction, determinism, training suitability, or safety.

## Frame-by-frame dynamic actor audit (2026-12-14)

`compare_recorded_scene.py --common-history` compares the PDM probe's captured
actor observations with the bound full recorded-control replay at all 22
consecutive 20 Hz frames from 21 ticks before the boundary through the
handoff. In `pdm_common_history_scene_20hz_checked.json`, all four dynamic
actors (including ego) are associated at every frame, with no unmatched actors
and zero observed difference in position, orientation, linear or angular
velocity, or acceleration. Actor identity apart from ego is inferred by unique
same-type proximity, not proven, and enumeration is not atomic. This compares
the reconstructed history to the recorded-control replay; it does not inspect
unobserved hidden state or prove behavior after PDM takeover.

For subsequent recorded-control probes, `--observe-scene-every-frame` records
the scene on every released control frame. The comparator's
`--require-every-frame` mode checks that no released frame is missing and
reports the same motion and orientation metrics. These diagnostics do not
make an acceptance decision or validate the complete ScenarioRunner state.

A fresh Town02 recorded-control probe using that option completed after the
server had finished starting. Its
`partial_recorded_scene_every_frame_comparison.json` covers all 60 released
control frames: seven dynamic actor identities were associated over the
sequence, with no unmatched actors and zero observed error for all five
metrics. The restored collision criterion also reported a static collision at
the previously observed location. A first attempt timed out subscribing to the
world before server startup completed and produced no comparison. The fresh
probe still reconstructs only the constrained partial scenario; matching the
observed actors does not prove complete hidden state or generalize to other
events and policy-dependent behavior.

## Full-benchmark PDM comparison for the fresh event (2026-12-14)

A fresh full benchmark replay of the VAD source switched to PDM at frame 34466
and continued through frame 34526. Against the previously captured partial
PDM probe, all 60 PDM control requests and all 60 corresponding ego
observations matched exactly. Across the same 60 frames,
`pdm_full_benchmark_actor_comparison.json` reports 362 matched non-ego actor
observations, no unmatched actor frames, and zero observed position,
orientation, velocity, angular velocity and acceleration differences.
New actor associations require unique nearby type/role matches; identities
remain observational. The six sampled T-junction, criterion and blocked-test
comparisons had no reported differences. The recorded-control prefix had 115
matching ego commands, 115 matching background speed calls and 181 matching
observed Traffic Manager calls. See the `pdm_full_benchmark_*_comparison.json`
reports and `town02_vad_fixed_headers_full_benchmark_pdm_retry_20261214/`.

This compares partial and full PDM continuations for one actual event; it does
not prove causal traffic responses or general scenario completeness. For
context, `pdm_vs_vad_background_evolution.json` compares the full benchmark
PDM continuation with the original VAD continuation: several same-ID/type
background actors move differently, with observed maximum position differences
up to 7.88 m. Actor sets differ in 38 of 61 frames and same-ID type/role
mismatches occur in 12 frames, so IDs alone must not be used to assert identity
after the branches diverge. Different ego actions, scenario scheduling and
unobserved state can all contribute; this report cannot establish cause.
Neither comparison accepts a scenario for training or establishes safety.

## Dynamic-actor coverage and terminal state (2026-12-14)

The original event was captured with a 60 m three-dimensional actor radius,
whereas the diagnostic annotation exporter selects dynamic actors within a
100 m horizontal radius. `audit_partial_pair_actor_coverage.py` compares each
of the 41 original-branch samples with the full same-frame source trace. For
this event, all 185 traced dynamic-actor observations within 100 m were
present in the window, with matching types and zero observed position and
velocity differences; the farthest matched actor was 59.69 m away. This is a
property of this particular event, not a general guarantee that a 60 m window
contains all actors within 100 m. See `vad_source_dynamic_coverage_100m.json`.

`export_partial_pair_actor_annotations.py --source-coverage` now requires a
bound report with complete frame coverage, a radius of at least 100 m and no
missing or mismatched actors. It records the report digest and counts. Using
that gate produced `vad_pdm_actor_annotations_coverage_checked.json`: 185
original and 217 reconstructed dynamic-actor annotations, with no unmapped
types. `vad_pdm_vad_temporal_coverage_checked.json` derives boundary targets
from these annotations through the VAD loader; both ego future masks have six
valid steps. The gate checks source dynamic-actor coverage only, not the box
geometry, counts, static objects, target-branch completeness or the scenario.

The optional terminal comparison in `compare_partial_pdm_actor_motion.py`
also checks the state after the final PDM control. In
`pdm_full_benchmark_actor_terminal_comparison.json`, all seven non-ego actors
and ego matched the corresponding full benchmark PDM snapshot at +3 s; no
actors were unmatched. As elsewhere, actor associations are observational
and these diagnostics do not by themselves establish training suitability.

## Native VAD detection filtering at the boundary (2026-12-14)

The VAD loader's `get_ann_info` excludes boxes whose `num_points` is zero.
`export_partial_pair_temporal.py` now invokes this native method using the
estimated collector-style current-half-sweep counts, in addition to exporting
the unfiltered temporal actor targets. For the fresh Town02 event, all three
observed non-ego actors at the boundary have estimated current-half-sweep
counts of zero on both branches, so `get_ann_info` retains no detection boxes
at that frame. The diagnostic merged clouds do contain estimated points for
these actors; substituting those counts would change the loader's result and
has not been validated as matching the source collector. See
`vad_pdm_vad_temporal_with_detection_filter.json` and the annotations bound
therein. Counts and predicted boxes remain estimates, and this one frame does
not establish whole-window or training compatibility.

## Event-collection profile trial (2026-12-14)

The first live trial of `run_feedback_event_collection.sh` recorded a Town02
static collision and automatically exported one bound event source under
`town02_event_collection_profile_20261214/`. The source window had no dropped
frames, the trace closed without dropped records, and `source_10hz.json`
contains 41 verified six-camera and LiDAR samples. The event anchor was frame
35060 and the trigger was frame 35095. Writer backpressure waited 54.87 s
while the event was saved; this can affect wall-clock scenario behavior.

The trial used a 2.5 s trigger-relative history. Since the periodic preflight
candidate fell 1.75 s before the trigger, the selected window begins exactly
one second before the candidate and omits the earlier LiDAR half-sweeps used
by the merged-cloud and phase-selection tools. The profile now requests 3.5 s
of history, but that revised profile has not yet been tested in a live run;
buffer exhaustion or delayed callbacks can still require rejection.

The trial recorded 102 `set_transform` calls before the candidate. Their
recorded caller and actor ID are consistent with spectator movement, but that
trace did not include actor type, so the new reconstruction guard rejects it
as unclassified rather than assuming it is safe. Future mutation observations
include actor type. The guard skips only complete observed spectator transform
calls and rejects other observed mutations or calls crossing the boundary;
it does not establish that skipped spectator movement has no rendering or
streaming effect, or that unobserved mutations are absent. The source prefix
audit is `source_prefix_audit.json`. The event remains diagnostic, and its
export is not a simulator checkpoint or accepted PDM pair.

A second live trial on 2026-12-15 used the revised 3.5 s profile. Its
`town02_event_collection_profile_v2_20261215/event_sources/manifest.json`
reports one verified event, candidate frame 36935 and trigger frame 36971.
All 83 required frames from candidate -22 through +60 were retained, and the
initial source-input check found no missing or misaligned sensor inputs. The 102 observed
pre-boundary mutation calls were typed spectator transforms. The 82 frames
needed for the paired LiDAR window had aligned camera, LiDAR, GNSS and IMU
headers, and all 41 source two-sweep LiDAR merges succeeded. The original VAD
footage is `source_six_camera.mp4`. The recorder dropped no frames but waited
65.34 s on writer backpressure during a 67.86 s window save. This is one
diagnostic source event; neither eligibility nor successful source export
proves complete mutation capture, a valid reconstruction or training data.
The recorded-control replay launcher then submitted all 161 controls through
candidate +3 s with matching seeds, simulator settings and dense route. Its
audit reports 11,125 same-ID/type/role actor observations with no observed pose
or motion differences, and no actor-set or read failures. Image and LiDAR
bytes differed from the first observed frame; the actor identity and byte
comparisons are not full sensor or scenario acceptance. The audit is
`town02_event_profile_v2_control_replay_20261215/control_replay_audit.json`.
The subsequent reconstruction attempt rejected this event: the collection
profile had not enabled the original scenario-tree inventory, so the collision
criterion state at the candidate is unavailable. The earlier manifest's
input-eligibility result predates this check; `diagnostic_input_readiness_v3.json`
supersedes it and marks the source ineligible. The collection profile now
enables scenario-tree and node-state observation, and source readiness checks
for a frame-aligned inventory and a supported fresh collision criterion for
both collision and lane-infraction events. These revised settings had not yet been validated in a
fresh live run. A diagnostic override can inspect some incomplete sources but
does not provide missing state or authorize training.

A third source trial enabled scenario-tree and node-state observation. The
event under `town02_event_collection_profile_v3_20261215/` has candidate
frame 129 and collision frame 163. Its automatic input check accepted the
diagnostic prerequisites: the -22 through +60 frame range, selected sensor
headers, 163 same-frame dynamic-actor observations within 100 m, typed
spectator mutations and a frame-aligned fresh collision criterion. The 82
checked sensor-header frames were aligned and all 41 source LiDAR merges
completed; `source_six_camera.mp4` is original VAD footage. Window persistence
waited 74.94 s for the writer and no frames were dropped. These checks do not
validate unobserved scenario state or establish a restorable checkpoint.
Its subsequent full-benchmark recorded-control replay matched all 161
submitted controls, the dense route, and the compared simulator settings.
Across 11,124 same-ID/type/role actor observations there were no observed
pose or motion differences or actor-set discrepancies. At the candidate, the
observed scenario fields matched; 32 nodes had incomplete observations,
including 14 with partially observed fields. Seven candidate camera comparisons
were saved; the six VAD camera mean BGR differences ranged from 0.284 to 0.567
on a 0–255 scale. See
`town02_event_profile_v3_control_replay_20261215/control_replay_audit.json`
and `candidate_camera_comparison/`. This is a fresh full benchmark rerun, not
restoration of hidden simulator or scenario state.

A partial reconstruction of this event using recorded ego controls continued
for 60 frames after the candidate. Six compared actor identities matched in
pose and motion, with no unmatched actors, and the sampled T-junction and
triggerer fields matched. The restored collision criterion also reported a
static collision at the same location. These observations cover the selected
actors and fields only; they do not establish complete scenario restoration.
See `partial_recorded_scene_comparison.json`,
`partial_recorded_t_junction_comparison.json` and
`partial_recorded_triggerer_comparison.json` in the v3 source directory.
The partial camera comparison showed larger visual differences than the full
benchmark replay, including a streetlamp with a different apparent state.
Small weather or lighting differences need not invalidate an otherwise similar
scene, but differences that alter observations or scenario behavior still need
to be understood and assessed.

The first partial probes constructed `RouteLightsBehavior` with its default
50 m base radius, although the source inventory recorded 100 m. The probe now
uses the source-observed radius and rate, checks the observed night-mode state
at the candidate, and rejects sources without supported light behavior state.
This mismatch alone does not establish the cause of the streetlamp difference.
In a new partial PDM continuation, the source and reconstructed candidate
both had `previous_night_mode=true`, `radius=100` and `radius_increase=15`;
the probe recorded 60 PDM decisions. The previously dark streetlamp appeared
lit in the new candidate image, although these separate runs do not isolate
the cause. Six candidate-camera mean absolute channel differences were
2.41–3.47 on a 0–255 scale. The diagnostic video
`vad_pdm_fixed_lights_comparison.mp4` shows the original VAD and partial PDM
continuations; `vad_pdm_fixed_lights_pair.json` contains 41 samples from one
second before to three seconds after the candidate, and
`vad_pdm_fixed_lights_merged_lidar/` contains their merged LiDAR. Camera
timestamps matched the LiDAR timestamps in this export. The history in the
reconstruction uses recorded source controls; PDM takes over at the candidate.
This remains a diagnostic pair, not a fully restored or training-ready event.

A first v3 full-benchmark PDM comparison used an unreanchored benchmark planner
against the reanchored partial planner. Although the observed ego state at
takeover matched, their selected route indices were 550 and 506, respectively,
and the first steering commands differed (-0.487 versus 0.289). The differing
planner initialization makes that run unsuitable as a like-for-like test of
scenario reconstruction. `compare_partial_pdm_release.py` now reports the
observed handoff inputs and planner initialization to expose this confounder;
it does not assert that all policy state has been compared.

A second full-benchmark run used the same reanchored planner initialization as
the partial probe. All compared handoff input fields matched, as did the 60
PDM controls. At the 60 paired observation frames, the ego and 321 associated
non-ego actor observations had zero measured pose, velocity, angular velocity
and acceleration difference; no frames had unmatched actors. Six sampled
T-junction and triggerer observations had no compared-field differences. The
lane criterion had four differences in its last-ego-waypoint at the candidate
(approximately 9 mm in XY and 0.04 degrees heading); its next five sampled
states matched. These are sampled fields and non-atomic observations, not a
complete scenario-state comparison. During the recorded-control prefix, all
100 submitted controls, 100 observed background-speed calls and 151 observed
Traffic Manager calls matched. The first CARLA startup request timed out and
the built-in retry connected successfully before the route was loaded.

Reports are `v3_full_pdm_reanchored_compare_*.json` and
`v3_full_pdm_reanchored_prefix.json` in the v3 source directory; the full run
is `town02_event_profile_v3_full_benchmark_pdm_reanchored_20261215/`. The
route-completion and in-route comparisons can use an explicit initialization
trace distinct from the benchmark comparison trace. They verify the recorded
initialization-trace digest, shared original source, mapped candidate ego, and
the observed initial criterion fields before comparing the two series. For
this event all six sampled route-completion and all six sampled in-route
observations matched; see `v3_full_pdm_reanchored_route_completion_criterion.json`
and `v3_full_pdm_reanchored_in_route_criterion.json`. This bridge checks only
observed fields, not complete criterion state. This is evidence for the
observed behavior of one event, not validation of all
ScenarioRunner state, actor identities, data annotations or training readiness.

For this v3 pair, `vad_pdm_fixed_lights_pair_merged.json` links all 41 paired
merged-LiDAR samples. The source coverage audit found all 163 traced dynamic
actor observations within 100 m, with matching observed pose and velocity.
The diagnostic annotation export produced 163 original and 197 reconstructed
dynamic actor observations, without unmapped dynamic types. At the candidate,
the actual VAD loader retained all three estimated boxes on each branch after
its point-count filter, and both ego future masks contain six valid entries.
These are estimated annotations, not validated dataset ground truth.

Across the 11 paired pre-handoff samples, the common-history audit matched 33
associated actor observations and measured no ego or actor motion differences;
their estimated half-sweep and merged-cloud point counts matched. At three
history frames, 98.36–98.62% of sampled merged-cloud points had a neighbor
within 10 cm; this is descriptive and does not prove complete geometric
equivalence. The reconstructed camera sensor poses were closest to the
same-frame predicted poses for all 246 observations, with maximum position
error below 0.04 mm. This sensor metadata comparison does not independently
prove render-time pixel pose.

Pre-handoff navigation also exposed non-identical noisy GNSS samples, with a
maximum horizontal difference of 2.38 m over 11 samples despite matched
physical motion. `vad_pdm_fixed_lights_gnss_noise.json` compares each branch's
residuals with the configured sensor noise; it does not prove the random
streams are aligned. Other data fields, hidden state and policy acceptance
remain to be established before training use.

A controlled fixed-position GNSS experiment on the same local CARLA build
spawned two identical seed-0 sensors 30 ticks apart. None of their 50
simultaneous readings matched, while all 50 matched when aligned by sensor
age (`gnss_same_seed_stagger_verified.json`). CARLA's GNSS implementation
draws from a sensor-local seeded random engine on each sensor tick. For the
v3 event, `vad_pdm_fixed_lights_gnss_lag_verified.json` compares estimated
residual sequences and finds the closest alignment between original frame f
and reconstructed frame f-3: horizontal RMS difference 0.000022 configured
standard deviations across 82 observations, versus 1.33 at equal frames.
This strongly indicates a three-sample noise-stream offset in this event;
sensor poses and noise magnitudes used by the residual calculation still carry
the assumptions recorded in the report. The controlled PDM interface receives
IMU and world state rather than these recorded GNSS measurements. A production
solution should record sensor spawn/tick history and reproduce or explicitly
restore sensor RNG progression; aligning one measured lag is not a general
sensor-state restoration method.

The opt-in event collection profile now observes navigation sensor
registration, runtime actor attributes and delivered GNSS/IMU callbacks in
the determinism trace. This feature can be disabled with
`FEEDBACK_SENSOR_LIFECYCLE_TRACE=0`; it requires determinism tracing. A fresh
Town02 collection under `town02_event_collection_sensor_lifecycle_retry_20261215/`
exported one diagnostic event at candidate frame 129 and trigger frame 165.
`navigation_lifecycle_audit.json` reports 111 contiguous delivered callbacks
for each sensor, from frame 19 through frame 129; both registrations were
observed at frame 18. Runtime actor attributes report `sensor_tick=0.0` for
both sensors, even though the agent sensor specification contains tick
values. The bundle passed existing diagnostic input checks and remains
non-replayable and not training-ready. The first collection attempt used an
incompatible trigger profile and exited before launching the simulation.

These records do not prove which internal sensor ticks consumed random draws,
and the registration snapshot is not an atomic sensor-spawn event. Recreating
GNSS and IMU streams still requires a validated relationship between sensor
spawn, server-side ticks and delivered callbacks, plus a replay implementation.

For the newly recorded event, an opt-in
`probe_benchmark_bootstrap_sequence.py --match-source-navigation-age` starts
the controlled GNSS and IMU actors at the mapped recorded registration frame.
It requires observed contiguous source callbacks, supported seeds and runtime
tick settings, and rejects an unavailable setup interval or a reconstructed
callback history that differs through the candidate. A recorded-control
experiment retained 82 navigation frames (-21 through +60 relative to the
candidate); all GPS and IMU values matched the original exactly. See
`partial_matched_navigation_probe.json` and
`matched_navigation_values_verified.json` in the lifecycle collection
directory. This supports the startup-alignment hypothesis for this event,
but it does not serialize the sensors' internal RNG state or establish that
all events support this reconstruction.

A separate aligned-start PDM continuation for the same event issued 60 PDM
control requests. All 22 retained 20 Hz GPS and IMU measurements through the
candidate matched the original exactly; values diverged starting on the next
frame after the PDM action. The side-by-side video is
`vad_pdm_matched_navigation_comparison.mp4`, and the detailed navigation
comparison is `pdm_matched_navigation_values_verified.json`. The partial
probe's collision sensor and reconstructed collision criterion reported no
collision, but their observations and scenario coverage do not establish
that the PDM continuation is safe or fully reconstructed. This experiment
alone does not validate the full benchmark PDM continuation.

A later full-benchmark PDM replay of this same sensor-aligned event is under
`town02_event_sensor_aligned_full_pdm_retry_20261215/`. The matching
reanchored planner initialization and observed handoff inputs produced 60
identical PDM controls and identical measured ego motion. Across those 60
frames, 323 associated non-ego actor observations matched in the compared
pose and motion fields, with no unmatched frames. Six sampled T-junction,
triggerer, lane, route-completion and in-route states had no compared-field
differences. The 100 recorded prefix controls, 100 observed background-speed
calls and 151 observed Traffic Manager calls matched. The first launcher
attempt incorrectly resolved the PDM Python symlink outside its virtual
environment and failed before rollout; the runner now preserves that path.

`scripts/run_event_pdm_benchmark.py` validates the source bundle, route,
recorded-control replay link, partial PDM probe and reanchored planner before
launching this diagnostic and running the comparison scripts. Its
`comparison_manifest.json` records whether each comparison completed; it does
not establish training readiness. New runs also include an
`observed_assessment` that checks the 60-frame control and actor horizon,
observed handoff inputs, prefix calls and six sampled scenario observations.
Its conservative default limits are 0.05 m position, 0.5 degrees orientation,
0.05 m/s velocity, 0.5 degrees/s angular velocity and 1 m/s² acceleration;
controls and compared scenario fields must match as reported. Weather and
pixel equality are not checked. An incomplete report or mismatch makes the
runner return a failure status, while passing remains diagnostic only. The
standalone `scripts/assess_pdm_comparison.py` applied these checks to the
completed event in `observed_assessment_v3.json`. These results
cover one event and observed fields, not complete simulator and scenario state.

`scripts/run_event_partial_reconstruction.py` now orchestrates this supported
partial path from a verified event source and recorded-control replay on a
caller-supplied dedicated server. It validates source/replay provenance,
observed replay motion and coverage, candidate scenario fields, dense route,
the single supported failed-spawn batch and navigation callback history. It
then runs the partial reconstruction, checks common-history GNSS/IMU values,
and exports the pair, a side-by-side video and merged LiDAR. It rejects
unsupported traces instead of treating them as general checkpoints. A live
PDM trial is in the lifecycle source directory under
`automated_partial_pdm_20261215/`: all six stages completed, and the 22
pre-boundary navigation samples matched. Its 60 controls and 323 associated
actor observations matched the existing full-benchmark PDM replay; the
separate `full_benchmark_observed_assessment.json` passes the diagnostic
comparison. This trial was launched before the stricter actor preflight and
navigation mismatch exit check were added; those later checks were separately
verified with the same inputs and tests. A second live run under
`automated_partial_pdm_v2_20261215/` exercised the stricter checks and all
eleven stages, including source coverage, common history, PDM geometry,
estimated actor annotations and VAD temporal output. It also passed the
separate full-benchmark observed assessment, with 60 matching controls and
323 matching associated actor observations. The outputs remain diagnostic
and are not training-ready.

The partial runner also accepts `--benchmark-pdm-trace` for an existing closed
full-benchmark PDM replay of the same event. It validates that trace's source,
candidate and route, then runs the eight comparison scripts and stores the
observed assessment in `run_manifest.json`; a mismatch or incomplete
comparison makes the workflow fail. It does not launch a new benchmark replay.
The live run `automated_partial_full_assessment_20261215/` completed all
eleven reconstruction/export stages and passed the integrated observed
assessment against the previously captured full-benchmark trace: 60 controls
and 323 associated non-ego actor observations matched. This result is still
diagnostic and is not full simulator-state or dataset acceptance.

A lane-only trigger profile, `trigger_config_lane_once.json`, was used to
collect a fresh Town02 lane event in `town02_lane_event_lifecycle_20261215/`.
It selected candidate frame 129, 1.25 seconds before the lane event at frame
154. The source passed diagnostic input checks, including a fresh collision
criterion and contiguous GNSS/IMU callback history. Its recorded-control
benchmark replay, `town02_lane_event_control_replay_20261215/`, matched the
control stream, dense route, observed candidate scenario fields and all 11,123
same-ID/type/role actor observations in the sampled pose and motion fields.
These observations support a further reconstruction attempt, not a claim that
the whole scenario is restorable or that this generalizes beyond this route.
The partial PDM workflow completed all eleven diagnostic stages for this lane
event under `town02_lane_event_lifecycle_20261215/partial_pdm/`, including a
41-sample pair, merged LiDAR and `comparison.mp4`. The 22 retained GNSS and
IMU samples through the candidate matched, as did the observed common-history
ego and 33 associated actor observations. Source coverage included 162
dynamic actor observations; the VAD loader retained all three estimated boxes
on each side at the anchor. These are diagnostic estimates, not validated
ground truth or proof of complete scenario restoration.
The subsequent full-benchmark PDM run under
`town02_lane_event_full_pdm_20261215/` passed the observed assessment: all 60
PDM controls and 321 associated non-ego actor observations matched in the
compared fields, with no unmatched frames; the sampled scenario and criterion
comparisons reported no differences. This is a second trigger type on the
same route and scenario, not evidence that other scenario types are supported.

For this sensor-aligned PDM pair, all 41 paired LiDAR merges are linked in
`vad_pdm_matched_navigation_pair_merged.json`. The source coverage check found
163 dynamic-actor observations with no missing or mismatched actors within
100 m. Estimated annotations contain 163 original and 198 reconstructed
dynamic actor observations; at the boundary the VAD loader retained all
three estimated boxes in each branch and produced six valid ego future-mask
entries. These are diagnostic estimates rather than accepted ground truth.
The sampled PDM geometry report covers 31 states over the three-second
continuation: maximum route distance was 0.704 m and no sampled dynamic-box
overlaps were detected. It is not a continuous collision or safety check.

# Town02 pedestrian-crossing collection probe (2026-12-15)

A VAD collection run on benchmark route 24224 (`DynamicObjectCrossing`) completed
without the configured collision or outside-route-lanes trigger. Consequently it
exported no event source and cannot validate a reconstructed event. The retained
trace is under `outputs/feedback_closed_loop/town02_crossing_event_lifecycle_20261215`.
It records a scenario-owned advertisement and walker being spawned, physics
being disabled during initialization, and walker transform, angular-velocity and
physics mutations at frames 93–94. These observed mutations are unsupported by
the current partial T-junction bootstrap and must not be silently skipped.

That run started before the expanded actor observer was installed and did not
observe `set_location`, destruction, or walker controls; their absence from that
trace is not evidence that they did not occur. Future event-collection runs
record those selected Python calls and identify the enabled observers in their
run settings. The partial bootstrap rejects observed walker controls before the
boundary; these observations are not yet a walker replay implementation and
do not establish complete capture of simulator or scenario state.

For subsequent scenario inventories, partial observers record the walker
`KeepVelocity` node's target, control, elapsed-time origin, distance progress
and previous location, plus `MovePedestrianWithEgo`'s actor references and
teleport timer. These values are observations only: restoring the nodes,
their actor references, behavior-tree state and shared scenario state remains
unimplemented. The first instrumented rerun was launched before these node
observers were added, so its inventories do not include them.

The instrumented rerun (`town02_crossing_walker_trace_20261215`) has now
observed `KeepVelocity.initialise` submit a walker control at frame 36471:
speed 2 m/s, direction approximately (0, 1, 0), and jump false. This is
evidence of the control call, not evidence that the walker's physical motion
or behavior-tree state can be restored. At this observation the run was still
in progress and had not exported an event bundle. It subsequently completed
successfully with zero configured event captures and exported no event bundle.
Applying the partial-bootstrap mutation audit directly to the real trace at
frame 36480 rejects it with `unhandled walker control before boundary`. This
checks the guard on the observed crossing; it is not a reconstruction test.
World observations show the pedestrian accelerating after that request: its
Y coordinate moved from 101.127 m at frame 36471 to 103.498 m at frame 36501,
and its Y velocity reached 2 m/s. Thus a restored initial position alone would
not reproduce the observed continuation. These sampled observations do not
establish that a reconstruction matches it.
At frame 36472, the background behavior also destroyed vehicle 303. Its
source implementation first removes the vehicle from background inventories
and disables autopilot; replaying only the observed `destroy` call would omit
those state changes. This run did not enable the separate background RPC
observer, so it does not establish whether the autopilot call succeeded.
`FEEDBACK_BACKGROUND_RPC_TRACE=1` is available for a follow-up collection;
it source-checks and wraps that behavior and records the two RPC outcomes.
At frame 36562 the walker received a zero-speed control and the scenario's
provider removed both the walker and its advertisement blocker. At frame 36561
the last observed walker Y position was 109.498 m; by frame 36571 it was no
longer in the actor observations. A reconstruction crossing this point must
also update provider and behavior-tree state rather than leaving those actors
alive or replaying only the pedestrian's initial control.

An earlier separate CARLA moving-walker probe provides a useful baseline:
`checkpoint-results/20261124-live-vehicles/checkpoint-walker-native-moving-20261124.json`
in the `carla-casko` checkout has 40 paired samples with maximum root-position
error 0.0000306 m and matching sampled velocity, using a fresh episode, public
transform and an experimental native velocity probe. Its own exact comparison
fails and it excludes animation, contacts and character movement internals.
It does not validate this crossing or the benchmark scenario; it suggests a
controlled moving-walker continuation is worth testing with the crossing's
actual control and observations.

A subsequent isolated Town02 test used the crossing's walker blueprint, pose
at frame 36471 and first recorded control. The next 40 sampled positions and
velocities matched the source values exactly (maximum error zero for both),
as recorded in `town02_crossing_walker_trace_20261215/walker_probe.json`.
This compares root motion for the first two seconds from the stationary
crossing start. It does not restore a moving checkpoint, surrounding actors,
scenario behavior, animation, or contacts, and it is not event-pair validation.
The moving-anchor variant reenacted the first 20 frames, captured native
walker velocity state, replaced the moving walker and compared the following
40 frames with the source. Maximum position error was 0.0000188 m and sampled
velocity error was zero (`walker_moving_probe.json` in the same output
directory). The native state was captured from the reenactment, not from the
original benchmark run, and the same scenario and hidden-state limitations
apply.
The handoff-measurement rerun (`walker_handoff_probe.json`) additionally
observed zero position and velocity error at source frame 36491 before
replacement, followed by 40 consecutive comparison frames with the same
maximum errors. This verifies the root-state handoff only for this isolated
reenactment and does not establish restored scenario behavior.
The completed crossing run retained only its latest scenario inventory at
frame 36744, where `AdversaryCrossing` had already succeeded; the run also
predated the ScenarioRunner clock observer. It cannot supply the running-node
state and clock for the new selector. A fresh capture must retain an inventory
while the walker behavior is running.

A later VAD run captured a real pedestrian collision at frame 34920, with a
running walker-node boundary at frame 34896. An isolated reconstruction using
that inventory and a native velocity state captured from reenactment matched
sampled walker position and velocity at the boundary and throughout the next
23 frames; the restored node returned RUNNING on all 23. See
`town02_crossing_node_inventory_20261215/collision_walker_node_probe.json`.
The probe ends before impact and manually supplies provider location and clock;
it does not reproduce the ego, collision, full behavior tree or traffic.

A fresh full-benchmark recorded-control diagnostic replay subsequently produced
the same pedestrian collision at source-relative frame 34920 (target frame
36876). Its audit found 221 shared frames, complete control replay, matching
dense route and settings, and zero sampled pose/velocity/acceleration error for
16079 same-ID actor observations. Camera and LiDAR hashes differed from the
first frame, and the scenario inventory comparison left many node fields
unobserved or partial. The explicitly unsupported-source diagnostic remains
unaccepted and not training-ready. This replay runs the original benchmark
prefix; it does not demonstrate restoring the selected boundary independently
or taking over with PDM.

An initial exploratory PDM takeover reached that boundary but stopped at the
context guard, which only recognized the earlier T-junction. The benchmark
launcher nevertheless exited with status zero after the agent error. The
exploratory runner now checks for the takeover marker and every requested
control frame before reporting completion. A crossing-specific diagnostic
classification recognizes only the pinned benchmark and Garage crossing
sources and pinned Garage autopilot, a single initialized crossing with no
pending scenario, and live walker and static-prop scenario actors. The pinned
Garage crossing does not register a special active-scenario entry; its
autopilot forecasts pedestrians from world actors. This classification does
not verify that PDM observed the walker, authorize training data, or restore
the benchmark from an independent checkpoint.

The retry in `town02_crossing_collision_full_pdm_retry_20261215` replayed the
full benchmark prefix and produced all 61 requested PDM control frames from
34896 through 34956. At the handoff the sampled source and replay snapshots
had identical actor-ID sets (75 actors) and zero position and velocity error
for the same-ID actors. PDM reported a walker hazard and applied full brake
for 27 frames; the benchmark collision criterion reported zero collisions in
this run. This does not prove which walker caused the reported hazard or that
PDM is generally safe. After the policies diverged, the walker first exceeded
10 cm position difference at source-relative frame 34921, just after the source
collision, and background actors also diverged. Those differences have not
been causally attributed. `background_evolution.json` contains the sampled
comparison and limitations.

`original_vad_vs_pdm.mp4` is H.264 footage captured in the two simulations,
aligned by source frame: one second before the diagnostic boundary followed
by approximately three seconds. The right side is a recorded-control prefix
followed by PDM, not an independent checkpoint restore. The pair is not
training-ready and has not passed scenario, sensor or annotation validation.

For this crossing, `source_event_10hz.json` in the source run now contains 41
verified source samples from one second before through three seconds after the
boundary. `source_merged_lidar/` contains their ego-motion-compensated
adjacent-sweep clouds. These are source-only diagnostic artifacts, not a
validated open-loop dataset or a PDM pair. The exploratory PDM runner offers
`--capture-observations` to retain the corresponding six camera streams,
LiDAR, navigation and physical observations; its capture still requires a
separate integrity audit and does not imply reconstruction acceptance.

The completed run `town02_crossing_pdm_multisensor_20261215/` has a diagnostic
41-sample original/PDM pair (`pair_10hz.json`). The capture audit verified
574 camera images (six driving views plus overhead) and 82 LiDAR sweeps against
the trace. The pair exporter checked 492 driving-view images and 82 sweeps,
and `merged_lidar/report.json` records 41 adjacent-sweep clouds per side.
`merged_actor_annotations.json` contains approximate actor boxes and point
counts for all 41 samples, subject to the limitations recorded in that file.
`lidar_calibration.json` contains modeled LiDAR transforms for the same
samples; these transforms are not independently validated capture-time poses.
The 22-frame common history and boundary comparison found no sampled
same-ID actor motion, traffic-light or weather differences; per-camera maximum
mean absolute BGR differences ranged from 0.0011 to 0.0587 on the 0–255 scale.
See `camera_history_comparison.json` for details and scope. This is still a
route-prefix replay, not an independently restored checkpoint, and does not
establish renderer pose, complete dataset annotations or training acceptance.

The recorded crossing inventory places `AdversaryCrossing` at child 4 of an
inner `CrossingActor` sequence, after four successful setup steps. The
experimental `crossing_sequence_restore.py` can resume that exact topology at
a separately restored running walker without ticking those setup steps again.
It checks the observed statuses and pinned py_trees sequence implementation
before changing state. This transfers only a sequence cursor and child statuses:
it does not recreate setup effects or restore parent composites, provider,
background manager, actor physics, criteria or the complete scenario. It has
not yet been exercised in a restored live benchmark tree.
An offline test now builds the actual benchmark `DynamicObjectCrossing`
behavior with mocked actors/provider and resumes its real `KeepVelocity` node
inside that sequence. It confirms that a running walker node does not apply
its control during `update`; a live restore must apply the saved walker
control separately, in addition to restoring native motion. The two skipped
background setup nodes communicate through blackboard requests which
`background_activity.py` consumes and clears; restoring only the tree statuses
does not recreate their effects or establish whether a request was pending.

A live isolated CARLA probe now constructs the actual inner crossing sequence,
restores its running walker node and resumes its cursor from the recorded
frame-34896 inventory. It matched sampled walker position and velocity at the
boundary and for all 23 pre-impact frames, with the node RUNNING throughout;
see `collision_walker_real_sequence_probe.json` in the source run. The native
walker velocity came from a reenactment and the walker control was explicitly
applied. Provider location and game time were supplied manually; ego, blocker,
parent tree, background-manager effects and collision were not reconstructed.

The recorded parent sequence has a completed `ScenarioTrigger`, a running
crossing sequence and an inactive end sequence. An experimental parent cursor
restore checks that exact topology and status pattern. An offline nested-tree
test confirms that ticking resumes the walker without re-running the trigger
or inner setup. The helper does not restore trigger effects, blackboard values
or parent parallel nodes and has not been tested with the full benchmark tree.

New crossing inventories also observe the two background-manager blackboard
requests (`BA_LeaveSpaceInFront` and `BA_LeaveCrossingSpace`) without consuming
them. A pending waypoint is saved by map coordinates and identity. These reads
are not atomic with the worker, and an empty request does not reveal what
effects were already applied. The existing collision inventory predates this
observation, so its request state remains unknown; this change cannot fill it
in retroactively or authorize its reconstruction.
`crossing_blackboard_restore.py` can experimentally restore the two observed
values to an otherwise clear target blackboard, resolving any pending waypoint
against the map first. It does not recreate already consumed requests or their
effects, synchronize the worker, or restore any other blackboard entries.
In `town02_crossing_blackboard_20261215`, the first running-walker inventory
(frame 36984) observed both request slots empty. The trace also records
background-actor destruction before that observation; it does not establish
which request caused the destruction. No trigger had been captured when the
pedestrian scenario completed, so this is not a selected event boundary.
The route subsequently finished with no configured feedback trigger and no
event bundle. A new component selector checks that the walker, both sequence
levels, background observation and request values come from the same inventory
and match the supported topology. It selects this frame-36984 observation and
rejects inventories missing the request fields; it does not authorize or run
restoration and does not replace an event anchor.
The selected background manager is required to share the crossing's route
parallel parent. In this observation its six recorded background actor IDs
are present in the same-frame world trace and its active-junction list is
empty. This does not verify actor reconstruction, Traffic Manager internals or
the unobserved background fields.

`crossing_candidate_restore.py` coordinates the partial background, request,
walker and inner/outer sequence restores for a disposable paused world. It
requires the mapped walker control to be present first and reports failures as
requiring the target world to be discarded. An offline test ticks the actual
crossing behavior through this coordinator with background and request restore
mocked. The coordinator has not yet been run against the full live scenario;
native physics, parent parallel nodes, criteria, TM and worker ownership remain
caller responsibilities and the result is never marked training-ready.
It also requires a same-frame world observation containing the selected walker
and all referenced background actors with compatible types; this validates
presence only, not their motion or restored physical state.

The dedicated `probe_crossing_candidate_components.py` has now constructed
real CARLA actors and real ScenarioRunner background/crossing objects for the
frame-36984 inventory. The coordinator restored its selected fields, requests,
walker and sequence cursors. The background lifecycle is explicitly resumed
as RUNNING so ticking does not repeat its actor-spawning `initialise` method;
this lifecycle behavior is also tested with the real class. In a three-frame
diagnostic continuation both background and walker nodes stayed RUNNING, but
the walker position error grew from 0.093 m to 0.255 m and velocity error was
1.85 to 1.55 m/s. Actors were manually spawned and native motion was not
restored, so this is not a reconstruction fidelity result. See
`crossing_components_probe_follow.json` in the collection directory.

A follow-up probe reenacted the walker from its recorded first control and
transferred the reenacted native velocity into the combined setup. Direct RPC
recapture matched the transferred native payload. At the boundary the client
reported 0.0074 m position error and 1.77 m/s velocity error; this velocity
read follows a native RPC without a world tick and may reflect a stale streamed
snapshot. Across the next 20 ticks sampled velocity error was zero and maximum
position error was 0.0115 m; walker and background nodes remained RUNNING.
See `crossing_components_probe_native_v3.json`. The native state came from a
separate reenactment, the other actors were manually spawned without their
native motion or TM state, and their continuation was not compared; this does
not establish whole-scene or checkpoint fidelity.

For future collection experiments, setting `FEEDBACK_DIAGNOSTIC_VEHICLE_BUILD_ID`
to the 64-character selected-file build fingerprint enables bounded portable
vehicle-physics capture at rolling preflight sample frames. The selected event
preflight artifact retains those vehicle payloads and their hashes. This is
opt-in: saving overwrites server-side vehicle checkpoint slots, so the recorder
requires exclusive use of those slots. The data covers vehicles only; it is not
atomic across actors, does not capture walkers, TM or ScenarioRunner, and does
not authorize an anchor or training sample. The build identifier is supplied
by the caller and its selected-file fingerprint must be retained separately.
Setting `FEEDBACK_DIAGNOSTIC_ORIGIN_RPC` to the compiled read-only origin
helper additionally records the observed source world origin before and after
each vehicle sample. The experimental portable restore helper requires a
recorded zero source origin, a verified zero target origin, matching build ID,
fixed time step, compatible mapped actor types and all payload hashes before
attempting import. A failed partial import requires discarding the target
world. Samples captured without the origin helper cannot use that restore path.
The helper is connected to the evaluator-selected CARLA endpoint, which may
differ from the requested `PORT`; new samples record that endpoint. An initial
hybrid-disabled attempt used the requested port after the evaluator selected a
different one and was stopped; its origin evidence must not be used.
In a dedicated test, capture exported seven manually spawned vehicles (8192
bytes total), and each vehicle accepted immediate reimport and restoration on
the same actor at a verified zero world origin. See
`town02_crossing_blackboard_20261215/vehicle_checkpoint_capture_probe.json`.
This verifies API acceptance only; it does not demonstrate a fresh-process or
moving-traffic replay. With `FEEDBACK_SAVE_RUNNING_WALKER_INVENTORY=1`, the
first running-walker sample and vehicle payloads are also retained together
for diagnostic inspection even if the run has no event.
The first benchmark capture attempt stopped sampling after CARLA rejected a
physics save for background vehicle 300; the route completed without an event.
The opt-in sampler now retains successful payloads and explicit actor failures
and continues sampling. Partial samples are marked incomplete and rejected by
the restore helper. A subsequent run adds source-origin observations; neither
the failed attempt nor a partial sample establishes vehicle reconstruction.
In `town02_crossing_vehicle_capture_origin_20261215`, the first running-walker
sample captured six of seven vehicles with a zero-origin observation; the
rejected active, non-dormant Mustang first appears in the world trace at that
same frame. This is consistent with, but does not prove, a transient spawn
initialization issue. The last sample also rejected that same actor after more
than 200 frames and rejected a second vehicle, so retries alone are not a
complete solution. Future opt-in collection retries incomplete samples for
up to three subsequent frames (configurable via
`FEEDBACK_DIAGNOSTIC_VEHICLE_RETRY_FRAMES`), retaining their actual frame
numbers and continuing to reject incomplete samples for restore.
When a trigger arrives with diagnostic vehicle sampling enabled, selection
prefers the latest complete vehicle sample meeting the configured lookback;
if none exists it retains the latest eligible diagnostic sample and labels
that choice. Neither selection grants checkpoint or training acceptance.
The CARLA branch now has opt-in native save-precondition logging, enabled in a
feedback run with `FEEDBACK_DEBUG_VEHICLE_CHECKPOINT=1`; it does not relax the
save checks. The instrumented server has a new selected-file fingerprint.
Those logs showed rejected background vehicles with root physics disabled and
no PhysX vehicle drive. The benchmark enables Traffic Manager hybrid physics,
and the rejected vehicles in the earlier run were approximately 70–77 m from
the ego, around or beyond the default 70 m radius. A separate opt-in experiment
can set `FEEDBACK_DIAGNOSTIC_DISABLE_HYBRID_PHYSICS=1` before the scenario
manager starts; this changes benchmark traffic behavior, is recorded in trace
settings, and is not an accepted reconstruction. Diagnostic hybrid-disabled
source replay is explicitly rejected until matching replay support exists.
The instrumented default-hybrid route finished without a feedback event; its
rolling recorder retained 44 samples with no overall sampling error. Native
warnings at the crossing reported `physics=0`, `drive=0`, and `vehicle=0`
for the rejected Mustang across the retry frames. The hybrid-disabled run is
separate and must not be interpreted as the default benchmark configuration.
In `town02_no_hybrid_vehicle_capture_v2_20261215`, the first running-walker
sample at frame 172 contained six of six vehicle payloads, with matching
hashes, a zero origin read on the actual evaluator-selected endpoint and a
same-frame scenario inventory. This is diagnostic evidence from a changed TM
configuration, not a default-benchmark event or an accepted checkpoint.
That run subsequently captured a pedestrian collision at frame 220. Its
selected frame-192 pre-trigger sample contains seven complete portable vehicle
payloads, verified origin and an aligned running-crossing inventory. A fresh
CARLA process imported all seven into newly spawned compatible actors and
restored the partial background and crossing state; walker native velocity
came from reenactment. With recorded ego controls replayed for 20 ticks, ego
position error stayed below 0.000001 m and sampled ego velocity error was
zero. The walker had at most 0.0115 m position error and zero sampled velocity
error. Other vehicles reached up to 4.713 m position and 10.14 m/s velocity
error. The probe did not reconstruct TM state or replay background controls,
and ended before the collision. See `collision_checkpoint_import_ego_replay.json`
in that run. It is not a full scenario restore or accepted training pair.
That source did not record background vehicle controls. A subsequent
hybrid-disabled diagnostic collection enables their observation, and the
probe can optionally apply the following frame's observed controls after the
background update. It requires observations for all mapped vehicles and flags
the result diagnostic: observed controls are not proven to be the original
submitted commands or to have identical timing, and this does not restore TM.

The subsequent `town02_no_hybrid_background_controls_20261215` source did
capture a pedestrian collision. Its selected candidate was frame 37007,
27 frames before the trigger, with a complete native vehicle sample and a
same-frame crossing inventory. Two fresh-world continuations imported that
sample, reconstructed the supported crossing components, reenacted walker
motion and replayed the recorded ego controls for 20 frames. Without replaying
background controls, the largest background-vehicle position error was
4.713388 m (velocity error 10.140261 m/s). Applying the following frame's
observed background controls reduced the largest position error to 0.000449 m
and the largest velocity error to 0.001501 m/s across the mapped vehicles. The
largest walker position error was 0.011456 m in each run. See
`baseline_ego_replay.json` and `background_control_replay.json` in that output
directory. These are diagnostic observed-state comparisons for one second,
not evidence that traffic reacts correctly to a different ego policy. The
source used hybrid physics disabled, and the scenario and TM state were only
partially reconstructed. Neither report is training-ready.

A third continuation from the same source candidate registered every restored
non-ego vehicle with a fresh synchronous TM seeded with zero and with hybrid
physics disabled (`fresh_tm_replay.json`). Its largest sampled background
position error over 20 frames was 1.1894 m, compared with 4.7134 m without TM
and 0.000449 m with observed-control replay. Individual vehicles can improve
or worsen relative to the uncontrolled case. Fresh registration assumes all
non-ego vehicles are TM-controlled and does not restore source registrations,
per-actor settings, path buffers, RNG position or controller state. This
comparison does not isolate a particular missing TM component and does not
validate a reactive branch.

Applying 32 last-known, successful, pre-candidate observed TM settings to the
fresh manager improved some actors but did not solve this divergence. In
`fresh_tm_observed_settings_controls_replay.json`, the largest background
position error was 1.1925 m; actor 299's sampled error became negligible,
whereas actor 303 remained the largest error. Actor 303's sampled controls
matched at offset 1 but differed at offset 2: original throttle was about
0.375 and the fresh TM produced 0.85. These are observed applied controls,
not proof of command-submission timing. Settings are projected from observed
calls strictly before the candidate; source TM registration and hidden state
are still unknown, so the differing control does not identify a unique cause.

In a later source run with speed-limit observation enabled, the active-crossing
sample at frame 36340 showed the opposing Mini's source limit was 30 km/h but
the fresh-world target reported 90 km/h. Another vehicle reported 60 versus 30
km/h. In `town02_speed_limit_diagnostic_20261215`, applying observed TM
settings without further correction gave the Mini a maximum one-second
position error of 1.1283 m. The opt-in `diagnostic-source-speed-targets`
experiment set the TM desired speed to the observed source limit for vehicles
without an observed explicit desired-speed setting; this reduced the Mini's
maximum error to 0.0012 m (`fresh_tm_source_speed_target.json`). This is one
short diagnostic, not a simulator-state restoration: the target actor's cached
speed limit remains different, other TM state is missing, and several attempted
background spawns failed in the second continuation. The source run used
hybrid physics disabled and did not yield an accepted event.

A later hybrid-disabled Town02 run captured a pedestrian collision with a
complete version 3 vehicle sample at candidate frame 35532, 38 frames before
the trigger. The fresh-process component probe imported all seven vehicles,
replayed ego controls and used a fresh TM with the last observed per-vehicle
settings. At the first continuation sample, all six background vehicle speed
limits matched the source, including the opposing Mini at 30 km/h. Across the
20 sampled frames, the largest background position error was 0.0106 m and the
largest walker position error was 0.0074 m; see `fresh_tm_replay_v3.json` in
`town02_v3_speed_checkpoint_20261215`. This ends before the collision, uses
partial ScenarioRunner state and a fresh TM, and does not restore source TM
internals, sensor state, hybrid traffic or the full benchmark scenario. It is
not a validated event reconstruction or training data.

Extending that diagnostic to 37 frames, immediately before the recorded
collision frame, gave maximum sampled position errors of 0.000001 m for ego,
0.0355 m for background vehicles and 0.0406 m for the walker; see
`fresh_tm_replay_v3_to_collision.json`. No collision sensor or full criteria
were restored, so this does not establish that the impact itself reproduces.

A follow-up attached a new ego collision sensor and ran 50 frames from the
same candidate (`fresh_tm_replay_v3_collision_sensor_50.json`). No collision
callback arrived within the bounded post-run wait. The walker position error
was approximately 0.0074 m through offset 35, rose at offsets 36–38 around
the source trigger, and reached 0.7044 m by offset 50. This is consistent
with the source impact not being reproduced, but an absent asynchronous event
cannot prove non-collision and the target sensor is newly spawned rather than
restored. Actor geometry, collision timing, walker/contact state, scenario
criteria and asynchronous sensor delivery need investigation.

The recorded spawn recipe exposed an important mismatch: source walker 288
had `is_invincible=false` and role `scenario`, while the reconstructed walker
used the blueprint defaults `is_invincible=true` and role `pedestrian`.
Reported local walker bounding boxes matched exactly; the ego box differed by
at most 0.0000031 in its recorded components, which does not establish that
the underlying collision shapes match. The opt-in source-spawn-attribute
diagnostic reapplied and checked all recorded actor attributes. In
`source_spawn_attributes_collision.json`, the new ego sensor observed a
collision with the mapped pedestrian at target frame corresponding to source
frame 35571, one frame after the source criterion trigger. Walker position
error stayed within 0.0157 m across the 50-frame continuation. This is a
single diagnostic with a newly attached asynchronous collision sensor, partial
scenario and fresh TM state, hybrid physics disabled and no restored benchmark
criteria. It is not a full reconstruction or training acceptance.

The same component probe can optionally start the PDM worker after one
recorded-control warm-up frame publishes the restored actors. In
`pdm_collision_checkpoint_diagnostic_retry.json`, PDM produced 49 consecutive
controls with a live synchronized IMU; no ego collision callback arrived in
the bounded observation window. The worker's scenario context was explicitly
empty, the route was diagnostically reanchored, and the original source
collision callback and new target callback are not identical measurement
systems. This 2.45-second PDM continuation used partial background/scenario
state, a fresh TM and a source run with hybrid physics disabled. It has no
camera or LiDAR rollout and is not a validated paired training example.

An extended continuation (`pdm_collision_checkpoint_60.json`) completed 60
PDM decisions after the one recorded-control warm-up frame. It retained target
actor positions and velocities and observed no ego collision callback in the
bounded wait. The crossing destroyed the walker by the final observation,
which is recorded as missing; the run also logged a non-existing actor removal
attempt. The same limitations apply: empty PDM scenario context, partial
scenario and fresh TM state, hybrid-disabled source, no camera or LiDAR, and
no training acceptance.

The rendered post-only retry in `pdm_multisensor_data_retry` completed 60 PDM
decisions and saved 30 frames for each of the six cameras, 61 LiDAR frames and
61 GNSS/IMU samples. Its manifest reports matching camera and LiDAR timestamps.
`vad_pdm_checkpoint_comparison.mp4` shows the original VAD front camera on the
left and the same original history through the checkpoint followed by the PDM
front camera on the right. The first target camera sample is 0.1 seconds after
the checkpoint and the first tick uses recorded ego control. The original and
PDM runs are from a hybrid-disabled source and partial scenario/TM restore;
sensor completeness and the video do not establish training acceptance.

Subsequent inspection found that the second IMU input in both the headless and
rendered PDM runs had acceleration components around 43,000 m/s². CARLA's IMU
uses the current and two previous sensor locations for a finite difference;
its newly spawned sensor begins with zero location history. The observed spike
is consistent with that initialization, but this has not yet been validated
with restored sensor history. These PDM actions and the video are therefore
not evidence of a valid policy rollout. The diagnostic now rejects implausible
acceleration in its first two PDM observations instead of silently consuming
it. Restoring sensor history and checking the resulting values remain open.

The CARLA workspace also contains a separately tested same-episode TM
checkpoint coordinator (`scripts/checkpoint_tm_same_episode.md` there). In
controlled following scenarios it restored vehicle, traffic-light and TM
slots and produced different reactive traffic responses to different expert
actions. That result is relevant to the next experiment, but it does not
support this event directly: the coordinator requires unchanged actor IDs and
episode, a fixed actor set and weather, and excludes walkers and sensors. The
TM API provides one in-memory slot, so a rolling pre-trigger history and a
fresh-process restore would need additional support; simply saving the slot on
every frame would overwrite the earlier candidate. ScenarioRunner state and
the benchmark's hybrid-physics actors also remain outside that result.

The feedback diagnostic `probe_tm_walker_same_episode.py` subsequently ran
the combined experimental coordinator on Town02 with two vehicles and one
manually controlled walker. In `tm_walker_same_episode_probe_retry3_20261215.json`,
repeated six-second hold and move branches had maximum traffic-vehicle position
errors of 0.000033 m and 0 m, respectively, and walker position errors below
0.000001 m. The two ego action branches produced a maximum 2.5355 m traffic
position difference and a 1.0 control difference; the minimum sampled vehicle
center distance was 9.9046 m. The walker moved during the experiment. This is
one controlled manually driven walker, not the Bench2Drive crossing tree,
and excludes sensors, collisions, lifecycle changes and hybrid-physics traffic.
It does not establish a portable checkpoint or a training-ready event.

A follow-up used the actual ScenarioRunner `KeepVelocity` node in the same
controlled setup, restored its running fields and rebased its elapsed time
after each combined TM/vehicle/walker restore. In
`tm_walker_node_probe_settled_20261215.json`, both repeated traffic position
and control traces had zero reported maximum error, while repeated walker
position error was at most 0.000001 m. Different ego actions produced a
2.5563 m maximum traffic position difference. The walker must first be
published in a world snapshot before the provider cache is initialized: an
earlier attempt instead measured a spurious 160 m distance from the origin
and immediately completed the node. This result covers the active node, not
the crossing sequence, background manager, sensors, actor lifecycle, contacts
or a real benchmark event.

The next controlled probe constructed the real route-mode
`DynamicObjectCrossing` inner sequence and resumed it at the active walker
node, with the preceding child statuses supplied as controlled assumptions.
In `tm_crossing_sequence_nodes_probe_20261215.json`, four six-second branches
completed; repeated traffic position and controls matched at the sampled
frames, walker position differed by at most 0.000001 m, and the node's
accumulated distance differed by at most 0.00000004 m. Different ego actions
produced a 2.5563 m maximum traffic position difference. The long crossing is
configured to stay active throughout the test: earlier trigger effects,
background behavior, crossing termination, actor destruction and contacts are
not exercised. This remains a controlled same-episode experiment.

