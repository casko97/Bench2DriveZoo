# Controlled VAD and PDM-Lite with reactive traffic

For a PDM takeover at an explicitly timed candidate inside the source
continuation, use `--record-continuation-journal --persist-controlled-boundary
--continuation-candidate-ticks N --vad-prefix-control --observe-ego-controls`
with `--vad-checkpoint` and `--pdm-python`. The source continues with VAD; the
fresh episode replays the restricted recorded history up to that candidate,
then uses PDM for the remaining ticks. `--suffix-frames` counts from the
original boundary, so `--suffix-frames 80 --continuation-candidate-ticks 20`
compares three seconds after the candidate at 20 Hz. This mode does not yet
select the candidate from a trigger or restore full simulator state.

PDM is initialized with a suffix of the saved synthetic route beginning at the
nearest waypoint, after checking proximity, heading and remaining route length.
The original route hash and alignment details are retained in provenance. This
is limited to the controlled route; it is not a general solution for route
ambiguity, intersections or recovering benchmark route progress.

In `outputs/feedback_closed_loop/vad_pdm_continuation_route_aligned_20261208/`,
the candidate was captured one second into the VAD continuation and the
reconstructed 41-frame sampled history and boundary navigation matched. The
audit covered two seconds of VAD history and three seconds of VAD/PDM rollout,
checking 1,212 images and all 120 next-frame control readings. The original
route start was 3.35 m from the candidate; the aligned start was 0.40 m away.
PDM's first steering request was 0.011. The maximum measured ego separation
was 2.75 m; it is not a safety or preference score. The marked video is
`vad_pdm_aligned_candidate.mp4`.

An initial diagnostic run in `vad_pdm_continuation_candidate_20261208/` used
the unaligned route and began with sustained full-left PDM steering. Garage's
startup heuristic treats a route starting over 2 m away as a parking exit;
the route-aligned rerun avoids that condition and the observed extreme turn.
The runs are separate executions, so they do not prove that route alignment was
the sole cause. Neither run is a benchmark event or training-ready correction.

## Trigger-selected continuation candidates

For a synthetic continuation callback, replace the explicit candidate tick with
`--continuation-candidate-interval 5 --synthetic-trigger-after-ticks 40
--trigger-lookback-seconds 1`. With 20 Hz and `--suffix-frames 80`, candidates
are captured every five ticks, the callback occurs two seconds after the
original boundary, and the most recent eligible candidate should be one
second before it. The selected candidate is reconstructed and PDM takes over;
the callback and candidate are marked in the video. The bounded in-memory
buffer may evict candidates, while the controlled experiment persists each
candidate for auditing. Selection fails if the trigger cannot select a usable
continuation candidate.

This explicitly instrumented, synthetic path is not a production rolling
checkpoint or a complete benchmark scenario reconstruction. It captures only
the restricted journal and sampled state described above.

In `outputs/feedback_closed_loop/vad_pdm_continuation_trigger_20261208/`,
the callback selected continuation tick 20, one simulated second before its
frame. The audit checked 17 candidate records, including candidates captured
after the callback, and verified the latest eligible selection. The rebuilt
41-frame sampled history and boundary navigation matched. The marked video
`vad_pdm_trigger_candidate.mp4` shows two seconds of VAD history and three
seconds of VAD/PDM continuation. The audit checked 1,212 images and all 120
next-frame ego-control readings. The maximum measured ego separation was
4.34 m; it is not a safety or preference score. The callback and route are
synthetic, and this result does not validate a benchmark event.

`probe_recorded_tm_lifecycle_speed_prefix.py` accepts `--pdm-python` in
addition to `--vad-checkpoint`. The source uses VAD for its continuation after
a scripted warm-up prefix. The reconstruction then checks that the recorded
prefix mutations, sampled state and actor attributes match, restores the
controlled road membership and provider cache, and uses PDM-Lite for the
continuation. The same synthetic route, six camera configurations and seeded
navigation sensors are used on both branches. The live traffic manager and the
restricted road-speed behavior continue to react independently to each ego.

PDM runs in an isolated Garage environment because its ScenarioRunner provider
differs from Bench2Drive's. Its client subscribes to the fresh CARLA episode
before replayed prefix ticks so its local streamed snapshot is populated. At
the boundary the worker registers the selected controlled actors, initializes
the expert with the saved route and an explicitly empty scenario list, and
checks the world frame. A private socket carries one frame-tagged IMU sample
and one PDM control at a time; the reconstruction process owns world ticks.
The worker checks its world frame before and after each policy call. Its
provider is independent of, and is not a serialization of, the source provider.

This is a controlled synthetic experiment, not a restored Bench2Drive event,
full scenario state, native simulator checkpoint, collision validation, or
training data. The prefix is scripted by default; PDM does not run before the boundary.
Navigation uses synchronously sampled speed, not the leaderboard's threaded
speedometer. The source and PDM continuations are expected to diverge.

Use the same dedicated rendered server and environment as the VAD reactive
probe, with the isolated PDM environment and pinned clean Garage checkout:

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-vad-cameras --record-navigation --suffix-frames 60 \
  --vad-checkpoint /path/to/vad_b2d_base.pth --pdm-python /path/to/pdm-venv/bin/python \
  --confirm-dedicated-server --output-dir /path/to/run
python scripts/compare_vad_pdm_reactive.py --run-dir /path/to/run \
  --video /path/to/run/vad_pdm_six_cameras.mp4 --output /path/to/run/comparison.json
```

The comparison command checks branch timing, boundary navigation, the
observation-to-control correspondence, and all image digests before reporting
trajectory differences. It also compares requested steering, throttle and
brake commands; these are not evidence of applied controls or safety. The video
labels the scripted warm-up when present and leaves the
PDM panels blank until the boundary. It is not a safety or preference score.

Add `--observe-ego-controls` to also record the CARLA ego-control reading after
each continuation tick. The report compares requested throttle, steering,
brake and control flags to that reading, associates it with the requested and
resulting frame numbers, and summarizes mismatches. Automatic gear changes are
not counted as mismatches; manually requested gears are checked. The comparison
command checks these records against the policy decisions and navigation frame
sequence. These extra actor reads are diagnostic instrumentation and the
next-frame reading is not proof of what physics applied during the tick.

In a 2026-12-07 controlled run at
`outputs/feedback_closed_loop/vad_pdm_observed_controls_20261207/`, the
reconstructed VAD-driven prefix and boundary navigation matched. Both the VAD
source and PDM branch recorded 20 continuation commands. Each matched its
next-frame CARLA control reading, with zero observed throttle, steer or brake
difference and no control-flag mismatches. The comparison independently checked
the observations against decision and navigation frames, and decoded and
digest-checked all 492 camera images. This covers one second after the
boundary, not the longer three-second run above, and does not establish a
complete simulator state or causal physics application.

For the experimental VAD-driven prefix, add `--vad-prefix-control`. The first
recorded prefix tick remains scripted so that the initial sensor observation
and route are available. Each later prefix tick uses the VAD action computed
from the previous frame, and the controlled mutation journal records those
actions for reconstruction. The comparison checks the recorded prefix controls
against the corresponding VAD decisions. This option is still a controlled
synthetic scene, and does not capture an actual benchmark event.

In a 2026-12-07 same-control test, the 21-frame prefix included one initial
scripted observation and 20 VAD-controlled transitions. After reconstructing
it on a fresh world and replaying ten more VAD controls, sampled prefix and
continuation state and traffic behavior matched exactly. GNSS, IMU and sampled
speed matched on all 31 observations. The audit decoded and digest-checked
372 images; mean RGB error per camera ranged from 2.466 to 5.310 on a 0–255
scale, and no corresponding images were pixel-identical. The results are in
`outputs/feedback_closed_loop/vad_driven_prefix_same_control_20261207/`.

A separate three-second PDM continuation from a VAD-driven prefix is recorded
in `outputs/feedback_closed_loop/vad_prefix_pdm_reactive_20261207/`. Its
reconstructed prefix and boundary navigation matched, and all 972 PNGs were
decoded and digest-checked. The maximum ego separation was 4.51 m, with 3.73 m
at the final sample. The auxiliary traffic actor's maximum separation was
0.88 m. VAD requested braking above 0.05 on 8 ticks, and PDM on 17; these are
command counts, not a safety comparison. Both branches use a synthetic route
and controlled traffic setup without a benchmark trigger.

## Controlled result on 2026-12-07

The run in `outputs/feedback_closed_loop/vad_pdm_reactive_20261207/` recorded
21 scripted prefix observations and 60 continuation ticks (3 seconds) per
branch. The sampled reconstructed prefix and boundary navigation matched. The
camera audit decoded and digest-checked all 972 source and reconstructed PNGs,
and the controls were aligned with the preceding observations.

The maximum ego position separation was 4.92 m, and the final separation was
4.76 m. Between the first and last continuation samples, VAD moved 9.80 m and
PDM moved 14.56 m. The survivor traffic actor's sampled state and TM controls
matched in the two branches. The auxiliary batch actor's sampled state first
differed at continuation tick 25, its maximum position separation was 1.31 m,
and the maximum difference in commanded road speed was 0.37 km/h. This single
comparison shows different observed traffic trajectories, but does not by itself
prove their cause or establish general repeatability.

The full comparison, lossless sensor images, control logs and H.264 video are
saved in the output directory. In this recorded run, the navigation boundary
check was performed by the comparison audit after the run; the current probe
also checks it before starting PDM.

## Synthetic trigger with VAD and PDM

The 2026-12-07 run at
`outputs/feedback_closed_loop/synthetic_trigger_vad_pdm_reactive_20261207/`
combines the VAD-driven prefix, explicit controlled-boundary candidate,
synthetic lane callback, six-camera observations and PDM continuation. The
callback selected the candidate 1.000000015 seconds earlier; the selected
digest, source frame and time were checked against the saved record and sensor
timeline. The sampled reconstructed prefix and boundary navigation matched.
The video marks the synthetic callback on the source branch.

Both continuations ran for 60 ticks. All 120 requested commands matched their
next-frame CARLA control readings, and all 972 PNG images were decoded and
digest-checked. Maximum ego separation was 4.46 m, with 3.94 m at the final
sample; the auxiliary traffic actor reached 1.17 m maximum separation. These
are observations, not safety or preference scores. The first recorded prefix
tick and settling are scripted, the route and callback are synthetic, and only
one boundary candidate is captured. This is not a benchmark-origin event, a
production rolling buffer, or a full ScenarioRunner checkpoint.

An additional run in `outputs/feedback_closed_loop/vad_pdm_earlier_takeover_20261207/`
selected the earlier of two candidates, 1.25 seconds before the synthetic
callback. PDM started directly at that reconstructed boundary. The VAD and PDM
comparison covers 0.75 seconds before and three seconds after it. Its 912
selected camera images were digest-checked; all 60 requests in each branch
matched their next-frame CARLA control readings. The observed final ego
separation was 4.52 m. The window does not yet provide the desired one second
of pre-boundary history and is not a benchmark-origin event.

## Full controlled history before the earlier candidate

`--prefix-extra-ticks 5` extends the event-free controlled prefix. With
`--earlier-candidate-ticks 5`, this gives the earlier candidate 20 recorded
VAD transitions before it. The extension adds no lifecycle events; when VAD
prefix control is enabled, VAD supplies the extra controls. The comparison
reports measured history and continuation durations from sensor timestamps.

In `outputs/feedback_closed_loop/vad_pdm_earlier_full_history_20261207/`, a
synthetic callback selected the earlier of two candidates 1.25 seconds before
the callback. The selected sampled prefix and boundary navigation matched.
The audited window has 1.00 second of VAD history before the boundary and
3.00 seconds of paired VAD and PDM continuation. All 120 policy requests
matched their next-frame CARLA control readings, and all 972 selected camera
images were decoded and digest-checked. Maximum ego separation was 3.80 m,
and final separation was 2.11 m. The video marks the synthetic callback.
These are not safety or preference scores. Initial settling and the first
prefix tick are scripted; this remains a synthetic route and trigger, not a
full benchmark event or complete simulator checkpoint.

## Several controlled candidates

The probe also accepts repeatable `--additional-candidate-ticks N` options,
where each distinct offset is 1–7 ticks before the final controlled boundary.
They can be combined with `--earlier-candidate-ticks`, provided the offsets
are distinct, and require a synthetic trigger. For example, offsets 7, 5 and
3 plus the final boundary give four candidates; the existing trigger buffer
selects the most recent candidate at least the requested lookback before the
callback. The audit checks the timing, source frame and digest of every
candidate, including unselected ones, and the reconstruction reloads the
selected candidate rather than assuming a particular filename.

These are explicit captures within the controlled prefix, not automatic
rolling capture throughout a Bench2Drive run. The same partial journal and
scenario-state limitations apply; they do not enable benchmark checkpointing.

In `outputs/feedback_closed_loop/vad_pdm_multi_candidate_20261207/`, the
controlled run captured four candidates at offsets 7, 5, 3 and 0 ticks. A
synthetic callback selected the offset-5 candidate, 1.25 seconds before the
callback. The audit verified all candidate digests and selected the latest
eligible frame. The reconstructed sampled prefix and boundary navigation
matched; the video covers 1.00 second of VAD history and 3.00 seconds of VAD
and PDM continuation. It decoded and checked 972 camera images, and the 60
requested controls per branch matched the next-frame CARLA readings. The video
is `vad_pdm_multi_candidate.mp4`. The two policies produced different
trajectories, as expected; this is not a safety or preference evaluation.

## Periodic candidates during the controlled VAD prefix

With `--vad-prefix-control --persist-controlled-boundary`, use
`--prefix-extra-ticks 20 --rolling-candidate-interval 1` to capture a
candidate each tick after the controlled lifecycle settles. Set
`--synthetic-trigger-prefix-index 38 --trigger-lookback-seconds 0.75` to
inject the callback during that prefix. The interval is measured in ticks;
the callback index is zero-based, and must lie between settled prefix index
20 and the final prefix index. Captures continue after the callback. The
bounded in-memory buffer may evict old candidates; the selected record is
copied into the emitted event, and each controlled test record is also written
to the experiment directory for auditing.

This schedule applies only to the extended, explicitly journaled controlled
prefix. It does not intercept arbitrary continuation operations, benchmark
scenario mutations or native simulator state. It is not a production rolling
checkpoint implementation.

In `outputs/feedback_closed_loop/vad_pdm_periodic_candidates_20261207/`,
the callback fired during the VAD prefix and selected a candidate 0.75 seconds
earlier. The audit checked 21 candidate records, including candidates created
after the callback. Since the in-memory buffer holds at most 16 candidates,
the selected record was subsequently evicted; the emitted copy still supported
reconstruction. The sampled reconstructed prefix and boundary navigation
matched, and the audited video contains 1.15 seconds of VAD history and
3.00 seconds of paired continuation. All 1,008 selected camera images passed
digest checks, and all 120 requested controls matched their next-frame CARLA
readings. The video is `vad_pdm_periodic_candidates.mp4`. The callback and
route remain synthetic and the recorded data is not a full simulator state.
