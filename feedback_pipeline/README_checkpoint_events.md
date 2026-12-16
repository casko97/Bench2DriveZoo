# Controlled trigger-to-checkpoint integration

`CheckpointEvents` connects accepted `CarlaTriggerAdapter` events to the CARLA
branch's `ReactivePrefixBuffer` and the existing asynchronous event recorder.
The simulation owner initializes CARLA's supported reactive setup, constructs
the backend immediately afterward, calls `observe(applied_control)` after each
tick, and sets the trigger adapter's `on_trigger` callback to `trigger`. Calls
to the backend occur only on the sole tick-owning thread. Trigger callbacks may
arrive on another thread; future-frame events are queued and late events use
the actual recorded time of their event frame, not the callback's time.

A selected recipe is copied before its buffer pin is released, then stored as
the `simulator_checkpoint` content-addressed artifact of an `Anchor`. The
anchor points to the selected simulator frame and remains `pending` with
`replay_verified: false`. The trigger's `simulator_checkpoint` metadata records
the source frame, episode, digest, actual lookback and capture status. Missing
history, an unavailable backend or an unobserved trigger frame is recorded as a
failure; an anchor whose frame was not captured in the event window is failed.
The original event/window can still be inspected. A captured recipe does not
prove that a simulator, scenario or policy can be reconstructed.

To retain a checkpoint around five seconds before the trigger with one-second
snapshot cadence, set the event recorder's `before` duration to at least six
seconds plus any model observation history needed before the selected frame.
The controlled probe uses seven seconds before and five seconds after the
trigger. Checkpoint recipe bytes held by pending windows count against the
window memory budget; saturation, dropped frames or early route termination
can make a window incomplete. The buffer's own history and prefix limits also
apply. Checkpoint bytes are only durable after the event writer persists them;
a crash before that can lose the capture.

## Scope and test

The experimental CARLA backend currently supports only controlled Town01/Town02
scenarios initialized with its own setup: one manually controlled ego and TM
vehicles, fixed props and weather, no sensors, walkers, lifecycle changes,
ScenarioRunner or recent collisions. It reconstructs TM by replaying the
complete prefix; it does not serialize a complete simulator state. The source
must supply every applied ego control and prevent other mutations. Consult
`checkpoint_tm_reconstruction_api.md` in the CARLA worktree for the full
restrictions. The implementation must not be attached to ordinary VAD runs
until those restrictions are lifted and independently validated.

The `scripts/probe_feedback_checkpoint.py` probe connects the existing trigger
adapter, a synthetic route-lane event, the actual CARLA checkpoint API and the
existing feedback store. It runs on a **dedicated** custom checkpoint server,
which it reloads and modifies. It records states without cameras or a policy;
the synthetic event is not evidence of a driving infraction. Set the matching
CARLA Python egg and source workspace explicitly. The probe imports helper
scripts from the `deterministic-cpt` worktree, where the corresponding CARLA
branch changes must be present.

The separate [camera feedback probe](README_camera_checkpoint_probe.md) tests
the same integration with one experimental RGB camera.

For the sensor-free probe, for example:

```bash
export CARLA_CHECKPOINT_WORKSPACE=/home/casko/phd-code/carla-casko
export PYTHON_EGG_CACHE=/tmp/carla-egg-cache
export PYTHONPATH="$CARLA_CHECKPOINT_WORKSPACE/deterministic-cpt/PythonAPI/carla/dist/carla-0.9.15-py3.8-linux-x86_64.egg"
/home/casko/phd-code/Bench2DriveZoo/b2d_zoo.venv/bin/python \
  scripts/probe_feedback_checkpoint.py --port 43000 --tm-port 9300 --output /tmp/feedback-checkpoint-probe-new
```

Normal VAD feedback collection continues as before, without simulator
checkpoint capture. `FEEDBACK_CAPTURE_CHECKPOINTS=1` explicitly fails before
launching the evaluator because the current backend cannot handle its sensors
and ScenarioRunner. `CARLA_ROOT`, `UE4_ROOT` and `CARLA_PYTHON_EGG` can be
set to the matching source build, Unreal engine and Python egg respectively;
`PORT` and `TM_PORT` can select isolated ports. These launcher options do not
override the checkpoint backend's capability restrictions.

## Opt-in benchmark capability report

`FEEDBACK_CHECKPOINT_PREFLIGHT=1` invokes the CARLA branch's read-only
`checkpoint_capability.py` once per route immediately after sensor setup and
its normal warm-up ticks. It writes a route/repetition-scoped JSON report under
`SAVE_PATH/checkpoint_preflight/`. When feedback windows are enabled, the
`CollectionRun` metadata links the report path and SHA-256 digest. The report
also identifies and hashes the trusted CARLA Python capability module. By
default it is loaded from `CARLA_ROOT/checkpoint-workspace/scripts/`;
`CARLA_CHECKPOINT_CAPABILITY_PATH` can specify another trusted module.

```bash
FEEDBACK_CHECKPOINT_PREFLIGHT=1 CARLA_ROOT=/path/to/deterministic-cpt \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --routes /path/to/route.xml
```

This is an observation at scenario startup, **not** at an eventual collision
anchor, and its result may not describe the scene later in the route. CARLA's
actor list can be stale until a tick publishes newly spawned actors, and
same-frame checks do not prove atomicity. The report cannot identify all TM or
ScenarioRunner state, so `unknown` is not approval. A missing or invalid
capability module/report writes an error report and stops the diagnostic run.
Existing report files are not overwritten. The output explicitly records
`checkpoint_capture_allowed: false`: every status is diagnostic, and even
with preflight enabled `FEEDBACK_CAPTURE_CHECKPOINTS=1` still fails before
launch. This integration does not attempt capture or create an anchor.

In a 2026-11-27 Town02 VAD integration run, the startup report recorded one
vehicle, nine CARLA sensors, 65 props and 24 traffic lights, and returned
`unsupported` because the reactive workflow excludes sensors. The report's
before/after frame matched, and the feedback `CollectionRun` metadata linked
the report with a matching SHA-256 digest. The benchmark's speedometer is a
pseudo sensor; the scenario worker can spawn other vehicles after this startup
inspection. The route completed, and the recorder reported 55 cumulative
queue drops; one saved event window was marked complete. This is an
integration check, not a checkpoint or reconstruction test or a verified
training example.

### Opt-in rolling candidate diagnostics

`FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT=1` additionally samples the same
read-only capability interface during agent ticks. It requires startup
preflight, feedback triggers and window recording. The default cadence is
20 frames and the default lookback is one simulation second; override these
with `FEEDBACK_PREFLIGHT_INTERVAL_FRAMES` and
`FEEDBACK_PREFLIGHT_LOOKBACK_SECONDS`. A zero lookback can select the trigger
frame itself. Samples retain at most 400 observed frame times and 8 MiB of
report bytes; callbacks awaiting future frames are also bounded.

When a trigger arrives, the sampler uses the recorded time of the event's
frame, not its callback-processing timestamp, and selects the most recent
retained sample at or before the requested lookback. The trigger stores the
candidate frame, actual lookback and capability status in
`metadata.checkpoint_preflight`, with the report as a content-addressed
`checkpoint_preflight` artifact. Future-frame callbacks wait for observation;
missing timing history, missing lookback, sampling errors, bounded-buffer
eviction and route shutdown produce explicit failed diagnostic metadata rather
than a simulator checkpoint. This does not change window anchor selection:
the diagnostic candidate may differ from the event window's selected anchor
or may not be in the saved window if observations were dropped.
On a normal scenario shutdown, `run.log` reports observed-frame and sample
counts, sampled and failed events, retained bytes, and any sampling error;
this distinguishes a trigger-free route from a broken sampler.

Set `FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES=1` to also retain the eligible
earlier samples that fall inside the saved event window. When scenario tree
inventory is enabled, those reports include its partial observations too.
Each is a digest-checked trigger artifact named by source frame and listed in
`metadata.checkpoint_preflight_candidates`; samples outside the saved window
are counted and excluded. Retention uses the existing bounded rolling history
and reports, and pending report bytes count toward the window memory budget.
Corrupt candidate data is marked failed rather than silently published. The
original selected anchor and its status are unchanged. Retained samples are
not complete scenario snapshots, and samples already evicted or never taken
cannot be recovered.

`scripts/audit_retained_preflight_candidates.py` verifies retained artifacts
and reports which candidates have one second of recorded history and three
seconds of continuation. Its coverage and inventory checks are diagnostic;
they do not establish that the scenario can be reconstructed.

`scripts/compare_event_candidate_inventory.py --candidate-frame FRAME` can
inspect a retained sample against a trace-linked replay at that same candidate
frame. It verifies the artifact, its event-window membership, source frame and
commands, and target alignment. It reports partial field comparisons without
accepting the candidate or establishing checkpoint restoration. Omit the option
to compare the original selected anchor as before.

These reports are read-only observations and may perturb wall-clock timing.
They do not freeze the world, serialize any state, establish an atomic actor
inventory, or authorize checkpoint capture. In particular, a matching frame
does not prevent another thread from mutating actors within that frame. The
normal `FEEDBACK_CAPTURE_CHECKPOINTS=1` guard remains in force.

```bash
FEEDBACK_CHECKPOINT_PREFLIGHT=1 FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT=1 \
  FEEDBACK_PREFLIGHT_INTERVAL_FRAMES=20 FEEDBACK_PREFLIGHT_LOOKBACK_SECONDS=1.0 \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --routes /path/to/route.xml
```

In the 2026-11-27 Town02 VAD retry, the sampler observed 304 frames and took
16 samples without a reported sampling error. A real
`OUTSIDE_ROUTE_LANES_INFRACTION` at frame 7456 selected frame 7424, 1.60
seconds earlier; its report listed nine vehicles and ten CARLA sensors and
returned `unsupported`. The 91-frame event window was complete, its report
artifact digest verified, and the candidate was inside that window. The
existing event-window anchor was frame 7431, so it did **not** match the
diagnostic candidate. Neither is a simulator checkpoint. The recorder reported
52 cumulative queue drops in the run; the audited window had no frame gaps.
An earlier same-route rolling run completed with no accepted trigger, so it
provided no event-associated report. Neither run demonstrates restoration or
PDM-Lite continuation.

### Diagnostic event-window anchor at the sampled candidate

`FEEDBACK_ALIGN_PREFLIGHT_ANCHOR=1` requires rolling preflight and opts into
placing the event-window anchor at the selected diagnostic candidate instead
of the window midpoint. This is an observation anchor only: it contains no
simulator checkpoint, remains unverified, and cannot authorize reconstruction
or training. The recorder verifies the preflight report, candidate frame and
timing, and checks for one second of recorded history and three seconds of
continuation around that candidate. An incomplete window or insufficient
coverage marks the anchor failed. If the diagnostic candidate or its report
cannot be linked to a captured frame, the trigger records a failure and no
midpoint anchor is substituted. Default recording is unchanged.

Configure the event window to cover the candidate plus its history, not just
the trigger lookback. At 20 Hz with a one-second lookback and five-frame
sampling cadence, a 2.5-second pre-trigger / 2-second post-trigger window
provides a margin for the requested 1-second history and 3-second continuation
when frames are retained. The actual recorded coverage is still checked; queue
drops, late callbacks and route termination can invalidate it.

The read-only `audit_benchmark_window.py` also reports coverage around an
existing preflight candidate without changing stored anchors. In the 2026-11-27
Town02 lane event, the candidate had 0.90 seconds of history and 3.60 seconds
afterward, so candidate-aligned coverage fails despite the midpoint anchor
having enough history. This does not change the original record or establish
that the candidate can be restored.

`scripts/render_feedback_window.py --preflight-candidate` can render a real
collision or lane window relative to its recorded diagnostic candidate. The
video labels the candidate and explicitly states that no checkpoint exists;
it allows a coverage-failed candidate to be inspected without claiming it is
replayable. For the historical Town02 event the rendered source footage is
`rolling_preflight_vad_28048_retry_20261127/real_event_preflight_candidate_20261208.mp4`.

On 2026-12-08, an opt-in Town02 route 28048 run completed with 310 observed
frames, 62 diagnostic samples and no recorded frame drops, but no accepted
collision or lane trigger. It therefore confirmed that the mode initialized
and sampled, not that a live trigger created an aligned anchor. A second run
with process seed 1 timed out on its first CARLA connection attempt and was
stopped during setup. These runs did not capture a simulator checkpoint.

## Replay a saved controlled event

`scripts/replay_feedback_checkpoint.py` reads the anchor's verified artifact and
its complete event window, reconstructs the restricted CARLA recipe on a
**dedicated server**, then applies each subsequently recorded ego control. It
requires consecutive source frames and compares the checkpoint boundary and
all continuation frames for both vehicles. Actor IDs may change on reload.
The reported componentwise tolerances are 1 mm for position, 0.01 degrees for
orientation, 0.001 m/s for velocity, 0.01 m/s² for acceleration and 0.01
degrees/s for angular velocity. An accepted `Rerun` record and a scoped
`replay_verified` flag are saved only after comparison succeeds. The test does
not compare traffic control, traffic-light state, hidden simulator state,
policy inference or sensors. Acceptance is not a claim of full simulator
state or Bench2Drive reconstruction.

Using the same CARLA environment above:

```bash
python scripts/replay_feedback_checkpoint.py \
  --feedback-data /path/to/feedback_data --anchor ANCHOR_ID \
  --port 43000 --tm-port 9300 --output /tmp/feedback-replay-new
```

The report and visualization trace JSON are also written to the new output
directory. `traces.json` is compatible with the CARLA branch's
`render_checkpoint_traces.py`. The resulting videos visualize saved poses in a
separate CARLA render; they are **not** RGB footage captured during the two
simulation runs.
