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
