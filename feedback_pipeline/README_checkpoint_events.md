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
CARLA Python egg and source workspace explicitly, for example:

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
