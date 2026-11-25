# VAD inference on recorded observations

`scripts/probe_vad_recorded_observations.py` runs the real VAD agent and the
recorded policy checkpoint on a complete six-camera feedback window. It reads
the database read-only, verifies camera artifact digests and frame alignment,
and checks that the supplied checkpoint SHA-256 matches the collection record.
It does not connect to or restore CARLA.

The probe starts the agent from a cold temporal state, feeds the recorded RGB,
GPS, IMU and speed inputs, and runs the sequence twice. It supplies the recorded
local route target and command through a small planner substitute and supplies
the recorded previous-control cache before each frame. The PID controller and
VAD BEV state start cold. The latitude and longitude reference must be provided
explicitly; the historical recording does not contain them. The recording has a
config path but not a config or runtime-environment digest, so equivalence to
the original configuration and environment cannot be established from it.

After five frames, the probe captures an in-process `VadRuntimeSnapshot` of
the VAD temporal BEV fields, PID controller, prior controls, agent step and
Python/NumPy/PyTorch RNG state. It later restores that snapshot to the same
agent and model and repeats the remaining frames. The probe compares all six
predicted trajectories and the three controls against both the earlier pass
and the original recorded outputs. The original VAD BEV, PID and route-planner
states were not recorded; differences from the original cannot be attributed
to one missing state or to model nondeterminism alone. This is teacher-forced
observation replay, not a reconstructed closed-loop policy run.

`VadRuntimeSnapshot` is an experimental in-memory copy for a paused, single
agent in the same process. It is not portable, not a complete agent checkpoint,
and is not wired to the trigger or simulator checkpoint buffer. It does not
capture the planner, agent route, scenario, sensors or simulator. Restoring it
also resets process-wide RNG state; use it only when the caller controls those
state changes. It rejects VAD configurations that use temporal history queues
(`prev_frame_num > 0`); the tested configuration uses the default value of zero.

Run with the project's matching Python environment, CARLA Python egg and CUDA
extensions. The feedback worktree must have the compiled local `mmcv` extension
modules available; in this workspace they can be linked from the existing
`Bench2DriveZoo` build because the `mmcv` source is identical. For example:

```sh
export PYTHON_EGG_CACHE=/tmp/carla-egg-cache
export PYTHONPATH=/home/casko/phd-code/carla-casko/deterministic-cpt/PythonAPI/carla/dist/carla-0.9.15-py3.8-linux-x86_64.egg
/home/casko/phd-code/Bench2DriveZoo/b2d_zoo.venv/bin/python scripts/probe_vad_recorded_observations.py \
  --feedback-data /path/to/feedback_data --window WINDOW_ID \
  --checkpoint /path/to/vad_b2d_base.pth --lat-ref 0 --lon-ref 0 \
  --output /tmp/vad-observation-replay-new
```

The zero geographic reference in the example matches the Town07 OpenDRIVE map
used by the experiment; it should not be assumed for another recording.

For a comparison with minisplit preprocessing and the optional VAD sensitivity
variants, see [the minisplit input analysis](README_vad_minisplit_comparison.md).

## Controlled result (2026-11-25)

For one 14-frame Town07 feedback window, two cold-start passes were identical
for all stored trajectory and control outputs. A snapshot after five frames
also reproduced all outputs for the remaining nine frames exactly after restore.
The first cold pass differed from the original recording by up to 8.262 m in
an individual trajectory coordinate across all six modes and by up to 0.573 in
a control component. These numbers describe this recorded window under the
limitations above; they do not identify the cause of the discrepancy.
