# Controlled feedback checkpoint with a camera

`probe_feedback_camera_checkpoint.py` is an integration experiment for the
existing trigger adapter, feedback window recorder and the CARLA branch's
experimental one-camera checkpoint code. It is not a Bench2Drive scenario or
policy run. A synthetic event selects an earlier rolling checkpoint; the
recorder stores that recipe, frame-aligned RGB images, applied controls and
sampled simulation state in the feedback store.

Run `capture` and `replay` as separate processes on dedicated checkpoint-enabled
CARLA servers. The replay reads the anchor and all referenced images and
controls from the feedback store, checks completeness and synchronization,
recreates the camera from the experimental recipe, reconstructs the prefix and
replays the recorded controls. It compares vehicle, control and traffic-light
samples exactly, measures raw RGB differences and stores a scoped `Rerun`
validation. It writes original and reconstructed camera videos and a
side-by-side video. Acceptance applies to this controlled sampled state only;
pixel identity is reported separately and is not an acceptance criterion.

Use the `deterministic-cpt` CARLA worktree, matching Python egg and a
GPU-rendered server. Both commands reload and modify their dedicated server:

```sh
python scripts/probe_feedback_camera_checkpoint.py capture --port 49000 --tm-port 9900 \
  --output /tmp/feedback-camera-source-new
python scripts/probe_feedback_camera_checkpoint.py replay --port 50000 --tm-port 10000 \
  --feedback-data /tmp/feedback-camera-source-new/feedback_data --anchor ANCHOR_ID \
  --output /tmp/feedback-camera-replay-new
```

The test locally enables the CARLA camera experiment guard and validates the
experimental camera recipe. The production coordinator and full VAD launcher
continue to reject sensor checkpoint capture. Camera internals, multiple
sensors, model observation history, policy inference, ScenarioRunner and actor
lifecycle changes are not restored or validated.

## Controlled result (2026-11-25)

A synthetic event selected a checkpoint 5.95 seconds before the event. A
separate replay process on a fresh server reconstructed the checkpoint and
compared 220 stored frames, including the checkpoint frame. The checkpoint
boundary and sampled vehicle, control and traffic-light states matched exactly.
All 220 camera frames were non-identical at the byte level; mean absolute RGB
component error was 0.193 on the 0–255 scale (largest frame mean: 0.339).
The accepted rerun and verified flag describe this controlled state comparison,
not policy execution, sensor internals, or exact pixel reproduction.
