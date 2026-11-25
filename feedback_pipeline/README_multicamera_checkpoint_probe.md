# Controlled multi-camera checkpoint and history probe

`scripts/probe_feedback_multicamera_checkpoint.py` is a restricted integration
test for the trigger adapter, feedback event recorder, and the experimental
CARLA checkpoint code. It uses a manually controlled ego, reactive TM traffic,
a synthetic event, and two frame-synchronized ego RGB cameras. The front and
front-left mounting positions and angles follow the local VAD agent, but this
test uses 640×360 images rather than VAD's 1600×900 images. It is not a VAD or
Bench2Drive evaluation.

The feedback store saves a rolling checkpoint, both PNG camera artifacts and
the applied controls and sampled simulator state. The test requires ten
consecutive frames immediately before the checkpoint as well as the checkpoint
and continuation frames. Ten frames match the agent's previous-control cache
length. In the tested VAD base configuration, the feature that reads this cache
is not collected for inference and `ego_lcf_feat_idx=None`; the model does not
use it directly. Ten frames do not establish recovery of temporal BEV or other
internal state. A separate replay process checks every stored sensor frame and
artifact, reconstructs the cameras and prefix on a dedicated server, and compares
the pre-checkpoint history and continuation. It records a scoped rerun,
per-camera pixel errors, and original/reconstructed side-by-side camera videos.
Exact sampled state matching is required for acceptance; pixel identity is
reported but is not an acceptance criterion.

Run capture and replay in separate processes on dedicated checkpoint-enabled,
GPU-rendered CARLA servers. Both commands reload their server. Set the matching
CARLA Python egg and worktree first. The capture command reports the anchor ID:

```sh
python scripts/probe_feedback_multicamera_checkpoint.py capture --port 51000 --tm-port 10100 \
  --output /tmp/multicamera-source-new
python scripts/probe_feedback_multicamera_checkpoint.py replay --port 52000 --tm-port 10200 \
  --feedback-data /tmp/multicamera-source-new/feedback_data --anchor ANCHOR_ID \
  --output /tmp/multicamera-replay-new
```

The experimental guard is limited to the exact two-camera configuration and is
not used by the production VAD launcher. Four other VAD cameras, IMU, GNSS,
speed input, sensor internals, policy inference, temporal BEV, route-planner
state, ScenarioRunner, actor lifecycle changes and full-resolution images are
not restored or validated by this test.

The separate [navigation-sensor probe](README_navigation_checkpoint_probe.md)
extends this controlled setup with GNSS, IMU and a calculated speed value.

## Controlled result (2026-11-25)

A fresh-server replay compared 230 frames per camera, including ten frames
before the checkpoint. The checkpoint boundary and sampled vehicle, control and
traffic-light state matched exactly across the whole sequence. Neither camera
had byte-identical RGB frames: mean absolute component error on a 0–255 scale
was 0.358 for the front and 0.365 for the front-left camera. Both side-by-side
videos begin with the ten pre-checkpoint frames. This result does not establish
that those frames recreate the policy's hidden model state.
