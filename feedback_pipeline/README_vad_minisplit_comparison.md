# VAD minisplit and live-input comparison

This diagnostic compares the local prepared mini validation metadata with the
live `VadAgent` and the base VAD configuration. `compare_vad_minisplit_inputs.py`
reads a trusted local mini pickle, compares the camera matrices for the first
sample of each route, and sends one decoded mini image through the actual
open-loop and live preprocessing transforms. The live BGRA input in this
same-image test is synthesized from the decoded mini image; it is not a paired
CARLA capture. It does not modify either pipeline.

## Findings

- The mini metadata contains 2,295 samples across ten routes. The six camera
  names and order match the live agent. For the first sample of each route,
  `lidar2img` matrices match the agent's hard-coded matrices within 4.7e-6
  maximum absolute element error. The dataset uses `LIDAR_TOP` geometry to
  construct these transforms, but this VAD configuration has `use_lidar=False`;
  the transform does not imply that live LiDAR points are required.
- The mini loader decodes JPEGs as BGR and `NormalizeMultiviewImage` with
  `to_rgb=True` swaps them to RGB. The live agent first converts CARLA BGRA to
  RGB, and the same normalizer swaps it again. Thus the normalized channel
  order is reversed between the two paths for equivalent physical pixels.
  On the tested image, the mean absolute pre-resize normalized component
  difference was 0.0399 and the maximum was 4.148.
- The open-loop test pipeline normalizes, scales by 0.8, then pads to a multiple
  of 32. The live inference pipeline normalizes and pads before scaling, then
  pads again. A 900×1600 image consequently produces 736×1280 in the former
  and 768×1280 in the latter.
- The mini conversion creates `ego_translation`, speed, acceleration and
  rotation-rate features; the live agent forms its `can_bus` from GPS, speed and
  IMU. Both paths use the navigation command. Their inputs are not necessarily
  identical even for similar driving scenes.
- The dataset code assigns `ego_accel[2:4]` to the two acceleration entries in
  `ego_lcf_feat`. For a three-component acceleration vector, NumPy broadcasts the
  single z component into both entries. The live agent computes x/y instead.
  For this base configuration, `ego_lcf_feat_idx=None`, and the live collector
  also omits `ego_lcf_feat`, so this mismatch is not used by the configured VAD
  head. It should not be generalized to other configurations.
- The model runs in video-test mode and retains `prev_bev`, previous position,
  angle and scene token. The training dataset's four-frame queue uses a default
  five-sample interval and randomly drops one prior candidate; its metadata
  labels frames at `frame_idx/10`. The live agent calls inference at 20 Hz.
  The test pipeline prepares one sample at a time and the model manages its own
  recurrent state; the training queue length alone is not a sufficient warm-up
  or snapshot specification.

## Effect on real VAD outputs

The optional `--compare-openloop-preprocessing` mode of
`probe_vad_recorded_observations.py` keeps the 14 original six-camera
observations, recorded route targets and prior controls fixed and cold-starts
VAD for each variant. It compares the current live preprocessing with a channel
change alone, removal of the early pad alone, and both changes together. At one
recorded frame (975), each variant changed brake from 0 to 1 relative to the
live-preprocessing cold replay. Across all six trajectory modes and the entire
window, the largest coordinate changes were 1.424 m for channels, 1.061 m for
padding, and 1.268 m for both. These are sensitivity measurements on one
teacher-forced window, not a driving-score or safety comparison.

The earlier historical-versus-cold-replay discrepancy cannot be attributed to
these open-loop/live differences: both that historical recording and the cold
replay used the live path. Missing original temporal BEV, PID and planner state,
plus unverified historical environment/config identity, remain confounders.
The original VAD rollout keeps its existing live preprocessing. Training data
should instead be exported to match the open-loop dataset conventions. VAD
hidden-state reproduction is not required for a PDM-Lite continuation. See
[the controlled takeover and camera preview](README_pdm_checkpoint_takeover.md).

## Reproduce

Use the local matching Python environment and compiled `mmcv` extensions:

```sh
python scripts/compare_vad_minisplit_inputs.py \
  --mini-info /path/to/data/infos/b2d_infos_val.pkl \
  --dataset-root /path/to/data/bench2drive \
  --agent /path/to/leaderboard/team_code/vad_b2d_agent.py \
  --report /tmp/vad-input-comparison-new.json
```

To run the model sensitivity experiment, use the command in
`README_vad_observation_probe.md` with `--compare-openloop-preprocessing`.
