# Six VAD RGB cameras in the controlled TM reconstruction

With `--record-vad-cameras`, `probe_recorded_tm_lifecycle_speed_prefix.py`
attaches the six RGB cameras defined by `VadAgent.sensors` to the controlled
expert in both source and fresh-world replay episodes. Their static VAD poses,
1600×900 dimensions and fields of view are read from the agent source; the
probe records its SHA-256 digest and checks the spawned camera attributes in
both episodes. The camera interval is 0.0, matching the VAD camera's default.
The rig is mutually exclusive with the existing two-camera option and requires
`--batch-road-reactive`.

Each camera writes PNGs through a bounded queue. To avoid overrunning the
full-resolution writers, the tick owner waits for all six target images to be
written before advancing. The manifest records reported frame IDs, simulation
times, per-image digests and CARLA's image timestamp and transform metadata.
Missing, conflicting or dropped frames fail the capture. The probe recreates
sensors in the fresh episode; it does not restore sensor internals. Backpressure
and sensor creation can affect timing.

`scripts/compare_vad_camera_reconstruction.py` requires a completed run whose
sampled prefix and continuation states matched, verifies the two camera
configurations and frame sequences, then reads, hashes and decodes each
1600×900 PNG. It reports per-camera source/replay RGB mean absolute error,
image-timestamp differences against the sampled world time, and source/replay
image pose differences. Its H.264 montage shows the source's six cameras above
the replay's six cameras, with each image resized only for display. Pixel
statistics use the full-size PNGs before resizing and annotation.

This is a controlled synthetic ego and road scene with a scripted prefix,
partially successful provider batch and live TM vehicles. It does not run VAD
or PDM, capture a real Bench2Drive event, restore a complete sensor or
simulator checkpoint, or produce training-ready open-loop records. Camera
metadata and equal sampled physics do not prove equality of hidden state or
pixel-perfect rendering. The normal benchmark checkpoint guard remains active.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-vad-cameras --suffix-frames 60 --confirm-dedicated-server --output-dir /path/to/run
python scripts/compare_vad_camera_reconstruction.py --run-dir /path/to/run \
  --video /path/to/run/six_camera_source_vs_replay.mp4 --output /path/to/run/camera_comparison.json
```

Use a dedicated GPU-rendered checkpoint-enabled server, with ScenarioRunner,
the matching CARLA egg and CARLA's checkpoint workspace scripts on
`PYTHONPATH`. The probe reloads the world, spawns and destroys actors and
sensors, changes settings and attempts cleanup.

## Controlled result on 2026-12-07

The rendered run at `outputs/feedback_closed_loop/vad_six_tm_reconstruction_20261207/`
saved 21 prefix and 60 continuation observations per camera in each episode.
The 21 prefix observations span one second, and the 60 subsequent ticks span
three seconds. This is a scripted prefix boundary, not a trigger-selected
benchmark checkpoint. The sampled prefix and continuation physics, controls,
road-speed requests and provider state matched; the batch-created TM actor
was included in that comparison. All 972 target PNGs were digest-verified and
decoded at 1600×900. There were no duplicate target callbacks in either episode,
and the spawned cameras' reported attributes matched the requested VAD rig.

For every view, the reported image timestamp matched its sampled world time,
and source/replay image locations and orientation basis vectors matched exactly.
No corresponding source/replay image was pixel-identical. Per-camera mean
absolute RGB errors, on a 0–255 scale, were 6.312 (`CAM_FRONT`), 5.765
(`CAM_FRONT_LEFT`), 4.750 (`CAM_FRONT_RIGHT`), 7.266 (`CAM_BACK`), 4.779
(`CAM_BACK_LEFT`) and 3.877 (`CAM_BACK_RIGHT`). These are measured rendering
differences, not a model-input acceptance threshold. The 81-frame
`six_camera_source_vs_replay.mp4` montage was decoded successfully; the
full-resolution images remain in the source and replay camera directories.
This single run does not establish a general accuracy bound or validate a
triggered VAD/PDM comparison.
