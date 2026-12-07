# Controlled VAD continuation with reactive traffic

The recorded lifecycle and road-speed probe accepts `--vad-checkpoint` together
with `--record-vad-cameras`, `--record-navigation` and the reactive batch-road
options. It warms the real VAD agent on the 21 scripted prefix observations,
then uses its decisions for the continuation. A synthetic route is constructed
from the ego's location. Each inference reads the PNGs and navigation sample
for the current world frame and must finish before the next tick. The bridge
converts BGR PNGs to BGRA as in the other controlled VAD source probe.

The first 20 proposed warm-up actions are not applied: the planned scripted
actions drive the prefix, and those actual actions replace the proposals in
VAD's previous-control cache. Its temporal and PID state have nevertheless been
warmed on that scripted trajectory and predicted controls. At the final prefix
frame, the predicted action starts the VAD continuation. Every subsequent
observation produces the next action. The decision log includes frame IDs,
model outputs, and the exact controls applied to the continuation. The fresh
episode replays these controls; it does not rerun or restore VAD.

This is a controlled synthetic route, actor lifecycle, partial provider batch,
and road behavior. The prefix is not a native simulator checkpoint or a VAD
rollout; the sensor speed is sampled synchronously rather than by the
leaderboard's threaded speedometer. There is no benchmark trigger, full
ScenarioRunner state, PDM continuation, or training data in this experiment.
Pixel-identical rendering is not assumed. The six-camera and navigation audits
must be run separately; the state comparison alone does not validate images.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-vad-cameras --record-navigation --suffix-frames 60 \
  --vad-checkpoint /path/to/vad_b2d_base.pth --confirm-dedicated-server \
  --output-dir /path/to/run
python scripts/compare_controlled_navigation.py --run-dir /path/to/run \
  --output /path/to/run/navigation_comparison.json
python scripts/compare_vad_camera_reconstruction.py --run-dir /path/to/run \
  --video /path/to/run/six_camera_source_vs_replay.mp4 --output /path/to/run/camera_comparison.json
```

Use the matching CARLA egg, ScenarioRunner, checkpoint workspace scripts, VAD
environment and compiled MMCV extensions, and a dedicated rendered server. The
probe reloads the world and spawns and destroys actors and sensors.

## Controlled result on 2026-12-07

In `outputs/feedback_closed_loop/vad_tm_reconstruction_20261207/`, the agent
processed 21 scripted prefix observations, then drove 60 ticks (3 seconds).
The saved action log passed the preceding-frame alignment check. The ego moved
9.29 m between its first and last continuation samples. On reconstruction
from a fresh world and replay of the saved controls, all sampled prefix and
continuation states, traffic controls, road behavior and provider observations
matched exactly. The sampled auxiliary batch actor also matched. GNSS, IMU and
sampled speed were identical across all 81 observations. These findings are
for this one controlled scenario, not a guarantee of general determinism.

The audit decoded and digest-checked all 972 source and replay images. The
per-camera mean absolute RGB error was 0.367–4.362 on a 0–255 scale; none of
the corresponding images was pixel-identical. Camera timestamps and poses
matched. The output contains these PNGs, a side-by-side video, the route and
model decisions, and separate navigation and camera audits. Matching sampled
physics does not imply pixel-identical rendering.
