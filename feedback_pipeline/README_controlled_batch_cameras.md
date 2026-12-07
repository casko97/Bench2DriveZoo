# Cameras in the controlled batch and TM reconstruction

With `--record-cameras`, the controlled batch-road-reactive probe attaches two
640×360 CARLA RGB sensors to the manually controlled expert: a front view and
an overhead view. It creates fresh sensors in each episode, warms them up for
five ticks before the prefix, and then waits for each target frame reported by
both sensors before advancing. The source and reconstructed episodes use
the same sensor configuration and warm-up. These are actual images captured by
CARLA, not pose-based renderings of a trace.

Each sensor callback queues an image for a bounded asynchronous PNG writer.
The manifest lists the simulation frame, elapsed time, prefix/continuation
phase, relative image path and SHA-256 digest. The capture fails on missing
frames, queue overflow, write errors or conflicting image data for duplicate
callbacks. Multiple callbacks carrying the same frame and identical raw data
are counted in the manifest; the first is retained. The capture does not save
sensor internal state, and matching a reported frame ID does not independently
prove when the pixels were captured. It does not prove that labels, timestamps or the
rest of a production scenario can be restored. Waiting for the sensors and
writing images may change execution timing.

`compare_controlled_camera_frames.py` verifies camera configuration, frame
sequence, relative timestamps and image digests, then writes a four-panel
source/reconstructed video and per-camera RGB mean absolute pixel errors. The
H.264 output uses `yuv420p` and fast-start metadata. Pixel differences are
measured from the PNGs before video encoding or labels. A comparison of images
is not a policy, collision or training-readiness evaluation.

In the local CARLA source, `PixelReader.h` reads `FCarlaEngine::GetFrameCounter()`
inside a render-thread command and assigns that value to the outgoing image.
That placement is a plausible contributor to ambiguous frame association when
the game and render threads progress differently; it is not yet a demonstrated
root cause. A controlled test with a game-thread frame marker or a simulator-side
change and rebuild is needed before treating reported IDs as independently
verified capture-time synchronization. Repeated callback images are retained
under the camera's `_duplicates` directory and summarized in `diagnostics.json`.

Use a dedicated GPU-rendered checkpoint-enabled server, with ScenarioRunner,
the matching CARLA egg and checkpoint-workspace scripts on `PYTHONPATH`:

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-cameras --suffix-frames 60 --confirm-dedicated-server --output-dir /path/to/run
python scripts/compare_controlled_camera_frames.py --source /path/to/run/source_cameras \
  --replay /path/to/run/replay_cameras --video /path/to/run/source_vs_replay.mp4 \
  --output /path/to/run/camera_comparison.json
```

The setup and route are controlled and synthetic. The recorded prefix contains
one partially successful provider batch and live TM road traffic, not a
Bench2Drive event, VAD rollout, PDM continuation or portable simulator
checkpoint. The CARLA production sensor and scenario checkpoint guard remains
in place.

## Controlled results and remaining frame-label issue

On 2026-12-07 a short rendered run at
`outputs/feedback_closed_loop/batch_road_camera_sync_v2_20261207/` recorded
21 prefix and six continuation images per camera in each episode. The sampled
physics and controls matched between source and replay. The camera comparison
matched reported frame sequences and decoded all PNGs; mean absolute RGB error
was 2.54 for the front view and 0.175 for the overhead view on a 0–255 scale.
No frame was pixel-identical. Its side-by-side video is `source_vs_replay.mp4`.
This run used `sensor_tick=0.0`; its matching reported IDs do not independently
validate capture-time alignment.

Longer 60-tick continuation attempts with both `sensor_tick=0.0` and `0.05`
were rejected because an overhead sensor produced two different images with
the same reported target frame. The diagnostic run retained both images under
`outputs/feedback_closed_loop/batch_road_camera_diagnostics_20261207/replay_cameras/`.
For reported frame 125970, the two decoded RGB images differed by a mean of
1.73 intensity levels, with a maximum channel difference of 97; roughly
190,259 of 230,400 pixels differed. `overhead_frame_125970_conflict.png` shows
both callbacks and an amplified difference. The source camera frames had no
conflicting targets, and all target IDs were received in both episodes. The
replay prefix's sampled physics matched before the camera conflict was detected;
the longer camera comparison is not accepted. The fixed sensor interval did
not eliminate this ambiguity. The earlier failed unsynchronized run also had a
missing first camera frame and a missing front-camera target.

## Experimental CARLA enqueue-frame label

The local CARLA `deterministic-cpt` branch has an experimental change in
`Unreal/CarlaUE4/Plugins/Carla/Source/Carla/Sensor/PixelReader.h`: it reads the
frame counter when the camera capture is queued and passes that value into the
render command, rather than reading the counter later on the render thread.
The local editor target was rebuilt. This changes the image frame label only;
image timestamp and sensor transform construction remain separate questions.
It is not a complete sensor checkpoint or proof that pixels correspond to the
labelled simulator state.

Two controlled rendered runs on 2026-12-07 used that rebuilt server:
`outputs/feedback_closed_loop/batch_road_camera_enqueue_frame_20261207/` and
`outputs/feedback_closed_loop/batch_road_camera_enqueue_frame_repeat_20261207/`.
Each recorded 21 prefix and 60 continuation frames per camera in both source
and fresh-world replay. Both runs reported all target IDs, no duplicate
callbacks for those IDs, and exact matching of the sampled prefix and
continuation physics and controls. The image audit verified and decoded all
648 target PNGs across the two runs. Mean absolute RGB errors for the first
run were 3.753 (front) and 0.025 (overhead) on the 0–255 scale; the repeat
produced 3.318 and 0.081. The videos are `source_vs_replay.mp4` in each run.

The earlier unmodified build produced conflicting overhead callbacks in longer
runs; these two rebuilt-server runs did not. This is encouraging evidence for
the frame-label hypothesis, not a controlled statistical comparison or proof of
capture-time alignment. The episodes used one controlled scene and seed. Sensor
metadata timing, additional cameras, other scenarios, and the full benchmark
remain unvalidated; matching reported IDs and sampled states cannot establish
hidden simulator or sensor state.

A separate [visual marker test](README_camera_frame_marker.md) now checks
reported overhead frame IDs against a moving marker in a stationary-camera
scene, and compares timestamps and stationary sensor transforms. Its scoped
result does not validate capture-time alignment in the batch-road scene.
