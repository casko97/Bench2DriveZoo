# Controlled visual test of camera frame labels

`scripts/probe_camera_frame_marker.py` uses a dedicated synchronous Town02
world with a stationary camera parent and a second vehicle as a visual marker.
On each tick it submits a batched transform command placing the marker at one
of two known locations, checks CARLA's response and the observed actor position,
and records the front and overhead RGB callbacks and reported image metadata.
The two positions are separated laterally and remain visible in the overhead
view. The test uses six ticks at each position to calibrate image templates,
then a fixed pseudorandom 48-tick position sequence. It waits for the camera
callbacks corresponding to the world-reported tick before continuing.

`camera_marker_check.analyze` identifies pixels that differ between the two
reference images, classifies each later overhead image by proximity to the
references, and reports ambiguous frames, same-frame matches and comparisons
with adjacent sequence positions. It does not choose a better lag and silently
relabel frames. This test checks a visible, externally commanded marker rather
than using the camera frame number as its only evidence. The output contains
PNG images, a per-tick command and observed-state timeline, measurement
metadata, the classifier report, and a labelled H.264 marker video.

The optional `capture_metadata=True` mode of `ControlledCameraCapture` stores
CARLA's image timestamp and transform with the image in the manifest. The probe
compares them to the world's sampled elapsed time and the sensor actor's
sampled transform for the reported frame. Those actor API reads are not an
atomic server-side snapshot. In the default case the camera is stationary;
matching transforms there cannot establish correctness for a moving camera. Conflicting
same-frame pixels or metadata fail the capture rather than being selected
silently. Camera capture and annotation can affect timing.

On 2026-12-07, using the locally rebuilt CARLA `deterministic-cpt` branch at
`c033a71`, the rendered run at
`outputs/feedback_closed_loop/camera_visual_marker_20261207/` recorded 60
frames per camera. All 48 scored overhead frames were unambiguous and matched
the position commanded for that reported frame; comparisons at offsets of one
to three frames matched 23–26 of the overlapping frames. The timestamp minus
sampled world elapsed time was zero for both sensors in all 60 observations;
their reported transform and the sampled sensor transform also matched exactly.
The video is `marker_observations.mp4` in the output directory. A second run
with marker-sequence seed 43 at
`outputs/feedback_closed_loop/camera_visual_marker_seed43_20261207/` also
matched all 48 scored frames, timestamps and sampled stationary transforms;
its offset comparisons matched 23–25 frames.

These are two sequences in one controlled scene. The stationary test does not
prove that the patch caused the result, and does not independently validate the front camera's pixel
content, moving-camera metadata, sensor internals or benchmark scenario state,
and does not establish a replayable event checkpoint.

```sh
python scripts/probe_camera_frame_marker.py --port 36000 --confirm-dedicated-server \
  --output-dir /path/to/new-output
```

Start a dedicated GPU-rendered checkpoint-enabled server and set `PYTHONPATH`
to the matching CARLA egg. The probe reloads Town02, changes world settings,
spawns and moves vehicles and sensors, and attempts cleanup. Use only a
server reserved for this probe.

## Moving-camera variant

`--moving-camera` moves the physics-disabled camera parent by a fixed distance
on every recorded tick, and applies the marker's selected position relative to
that parent in the same acknowledged command batch. The default step is 0.1 m
at a 0.05-second simulation step; `--step-distance` accepts positive values
up to 0.25 m. This is scripted teleportation, not vehicle dynamics or policy
control. The image classifier restricts its calibrated difference mask to red
marker pixels to reduce the influence of the moving background. The probe also
computes each camera's expected location from the observed level parent pose
and its configured sensor offset, and compares it with the image metadata.
Parent position is checked against the commanded position on each tick.

Two 2026-12-07 runs used marker-sequence seeds 42 and 43 at
`outputs/feedback_closed_loop/camera_moving_marker_20261207/` and
`outputs/feedback_closed_loop/camera_moving_marker_seed43_20261207/`. Each
recorded 60 images per camera, with the parent moving about 5.90 m between the
first and last samples. All 48 scored overhead frames in each sequence were
unambiguous and matched the marker position commanded for that reported frame.
The image timestamps and sensor transforms exactly matched the sampled world
and sensor actor values. In the seed-43 run, the maximum component error
between each reported image location and the location composed from the sampled
parent pose was approximately 2.45×10⁻⁷ m for the front camera and 4.90×10⁻⁷ m
for the overhead camera. The H.264 marker videos are in the output directories.

This test uses a level parent moving in a straight line, with no rotation,
vehicle physics, policy inference or concurrent benchmark worker. It validates
neither a turning camera nor synchronization under the full VAD sensor suite.
It does not prove that the simulator patch caused these results, or that a
Bench2Drive event can be reconstructed.

```sh
python scripts/probe_camera_frame_marker.py --port 36000 --moving-camera \
  --sequence-seed 43 --confirm-dedicated-server --output-dir /path/to/new-output
```

## Turning-camera variant

`--turn-degrees-per-tick` adds a scripted yaw change to the moving camera
parent and follows a corresponding circular arc. The marker is moved in the
same acknowledged batch so that its two positions remain fixed relative to the
turning parent. Its sampled position and yaw and the parent position and yaw
are checked against the commands. The test compares image metadata with both
the sampled sensor transform and the expected sensor location and orientation
composed from the sampled level parent pose and the sensor's mounting offset.
Orientation is compared using forward, right and up vectors, avoiding Euler
angle ambiguity for the downward-facing camera.

Three 2026-12-07 runs used 0.1 m and ±0.4 degrees per tick, with different
marker sequences, in `outputs/feedback_closed_loop/camera_turning_marker_20261207/`,
`outputs/feedback_closed_loop/camera_turning_marker_opposite_20261207/` and
`outputs/feedback_closed_loop/camera_turning_marker_yaw_check_20261207/`. Each
recorded 60 images per camera. Across each run's 48 scored overhead frames,
the visual marker matched the position commanded for its reported frame. Both
sensors' reported timestamps and sampled transforms matched exactly. The parent
moved about 5.86 m and changed yaw by 23.6 degrees between the first and last
samples. In the final positive-turn run, the maximum sampled parent and marker
yaw error against the command was 4.58×10⁻⁵ degrees; the maximum sensor-location
component error against the composed parent pose was 1.71×10⁻⁵ m, and the
maximum orientation-basis component error was 1.00×10⁻⁶. The run's
`marker_observations.mp4` is real CARLA overhead footage and was decoded after
encoding.

These are scripted, physics-disabled actor transforms in one scene, not a
vehicle following a route. The test checks the overhead image's marker content;
the front image is checked for metadata but not visual-marker placement.
It does not cover pitch or roll changes of the parent, the six VAD camera suite,
concurrent scenario workers, contact behavior, or a full benchmark checkpoint.

```sh
python scripts/probe_camera_frame_marker.py --port 36000 --moving-camera \
  --turn-degrees-per-tick 0.4 --sequence-seed 44 --confirm-dedicated-server \
  --output-dir /path/to/new-output
```
