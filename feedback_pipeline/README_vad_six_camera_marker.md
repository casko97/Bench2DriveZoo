# Six VAD camera frame-marker test

`scripts/probe_vad_six_camera_marker.py` reads the static RGB sensor list from
`team_code/vad_b2d_agent.py` without importing the VAD model. It validates the
six camera names and order and records a SHA-256 digest of the agent source.
The controlled test uses their VAD mounting poses, 1600×900 dimensions and
fields of view: 110° for `CAM_BACK` and 70° for the other five cameras. VAD's
camera definitions do not specify a sensor tick; this probe explicitly uses
CARLA's `0.0` camera interval. The test checks the spawned camera actors'
reported dimensions, field of view and interval against the configuration.

The synchronous Town02 scene uses one physics-disabled camera parent and six
physics-disabled red vehicle markers. Each marker is positioned ahead of a
camera and moves between two positions, following a fixed pseudorandom binary
sequence. The camera parent follows a scripted turning arc. Its pose and the
six marker poses are applied in one acknowledged batch before each tick; the
probe checks the observed parent and marker positions. It records full-size
PNG callbacks, image metadata and sampled sensor transforms for all six views.
The parent and markers do not run VAD, a driving policy or vehicle physics.

The probe waits for each camera's reported frame ID and for the bounded PNG
writers to finish each frame. Missing or conflicting target callbacks, queue
overflow, write errors and incomplete images fail the capture. Backpressure
can affect wall-clock scheduling; it does not establish an atomic snapshot.
Full-size PNGs are verified against their recorded digests and decoded. For the
visual classification only, each view is resized to 480×270 and calibrated
from six frames at each marker position. A red-pixel difference mask is used to
classify the next 24 frames in each view. Markers may appear in more than one
camera, so a correct binary classification does not isolate a particular actor.
The six-panel H.264 montage shows the actual camera images and classifications.

On 2026-12-07, three successful runs with sequence seeds 42, 43 and 44 are at
`outputs/feedback_closed_loop/vad_six_camera_marker_v2_20261207/`,
`outputs/feedback_closed_loop/vad_six_camera_marker_seed43_20261207/` and
`outputs/feedback_closed_loop/vad_six_camera_marker_attributes_20261207/`.
Each saved 36 images per camera. All six cameras classified all 24 scored
frames correctly in each run, with no ambiguous scored frames or duplicate
target callbacks. Reported image timestamps and sampled sensor transforms
matched the sampled world and actor values exactly. In the final run, the
largest component error between reported camera location and the location
composed from the sampled parent pose and VAD mounting offset was 1.77×10⁻⁵ m;
the largest orientation-basis component error was 7.99×10⁻⁷. The parent moved
about 3.49 m and changed yaw by 14° between the first and last samples. The
final run additionally checked all spawned sensor attributes. Each run has a
`six_camera_marker.mp4` montage; the target PNGs total 216 per run.

The initial attempt at
`outputs/feedback_closed_loop/vad_six_camera_marker_20261207/` was rejected
when the full-resolution image writer queues filled. The successful runs used
per-frame writer backpressure. These are three marker sequences in one
controlled scene, not source/reconstructed policy rollouts. They do not prove
that the simulator frame-label change caused the results or validate VAD model
preprocessing, GNSS, IMU, the speedometer, sensor internals, scenario-worker
concurrency, actor labels or a complete event checkpoint. These recordings are
not training-ready dataset records.

```sh
python scripts/probe_vad_six_camera_marker.py --port 36000 --sequence-seed 44 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

Start a dedicated GPU-rendered checkpoint-enabled CARLA server and set
`PYTHONPATH` to the matching CARLA egg. The probe reloads Town02, changes world
settings, spawns and moves vehicles and sensors and attempts cleanup. Use only a
server reserved for this probe.
