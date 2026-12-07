# Seeded navigation observations with six VAD cameras

`--record-navigation` extends the controlled six-camera TM reconstruction
with one attached GNSS sensor, one attached IMU and a synchronous calculation
of ego forward speed. It requires `--record-vad-cameras`. The probe checks the
static VAD navigation sensor mounts and speedometer frequency against the
local CARLA branch's controlled navigation configuration. The GNSS/IMU noise
magnitudes match the local leaderboard wrapper; noise seeds are 0 and 1, as in
the feedback launcher's default seed patch. Both sensors use `sensor_tick=0.0`:
the local wrapper does not apply the agent's declared GNSS/IMU tick settings.
The VAD source digest, declared sensor specs, actual sensor attributes and
controlled configuration are recorded with the run.

Each sensor's callback is retained in a bounded history by reported frame ID.
For each camera frame, the probe waits for matching GNSS and IMU measurements,
records their values, timestamps and transforms, and samples ego forward speed.
It also calculates forward speed from the corresponding CARLA world snapshot.
Conflicting target-frame sensor values, missing data, non-finite values or
history overflow fail the capture. The synchronous speed projection uses the
same formula as the leaderboard speedometer, but it does not reproduce that
pseudo-sensor's separate sampling thread or timing. Frame checks and actor API
reads do not prove an atomic simulator snapshot; no sensor internals are saved.

`compare_controlled_navigation.py` checks the source/replay navigation frames
against their camera manifests and each other, then reports componentwise GNSS,
IMU and speed differences, sensor timestamp differences from world time, and
speed differences from the snapshot projection. It also reports whether the
results fall within tolerances from the earlier controlled navigation probe;
those tolerances are not a training-readiness or policy-safety decision. The
separate six-camera comparator verifies image digests and creates the montage.

The scene remains synthetic: the expert uses scripted control, and the road
behavior and batch actor are restricted controlled experiments. It does not
run VAD or PDM, reconstruct a triggered Bench2Drive event, restore a complete
sensor/ScenarioRunner state, or generate dataset labels.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-vad-cameras --record-navigation --suffix-frames 60 --confirm-dedicated-server \
  --output-dir /path/to/run
python scripts/compare_controlled_navigation.py --run-dir /path/to/run \
  --output /path/to/run/navigation_comparison.json
python scripts/compare_vad_camera_reconstruction.py --run-dir /path/to/run \
  --video /path/to/run/six_camera_source_vs_replay.mp4 --output /path/to/run/camera_comparison.json
```

Use a dedicated GPU-rendered checkpoint-enabled server, with ScenarioRunner,
the matching CARLA egg and CARLA's checkpoint workspace scripts on
`PYTHONPATH`. The probe reloads the world, spawns and destroys actors and
sensors, changes settings and attempts cleanup.

## Controlled result on 2026-12-07

The rendered run at
`outputs/feedback_closed_loop/vad_six_navigation_reconstruction_20261207/`
recorded 21 prefix and 60 continuation frames in each episode. GNSS, IMU,
calculated speed and camera manifests had matching reported frame IDs and
phases. All GNSS, IMU and sampled-speed components matched exactly across the
source and fresh-world replay; sensor timestamps matched sampled world time,
sensor poses matched across episodes, and the sampled speed matched the world
snapshot's forward projection. The largest observed source speed was about
1.61 m/s. These observations met the earlier controlled probe's componentwise
tolerances.

The sampled prefix and continuation physics and controls also matched. The
separate camera audit verified and decoded all 972 target PNGs; no camera
source/replay pair was pixel-identical. Per-camera mean absolute RGB differences
ranged from 0.331 to 3.846 on a 0–255 scale. The full-resolution PNGs, navigation
JSON, reports and a six-camera H.264 montage are in the output directory. This
is one controlled run and does not establish a general reconstruction or
training-readiness guarantee.
