# Controlled camera and navigation checkpoint probe

`probe_feedback_navigation_checkpoint.py` extends the controlled two-camera
feedback test with an attached GNSS sensor, an attached IMU and a calculated
forward-speed value. The experiment uses the local VAD agent's GNSS/IMU
mounting point and the leaderboard wrapper's noise magnitudes. GNSS noise seed
is 0 and IMU noise seed is 1, matching the default feedback-launcher seed patch.
The local wrapper does not apply the agent's declared GNSS/IMU `sensor_tick`
fields, so this test explicitly uses CARLA's per-tick setting (`0.0`). Speed is
the same forward-velocity projection as the leaderboard's speedometer, sampled
synchronously; it is not the leaderboard's threaded pseudo-sensor.

The trigger and feedback window store two reduced-resolution ego RGB cameras,
frame-aligned GNSS, IMU, speed, applied controls and sampled simulator state. A
separate replay process reconstructs the saved experimental sensor suite and
compares ten pre-checkpoint history frames, the checkpoint and the continuation.
The rerun is accepted only when sampled simulator state is exact and the
navigation observations are within the following componentwise tolerances:

- GPS latitude and longitude: 1e-9 degrees; altitude: 1e-4 meters.
- IMU acceleration: 1e-5 m/s²; gyroscope and compass: 1e-5 radians/s and radians.
- Forward speed: 1e-5 m/s.

Camera image error is reported but pixel identity is not required. Both cameras
are reduced to 640×360, and the test still uses a synthetic trigger and manual
controls. Sensor internal state, model state, policy inference, the remaining
four VAD cameras, full-resolution images, ScenarioRunner and actor lifecycle
changes remain outside this test. The ordinary checkpoint guard and VAD
launcher still reject experimental sensors.

Run each command against its own dedicated GPU-rendered checkpoint server;
the commands reload and modify the world:

```sh
python scripts/probe_feedback_navigation_checkpoint.py capture --port 53000 --tm-port 10300 \
  --output /tmp/navigation-source-new
python scripts/probe_feedback_navigation_checkpoint.py replay --port 54000 --tm-port 10400 \
  --feedback-data /tmp/navigation-source-new/feedback_data --anchor ANCHOR_ID \
  --output /tmp/navigation-replay-new
```

## Controlled result (2026-11-25)

A separate-process replay on a fresh server compared 230 frames, including ten
pre-checkpoint frames. The checkpoint boundary, sampled vehicle/control/light
state, and every GNSS, IMU and calculated speed component matched exactly.
The accepted validation also records the stated tolerances. Camera frames were
not byte-identical: mean absolute RGB component error on a 0–255 scale was
0.355 for front and 0.381 for front-left. This is one controlled run; it does
not prove recovery of sensor internals, the threaded speedometer, or model state.
