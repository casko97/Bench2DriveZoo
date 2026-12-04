# Controlled Traffic Manager settings prefix

This experiment extends the controlled lifecycle-and-speed projection with four Traffic Manager calls observed in the earlier Town02 benchmark trace: `update_vehicle_lights`, `vehicle_lane_offset`, `ignore_lights_percentage` and `ignore_signs_percentage`. The source harness explicitly issues these calls; it does not intercept the benchmark's calls or reproduce their original timing. The separate `controlled_tm_settings_journal.py` format delegates lifecycle and speed validation to the existing projectors, then validates setting arguments, Python-visible returns and live actor mappings. It accepts a restricted per-tick order: lifecycle operations, then these settings, then speed updates. Unsupported order or values are rejected, and the journal remains marked as not replayable benchmark data.

With `--include-settings`, `probe_recorded_tm_lifecycle_speed_prefix.py` records a 21-tick controlled prefix containing a spawn, a destruction, 27 road-speed calls and eight settings calls: two of each supported setting. It then recreates the declared scene in a fresh episode, replays the projected operations with new actor IDs and compares sampled prefix state. Prefix sampling includes vehicle-light states in addition to vehicle physics, TM controls, traffic-light state, weather and provider values. At the matching boundary, the probe restores the limited road/provider state and compares an 80-tick moving continuation with real TM. Vehicle-light states are not included in that continuation comparison.

On 2026-12-04 the run at `outputs/feedback_closed_loop/recorded_tm_settings_lights_prefix_20261204/` matched all sampled prefix frames, including vehicle-light states, and matched the sampled 80-frame continuation. The initial traffic actor showed sampled light states 1 and 9; the replacement showed state 1. The source and replay observations independently reprojected to the same journal. The expert and surviving traffic vehicle moved about 4.13 m and 3.19 m between the first and last continuation samples; minimum sampled center distance was about 9.47 m. The `None` return from each TM settings call is only a Python-visible return, not proof of hidden TM state or a server-side acknowledgement.

This is a single controlled, sensor-free scene. The manually selected settings and event ordering are not evidence that the benchmark's concurrent worker operations can be replayed. Initial setup, direct and batch benchmark operations, arbitrary TM settings, sensor queues, collisions, VAD/PDM, full ScenarioRunner state and external mutation are outside the format. Matching sampled values does not establish a complete simulator checkpoint, and the production guard remains in effect.

Configure `PYTHONPATH` with local ScenarioRunner, the CARLA branch's `checkpoint-workspace/scripts`, `PythonAPI/examples`, Python agents and matching CARLA egg. Start a dedicated rendered checkpoint-enabled server with `-CheckpointFixedNoSleep`, then run:

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --confirm-dedicated-server --output-dir /path/to/new-output
```

The probe reloads the world, freezes props, creates and destroys actors, drives the simulation and attempts cleanup. Check the report and saved observations; process success alone does not assert suffix equality.
