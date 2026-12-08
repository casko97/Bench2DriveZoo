# Selecting a benchmark route from prior VAD results

`scripts/prepare_feedback_route.py` extracts exactly one route from a supplied
Bench2Drive routes XML and checks that its ID, town and scenario agree with at least one
record in the supplied VAD results. The selected route retains its benchmark
waypoints, scenario and weather. A JSON report records SHA-256 hashes for both
inputs and the selected XML, plus the matching historical collision and lane
infractions. The command refuses to overwrite an existing output or report.
Historical results guide route selection; they do not predict the outcome on a
different simulator build or prove that an event can be reconstructed.

For the 2026-11-26 experiment we selected route `28048`, `T_Junction_1` in
Town02, from `bench2drive220.xml` and the repository's `analysis/VAD.json`.
The published result completed the route in 16 simulated seconds and recorded
a vehicle collision around the middle of its waypoint sequence. A mid-route
event may leave enough time to collect both pre-event and post-event frames.
The route was not altered to force a collision.

For slow source-built servers, `B2D_EVALUATOR_TIMEOUT_SECONDS` optionally
overrides the evaluator's timeout in seconds. The upstream evaluator retries
server setup after a timeout; the same value also controls its agent watchdog,
so choose it to allow model initialization and inference. With the variable
unset, the upstream default is unchanged.

```sh
python scripts/prepare_feedback_route.py \
  --routes /path/to/Bench2Drive/leaderboard/data/bench2drive220.xml \
  --results analysis/VAD.json --route-id 28048 \
  --output /tmp/feedback-route-28048.xml --report /tmp/feedback-route-28048.json
FEEDBACK_RANDOM_SEED=0 TRAFFIC_MANAGER_SEED=0 CARLA_SENSOR_NOISE_SEED=0 \
  FEEDBACK_WINDOW_CONFIG=/path/to/window-config.json SUSTAINED_COLLISION_FRAMES=0 \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --routes /tmp/feedback-route-28048.xml
```

The experiment uses a dedicated local source-built CARLA server, 2.5 seconds
of pre-trigger and two seconds of post-trigger window history, and disables the
launcher's early collision stop. Bench2Drive may still end a route for other
reasons; an incomplete window remains failed. If a complete window is captured,
`scripts/analyze_feedback_controls.py` compares the VAD command at each frame
with the next frame's observed control. This does not enable the unsupported
production checkpoint backend, restore ScenarioRunner state, or produce a
PDM-Lite branch.

In the 2026-11-26 seeded run, VAD completed route `28048` without a collision
or lane trigger and the window recorder reported zero drops. Consequently,
there is no event window or command-alignment report for this run. The
benchmark did record a red-light infraction at frame 7338, but red-light events
are not currently supported as feedback triggers. The server also logged 47 failed
traffic-spawn attempts, so the traffic conditions cannot be assumed to match
the historical run. The route selection and the result are retained with the
run's output artifacts.
