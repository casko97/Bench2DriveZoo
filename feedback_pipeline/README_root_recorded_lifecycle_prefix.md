# Controlled route root with a recorded lifecycle prefix

`scripts/probe_root_recorded_lifecycle_prefix.py` combines the controlled route root and lifecycle-road adapter with the restricted lifecycle-plus-speed journal. On the source, the manually assembled root runs the triggerer, road subset, scenario sequence and criterion. The harness explicitly spawns a second traffic actor and later unregisters and destroys the first, updating the provider and road membership before each root tick. Lifecycle and road-speed calls are recorded in the same journal, before each acknowledged expert-control batch and world tick. The first root tick is inert for the road while the provider refreshes.

The target is a fresh episode. It replays the projected operations and compares actor and provider samples at each tick. The target root is not run during that replay: at the boundary the harness restores the supported triggerer, road membership and adapter, provider cache, scenario sequence, distance and timeout nodes, criterion and root state. Both roots then run before each of 80 world steps with the same scripted ego controls.

The probe also writes `source_root_observations.json`. It validates each sampled root status and adapter request against the projected journal's ordered active actors and speed calls, including the deliberately inert first road tick. This checks consistency of the harness's observations; it cannot detect mutations outside the recorded operation paths.

A further run on 2026-12-08, `outputs/feedback_closed_loop/root_lifecycle_evidence_retry_20261208/`, verified that the root was running for all 60 prefix ticks, with two road actors on ticks 6–12 and only `traffic_new` at the boundary. All 66 observed speed requests agreed with the journal. The 60 prefix samples and the compared root, road, provider and physics observations in all 80 continuation ticks matched.

In the Town02 run on 2026-12-08, `outputs/feedback_closed_loop/root_lifecycle_prefix_clean_20261208/`, all 60 sampled prefix states matched. The journal includes one spawn, one destruction and 66 road-speed calls, and source and replay captures independently project to the same journal. The 80 continuation samples matched for triggerer, vehicle physics, provider cache, scenario sequence, criterion and root status, and for background-road observations. Both branches emitted the controlled timeout criterion event at continuation frame 24. This is a deliberately constructed event, not a benchmark infraction. The expert moved about 6.07 m during the continuation.

The experiment manually synchronizes lifecycle, provider registration and synthetic road membership. It does not capture an actual Bench2Drive scenario worker, the full BackgroundBehavior, arbitrary Traffic Manager operations or internals, sensors, VAD/PDM state, or collisions. Exact sampled values do not prove equality of hidden state. Production checkpointing remains guarded; this is not evidence that an arbitrary benchmark event can be reconstructed.

Configure the local ScenarioRunner, leaderboard, checkpoint workspace scripts, CARLA Python agents and matching CARLA egg on `PYTHONPATH`, then run on a dedicated checkpoint-enabled server:

```sh
python scripts/probe_root_recorded_lifecycle_prefix.py --port 38000 --tm-port 8800 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

The probe reloads the world, creates and destroys actors, and drives the simulator. Inspect `report.json` and the saved source and replay observations; a completed process alone does not establish equivalence.
