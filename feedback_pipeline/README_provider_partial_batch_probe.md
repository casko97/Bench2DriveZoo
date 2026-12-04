# Controlled partial provider batch probe

`probe_provider_partial_batch.py` exercises the local ScenarioRunner `CarlaDataProvider.request_new_batch_actors` on a dedicated CARLA server. It occupies one spawn point and submits a two-command batch with one blocked and one free point, testing the failed command in each position with both `tick=False` and `tick=True`. `BatchClientProbe` temporarily proxies the provider's client to capture raw response IDs and errors as well as command transforms. `correlate_batch_responses` associates returned actor IDs with successful response indices and rejects ambiguous or inconsistent evidence. This proxy is only used in the dedicated probe; it adds reads and can affect timing.

On 2026-12-04 the final headless run at `outputs/feedback_closed_loop/provider_partial_batch_probe_20261204/report_v4.json` observed the intended one-failure/one-success response in all four cases. When the **first** command failed, the provider returned the actor from the second command but cached the first command's location for it, approximately 128.54 m from the successful spawn location. This occurred with both requested tick modes. When the **last** command failed, the returned actor's cached location matched the successful first command. In all four cases, the cache still held its initial value after an additional world tick; the explicit `CarlaDataProvider.on_carla_tick()` callback then refreshed it to the sampled actor location. A world tick and a provider-cache update are distinct operations.

The local provider's `handle_actor_batch` filters failed response IDs and returns the retrieved actors; `request_new_batch_actors` then uses `zip(actors, batch)` when registering them. A failure before a successful command can therefore shift the command-to-actor association. The probe verifies this particular two-command pattern; it does not establish all batch ordering, missing-actor, blueprint-selection or concurrency behavior. It does not modify the benchmark provider or enable checkpoint capture.

The earlier Town02 VAD trace contained two observed `handle_actor_batch` calls with one and two commands, both returning no actors. Its raw responses were not recorded. Those observations cannot show whether either call had a partial server-side success, and the controlled finding must not be retroactively attributed to that run. Other benchmark repetitions could encounter the issue. An incorrect provider cache before its next callback could affect code that reads it; whether it did so in a particular benchmark event requires additional evidence.

Run against an exclusively controlled disposable server with local ScenarioRunner, CARLA Python agents and the matching CARLA egg on `PYTHONPATH`:

```sh
python scripts/probe_provider_partial_batch.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The probe reloads Town02, changes settings, deliberately causes spawn failures and attempts cleanup. The report distinguishes server response IDs, returned actor IDs, the provider's cached location and the sampled actor location; it is not a replayable lifecycle journal. A next step is to design a source-guarded or upstream fix that preserves response-index-to-actor correspondence, and validate both partial success and missing returned actors before using batch events in reconstruction.
