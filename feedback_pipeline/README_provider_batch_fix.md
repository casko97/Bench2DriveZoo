# Experimental guarded provider batch fix

`provider_batch_fix.install(provider, carla)` substitutes the local `CarlaDataProvider.request_new_batch_actors` path only after checking the parsed source structure of that method and `handle_actor_batch`. It rejects unexpected code shapes, decorators and wrapped methods, and returns SHA-256 hashes of the verified sources. The replacement retains the handler's batch submission, tick/wait behavior, warning and actor lookup, but retains each successful response's original command index and registers each returned actor against the command associated with its ID. It preserves the actor list order returned by CARLA and leaves the separate `handle_actor_batch` method unchanged for other callers.

This changes benchmark behavior when installed and may change timing. It is **not installed by the feedback or standard launcher**. It bypasses the provider's `handle_actor_batch` method for this request path, so the existing nested handler instrumentation would not observe that path; installation also rejects methods that are already wrapped. Integration with the evaluator and its trace coverage requires separate work. The guard checks the current Python source shape, not server build identity or a server-wide transaction. A malformed response can raise after CARLA has already spawned actors, and a successful response whose actor cannot be retrieved is still not recovered or cleaned up by this fix. Other spawn APIs, concurrent operations and provider state are outside its scope.

On 2026-12-04 the dedicated headless probe at `outputs/feedback_closed_loop/provider_partial_batch_fix_20261204/report_v2.json` enabled the fix against the verified local source. In four two-command partial-failure cases—failure first or last, each with `tick=False` and `tick=True`—every returned actor was registered with the successful command's location. The same probe tested two full-success and two full-failure batches: both successful actors were returned and registered correctly in each success case, while the failure cases returned no actors. The earlier unfixed partial-failure report is in `outputs/feedback_closed_loop/provider_partial_batch_probe_20261204/report_v4.json`. Unit tests also cover returned actors in a different order, missing returned actors, inconsistent IDs, response-count mismatch and rejected unknown source. Missing returned actors were not forced in the live test.

Run the probe with local ScenarioRunner, CARLA Python agents and the matching CARLA egg on `PYTHONPATH`, using an exclusively controlled disposable server:

```sh
python scripts/probe_provider_partial_batch.py --port 36000 --tm-port 8600 \
  --fix --confirm-dedicated-server --output /path/to/new-report.json
```

The probe reloads Town02, creates actors, deliberately causes spawn failures and attempts cleanup. The next step is to design evaluator integration and trace coverage, then test the guarded path in a real benchmark run. It does not by itself provide a replayable batch journal or a complete event checkpoint.
