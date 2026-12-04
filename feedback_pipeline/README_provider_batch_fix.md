# Experimental guarded provider batch fix

`provider_batch_fix.install(provider, carla)` substitutes the local `CarlaDataProvider.request_new_batch_actors` path only after checking the parsed source structure of that method and `handle_actor_batch`. It rejects unexpected code shapes, decorators and wrapped methods, and returns SHA-256 hashes of the verified sources. The replacement retains the handler's batch submission, tick/wait behavior, warning and actor lookup, but retains each successful response's original command index and registers each returned actor against the command associated with its ID. It preserves the actor list order returned by CARLA and leaves the separate `handle_actor_batch` method unchanged for other callers.

This changes benchmark behavior when installed and may change timing. It is disabled by default; the feedback evaluator enables it only with `FEEDBACK_PROVIDER_BATCH_FIX=1`, which also requires `FEEDBACK_DETERMINISM_TRACE=1` and `FEEDBACK_PROVIDER_MUTATION_TRACE=1`. The evaluator checks the source before installing provider trace wrappers and records the source hashes in run settings. The standard launcher is unchanged.

The fixed request path bypasses `handle_actor_batch`, so it does not produce the usual nested handler trace. Instead, paired `provider_batch_fix_begin` and `provider_batch_fix_end` records link to the outer provider call and capture bounded commands, raw responses, returned actors and completed registrations. Summarize them with `python scripts/summarize_benchmark_provider_batch_fix.py TRACE --output SUMMARY`. These observations are diagnostic, not a replayable journal: records may be truncated, selected blueprint and chained-command details are incomplete, frame reads are not atomic, and tracing can affect timing.

The guard checks the current Python source shape, not server build identity or a server-wide transaction. A malformed response can raise after CARLA has already spawned actors, and a successful response whose actor cannot be retrieved is still not recovered or cleaned up by this fix. Other spawn APIs, concurrent operations and provider state are outside its scope.

On 2026-12-04 the dedicated headless probe at `outputs/feedback_closed_loop/provider_partial_batch_fix_20261204/report_v2.json` enabled the fix against the verified local source. In four two-command partial-failure cases—failure first or last, each with `tick=False` and `tick=True`—every returned actor was registered with the successful command's location. The same probe tested two full-success and two full-failure batches: both successful actors were returned and registered correctly in each success case, while the failure cases returned no actors. The earlier unfixed partial-failure report is in `outputs/feedback_closed_loop/provider_partial_batch_probe_20261204/report_v4.json`. Unit tests also cover returned actors in a different order, missing returned actors, inconsistent IDs, response-count mismatch and rejected unknown source. Missing returned actors were not forced in the live test.

Run the probe with local ScenarioRunner, CARLA Python agents and the matching CARLA egg on `PYTHONPATH`, using an exclusively controlled disposable server:

```sh
python scripts/probe_provider_partial_batch.py --port 36000 --tm-port 8600 \
  --fix --confirm-dedicated-server --output /path/to/new-report.json
```

Add `--trace-fix` to exercise the linked provider and fix traces. The probe reloads Town02, creates actors, deliberately causes spawn failures and attempts cleanup. On 2026-12-04 the linked trace probe (`outputs/feedback_closed_loop/provider_batch_fix_linked_trace_probe_20261204/report.json`) covered eight partial, full-success and full-failure calls with valid mappings and paired traces.

A VAD Town02 benchmark run with the opt-in fix and tracing reached 100% route completion (`outputs/feedback_closed_loop/provider_batch_fix_town02_20261204/`). Its two observed batch calls had three failed responses and no returned actors, so it validates integration for those calls but does not demonstrate a partial-failure correction in the benchmark. The controlled probe supplies that evidence. Neither run establishes a complete event checkpoint or deterministic reconstruction.
