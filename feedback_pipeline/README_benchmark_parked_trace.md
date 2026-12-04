# Direct parked-vehicle batch observations

`RouteScenario.spawn_parked_vehicles` builds `carla.command.SpawnActor` commands for selected parking slots and submits them directly with `CarlaDataProvider.get_client().apply_batch_sync`. Successful response IDs are appended to the scenario's `_parked_ids` list. This path does not use the provider batch wrappers; the scenario destructor later issues a separate direct batch destroy.

Set `FEEDBACK_DETERMINISM_TRACE=1` and `FEEDBACK_PARKED_MUTATION_TRACE=1` to enable this additional wrapper in the feedback evaluator. The parked flag defaults to `0`, independently of the provider and background flags, and is recorded as `parked_mutation_trace` in run settings. The wrapper logs `parked_spawn_begin` and `parked_spawn_end` with a call ID, observed frame and elapsed time, the ego ID and distance argument, and before/after observations of `_parked_ids` and available parking slots. Actor and slot lists are limited to 64 entries and carry counts and truncation flags. Snapshot or argument-read failures are recorded as `trace_error` where possible. The wrapper preserves the original method's result and exceptions, but adds reads and logging that can affect worker scheduling.

The observations are **not raw batch commands or CARLA responses**. Python-list snapshots can race with other code, cannot prove when a mutation took effect, and do not reliably associate an actor ID with a particular slot. A method returning without an exception does not prove that all requested spawns succeeded. Slot list changes can also reflect non-spawn behavior or concurrent changes. The destructor's direct batch destruction, other batch paths, TM state, contacts, sensors and ScenarioRunner state are not captured. No production checkpoint support is enabled.

Summarize a completed benchmark determinism trace with:

```sh
python scripts/summarize_benchmark_parked_trace.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-parked-summary.json
```

The summary reports paired call boundaries, frame spans, observed list and slot-count changes, errors, truncation and unmatched calls. It reports an actor-ID delta only if both bounded ID snapshots are complete and unambiguous. These deltas are observations, not verified per-command outcomes. The CLI requires a complete benchmark trace with route settings and rejects dropped records and `trace_error` events through the existing trace reader.

## Controlled live probe

`probe_benchmark_parked_trace.py` calls the actual `RouteScenario.spawn_parked_vehicles` method against a dedicated CARLA server, but uses an artificially constructed scenario object and a synthetic parking slot. Town02 has no supplied parked-vehicle list in this checkout. The probe creates an ego vehicle, makes one nonempty and one empty call, checks the observed parked actor after a tick and cleans up. It is not a full benchmark route. It loads a map and creates/destroys actors, so use only a disposable dedicated server. Configure `PYTHONPATH` with the local ScenarioRunner, leaderboard, CARLA Python agents and matching CARLA egg:

```sh
python scripts/probe_benchmark_parked_trace.py --port 64000 --confirm-dedicated-server \
  --output-dir /path/to/new-output
```

The 2026-12-04 headless probe under `outputs/feedback_closed_loop/benchmark_parked_trace_probe_20261204/` passed with two complete call pairs and no trace errors. The first call changed the observed slot count from one to zero and the parked ID list from empty to `[286]`; that actor appeared in the world after a tick. The second call had no remaining slots and produced no observed ID change. Both method boundaries were observed on the same simulation frame, which does not establish exact server-side timing. `parked_summary.json` was generated independently from the standalone probe trace; the benchmark summary CLI expects a complete benchmark trace.

A second run under `outputs/feedback_closed_loop/benchmark_parked_trace_integrated_20261204/` also passed after wrapping the method with the same generic worker-wrapper shape used by the evaluator. This catches an integration issue in which that wrapper hides the original parameter signature; the parked tracer reads the call arguments without relying on the hidden signature. The probe still uses a synthetic slot and does not run a full scenario.

The first worktree for this experiment was under `/tmp` and its uncommitted changes were removed by the 2026-12-04 restart. These source files were reconstructed from the session record in a persistent worktree; the original probe results above survived in the main workspace's outputs. The reconstructed code passed the focused regression suite, but the prior live results were produced before reconstruction.

## Town02 route 28048 after the NVIDIA restart

The 2026-12-04 route run at `outputs/feedback_closed_loop/background_parked_trace_28048_20261204/` enabled the reconstructed parked tracer alongside the committed background and provider tracers. The evaluator completed and the trace closed without drops or trace errors. The parked summary records 309 paired calls, no method errors or truncated snapshots, and no observed parked-ID or slot-count changes; one call spanned one observed frame. Town02 has no supplied parked-vehicle list in this checkout, so this is not evidence that the trace captures a nonempty production batch. The pre-restart headless synthetic-slot probe remains the nonempty-path evidence and was produced by the pre-reconstruction version of the code. The run did not capture raw batch responses or establish checkpoint support.
