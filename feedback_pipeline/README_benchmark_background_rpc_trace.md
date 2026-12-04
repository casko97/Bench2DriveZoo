# Source-guarded background RPC observations

`FEEDBACK_BACKGROUND_RPC_TRACE=1` enables an experimental capture path for `BackgroundBehavior._destroy_actor` when `FEEDBACK_DETERMINISM_TRACE=1`. It records the actual Python-visible return from `actor.destroy()`, the arguments and Python-visible return from `actor.set_autopilot(False, tm_port)`, frame observations around each call, and any `RuntimeError` swallowed by the benchmark method. It also records exceptions that escape the method. An autopilot return of `None` is not an acknowledgement of hidden Traffic Manager state; a `True` destroy return is the Python API's response, not a complete simulator-state checkpoint.

This is **not purely observational wrapping**. To see the otherwise discarded return, the instrumenter substitutes a narrowly source-verified implementation of the method that preserves the observed bookkeeping, call order and `RuntimeError` handling. Before installing, it compares the method's parsed source structure to the supported implementation, rejects unknown wrappers or source changes, and records the source SHA-256. The replacement and added frame reads can change thread timing. Only explicitly enabling this diagnostic mode changes that method; the regular benchmark path is untouched by this experiment.

The boundary-only `FEEDBACK_BACKGROUND_MUTATION_TRACE=1` and this RPC mode are mutually exclusive. Invalid combinations or missing determinism tracing are rejected before the launcher starts. The run settings include the RPC flag and source hash. The capture does not intercept other actor destruction, direct batches, changes to other controllers, sensor queues, contacts or ScenarioRunner state. Frame observations are not atomic and do not prove exact server-side mutation timing. No production checkpoint support is enabled.

Summarize a complete benchmark trace with:

```sh
python scripts/summarize_benchmark_background_rpc_trace.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-rpc-summary.json
```

The summary distinguishes `True`, `False`, no Boolean return and calls where destruction was not issued; it also reports swallowed exceptions and same-ID snapshot-disappearance observations. Those correlations are diagnostic, not proof of causal timing or complete lifecycle coverage. The CLI uses the existing complete-trace reader and rejects dropped records and recorded trace errors.

## Controlled live probe

`probe_benchmark_background_rpc_trace.py` uses the real local ScenarioRunner method against a dedicated CARLA server, but replaces scenario bookkeeping with a simple local recorder and does not construct a full route. It validates the source guard and exercises a live actor and an already-dead actor. It loads a map and creates/destroys actors; use only an exclusively controlled disposable server. Configure `PYTHONPATH` with the local ScenarioRunner, leaderboard, CARLA Python agents and matching CARLA egg:

```sh
python scripts/probe_benchmark_background_rpc_trace.py --port 64300 --tm-port 11761 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

On 2026-12-04 the final headless probe under `outputs/feedback_closed_loop/background_rpc_trace_probe_final_20261204/` passed. For the live actor, autopilot returned `None` and `destroy()` returned `True`. For the already-dead actor, autopilot returned `None`, `destroy()` raised `RuntimeError`, and the instrumented method swallowed it just as the verified original does. Both actors were absent from the sampled world after a tick. The observed frame did not change across each call in this controlled test. `rpc_summary.json` was generated independently from the standalone probe trace; the benchmark summary CLI expects a complete benchmark trace. Unit tests also cover a false destroy return, source drift, unknown wrappers, and exceptions in bookkeeping and the calls.

## Town02 VAD route

On 2026-12-04 an opt-in run of route 28048 completed with this tracing enabled. The complete trace and summaries are in `outputs/feedback_closed_loop/background_rpc_trace_28048_20261204/`. The captured source hash matched the run settings. All ten paired destruction calls returned `True`: five at frame 222 were followed by same-ID disappearance observations at frame 223; the remaining five were at the final sampled frame, 336, so there was no later sampled frame to establish their disappearance. These are correlations within this episode, not exact server-side mutation timestamps. The previous boundary-only run did not capture RPC returns and cannot be retroactively compared at this level. The source substitution and extra reads can affect timing.

The run also stored a complete outside-route-lanes event window of 91 consecutive frames. Its anchor has 1.25 seconds of history and 3.25 seconds of continuation, with all six VAD camera streams and GPS, IMU and speed present and synchronized according to the window audit. The recorder reported 53 cumulative dropped frames, despite this window being consecutive. The anchor has no simulator checkpoint and replay has not been verified. See `lane_window_audit.json` for the scope of the checks.

This remains a partial diagnostic, not a reconstruction journal. In particular, background actor initialization and later changes can call Traffic Manager operations such as lane-change, lighting, following distance, lane offset, desired speed and path settings; ScenarioRunner also maintains its own actor and road structures. Those operations and structures are outside this trace and need investigation before faithful event reconstruction.
