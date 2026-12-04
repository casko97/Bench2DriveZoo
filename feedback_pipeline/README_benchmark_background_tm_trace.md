# Experimental background Traffic Manager observations

Set `FEEDBACK_DETERMINISM_TRACE=1` and `FEEDBACK_BACKGROUND_TM_TRACE=1` to wrap the Traffic Manager reference held by each newly constructed `BackgroundBehavior`. Each subsequent method call through that reference emits paired `background_tm_begin` and `background_tm_end` records, including a call ID, method name, serializable arguments, observed frame contexts, return value and escaping exception. Actor arguments are represented by episode-local IDs, and paths by location coordinates. Serialization and context failures produce `trace_error` records; the complete-trace reader rejects these and dropped records.

This changes the object's `_tm` reference to a Python proxy and adds reads and logging, which can affect timing. Calls, returns and exceptions are forwarded to the underlying manager. The proxy is installed only after the original constructor returns: the constructor's `global_percentage_speed_difference` call is not captured. Nor does it observe calls through other references, actor `set_autopilot`, internal Traffic Manager state, or ScenarioRunner state. A Python return of `None` is not proof of server-side application, frame samples are not atomic, and actor IDs do not identify actors across episodes. The result is a diagnostic trace, not a replayable journal or checkpoint.

The implementation has unit coverage using a fake manager. On 2026-12-04 a controlled probe against a dedicated headless CARLA server exercised the real Python bindings for lane change, vehicle lights, following distance, lane offset and desired speed. All five calls produced paired records with the actor ID and values, returned `None`, and had no recorded errors. The report is at `outputs/feedback_closed_loop/background_tm_proxy_probe_20261204/report.json`. This probe uses the proxy directly; it does not construct a full ScenarioRunner behavior or demonstrate that settings took effect. Path serialization is covered by a fake-manager test, not the live probe.

Run the probe with the matching CARLA egg and this repository on `PYTHONPATH`:

```sh
python scripts/probe_benchmark_background_tm_trace.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The probe changes world settings and creates an autopilot actor; use only a dedicated disposable server. It attempts to restore world settings and destroy the actor. The regular benchmark does not install the proxy unless explicitly enabled.

For a complete benchmark trace, summarize calls with:

```sh
python scripts/summarize_benchmark_background_tm_trace.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-tm-summary.json
```

The summary counts paired calls by method and reports their arguments, episode-local actor IDs, frame spans, errors, and unmatched call IDs. It uses the complete-trace reader, which rejects dropped or out-of-sequence records, trace errors, absent or out-of-order frame records and multiple route settings; it does not check for gaps between frame offsets. The summary does not prove that the captured calls cover all relevant mutations.

## Town02 VAD route

On 2026-12-04 the opt-in tracer was enabled for a seeded VAD run of route 28048, alongside the background RPC, provider and parked tracers. The evaluator completed and route completion reached 100%. The trace closed with zero dropped records and passed the complete-trace reader. It contains 574 matched TM calls for 11 episode-local actor IDs, with no escaping method errors, unmatched calls or observed frame spans. All Python-visible returns were `None`, which does not establish server-side controller state.

There were 11 calls each to `auto_lane_change(False)`, `update_vehicle_lights(True)`, `distance_to_leading_vehicle(10)` and `vehicle_lane_offset(0.1)`; 522 `set_desired_speed` calls with recorded values from 30 to 60; and four calls each to `ignore_lights_percentage(100)` and `ignore_signs_percentage(100)`. No `set_path` call was observed in this run. These figures describe this repetition, not exhaustive coverage of every background scenario. The RPC trace additionally recorded ten successful destruction returns, five followed by sampled disappearances.

The run produced no accepted feedback trigger, event window or simulator checkpoint. Its artifacts, including `tm_summary.json`, `rpc_summary.json` and the original rollout's sampled front/overhead video, are under `outputs/feedback_closed_loop/background_tm_trace_28048_20261204/`. The video uses source images saved every ten 0.05-second frames and repeats them at 20 fps. The benchmark checkpoint JSON was moved into that directory after completion; the launcher log retains its original path. This run validates the proxy in the actual route but does not demonstrate event reconstruction or TM state restoration.
