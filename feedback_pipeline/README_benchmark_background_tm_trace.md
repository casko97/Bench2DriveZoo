# Experimental background Traffic Manager observations

Set `FEEDBACK_DETERMINISM_TRACE=1` and `FEEDBACK_BACKGROUND_TM_TRACE=1` to wrap the Traffic Manager reference held by each newly constructed `BackgroundBehavior`. Each subsequent method call through that reference emits paired `background_tm_begin` and `background_tm_end` records, including a call ID, method name, serializable arguments, observed frame contexts, return value and escaping exception. Actor arguments are represented by episode-local IDs, and paths by location coordinates. Serialization and context failures produce `trace_error` records; the complete-trace reader rejects these and dropped records.

This changes the object's `_tm` reference to a Python proxy and adds reads and logging, which can affect timing. Calls, returns and exceptions are forwarded to the underlying manager. The proxy is installed only after the original constructor returns: the constructor's `global_percentage_speed_difference` call is not captured. Nor does it observe calls through other references, actor `set_autopilot`, internal Traffic Manager state, or ScenarioRunner state. A Python return of `None` is not proof of server-side application, frame samples are not atomic, and actor IDs do not identify actors across episodes. The result is a diagnostic trace, not a replayable journal or checkpoint.

The implementation has unit coverage using a fake manager. On 2026-12-04 a controlled probe against a dedicated headless CARLA server exercised the real Python bindings for lane change, vehicle lights, following distance, lane offset and desired speed. All five calls produced paired records with the actor ID and values, returned `None`, and had no recorded errors. The report is at `outputs/feedback_closed_loop/background_tm_proxy_probe_20261204/report.json`. This probe uses the proxy directly; it does not construct a full ScenarioRunner behavior or demonstrate that settings took effect. Path serialization is covered by a fake-manager test, not the live probe.

Run the probe with the matching CARLA egg and this repository on `PYTHONPATH`:

```sh
python scripts/probe_benchmark_background_tm_trace.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The probe changes world settings and creates an autopilot actor; use only a dedicated disposable server. It attempts to restore world settings and destroy the actor. A full route with this tracer remains to be tested. The regular benchmark does not install it unless explicitly enabled.
