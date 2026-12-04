# Direct background-actor destruction observations

The local ScenarioRunner `BackgroundBehavior._destroy_actor` removes the actor from its Python bookkeeping, calls `actor.set_autopilot(False, ...)`, and then calls `actor.destroy()` directly. It catches `RuntimeError` and does not check the Boolean returned by `destroy()`. This path bypasses `CarlaDataProvider.remove_actor_by_id` and `remove_actors_in_surrounding`, so provider-only tracing cannot observe the method call.

Set `FEEDBACK_DETERMINISM_TRACE=1` and `FEEDBACK_BACKGROUND_MUTATION_TRACE=1` to enable the additional wrapper in the feedback evaluator. The background flag defaults to `0`, independently of `FEEDBACK_PROVIDER_MUTATION_TRACE`; it is recorded as `background_destruction_trace` in run settings. The wrapper logs `background_destroy_begin` and `background_destroy_end` with a call ID, actor ID and type, observed proxy liveness, frame and elapsed time on both sides, the observed TM port at entry and any exception that escapes the original method. It preserves the method's return and exception behavior and avoids changing benchmark execution when disabled. It adds synchronous reads and logging when enabled, which may affect scheduling.

A method return without an error is **not a confirmed destruction**: the original method can swallow an RPC exception or ignore a false destroy return. The liveness value is a proxy observation, not a raw RPC response, and it may be unavailable or change concurrently. Frame readings are not atomic and do not identify the exact mutation frame. Other direct destruction and batch paths, provider cleanup, traffic-manager internals, actor/controller state, and ScenarioRunner bookkeeping are not captured by this wrapper. The trace is diagnostic and does not enable production checkpointing.

For a completed real benchmark determinism trace, summarize and correlate actor IDs with snapshot disappearance observations:

```sh
python scripts/summarize_benchmark_background_trace.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-background-summary.json
```

The summary groups paired method calls by observed liveness transition, records escaped method errors and frame spans, and lists same-ID disappearance observations from anywhere in the same trace. An ID match is correlation within an episode, not proof that the call caused the disappearance or of its exact timing. Unmatched call boundaries and missing observations remain visible. As with other determinism summaries, incomplete or dropped traces and recorded `trace_error` events are rejected by the existing trace reader.

## Controlled live probe

`probe_benchmark_background_trace.py` exercises the **actual** `BackgroundBehavior._destroy_actor` method against a dedicated CARLA server. It deliberately replaces `_remove_actor_info` with a simple local recorder, so this is not a full scenario instance. It tests a live actor and an already-dead actor, then ticks the world and checks their sampled absence. The probe loads Town02 and mutates/destroys actors: use only an exclusively controlled disposable server. Configure `PYTHONPATH` with the local ScenarioRunner, leaderboard, CARLA Python agents and matching CARLA egg:

```sh
python scripts/probe_benchmark_background_trace.py --port 63000 --tm-port 11730 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

On 2026-12-04 the probe under `outputs/feedback_closed_loop/benchmark_background_trace_probe_20261204/` recorded two complete call pairs without trace errors. The first actor was observed alive before and not alive after the method. The already-dead actor was observed not alive on both sides and the method still returned without an escaping error. Both were absent from the sampled world after a tick. The saved `background_summary.json` was generated independently from the probe's standalone trace; the benchmark summary CLI instead expects a complete benchmark trace with route settings and frame records.

The earlier route 28048 trace showed five actor IDs disappearing and the CARLA server logged their destruction, but it predates this wrapper. This probe therefore does not prove that the background method caused those earlier destructions. The next step is a real opt-in benchmark run with this flag enabled to test correlation, and separate instrumentation of direct parked-vehicle and other batch paths.
