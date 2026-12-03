# Benchmark provider mutation observations

When `FEEDBACK_DETERMINISM_TRACE=1`, the feedback evaluator also observes selected ScenarioRunner `CarlaDataProvider` calls: `request_new_actors`, `request_new_batch_actors`, `handle_actor_batch`, `remove_actor_by_id` and `remove_actors_in_surrounding`. The existing trace of individual `request_new_actor` calls remains separate. These wrappers do not change provider return values or suppress its exceptions. They do add reads and logging, which can perturb timing.

Each provider call emits a begin and end record, with a call ID, thread-local parent call ID for nested calls, and observed frame and elapsed time on either side. Batch request records include available request attributes and transforms; the nested handler records available command types and transforms. Actor lists returned by the provider are logged by ID and type. Removal calls also record before/after snapshots of the provider's actor-pool IDs. Lists and mappings are limited to 64 items and carry a total count and truncation flag. These pool snapshots are not atomic and can include unrelated concurrent changes.

The records observe the provider method boundary, not the underlying individual CARLA RPC responses or exact server-side mutation frames. A provider returning no exception or removing an ID from its Python pool is not proof of successful destruction. The batch handler may return only the actors it could retrieve after its calls, and the requested model or transform need not identify the finally selected blueprint or every chained command. Direct world or actor calls, other provider paths including `cleanup`, TM configuration and scenario behavior-tree state are not captured by these wrappers. The original single-spawn trace also has its own documented limitations. This is diagnostic evidence, not a complete lifecycle journal or permission to enable production checkpointing.

Serialization or context failures generate `trace_error` where possible; the existing trace validation rejects traces with such errors or dropped records. Tracing itself is bounded and asynchronous, but the reads and method wrapping are synchronous and may change thread scheduling. No changes are made to provider methods unless determinism tracing is enabled for the feedback evaluator.

## Controlled live test

`probe_benchmark_provider_trace.py` tests the real ScenarioRunner provider in a disposable, dedicated CARLA server. It loads Town02, creates a TM, exercises both provider batch entry points, removes one vehicle individually and one by area, and checks provider records and cleanup after a world tick. It does not run VAD, a Bench2Drive route or ScenarioRunner behaviors. Set the ScenarioRunner, leaderboard, CARLA Python agents and matching CARLA egg paths on `PYTHONPATH`, then run:

```sh
python scripts/probe_benchmark_provider_trace.py --port 61000 --tm-port 11702 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

The 2026-12-03 run at `outputs/feedback_closed_loop/benchmark_provider_trace_probe_retry_20261203/` recorded seven paired provider calls with no trace errors; three spawned actors were absent from the provider pool and the sampled world after removal and a tick. Both batch handler calls began and ended two simulation frames apart; the removal calls began and ended on the same observed frame. This reflects the particular synchronous, `tick=True` test and does not identify individual mutation frames. The first, narrower probe in `benchmark_provider_trace_probe_20261203/` also passed. An intermediate expanded attempt did not connect after the dedicated server exited and did not produce a report; the final run used a restarted server.

The next step is to use these observations in a short opt-in real benchmark run to measure which provider paths are actually exercised, their frame spans and recording overhead. Capturing raw batch responses, direct destruction paths and an ordering protocol tied to the sole tick owner remains separate work; recorded provider boundaries alone cannot recreate a benchmark scenario.
