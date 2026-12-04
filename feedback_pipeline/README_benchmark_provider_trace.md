# Benchmark provider mutation observations

When `FEEDBACK_DETERMINISM_TRACE=1`, the feedback evaluator also observes selected ScenarioRunner `CarlaDataProvider` calls: `request_new_actors`, `request_new_batch_actors`, `handle_actor_batch`, `remove_actor_by_id` and `remove_actors_in_surrounding`. The existing trace of individual `request_new_actor` calls remains separate. Set `FEEDBACK_PROVIDER_MUTATION_TRACE=0` to disable these additional provider wrappers while keeping determinism tracing enabled; the default is `1`. The selected mode is recorded in the trace run settings. These wrappers do not change provider return values or suppress its exceptions. They do add reads and logging, which can perturb timing.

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

## Summarizing benchmark traces

`scripts/summarize_benchmark_provider_trace.py` pairs the recorded provider call boundaries and reports method counts, nesting, frame spans, errors, truncation, existing single-spawn result counts and sampled-frame throughput. An optional `--control` trace compares throughput with the provider wrappers disabled. For example:

```sh
python scripts/summarize_benchmark_provider_trace.py /path/to/enabled/determinism_trace.jsonl \
  --control /path/to/control/determinism_trace.jsonl --output /path/to/new-summary.json
```

Trace timing spans include provider execution and scheduling, not just wrapper cost. The throughput comparison is descriptive: a single repetition in each mode cannot isolate tracing overhead from rendering, VAD inference, traffic, scenario scheduling or differing route outcomes. It compares recorded settings and labels missing information; neither matching settings nor similar throughput proves deterministic reconstruction.

## Town02 route 28048: provider tracing comparison

On 2026-12-03, two sequential VAD runs used the same selected route, local source-built CARLA server, seed values and feedback configuration. The control had `FEEDBACK_PROVIDER_MUTATION_TRACE=0`; the second had it enabled. Both completed the route according to the route-completion criterion and recorded no collision. This does not imply the benchmark judged either run fully successful. Each trace closed with no dropped records or `trace_error`, and no provider call boundaries were unmatched. Both initially timed out during CARLA startup and connected on the second attempt; startup is excluded from the frame-throughput measurement below.

The enabled trace recorded two `request_new_batch_actors` calls and their two nested `handle_actor_batch` calls. All requested `tick=False`, began and ended in the same observed frame, and the provider returned zero actors for each. The trace does not contain the raw batch responses, so it cannot determine whether these were failed spawns, unavailable actor objects or another cause. It recorded no calls to the instrumented provider removal methods. The existing individual-spawn instrumentation recorded 55 attempts and 55 results in each run, with 12 actor IDs and 43 results without an actor ID; absence of an ID alone does not establish a specific failure cause.

The lifecycle audit identified five actor IDs disappearing from sampled frames in each run. In the enabled run, the CARLA server log contains destruction messages for those same five IDs around that time, but the provider trace does not identify their caller. The local benchmark has other candidate paths: for example, `BackgroundBehavior._destroy_actor` calls `actor.destroy()` directly, and `RouteScenario` issues direct parked-vehicle batch commands. These code paths are reasons to expand coverage, not proof of which path caused the observed destructions.

The control recorded 314 consecutive frames over 309.376 seconds between first and last frame records, or 1.012 sampled intervals per wall-clock second. The enabled run recorded 309 consecutive frames over 309.619 seconds, or 0.995 intervals per second. Their enabled/control throughput ratio is approximately 0.983 (about 1.7% lower for the enabled run). This is a descriptive one-run comparison, **not an isolated overhead measurement**: the runs differed in frame count and can differ in rendering, policy, traffic and worker scheduling. Recorded route, fixed-step and seed settings matched, but a complete build/environment fingerprint was not captured for both runs.

The machine-readable `provider_trace_comparison_28048_20261203.json` and per-run lifecycle audit files are saved under the main workspace’s `outputs/feedback_closed_loop/`. The enabled evaluator finished and saved its trace, but its launcher exited with a shell syntax error during the post-run GIF step. A comment was edited in the launcher while Bash was still executing it; that likely changed Bash's read position. The updated launcher passes `bash -n`, and its two skipped GIFs were generated separately. `front_and_overhead.mp4` was also generated from the saved images: the VAD agent saves every tenth 0.05-second frame, so the video uses those 2 Hz images repeated to 20 fps and is not a continuous 20 Hz capture.

The benchmark evaluator's two generated checkpoint JSON files were moved from the temporary feedback worktree's `outputs/feedback_closed_loop/` to the main workspace's ignored `outputs/feedback_closed_loop/` after the runs. The launcher logs retain their original temporary paths. Both files report completed checkpoint progress.

A separate opt-in wrapper now observes the direct `BackgroundBehavior._destroy_actor` method. See [the background trace notes](README_benchmark_background_trace.md); it does not retroactively identify callers in the earlier route trace or capture raw destruction responses.

A later [controlled partial-batch probe](README_provider_partial_batch_probe.md) found that a failed command preceding a successful spawn can make the local provider cache the failed command's location for the returned actor until the next provider update. The earlier benchmark trace did not record raw batch responses, so it cannot establish whether a partial success occurred in that run.
