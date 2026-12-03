# Benchmark actor-lifecycle trace audit

`scripts/audit_benchmark_lifecycle.py` audits an existing, complete determinism trace without connecting to CARLA or changing the trace. It correlates actor IDs first seen in sampled frames with the instrumented `request_new_actor` results from the same episode, counts snapshot membership changes, and reports gaps, snapshot races and read failures. It does not construct a replay journal. The command checks trace closure, sequence, drops and trace errors using the existing trace reader, verifies the trace hash before and after the audit, and writes a new report without overwriting an existing file.

```sh
python scripts/audit_benchmark_lifecycle.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-lifecycle-audit.json
```

The snapshot tracer includes selected vehicles, pedestrians and static props, not every world actor. A first observation or disappearance is not proof of a spawn or destruction: snapshots can miss reads, actors and intermediate changes. The trace wraps one ScenarioRunner provider spawn method, not all batch or other CARLA paths; it does not instrument destruction. ID matching correlates records within one episode, but it does not establish a mutation's effective frame, completeness of spawn coverage, full blueprint attributes, actual applied ego controls, TM setup or ScenarioRunner state. Worker operations can overlap the sampling thread, and result-frame readings bracket operations rather than establish the exact mutation frame. Even a trace without gaps, frame races or read failures cannot prove an atomic or complete simulator state. `replayable_journal` is always false.

## Town02 route 28048 traces

On 2026-12-03, the four previously recorded 2026-11-26 route traces were audited. Reports are in `outputs/feedback_closed_loop/benchmark_lifecycle_audit_20261203/`. The underlying traces have 308–324 consecutive sampled frames, with no reported snapshot frame races or read failures. Each initial snapshot contained 66 selected actors; across each trace, 65 distinct props and 12 or 13 distinct vehicles were observed. These numbers include actors outside the original event recorder's 60-metre radius and do not establish full-world coverage.

| Trace | Later first-observed actor IDs | IDs with matching instrumented spawn result | Observed disappearances | Unsuccessful spawn results |
| --- | ---: | ---: | ---: | ---: |
| baseline A | 11 | 11 | 5 | 43 |
| baseline B | 12 | 12 | 5 | 41 |
| frame-scheduler A | 12 | 12 | 5 | 54 |
| frame-scheduler B | 11 | 11 | 5 | 43 |

All later-observed IDs in these samples were vehicles. In frame-scheduler A, the five disappearances all occur at sampled frame 7480; the trace does not show whether these were destructions or another observation effect. Counts vary with run duration and timing, so this table is not a controlled comparison of scheduler quality. Correlation with the one instrumented spawn path is encouraging but cannot prove that other spawn paths did not run or that unobserved short-lived actors did not exist.

The next implementation step is to design an opt-in journal that records actual mutation commands and responses for all relevant creation, deletion and TM-configuration paths, ordered relative to the single tick owner. Its coverage and overhead need controlled tests before use with an unmodified full benchmark. ScenarioRunner behavior trees, criteria, actor references and concurrent worker operations remain a separate reconstruction problem; see [the collision checkpoint inventory](README_collision_checkpoint_inventory.md). The guarded CARLA lifecycle prefix experiment is limited to declared controlled actions and does not make these benchmark traces replayable.
