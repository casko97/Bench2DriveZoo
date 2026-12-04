# Experimental background speed-state restoration

`background_speed_state.py` captures the ordered actor-to-percentage mapping, ego target speed and scenario speed cap read by the local `BackgroundBehavior._set_actors_speed` method. The serialized data contains source-episode actor IDs; restoring it requires an explicit source-ID-to-target-actor mapping. The restore validates all fields, finite numbers, missing IDs and one-to-one actor mappings before assigning the three fields. Insertion order is preserved because the original method iterates the mapping in order.

This is a **restricted experiment**, not a checkpoint format or a supported integration. It does not establish that mapped actors correspond semantically or that they are alive. It does not capture `_all_actors`, road and junction structures, behavior-tree state, pending operations, scenario flags beyond the speed cap, random generators, CARLA or Traffic Manager state. In normal execution `_update_road_actors` and other behavior steps can change speed percentages before `_set_actors_speed` runs. Reproducing this one method therefore does not imply that a full `update()` or a rollout will match. No trigger or training path uses this module.

On 2026-12-04 `probe_background_speed_state.py` used the actual local ScenarioRunner method on two otherwise uninitialized behavior objects, synthetic actor proxies and fake managers. After a JSON round trip and explicit actor remapping, the original and restored method calls matched by mapped actor and order. The test covered an uncapped scenario (including the method's 90 speed limit) and a scenario cap of 40. There was no live simulator or Traffic Manager. The local report at `outputs/feedback_closed_loop/background_speed_state_probe_20261204/report.json` records the source path, method hash and commands; the output is generated and Git-ignored.

Run the probe with the local ScenarioRunner, matching CARLA egg and CARLA Python agents on `PYTHONPATH`:

```sh
python scripts/probe_background_speed_state.py --output /path/to/new-report.json
```

## Recording real method-boundary inputs

For an experimental benchmark run, `FEEDBACK_DETERMINISM_TRACE=1`, `FEEDBACK_BACKGROUND_TM_TRACE=1` and `FEEDBACK_BACKGROUND_SPEED_TRACE=1` wrap the real `_set_actors_speed` method. The wrapper captures its speed-state inputs immediately before the method, along with a thread ID, observed frame and source hash, then emits an end record. The TM proxy also records thread IDs. Invalid snapshots and context reads produce trace errors. The wrapper adds observations and may change timing; it does not freeze other threads or provide an atomic simulator snapshot.

After the run, `compare_benchmark_background_speed_trace.py` requires a complete trace with both modes recorded as enabled and a matching current method source hash. It restores each captured subset into an otherwise uninitialized behavior with synthetic remapped actors and a fake TM, runs the actual method offline and compares its commands in order to the same-thread TM calls observed inside that method boundary. It reports unmatched or malformed calls, method errors and command mismatches. Configure `PYTHONPATH` with local ScenarioRunner, the matching CARLA egg and CARLA Python agents, then run:

```sh
python scripts/compare_benchmark_background_speed_trace.py /path/to/determinism_trace.jsonl \
  --output /path/to/new-comparison.json
```

Even if all commands match, this is not CARLA replay: it does not reconstruct the state before `update()`, prove the commands were applied, or restore TM, simulator or other ScenarioRunner state. A later controlled experiment must capture the state needed before the preceding update steps and validate actor correspondence and an explicit tick boundary.

## Town02 boundary experiment

On 2026-12-04 a seeded VAD run of route 28048 completed with both experimental tracers enabled. Its complete trace had no dropped records or recorded trace errors. The recorded and current `_set_actors_speed` source hashes matched. The offline comparison matched all 599 observed desired-speed commands across 320 paired method calls; 136 calls contained actors and 184 had empty actor lists. No compared method or TM call reported an error, and all sampled begin/end frame numbers were equal. Equal frame samples are not proof that the reads were atomic.

The result uses the actual ScenarioRunner method but synthetic target actors and a fake TM. It establishes command reproduction for these captured inputs, not recreation of the preceding behavior update or simulator state. This run produced no accepted feedback trigger, event window or simulator checkpoint. The trace, `speed_comparison.json`, `tm_summary.json` and sampled original-rollout video are under `outputs/feedback_closed_loop/background_speed_trace_28048_20261204/`. The video repeats source images saved every ten 0.05-second frames at 20 fps. The benchmark checkpoint JSON was moved into that directory after completion; the launcher log retains the original path.
