# Controlled recorded Traffic Manager speed prefix

This experiment addresses one operation missing from the reactive prefix API: `set_desired_speed` before the anchor. It uses the CARLA branch's `MutationRecorder` from an explicitly controlled, single-threaded caller. The actual ScenarioRunner road methods calculate the speed; their calls and the expert control batch are routed through the recorder. The first tick has no speed call so that the provider can populate its actor cache. This is a controlled research harness, not interception of the benchmark.

`controlled_tm_speed_journal.py` projects only the recorder's v2 observations with at most one traffic speed call per tick. It checks ordered operation ranges, same-frame operation boundaries, the `None` Python return, control batch response, tick advancement, requested and observed control, actor ID and numeric values. It rejects unsupported operations and gaps. The resulting `controlled-tm-speed-prefix-v1` is deliberately marked `replayable_benchmark_journal: false`: the checks do not prove that uninstrumented calls or external mutations were absent. TM's `None` return does not prove hidden state or a server-side acknowledgement.

`probe_recorded_tm_speed_prefix.py` records a 60-tick Town02 prefix, projects the saved observations, creates a fresh episode with the same declared setup, maps actor labels to new IDs, and replays the projected calls and control batches. It checks selected CARLA asset fingerprints, fixed props and actor attributes, records replay responses, and compares each sampled prefix boundary and provider cache. At the matching boundary it restores the limited road membership and provider cache, then runs the actual road update and real TM for an 80-tick moving-expert continuation. The road state and fixed route waypoint are synthetic; the fresh-episode setup/replay is an explicit controlled harness, not the existing reactive API's recipe format or TM-state serialization.

On 2026-12-04 the run under `outputs/feedback_closed_loop/recorded_tm_speed_prefix_20261204/` recorded 60 acknowledged control batches and 59 speed calls, ranging from approximately 33.06 to 35.40 km/h. The projected source and replay observations matched when independently revalidated after the run. All sampled prefix boundaries and provider values matched; the 80-tick continuation also matched exactly for sampled vehicle states, provider values, speed requests and TM controls. Between the first and last sampled continuation frames, the expert moved about 4.13 m and the traffic actor about 3.01 m; their minimum sampled center distance was about 10.19 m. Actor IDs changed from 285/286 to 398/399. The saved raw observations, projected journal and report are in that directory.

The result covers one manual expert, one TM vehicle, ordinary road behavior and the single explicitly recorded speed operation. It does not record initialization, arbitrary TM calls, actor spawn/destruction, background worker concurrency, actual benchmark control handling, sensors, collisions, VAD/PDM state or a full ScenarioRunner tree. Python-visible results and sampled equality do not establish hidden TM state or a complete simulator checkpoint. The production checkpoint guard remains in effect.

Configure `PYTHONPATH` with local ScenarioRunner, the CARLA branch's `checkpoint-workspace/scripts`, `PythonAPI/examples`, Python agents and matching CARLA egg. Start a dedicated rendered checkpoint-enabled server with `-CheckpointFixedNoSleep`, then run:

```sh
python scripts/probe_recorded_tm_speed_prefix.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

The probe reloads the world, freezes props, creates actors, drives the simulation and attempts cleanup. A successful process exit does not itself mean the suffix matched; inspect `suffix_summary.exact` and the saved observations.
