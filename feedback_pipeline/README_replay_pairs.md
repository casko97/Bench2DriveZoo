# VAD/PDM pairs by route replay

This is the supported way to turn a recorded event into a pair. It reruns the
route from its start with the recorded VAD controls and lets PDM-Lite take over
at the event's candidate frame. No simulator state is restored.

## 1. Record an event

```bash
export CARLA_ROOT=... UE4_ROOT=... BENCH2DRIVE_ROOT=... B2D_ZOO_VENV=... CARLA_PYTHON_EGG=...
SAVE_PATH=/path/to/source FEEDBACK_STOP_AFTER_COMPLETE_WINDOW=1 \
FEEDBACK_TRIGGER_CONFIG=feedback_pipeline/trigger_config_event_once.json \
scripts/run_feedback_event_collection.sh --routes one_route.xml
```

The route file must contain one route. A run without a collision or
outside-route-lanes event exports nothing.

## 2. Create and check the pair

```bash
scripts/run_event_replay_pair.py --source-run /path/to/source \
  --routes "$BENCH2DRIVE_ROOT/leaderboard/data/bench2drive220.xml" \
  --output-dir /path/to/pair --pdm-python /path/to/pdm-venv/bin/python
```

The event's route is taken from the route file by ID. One CARLA run is enough:
the takeover run's own prefix is compared with the source, so a separate
recorded-control baseline is not needed. `--reuse-run` checks an existing run. `--simulate-only` stops before the checks.

`pair/result.json` holds the verdict. `pair/` also contains the 10 Hz pair,
merged LiDAR, estimated annotations, camera comparison and a side-by-side video.
Exit codes: 0 accepted, 1 rejected, 2 no checkable pair.

## Acceptance rules

Start, for every frame up to and including the takeover:

- same route, controls, actors, traffic-light states and weather
- every actor within 0.05 m, 0.5 degrees, 0.05 m/s, 0.5 degrees/s and 1 m/s²

- ego has not touched a vehicle or pedestrian before the takeover; Bench2Drive can
  report a collision seconds after the first contact

PDM, for the first three seconds:

- no collision or outside-route-lanes event and no box overlap with a vehicle or
  pedestrian
- at most 2 m from the route and 0.5 m backwards
- at least 1 m progress, unless PDM reported a vehicle, walker or light hazard
  or an object it slowed down for
- when PDM was given an obstacle entry, the route limit is 5.5 m instead of 2 m,
  because PDM then moves about one lane sideways

The limits are in `replay_pair_acceptance.py`. They are starting values chosen
by judgement, not tuned.  Camera differences are reported but not limited.

## Driving until the situation is resolved

PDM drives until it has resolved the situation, then three seconds more so that the
resolution itself gets planning targets. It drives at least 6 s and at most 45 s
(`--pdm-max-seconds`). `pdm_resolution.py` holds the rule; the evaluator uses it to
end the run and the checks repeat it from the trace. Resolved means that PDM

- is moving, outside a junction and within 2 m of the route
- does not slow for a red light or stop sign
- is 6 m past every obstacle it was told about at the takeover
- has driven 15 m since it last stood still, or since the takeover

If VAD was stuck and PDM does not get this far, the pair needs a better correction:
`ineffective`, or `unresolved` if PDM was still waiting at a red light. After a
collision or lane departure a safe stop can be the right answer, so there the outcome
is only reported. `resolution` in `result.json` gives the outcome, its time, what was
missing at the end, and the phases `approach`, `waiting`, `go` (one second either side
of driving off), `passing` and `after`. `path_clear_seconds` is when PDM found the
oncoming lane free, for the two-way obstacle types.

`--pdm-seconds N` drives exactly N seconds instead. The outcome is then only reported.

## Validating without VAD

`TEAM_AGENT=<path from the Bench2Drive root>/team_code/standin_b2d_agent.py` replaces
VAD by a route follower that ignores traffic, about 2.7 times faster per step.
`STANDIN_SPEED` and `STANDIN_LEFT_OFFSET` adjust it, and
`STANDIN_CONTROLS=<determinism_trace.jsonl>` repeats the driving of an earlier recording. Its results are marked as not VAD
in `source_driver` and must not be used for training.

## Scenario types

All 44 Bench2Drive220 types are covered by `pdm_scenario_context.py`. In PDM-Lite's own
setup, 11 obstacle types tell it which actors to drive around through
`active_scenarios`; Bench2Drive's scenario files do not, so the entries are rebuilt
from the live scenario at takeover. The other 33 types get no entry there either.

## Limits

- Obstacle scenarios are rejected if the takeover starts beside the obstacle or
  before the obstacle exists, since PDM's overtaking state is then unknown.
- Accepted is not training-ready: boxes, classes and point counts are estimates,
  and the Bench2Drive info format is not produced yet.
- Replay time grows with the distance from route start to the event.

## CARLA startup

A request sent just before CARLA is ready is never answered and blocks for the
client's full timeout. The evaluator connects after a fixed 30 s, close to the
actual startup time, so runs often lost 180 s. `carla_startup.py` polls with 5 s
timeouts before the evaluator's first connection.

CARLA can also lose a single tick and then never answer. `stall_guard.py` stops a
run whose trace has not grown for 200 s, and the pair command then retries once.

A replay is not always exact: on Town13, traffic drifted by up to 14 cm in one
replay and not at all in the next. The pair command replays up to three times
(`--start-attempts`) until the start matches. Earlier attempts are kept as
`<output>_attempt<N>` and listed in `result.json`.

## Export for open-loop training

    python scripts/export_openloop_pair.py PAIR_DIR... --output CLIPS
    python scripts/check_openloop_clips.py CLIPS --maps MAPS [--overlay IMAGES]

Each accepted pair gives two clips that `B2D_VAD_Dataset` reads unchanged: what
VAD did, and what PDM did from the same start. The PDM clip begins with the
recorded history, because the start check proved it identical. Use `CLIPS` as
`data_root`, `CLIPS/infos_meta.pkl` as `ann_file`, and set
`use_separated_clip_data=True`. `MAPS` holds one `<Town>.pkl` per town.

Only what the loader uses is written: images (JPEG quality 20, like the
dataset), calibration, pose, navigation command, and vehicle and pedestrian
boxes. The loader derives future paths, masks and map lines itself.

- Select samples with `clips.json`: `training` marks the PDM samples to use. While PDM
  waits only one sample per second is chosen, so that a long wait does not mostly teach
  standing still; all frames stay in the clip for the history. `planning_target` marks frames with the 1 s
  history and 3 s future the loader needs; `driver` says who drove from there.
  The VAD clip shows the failure, so it is not a target to imitate.
- Boxes miss signs, lights, cones and parked map cars, and `num_points` is -1.
  Do not train detection of those classes on these clips.
- The acceptance rules cover PDM's first 3 s; after that only driving violations,
  contact with another road user and the resolution are checked.
