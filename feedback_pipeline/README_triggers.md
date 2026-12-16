# Triggers

## Collision and off-road trigger monitoring

The feedback pipeline has its own closed-loop launcher. It emits trigger events by default without changing vehicle control or route stopping behavior. The standard and feedback launchers share `scripts/closed_loop_common.sh` and `scripts/closed_loop_evaluator.py`; only the feedback entry point enables feedback hooks:

```bash
./scripts/run_feedback_closed_loop_vad_v004.sh --one-scenario
```

Events are appended to `feedback_triggers.jsonl` in the run's artifact directory. Each contains `type`, benchmark `frame`, simulator `simulation_time_seconds`, route index/repetition, and source-specific `evidence`. 

Collision triggers use only benchmark events (callbacks filtered out by the benchmark do not trigger):
* `COLLISION_STATIC`
* `COLLISION_VEHICLE`
* `COLLISION_PEDESTRIAN`
* `OUTSIDE_ROUTE_LANES_INFRACTION` *(outside-lane or wrong-direction driving)*

For collisions, `frame` is the benchmark event's frame and `simulation_time_seconds` is the current world snapshot time when the event is processed. Since collision callbacks are asynchronous, those values can refer to different simulation ticks. Preserve both and resolve alignment explicitly during event-window collection.

Configure each trigger reason in [`trigger_config.json`](trigger_config.json), loaded when the evaluator starts:

```json
{
  "global": {"mode": "multiple"},
  "collision": {"mode": "multiple", "cooldown_seconds": 2.0},
  "outside_route_lanes_infraction": {"mode": "once", "cooldown_seconds": 2.0}
}
```

| Field | Default | Meaning | Benchmark limitations and impact |
| --- | --- | --- | --- |
| `global.mode` | `multiple` | `once` emits at most one trigger in total per route and repetition, across all reasons; `multiple` leaves the per-reason policies in control. | `once` keeps the first eligible event processed. Asynchronous callbacks mean this is not necessarily the earliest event by recorded frame. |
| `collision.mode` | `multiple` | `once` emits at most one collision trigger per route; `multiple` permits more; `disabled` emits none. Static, vehicle and pedestrian collisions share this policy. | Bench2Drive filters collisions using conditions including proximity and ego speed; filtered contacts cannot trigger. The launcher stops after the first accepted collision by default, so observing later collisions also requires `SUSTAINED_COLLISION_FRAMES=0`. This changes the launcher's early stop, not the benchmark criteria. |
| `collision.cooldown_seconds` | `2` | Non-negative finite simulation-time cooldown per other actor in multiple mode. | Even at `0`, only benchmark-accepted collisions can trigger; the benchmark's own filtering still applies. |
| `outside_route_lanes_infraction.mode` | `once` | `once` emits the first populated lane event update; `multiple` permits later updates; `disabled` emits none. | Bench2Drive maintains one cumulative event per route. Multiple triggers are updates to that event, **not necessarily separate departures**, and updates may continue after returning to the lane. The update frame may be later than the actual departure; distinct departures cannot be reliably inferred from this event alone. |
| `outside_route_lanes_infraction.cooldown_seconds` | `2` | Non-negative finite simulation-time cooldown between lane-event updates in multiple mode. | A cooldown of `0` can emit every populated update to the cumulative event, including updates that are not new departures. |

An optional fourth entry, `stuck`, reports a driver that no longer makes progress:

```json
"stuck": {"mode": "once", "cooldown_seconds": 2.0, "seconds": 10.0, "max_distance_m": 2.0}
```

It fires when the ego vehicle has moved less than `max_distance_m` in `seconds`, so it also catches a creeping car, which Bench2Drive's own 60 s blocked test can miss. Time spent at a red or yellow light does not count, either for the ego vehicle or for a vehicle queuing up to 40 m ahead in the same direction. Other justified waits, such as yielding to crossing traffic, do trigger; the replay then rejects the pair if PDM does not move at least 3 m either. Without this entry the trigger is off. It is on in `trigger_config_event_once.json`. With global `once`, a stuck event comes instead of any later collision on that route.

A cooldown of `0` disables our additional suppression. Cooldown has no practical effect after the first event in a per-reason `once` mode. Global `once` takes precedence over per-reason modes: after one trigger has been emitted, all later reasons are suppressed until the next route or repetition. It affects feedback triggers only; benchmark events and route behavior remain unchanged. Both reasons and their two fields are required; the global setting is optional for older config files and defaults to `multiple`. Unknown fields, invalid modes, and negative or non-finite cooldowns are rejected. Previous per-reason cooldown and mode environment variables are no longer read.

For a collision-only, single-event collection, use `FEEDBACK_TRIGGER_CONFIG`
with `feedback_pipeline/trigger_config_collision_once.json`. A disabled reason
does not consume the global `once` allowance; benchmark infraction recording
itself is unchanged.

Example:

```bash
FEEDBACK_TRIGGER_CONFIG=/path/to/my-trigger-config.json \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --one-scenario
```

`FEEDBACK_TRIGGER_CONFIG` is optional; it selects an alternative file rather than overriding individual fields. A relative path is resolved from the directory where the launcher is invoked. Monitoring defaults to enabled in the feedback launcher; set `FEEDBACK_TRIGGERS=0` to disable it. Output defaults to `outputs/feedback_closed_loop`, separate from the default evaluation launcher.

For a seeded feedback experiment, set `FEEDBACK_RANDOM_SEED` to an integer
from 0 to 4294967295. The launcher sets `PYTHONHASHSEED` before starting Python;
the evaluator seeds Python's global `random`, NumPy's legacy global generator,
and PyTorch CPU and CUDA generators before loading the evaluator or policy. It
also disables cuDNN benchmarking and requests deterministic cuDNN algorithms.
The value and hash seed are included in collection-run metadata. This is
opt-in and does not alter the standard evaluator. Set `TRAFFIC_MANAGER_SEED`
and `CARLA_SENSOR_NOISE_SEED` separately; they both default to zero. The
ScenarioRunner data provider uses its own independent generator, whose seed
is recorded when exposed by the installed ScenarioRunner. The
process seed is set once per evaluator, not reset per route. It does not seed
independently created generators or guarantee deterministic GPU operations,
CARLA physics, ScenarioRunner behavior, or checkpoint reconstruction.

```bash
FEEDBACK_RANDOM_SEED=0 TRAFFIC_MANAGER_SEED=0 CARLA_SENSOR_NOISE_SEED=0 \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --one-scenario
```

In a 2026-11-26 experiment on the source-built CARLA, VAD completed Town07
`RouteScenario_24948` with process, hash, Traffic Manager and sensor seeds set
to zero. The installed ScenarioRunner's independent seed was 2000. The run
emitted no configured lane or collision trigger, and no event window was
created; it therefore did not validate control alignment in a genuine event.
The ScenarioRunner provenance field was added after this experiment started,
so that run's database does not contain that field. Matching these seeds does
not establish that a different CARLA build reproduces an earlier run.
