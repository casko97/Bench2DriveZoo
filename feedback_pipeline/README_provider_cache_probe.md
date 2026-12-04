# Restricted ScenarioRunner provider-cache experiment

`provider_cache_probe.py` captures selected registered actors' cached scalar velocity, location and transform from `CarlaDataProvider`. Restoration requires an explicit source-ID-to-target-actor mapping and existing, unambiguous entries in all three target maps. It validates the complete mapping and values before writing and holds the provider lock used by `on_carla_tick`. The three cached values are recorded independently, including `None` locations and transforms; they need not represent an atomic simulator snapshot.

This is an experimental subset, not a simulator or full provider checkpoint. It does not create actors, update CARLA, restore the provider's actor pool, map, random state or `_all_actors` cache, or verify semantic actor correspondence. Provider getters do not take the updater lock, so concurrent readers can still observe intermediate assignments. A later provider tick overwrites these entries from the actual simulator actors. Do not apply it to a running benchmark without a controlled boundary.

On 2026-12-04 the dedicated Town02 probe captured one live actor's provider values and restored them into the cache entry of a separate live actor. The target's cached velocity, location and transform matched the source immediately after restoration. The isolated road update then produced the same 65.2442% speed percentage as the source, with the same requested Traffic Manager speed. After one world tick and the normal provider callback, the target cache reflected the target actor's real position again, approximately 94 meters from the copied source position. The result is `outputs/feedback_closed_loop/live_provider_cache_probe_20261204/report.json`.

The probe uses a manually assembled behavior, a real waypoint, a real provider cache and live actors, but it does not reset or restore the simulator, compare trajectories or establish that a Traffic Manager command took effect. The target actor is physically elsewhere. This result reinforces that provider-cache restoration must be coordinated with restoring CARLA actor state and a suitable tick boundary.

Run the probe with the local ScenarioRunner, matching CARLA egg and CARLA Python agents on `PYTHONPATH`, against an exclusively controlled disposable server:

```sh
python scripts/probe_live_background_road_speed.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The script reloads Town02, changes world settings and creates actors; it attempts cleanup. Unit tests cover missing and ambiguous registrations, invalid values, one-to-one mapping and validation before writes.

## Physics slot and provider cache together

`probe_provider_physics_restore.py` exercises a restricted same-episode restore using the local CARLA build's vehicle physics checkpoint API. In a dedicated synchronous Town02 world it drives one manual vehicle, saves that actor's physics slot and provider cache without advancing the frame, records a suffix with fixed controls, restores both the same actor's slot and cache, and reapplies the same controls. It compares sampled transform, linear and angular velocity, acceleration, controls and provider entries after each tick. The restore uses the same actor ID; it does not exercise fresh-world actor mapping. It checks that the frame did not advance during capture or restore, but cannot provide a server-wide barrier against another client.

On 2026-12-04, a 20-frame controlled run using `-CheckpointFixedNoSleep` matched all these sampled fields and controls exactly after restore. The provider cache also matched immediately after restore and on each sampled suffix frame. The report is `outputs/feedback_closed_loop/provider_physics_restore_probe_20261204/report.json`. This result covers one manual actor and one same-episode suffix. The world clock, traffic lights, map props, sensors, Traffic Manager, ScenarioRunner behavior trees, other actors and contact/solver state were not restored or validated, so it is not evidence that an actual Bench2Drive event can be reconstructed.

Run with the local ScenarioRunner, matching checkpoint-enabled CARLA egg and CARLA Python agents on `PYTHONPATH`, against an exclusively controlled disposable server:

```sh
python scripts/probe_provider_physics_restore.py --port 36000 --suffix-frames 20 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The probe reloads Town02, changes settings, creates and drives an actor, and attempts cleanup.

## Two vehicles and a restricted road update

`probe_road_update_physics_restore.py` extends the same-episode experiment to two manual vehicles. At a controlled boundary it saves both physics slots, both provider-cache entries and the restricted road membership. Each suffix step runs the actual ScenarioRunner `_update_road_actors` and `_set_actors_speed` methods, records desired-speed requests through a fake Traffic Manager sink, applies fixed manual controls to both vehicles, ticks and samples their state and provider entries. It restores the same actors, the provider entries and the road membership, then repeats the suffix. The route waypoint and remaining road-behavior parameters are manually supplied and held fixed, not reconstructed from a full behavior tree. The fake sink records desired speeds but does not control either vehicle.

On 2026-12-04 a 20-frame Town02 run with `-CheckpointFixedNoSleep` matched all sampled fields, controls, provider entries, road percentages and desired-speed requests exactly for both vehicles. Both vehicles moved; the minimum sampled center-to-center distance was approximately 34.43 m. The generated report is stored as `outputs/feedback_closed_loop/road_update_physics_restore_probe_20261204/report.json`. This single isolated case does not cover interaction, collisions, live Traffic Manager behavior, sensors, world time, traffic lights, actor lifecycle, dynamic route updates or the rest of ScenarioRunner.

Run with the same environment and dedicated server requirements as the single-vehicle probe:

```sh
python scripts/probe_road_update_physics_restore.py --port 36000 --suffix-frames 20 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The next step is to test how a real Traffic Manager continuation interacts with this restored boundary; that requires the separately supported TM reconstruction approach and should not be inferred from the fake-sink result.
