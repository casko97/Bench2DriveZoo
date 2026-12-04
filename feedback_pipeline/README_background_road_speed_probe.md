# Controlled road-speed input experiment

`background_road_speed_probe.py` captures a narrow set of inputs to ScenarioRunner's `_set_road_actor_speed`: the actor location, current route and ego-waypoint transforms, road radii, junction-entry settings, ego target speed, caller multiplier and the ego velocity supplied by the caller. It can build an otherwise uninitialized synthetic behavior using reconstructed CARLA geometry. The caller must explicitly supply the captured velocity to the ScenarioRunner data-provider cache; the helper does not mutate that global cache or any live behavior.

This is not a checkpoint implementation. It does not choose which actors to process, reproduce `_update_road_actors`, capture actor or waypoint lifecycles, restore the provider cache or a complete behavior, verify actor correspondence, or establish that a state represents an atomic tick boundary. The caller passes a velocity value rather than the helper sampling a live provider. No benchmark or feedback training path uses this experiment.

On 2026-12-04 `probe_background_road_speed.py` ran the actual local `_set_road_actor_speed` and `_is_location_behind_ego` methods with CARLA's Python geometry types, synthetic actors and manually populated provider velocity caches. After a JSON round trip, the original and reconstructed calculations agreed in front, behind, junction-entry and rotated-heading cases. The front case exercised a non-saturated multiplier. In the junction case, changing only the provider's ego velocity from 5 to 9 changed the percentage from 0 to 10, demonstrating that provider cache state matters independently of the geometry supplied to this calculation. No CARLA server was used. The output includes both method source hashes and is at `outputs/feedback_closed_loop/background_road_speed_probe_20261204/report_v2.json`.

Run the probe with the local ScenarioRunner, matching CARLA egg and CARLA Python agents on `PYTHONPATH`:

```sh
python scripts/probe_background_road_speed.py --output /path/to/new-report.json
```

## Live CARLA calculation probe

The earlier version of `probe_live_background_road_speed.py` started from a dedicated server, enabled synchronous fixed-step operation and reloaded Town02. It spawned an ego vehicle and two background vehicles, ticked after spawning before reading their transforms, and filled the actual ScenarioRunner provider cache with its normal tick callback. It took the source actor's cached location, a real map waypoint and the ego's cached velocity, then ran the actual road-speed method. The probe rebuilt the limited inputs in a synthetic behavior using the same ego and the captured source location, applied the result to the second live actor, and sent both actors' resulting desired-speed commands to the live Traffic Manager. It verified the command arguments and that the observed world frame did not change across the comparison. The script now additionally exercises the road-actor update; see [the road-update experiment](README_background_road_update_probe.md).

On 2026-12-04 the final run at `outputs/feedback_closed_loop/live_background_road_speed_probe_20261204/report_v4.json` produced matching percentages of approximately 65.2442 and matching requested speeds of approximately 19.5733 km/h. The controlled radii were 0 and 100 so that the sampled calculation did not hit a clamp; they are test inputs rather than a reconstruction of benchmark behavior. The provider reported ego speed approximately 4.9997. Both Traffic Manager calls returned `None`; that is not proof of their later effect. The target actor was physically elsewhere: its calculation deliberately used the captured source actor location. No reset, continuation comparison, full behavior update or checkpoint was performed. Equal frame reads do not establish an atomic snapshot.

Earlier probe attempts exposed that immediately reading actors after spawn can yield stale transforms. The final script ticks before using those positions. Run only against an exclusively controlled disposable server; the script reloads the map, changes settings, creates actors and attempts cleanup:

```sh
python scripts/probe_live_background_road_speed.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output /path/to/new-report.json
```

The subsequent controlled `_update_road_actors` experiment is described in [the road-update notes](README_background_road_update_probe.md). Neither experiment establishes how to restore a full scenario.
