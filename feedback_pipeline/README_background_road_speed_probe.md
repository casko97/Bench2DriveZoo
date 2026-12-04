# Controlled road-speed input experiment

`background_road_speed_probe.py` captures a narrow set of inputs to ScenarioRunner's `_set_road_actor_speed`: the actor location, current route and ego-waypoint transforms, road radii, junction-entry settings, ego target speed, caller multiplier and the ego velocity supplied by the caller. It can build an otherwise uninitialized synthetic behavior using reconstructed CARLA geometry. The caller must explicitly supply the captured velocity to the ScenarioRunner data-provider cache; the helper does not mutate that global cache or any live behavior.

This is not a checkpoint implementation. It does not choose which actors to process, reproduce `_update_road_actors`, capture actor or waypoint lifecycles, restore the provider cache or a complete behavior, verify actor correspondence, or establish that a state represents an atomic tick boundary. The caller passes a velocity value rather than the helper sampling a live provider. No benchmark or feedback training path uses this experiment.

On 2026-12-04 `probe_background_road_speed.py` ran the actual local `_set_road_actor_speed` and `_is_location_behind_ego` methods with CARLA's Python geometry types, synthetic actors and manually populated provider velocity caches. After a JSON round trip, the original and reconstructed calculations agreed in front, behind, junction-entry and rotated-heading cases. The front case exercised a non-saturated multiplier. In the junction case, changing only the provider's ego velocity from 5 to 9 changed the percentage from 0 to 10, demonstrating that provider cache state matters independently of the geometry supplied to this calculation. No CARLA server was used. The output includes both method source hashes and is at `outputs/feedback_closed_loop/background_road_speed_probe_20261204/report_v2.json`.

Run the probe with the local ScenarioRunner, matching CARLA egg and CARLA Python agents on `PYTHONPATH`:

```sh
python scripts/probe_background_road_speed.py --output /path/to/new-report.json
```

The next step is a controlled live observation at a known update boundary: capture which branch `_update_road_actors` takes, the relevant waypoint and actor references, and the provider values it reads. This requires preserving the original method's behavior and handling its lane-ending and scenario-controlled actor branches; the present calculation alone does not cover them.
