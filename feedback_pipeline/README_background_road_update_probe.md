# Restricted background road-update experiment

`background_road_membership_probe.py` captures ordered road-lane membership, scenario-controlled actor lists and the earlier experimental speed-state subset. Restoring requires explicit source-to-target actor mappings and builds synthetic road-source shells containing only actor lists. It validates the representation before changing the target behavior. It does not restore source waypoints, source activation, junction state, provider cache, actor state or a full ScenarioRunner behavior. The shells are suitable only for this isolated method experiment; no feedback capture or training path uses them.

The live CARLA probe in `probe_live_background_road_speed.py` now invokes the actual `_update_road_actors` method with a real Town02 waypoint, live source and target actors, and a ScenarioRunner provider cache updated from the simulator. The source behavior and road structure are manually assembled. For the reconstructed call, the target actor's provider location is temporarily overwritten with the captured source location; this deliberately isolates bookkeeping from the fact that the target is physically elsewhere. A second actor is listed as scenario-controlled, with a sentinel percentage that must remain unchanged. The live test covers an ordinary-width lane, not a lane-ending or full behavior-update path.

On 2026-12-04 the offscreen CARLA probe completed at a sampled Town02 waypoint with lane width 4.0. The original and reconstructed road updates both yielded approximately 65.2442% for the source/target actor and preserved the scenario-controlled actor's percentage of 17. Their subsequent Traffic Manager commands requested approximately 19.5733 km/h; both returned `None`, which does not establish server-side controller state. Both frame observations were equal, but this is not an atomic simulator snapshot. The report is `outputs/feedback_closed_loop/live_background_road_update_probe_20261204/report.json`. The manually selected road radii were 0 and 100 to avoid a saturated calculation. No world reset or trajectory comparison was performed.

`probe_background_road_lane_end.py` separately invokes the actual `_update_road_actors` method with synthetic actor proxies and a synthetic narrowing waypoint. It captures and restores actor membership, then checks the sequence of actor-side effects and the resulting percentages. On 2026-12-04 the original and restored calls both issued zero target velocity, light state 49 and autopilot disablement; both set the affected speed percentage to zero and left the scenario-controlled actor at 17 with no side effects. The report is `outputs/feedback_closed_loop/background_road_lane_end_probe_20261204/report.json`. This synthetic check does not demonstrate that real actor control RPCs or a real map's lane-ending behavior are restored.

For the synthetic probe, configure `PYTHONPATH` with the local ScenarioRunner, matching CARLA egg and CARLA Python agents:

```sh
python scripts/probe_background_road_lane_end.py --output /path/to/new-report.json
```

The tests do not establish simulator checkpoint support, behavior-tree state restoration, automatic actor correspondence, provider-cache reconstruction or equivalent trajectories. A full update also changes routes, junctions, sources and scenario parameters before and after the methods exercised here.
