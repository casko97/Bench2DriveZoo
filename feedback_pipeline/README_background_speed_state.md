# Experimental background speed-state restoration

`background_speed_state.py` captures the ordered actor-to-percentage mapping, ego target speed and scenario speed cap read by the local `BackgroundBehavior._set_actors_speed` method. The serialized data contains source-episode actor IDs; restoring it requires an explicit source-ID-to-target-actor mapping. The restore validates all fields, finite numbers, missing IDs and one-to-one actor mappings before assigning the three fields. Insertion order is preserved because the original method iterates the mapping in order.

This is a **restricted experiment**, not a checkpoint format or a supported integration. It does not establish that mapped actors correspond semantically or that they are alive. It does not capture `_all_actors`, road and junction structures, behavior-tree state, pending operations, scenario flags beyond the speed cap, random generators, CARLA or Traffic Manager state. In normal execution `_update_road_actors` and other behavior steps can change speed percentages before `_set_actors_speed` runs. Reproducing this one method therefore does not imply that a full `update()` or a rollout will match. No trigger or training path uses this module.

On 2026-12-04 `probe_background_speed_state.py` used the actual local ScenarioRunner method on two otherwise uninitialized behavior objects, synthetic actor proxies and fake managers. After a JSON round trip and explicit actor remapping, the original and restored method calls matched by mapped actor and order. The test covered an uncapped scenario (including the method's 90 speed limit) and a scenario cap of 40. There was no live simulator or Traffic Manager. The local report at `outputs/feedback_closed_loop/background_speed_state_probe_20261204/report.json` records the source path, method hash and commands; the output is generated and Git-ignored.

Run the probe with the local ScenarioRunner, matching CARLA egg and CARLA Python agents on `PYTHONPATH`:

```sh
python scripts/probe_background_speed_state.py --output /path/to/new-report.json
```

The next meaningful extension is to test restoration at an actual behavior update boundary in a controlled scene, including the state that can change these percentages before the speed method executes. That requires an explicit boundary and verified actor correspondence, and should remain separate from any claim of full benchmark reconstruction.
