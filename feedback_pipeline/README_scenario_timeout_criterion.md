# Controlled timeout criterion reconstruction

`scenario_timeout_criterion.py` captures one narrow, event-free, running
criteria subtree: a `SUCCESS_ON_ONE` parallel containing the local
`ScenarioTimeoutTest` followed by a `WaitForBlackboardVariable` waiting for
a controlled route flag to become false. It requires the criterion's initial
`INIT` status, zero value and empty event list, and a true route flag. Restore
validates a fresh equivalent subtree, restores that flag and sets the parent
and both children to RUNNING. It checks the relevant local ScenarioRunner,
game-frame and `py_trees` source hashes.

This does not capture criteria with existing events or accumulated results,
map actors automatically, restore the enclosing route scenario or serialize
arbitrary blackboard values. The caller must own the global blackboard, choose
the corresponding actor, initialize `GameTime` and control the tree tick order.

The opt-in `--drive-distance --scenario-timeout --timeout-criterion` variant
of `scripts/probe_reconstructed_scenario_triggerer.py` combines this subtree
with the controlled timeout/distance parallel and reactive-prefix replay.
When the behavior parallel succeeds, the probe explicitly sets its controlled
scenario-active flag to false, representing the scenario end sequence; it
then ticks the actual criteria subtree. The waiter causes the parallel to stop
the criterion, whose real `terminate` method consumes the timeout flag and
emits a `SCENARIO_TIMEOUT` event. This is a manually assembled subtree and a
scripted end flag, not execution of an entire benchmark scenario.

In the 2026-12-08 Town02 run, the source expert/traffic IDs were 223/224 and
the restored IDs 336/337. Both branches produced one matching timeout event
at continuation index 23, or world-frame offset 24 from the boundary. Their
absolute event frames differed (135661 and 135805), as expected across
episodes. Criterion status, test status, actual value, flag effects and
relative event details matched on all 80 samples, as did the sampled
triggerer, timeout, distance, provider and physics records. The timeout flag
was cleared to `None` after criterion termination. The source and restored
observations and comparison summary are under
`outputs/feedback_closed_loop/scenario_timeout_criterion_reactive_20261208/`.

The run has no VAD/PDM, sensor suite, dynamic ScenarioRunner worker, actual
benchmark trigger or full behavior tree. Backend boundary checks cover
sampled state, not every hidden physics or Traffic Manager field. Process
success means the experiment ran; inspect the report's per-field comparison.
