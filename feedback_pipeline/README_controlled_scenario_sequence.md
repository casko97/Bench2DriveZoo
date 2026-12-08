# Controlled BasicScenario start and end sequence

`controlled_scenario_sequence.py` wraps the controlled distance/timeout
parallel using the local `BasicScenario._setup_scenario_trigger` and
`_setup_scenario_end` builders. The resulting sequence contains the real
blackboard start waiter, the manually assembled behavior parallel, and the
real end sequence: set the route flag to false, then wait forever. A minimal
`BasicScenario` shell and a placeholder trigger point are used; the full
scenario constructor and `_create_behavior` are not run.

The supported snapshot is deliberately narrow: the parent sequence is
RUNNING at child index 1, the start waiter is SUCCESS, the controlled
parallel is RUNNING, and the end sequence has not started. Restore requires a
fresh target sequence, already restored parallel and true route flag, then
restores the parent index and completed start-waiter status. The helper
checks the selected local ScenarioRunner and `py_trees` method source hashes.
It does not serialize arbitrary sequence positions, nodes, actors, blackboard
state or a complete scenario.

With `--drive-distance --scenario-timeout --timeout-criterion --scenario-end`,
`scripts/probe_reconstructed_scenario_triggerer.py` uses this sequence in the
controlled moving reactive-prefix experiment. The harness explicitly marks the
scenario-active flag true before the prefix; it does not yet connect the
separate triggerer to this flag. After restoring the running sequence in a
fresh episode, it lets the real end builder clear the flag. The real criteria
subtree observes the flag and emits the timeout event. The end sequence then
remains RUNNING in `WaitForever`.

In the 2026-12-08 Town02 run, the selected start/behavior/end sequence,
timeout, criterion, distance condition, separate triggerer, sampled provider
and physics records matched for all 80 continuation samples. In both
episodes the end sequence started at zero-based continuation frame 23, and
one `SCENARIO_TIMEOUT` event was emitted at boundary-relative world-frame
offset 24. Absolute event frame IDs were 77099 and 77243. The source and
restored expert/traffic IDs were 223/224 and 336/337; the expert moved about
6.07 m. Reports are under
`outputs/feedback_closed_loop/scenario_actual_end_reactive_20261208/`.

This remains a controlled, manually assembled scenario: there is no complete
ScenarioRunner route worker or behavior tree, VAD/PDM, sensor suite or actual
benchmark event. Backend boundary checks cover sampled state, not all hidden
simulator or Traffic Manager state. A successful process exit only means the
probe ran; inspect its report and comparison fields.

## Trigger-linked start

The additional `--trigger-scenario-start` option links the controlled scenario
start variable to a real `ScenarioTriggerer` tick during the prefix. The
`BasicScenario` trigger constructor initializes the flag to false; the
triggerer then sets it true, the scenario's start waiter succeeds, and the
behavior and criterion subtrees start. At the boundary the triggerer is
already RUNNING and records the scenario as triggered. The controlled
triggerer lifecycle adapter preserves that status, cursor, triggered list and
registered flags; it rejects waypoint-follower blackboard state rather than
claiming to restore it.

In the 2026-12-08 Town02 run, the triggerer raised the start flag during the
prefix and the start waiter entered SUCCESS. After prefix reconstruction, all
80 sampled triggerer, scenario-sequence, timeout, criterion, distance,
provider and physics records matched. Both end sequences cleared the flag at
continuation frame 23; neither triggerer reactivated it afterwards. Both
criteria emitted the timeout event at boundary-relative world-frame offset 24.
The expert moved about 6.07 m; source expert/traffic IDs 223/224 became
336/337. The report and comparison summary are under
`outputs/feedback_closed_loop/scenario_triggered_start_reactive_20261208/`.

The triggerer is ticked individually, not as part of a restored benchmark
root tree. The route and trigger registry are manually assembled and reused,
and the behavior subtree remains controlled. There is no benchmark scenario
worker, sensor suite, VAD/PDM or actual benchmark event. The backend checks
sampled boundary state, not every hidden simulator or Traffic Manager field.
