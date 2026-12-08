# Controlled DriveDistance reconstruction

`drive_distance_checkpoint.py` captures a **running** local ScenarioRunner
`DriveDistance` condition: its target distance, accumulated distance and
previous actor location. A restore requires a fresh, INVALID node with the
same target distance and an explicitly supplied location factory. It sets
the node's status to RUNNING because `py_trees` otherwise calls `initialise`
on the first tick and replaces the restored previous location. The helper
checks the exact local condition, distance helper and tree-tick source hashes.
It rejects non-finite, incomplete, incompatible or non-running states.

The caller must supply the correctly remapped actor, a valid provider cache,
and exclusive control of ticks and tree state. This is a controlled subset,
not an actor, provider, tree or simulator checkpoint; other tree nodes,
blackboard values and worker state are not restored. It is not connected to
benchmark checkpoint capture.

`scripts/probe_reconstructed_scenario_triggerer.py --drive-distance` adds the
condition to the controlled reactive-prefix experiment. The expert is held
for 40 ticks and then driven for 20 ticks before capture. The condition starts
only after the first world tick and provider-cache refresh. The backend then
reconstructs the declared prefix in a fresh episode, the actor/provider and
triggerer subsets are restored, and both continuations tick the condition
until it reports SUCCESS. It is not ticked after success, approximating the
isolated child-completion behavior, not a restored full behavior tree.

In the 2026-12-08 Town02 run, the running node had accumulated 0.345644 m at
the boundary, with a 5 m target. All 80 continuation samples matched; source
and restored conditions first returned SUCCESS at zero-based frame 65, with
5.044850 m accumulated. Triggerer, provider and sampled physics records
also matched for all 80 frames, and the expert moved approximately 6.07 m.
The source expert/traffic IDs 449/450 were remapped to 562/563. The report
and comparison summary are in
`outputs/feedback_closed_loop/scenario_drive_distance_reactive_refreshed_20261208/`.

An earlier probe initialized the condition before the first tick and recorded
an apparent 160.37 m jump, causing premature SUCCESS. The observation is
consistent with a stale initial actor proxy; the failed probe did not retain
the two locations needed to prove that cause. Initializing after a tick and
provider refresh produced the nonzero but plausible boundary above.

This remains a manually assembled scenario and declared prefix, with no
VAD/PDM, sensors, active ScenarioRunner worker, full tree or collision replay.
The backend checks sampled boundary state rather than every hidden physics or
Traffic Manager state. Run the existing reactive-prefix probe command with
`--drive-distance` and a dedicated checkpoint-enabled server to reproduce it.
