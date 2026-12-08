# Controlled ScenarioTimeout and parallel-tree reconstruction

`scenario_timeout_checkpoint.py` captures a running local `ScenarioTimeout`:
its duration, scenario name, elapsed `GameTime`, and the presence and values
of its blocked-test switch and scenario-timeout blackboard flag. Restore
rebases the elapsed duration on an already initialized target `GameTime` and
sets the fresh node to RUNNING so that `py_trees` does not reinitialize it.
It preserves the distinction between an absent timeout flag and a present
flag with value `None`. The helper checks the local timeout, clock and tree
tick implementations against recorded source hashes.

This does **not** restore the complete `GameTime` clock. The caller must
initialize and advance the target clock once per simulator tick, ensure the
correct timeline and own the global `py_trees` blackboard. Wall-clock time,
other blackboard keys, timeout criteria, scenario worker state and actor or
simulator state remain outside the snapshot. Restoring the two selected
blackboard keys can affect other behaviors in the same process.

`controlled_scenario_parallel.py` guards one specific running
`SUCCESS_ON_ONE` parallel containing a running `DriveDistance` followed by a
running `ScenarioTimeout`. It restores the parent RUNNING status only after
both child subsets have been restored. This is not a general tree serializer.
It models the parent and child types observed in the real collision inventory,
but it does not restore the surrounding benchmark tree or its state.

With `--drive-distance --scenario-timeout`,
`scripts/probe_reconstructed_scenario_triggerer.py` runs this controlled
parallel in the moving reactive-prefix experiment. The source clock starts
with the first provider-refreshed world tick. After reconstructing the prefix,
the target clock is restarted and initialized from the target boundary tick;
the timeout's elapsed time is rebased onto it. The parallel is ticked until
it completes and is not ticked afterward. Because the timeout comparison is
strictly greater-than, floating-point differences near its threshold could
change the completion frame in other runs.

In the 2026-12-08 Town02 run, the source boundary game time was approximately
3.00 s, the target boundary clock was 0.05 s, and the saved timeout had
approximately 2.95 s elapsed of its 4.12 s duration. Across 80 continuation
samples, timeout and parent statuses, selected blackboard effects, triggerer,
distance-node, provider and sampled physics records matched. Both timeouts
completed at zero-based frame 23, set both observed flags to `True`, and the
parallel invalidated the still-running distance child. The expert moved about
6.07 m. The report and adjacent comparison summary under
`outputs/feedback_closed_loop/scenario_timeout_tree_reactive_20261208/`
contain the complete observations.

There was no full ScenarioRunner tree or worker, VAD/PDM, sensor suite or
collision replay. The route and trigger registry were constructed manually
and reused, and the backend validates sampled boundary state rather than all
hidden simulator or Traffic Manager state. A successful process exit only
means the experiment ran; inspect the saved comparison before drawing a
conclusion. Use the same dedicated-server command as the reactive-prefix
probe with both `--drive-distance` and `--scenario-timeout`.
