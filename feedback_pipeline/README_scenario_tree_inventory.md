# ScenarioRunner tree inventory at rolling candidates

Set `FEEDBACK_SCENARIO_TREE_INVENTORY=1` together with rolling checkpoint
preflight to observe the ScenarioManager's behavior tree at each sampled
candidate. A selected sample is included in the existing diagnostic preflight
artifact for an accepted trigger. On graceful shutdown the latest retained
sample is also saved under `checkpoint_preflight/route-*-latest-scenario-inventory.json`,
even if no trigger occurred.
When a selected candidate has an inventory, the benchmark-window audit
summarizes its node types, statuses, frame checks, truncation and errors. The
complete node list remains in the attached diagnostic artifact.

The inventory records up to 1,024 nodes' tree paths, names, Python types,
statuses and child counts. It reports truncation, shared nodes or cycles,
read errors, frame bounds and whether both frame reads match the candidate.
It is sampled on the evaluator thread after the policy returns and before
ScenarioManager applies its returned control and ticks the behavior tree.
The scenario construction worker is not locked and may modify the tree
concurrently. Same-frame reads do not guarantee atomicity. The node limit and
rolling preflight byte budget can omit nodes or evict old candidates; users
must inspect the corresponding flags and failures.

The inventory omits behavior-specific fields, blackboard state, timers,
pending operations, actor/TM state, and sensor internals. It is not a
ScenarioRunner snapshot and does not permit checkpoint capture or replay.
Inventory errors are included in the sampled diagnostic report without
invalidating the underlying CARLA capability sample.

In a 2026-12-08 Town02 route 28048 VAD run, a static collision and an
outside-route-lanes event each produced a 91-frame consecutive window. Their
selected candidate samples contained 33 tree nodes, with 27 RUNNING, 2
SUCCESS and 4 INVALID statuses. Both inventories reported matching candidate
frame reads, no truncation and no read errors. The tree included background
activity, scenario triggering, route criteria, weather and light behaviors.
The route did not complete after the collision; the diagnostic run was stopped
after the event windows were saved. The samples are observations, not proof
that the worker did not mutate the tree during the reads.

In the same run the writer saved two windows in 63.073 seconds total (55.028
seconds for the longest save), and all 68 reported frame drops occurred while
a save was active. This establishes that save-time pressure occurred in this
run; it does not prove the cause of drops in earlier runs.

Set `FEEDBACK_SCENARIO_NODE_STATE=1` along with the inventory to additionally
observe selected running ScenarioTriggerer, DriveDistance and ScenarioTimeout
nodes using the existing controlled-experiment serializers. Every node reports
an `observed`, `unsupported` or `error` state observation; errors include the
serializer's reason. These are source-guarded component observations, not a
claim that the full benchmark tree can be restored. Serializers read the live
blackboard and clock, and the worker remains unlocked. The observations add
work to the tick and may affect scheduling or the rolling byte budget. Other
nodes, including background activity, criteria, weather and lights, remain
unsupported; a successful individual observation does not enable checkpoint
capture or imply the sampled state is atomic.

In a 2026-12-09 Town02 route 28048 run, the combined trace closed with zero
trace errors and zero dropped trace records. The accepted outside-lanes window
has 91 consecutive frames and verified artifact digests. Its candidate is
1.15 seconds before the trigger and has 1.35 seconds of history and 3.15
seconds of continuation. The 33-node inventory has matching frame bounds and
no traversal errors: the controlled triggerer and DriveDistance observers
accepted their nodes, the ScenarioTimeout observer rejected the blocked-test
switch because it was not a present Boolean, and 30 nodes lack observers. The
recorded error does not distinguish an absent switch from a `None` value. The
local ActorBlockedTest consumes this switch by setting it to `None`, which is a
plausible explanation but was not captured in that run. Subsequent timeout
errors include a read-only switch diagnostic to distinguish those cases.
The window recorder dropped 59 frames during the run, all during its 59-second
save; the saved event window itself is consecutive. Outputs, trace and audit
are in `outputs/feedback_closed_loop/scenario_node_state_28048_20261209/`
under the main workspace. These observations do not make the trace complete:
only instrumented mutation paths are covered and no fresh-process replay was
performed.
