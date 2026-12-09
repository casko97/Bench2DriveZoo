# Experimental CARLA batch request and response observations

Set `FEEDBACK_DETERMINISM_TRACE=1 FEEDBACK_BATCH_RPC_TRACE=1` to observe
Python `carla.Client.apply_batch_sync` calls. CARLA's Python binding does not
expose a constructed `SpawnActor` command's blueprint and chained commands,
so the opt-in wrapper observes its constructor and `then()` calls and retains
the original CARLA objects. The actual call receives the same objects and
arguments and its original result or exception is forwarded. Each batch record
includes supported command fields, `do_tick`, response IDs/errors and frame
observations. The tracer records actor blueprints with typed attribute values.
Unknown command types and commands whose construction was not observed are
marked unsupported. Serialization failures or the bounded 10,000-object
registry limit emit trace errors; the normal complete-trace reader rejects them.

`scripts/audit_benchmark_batch_rpc.py TRACE --output REPORT` reports paired
calls, command types, response failures and unsupported commands. A complete
batch-field report applies only to the observed Python calls; it does not prove
that all mutations went through these hooks. Direct world or actor RPCs,
asynchronous `apply_batch`, client-side or server-side hidden TM state,
scenario state and sensors remain outside its coverage. Begin and end frame
reads and trace sequence are not an atomic server execution order. Installing
Python class wrappers and performing reads can affect timing.

A dedicated headless CARLA probe captured a `vehicle.audi.a2` blueprint,
spawn pose, chained `SetAutopilot(False, 8800)` and successful actor response,
then destroyed the test actor. The asynchronous server advanced many frames
between observations; this probe verifies the binding hook, not deterministic
replay or timing fidelity.

In a 2026-12-09 Town02 route 28048 VAD repetition, the closed trace recorded
298 paired batch calls. Three calls were nonempty: they contained three spawn
commands, each with a failed CARLA response, and two later destroy commands
with successful responses. All commands in these calls had supported recorded
fields; three calls had different begin/end frame reads. The trace closed with
zero dropped records and trace errors. The route produced no accepted feedback
trigger, so this is not event-bound evidence. The trace and audit are in
`outputs/feedback_closed_loop/batch_rpc_28048_20261209/` under the main
workspace. A failed spawn response is retained as a result, not a successful
actor or proof that the rest of the benchmark can be reconstructed.
