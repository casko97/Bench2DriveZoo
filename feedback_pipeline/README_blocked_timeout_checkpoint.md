# Coupled timeout and blocked-test state

`ScenarioTimeout.initialise()` writes `AC_SwitchActorBlockedTest=False`.
`ActorBlockedTest.update()` consumes that switch, stores `_active=False` and
a last-valid time, and clears the switch to `None`. When the timeout
terminates it writes `True`, which the criterion consumes on its next update.
A snapshot containing only the switch cannot reconstruct the criterion's state.

`blocked_timeout_checkpoint.py` provides a controlled, source-guarded
snapshot of one running timeout and one running, event-free blocked criterion
when the shared switch is present and `None`. It records the timeout state,
criterion configuration and active flag, and its last-valid timer relative to
`GameTime`; a zero timer is preserved separately because the benchmark uses its
truthiness. Restore requires a fresh compatible target, a clock that preserves
the timer's truthiness, and exclusive ownership of the tree and blackboard.
Existing standalone timeout capture keeps rejecting a consumed switch by
default; the coupled path explicitly opts into capturing it.

The controlled test ticks the actual ScenarioRunner behaviors with controlled
actor velocity and game time, and compares the source and restored continuation
through timeout, reactivation and blocked events. This does not capture earlier
events, actor/provider state, other criteria, multiple matching timeout nodes or
concurrent tree mutation. It is not a full benchmark checkpoint or a replay
validation. The optional scenario inventory attempts this coupled observation
only when exactly one running timeout and one running blocked criterion are
present; its frame bounds remain observational and non-atomic.

In a 2026-12-09 Town02 route 28048 VAD repetition, the route reached 100%
without an accepted feedback trigger, so there is no event-bound sample. The
latest retained preflight sample (frame 344) observed one running timeout and
one running blocked criterion. The coupled observer accepted their state:
the shared switch was present and `None`, the criterion was inactive, and
both the timeout and last-valid timer had elapsed about 10 seconds. The
individual strict timeout observer still reports an error for that consumed
switch, as intended. The sample's frame reads matched and its inventory had no
traversal errors; the scenario worker was not locked. The combined trace
closed with 319 frames and observations, zero dropped trace records and zero
trace errors. Results are in the main workspace under
`outputs/feedback_closed_loop/blocked_timeout_28048_20261209/`. This confirms
that the controlled observer accepts a real sampled state, not that restoring
it recreates the full benchmark or that an event was captured in this run.
