# Benchmark submitted-control trace

With `FEEDBACK_DETERMINISM_TRACE=1`, the feedback evaluator records the policy
command and the command returned by the benchmark agent wrapper on every
policy step, whether or not event-window capture is enabled. The two commands
are kept separately because the wrapper can alter the policy result. These
records are observed before the ScenarioManager applies its returned command;
they do not prove execution by CARLA and do not capture other command sources.

`scripts/audit_benchmark_submitted_controls.py TRACE --output REPORT` requires
a closed, loss-free trace without instrumentation errors, then checks frame
coverage, ordering, duplicates, valid control values and policy agreement. It
also compares submitted controls to the following frame's observed ego control,
reporting field differences without declaring execution or replay fidelity.

In a 2026-12-09 Town02 route 28048 VAD run, the trace closed with 317
consecutive observations, submitted controls and world frames; the audit
found no missing, duplicate, invalid or mismatched policy records. Among 316
following observed controls, 34 matched exactly and 282 differed in gear only.
Automatic gear behavior is a possible explanation, not a proof of execution.
The run recorded a vehicle collision at frame 182 and selected candidate frame
159, 1.15 seconds earlier. The event window contained 91 consecutive frames,
with 1.35 seconds of history and 3.15 seconds of continuation, and its artifact
digests verified. The coupled timeout/blocked-test observer accepted its
candidate state; the tree worker remained unlocked. The window writer dropped
58 other frames while saving. The trace, audits and event data are in the main
workspace under `outputs/feedback_closed_loop/submitted_controls_28048_20261209/`.

The observed control stream is only one part of a replay recipe. Actor and
Traffic Manager mutations, scenario-worker ordering, provider state, traffic
lights, sensors and other simulator state still require complete capture and
fresh-process reconstruction. The production checkpoint guard remains enabled.
