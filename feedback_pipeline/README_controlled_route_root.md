# Controlled route-root reconstruction

`controlled_route_root.py` builds a deliberately partial route root. Its
behavior parallel ticks a running `ScenarioTriggerer` before one controlled
scenario sequence. Its criteria branch is built by the local
`RouteScenario._create_criterion_tree` and contains the real scenario-start
waiter, timeout criterion parallel and trailing `Idle`. The outer root is a
`SUCCESS_ON_ONE` parallel; its behavior branch is `SUCCESS_ON_ALL`.

The supported boundary has a running root and behavior branch, a running
triggerer and scenario sequence, and a running criteria sequence at index 1
with the start waiter complete and `Idle` not yet started. Restore first
reconstructs the triggerer, scenario and event-free criterion subsets, then
restores these parent statuses and criteria index. The helper validates the
specific topology, policies, selected local source hashes and fresh infinite
`Idle` state. It is not a general behavior-tree serializer.

With `--drive-distance --scenario-timeout --timeout-criterion --scenario-end
--trigger-scenario-start --route-root`,
`scripts/probe_reconstructed_scenario_triggerer.py` ticks this root in the
controlled moving reactive-prefix experiment. The triggerer sets the scenario
start flag during the prefix. After a fresh-episode prefix reconstruction,
the remapped actor, provider cache and supported tree subsets are restored.
The root is ticked once after each controlled world step in this probe; this
is not a claim that the benchmark's complete tick ordering has been replicated.

In the 2026-12-08 Town02 run, the selected root, triggerer, scenario,
criterion, provider and sampled physics records matched over 80 continuation
samples. The timeout event occurred in both branches at zero-based
continuation frame 23 (world-frame offset 24); the route flag stayed false
after the end sequence and the criteria sequence advanced to its running
`Idle`. The expert moved about 6.07 m. Source expert/traffic IDs 223/224
became 336/337; absolute event frames were 95237 and 95381. Reports are under
`outputs/feedback_closed_loop/scenario_route_root_reactive_20261208/`. The
fresh-`Idle` guard was added after the live run and is separately unit tested.

The root omits the benchmark's background behavior, weather, lights,
additional wrappers and criteria, dynamic scenario worker, sensors, VAD/PDM
and real benchmark event. Route and trigger data are manually assembled and
reused. The backend checks sampled boundary state, not all hidden simulator or
Traffic Manager state. A successful process exit only means the probe ran;
inspect its report and comparison fields.

An opt-in restricted road-speed adapter can also be added to this root; its
scope and separate results are documented in
[README_controlled_background_road.md](README_controlled_background_road.md).
