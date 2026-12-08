# Controlled ScenarioTriggerer state experiment

`scenario_triggerer_checkpoint.py` captures a narrow subset of the local
ScenarioRunner `ScenarioTriggerer`: route cursor, ordered already-triggered
scenario names and the Boolean blackboard flags for registered scenarios. It
also records the ordered trigger names and positions, distance threshold,
route length and a SHA-256 digest of ordered route waypoint positions. Restore
requires these configuration values to match the separately constructed target.
Only the exact local `ScenarioTriggerer.update` implementation identified by
the source hash in the module is supported. Missing/non-Boolean blackboard
values, duplicate trigger names and incompatible targets are rejected.

This is a **controlled experiment**, not a production checkpoint interface.
The caller must stop concurrent tree and scenario-worker updates, provide the
correct corresponding ego actor and provider cache, and isolate the global
`py_trees` blackboard. Capturing and restoring flags can affect unrelated
behaviors sharing those names. Route geometry validation does not establish
actor mapping, CARLA physics, provider state, other blackboard values,
scenario worker queues or any other behavior-tree node's state. The module
does not enable benchmark checkpoint capture or claim whole-tree replay.

The test uses the actual local ScenarioRunner class with controlled Python
locations and a stubbed provider. It captures after the first scenario has
triggered and reset its flag, restores a new triggerer, then applies the same
seven ego positions. The route cursor, trigger decisions and Boolean flags
match at every step, including not triggering the completed scenario again.
No CARLA server or simulator reset is involved.

## Live actor probe

`scripts/probe_live_scenario_triggerer.py` uses a dedicated headless Town02
server, one real CARLA vehicle with physics disabled and the actual
`CarlaDataProvider` cache. It teleports the actor along a real map waypoint
route, refreshes the provider on each synchronous tick and captures the
triggerer after one scenario has fired and its flag has been reset. It then
compares seven subsequent triggerer decisions against a newly constructed
triggerer restored from that state, using the same actor and waypoint positions
in the same live world.

On 2026-12-08 the seven provider positions, statuses, cursor values, triggered
scenario lists and flags matched. The first completed scenario remained
inactive and the other two were triggered. The report is
`outputs/feedback_closed_loop/scenario_triggerer_live_20261208/report.json`.
This does not restore a CARLA world or actor state, exercise moving-vehicle
physics, run an active ScenarioRunner behavior tree, or establish that a
benchmark event can be reconstructed.

Start a dedicated checkpoint-enabled CARLA server, then use the same
`PYTHONPATH` and Python environment shown below with:

```sh
python scripts/probe_live_scenario_triggerer.py --port PORT \
  --output /path/to/new-report.json --confirm-dedicated-server
```

To run the controlled test with the local CARLA bindings and ScenarioRunner:

```sh
PYTHON_EGG_CACHE=/tmp/carla-egg-cache \
PYTHONPATH=/home/casko/phd-code/Bench2Drive/scenario_runner:/home/casko/phd-code/carla-casko/deterministic-cpt/PythonAPI/carla/dist/carla-0.9.15-py3.8-linux-x86_64.egg:/home/casko/phd-code/carla-casko/deterministic-cpt/PythonAPI/carla \
/home/casko/phd-code/Bench2DriveZoo/b2d_zoo-casko-carla.venv/bin/python -m pytest -q tests/test_scenario_triggerer_checkpoint.py
```
