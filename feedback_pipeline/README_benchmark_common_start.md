# Conservative benchmark boundary comparison

`benchmark_common_start.py` compares BenchmarkTrace frame and policy-observation
records using caller-supplied, one-to-one mappings for episode-local actor and
traffic-light IDs. It checks the ego and nearby dynamic actors' type, position,
orientation, velocity and angular velocity; nearby unexpected target actors;
the ego's observed control; all observed traffic-light states, timers and
locations; weather; synchronized GPS, IMU and speed; and six synchronized
camera input hashes. Default numerical tolerances are recorded in the report
and can be supplied explicitly. Camera hashes require exact raw-image equality,
a deliberately strict criterion that can reject visually similar inputs.

For investigations where small weather differences are acceptable, the CLI's
`--weather-tolerance` can adjust the per-field limit, and its optional camera
pixel comparison can assess images without requiring identical hashes. Record
the chosen limits with the results; these checks do not establish that the scene
evolves similarly. That requires a separate continuation comparison under
similar ego controls, including nearby actors, traffic lights and scenario
behavior. Weather fields with different units or effects need individual
judgment; a single tolerance is not a general equivalence guarantee.

The comparison rejects missing observations, frame mismatch, actor read
failures, missing or different weather and unvalidated scenario state. Matching
frame reads do not prove an atomic capture. Actor/light correspondence and the
scenario-state validation flag are supplied externally; matching observed fields
does not establish hidden simulator, Traffic Manager or ScenarioRunner state.
The command-line wrapper does not offer a scenario-acceptance flag: until an
independent benchmark scenario verifier exists it always rejects on that gate.
It also checks the event bundle's source trace digest and candidate records.

The original 2026-12-09 vehicle-collision candidate compared against itself
with identity mappings matched seven nearby actors, 24 lights, observed ego
control and all nine listed sensors. The current gate still rejects that
identity comparison because its older trace lacks weather and no scenario-state
validation exists. This is a comparator sanity check, not a reconstruction.
Future determinism traces include the 14 CARLA weather fields; their reads,
like traffic-light reads, are not atomic with the world snapshot.
