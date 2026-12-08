# Restricted background road behavior in the controlled root

`controlled_background_road.py` adds a clearly limited `py_trees` adapter
between the triggerer and scenario in the controlled route behavior parallel.
It delegates to the local `BackgroundBehavior._update_road_actors` and
`_set_actors_speed` methods for one traffic actor on an ordinary-width lane.
It records the requested desired speed, calculated percentage and lane actor
counts. The adapter checks selected local method source hashes and rejects
instance-level overrides. A boundary guard requires exactly one unstopped
traffic actor in one road lane and speed map. It is not
`BackgroundBehavior.update` and does not run that behavior's initialization
or termination.

With `--background-road`, the adapter is inert while the declared prefix is
recorded: the reactive-prefix backend does not capture arbitrary background
Traffic Manager calls during that prefix. At the boundary the probe manually
constructs the restricted road state, captures its road membership and
speed-calculation inputs, and attaches it to the already-running adapter. In
the fresh episode it remaps the actors, restores the provider cache and these
restricted inputs, and restores the adapter's running status before restoring
the controlled root. The same two methods then run once per continuation tick.

In the 2026-12-08 Town02 run, all 80 restricted road observations and desired
speed requests matched between source and reconstructed episodes. The source
requests ranged from about 31.54 to 33.06 km/h; sampled triggerer, scenario,
criterion, provider and physics records also matched for all 80 frames. The
expert moved about 6.07 m and the Traffic Manager-controlled actor about
5.07 m. Their minimum sampled center distance was about 10.23 m; that distance
is not a collision test. Source expert/traffic IDs 223/224 became 336/337.
The report and comparison summary are under
`outputs/feedback_closed_loop/scenario_route_root_background_road_20261208/`.
After adding the membership guard, a second run passed it and produced the
same 80-frame comparisons and speed range. Its report is under
`outputs/feedback_closed_loop/scenario_route_root_background_guarded_20261208/`.

This is a synthetic fixed-road subset, not a restored full background
behavior. It omits road-source creation and motion, junction and opposite-lane
state, dynamic actor lifecycle, other Traffic Manager calls, scenario worker,
sensors, VAD/PDM and real benchmark events. A matching request does not by
itself prove it took effect; the sampled physics and controls provide
additional, limited evidence. The root is ticked after each controlled world
step, and sampled boundary equality does not prove hidden simulator or Traffic
Manager state equality. A successful process exit only means the probe ran;
inspect the report and comparisons.

Run the controlled route-root probe on a dedicated checkpoint-enabled server
with the existing flags plus `--background-road`.

A later controlled experiment records these speed calls during the prefix;
its different initialization and replay scope are described in
[README_root_recorded_background_prefix.md](README_root_recorded_background_prefix.md).
