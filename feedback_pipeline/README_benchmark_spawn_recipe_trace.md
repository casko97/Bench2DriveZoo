# Provider spawn recipe observations

Set `FEEDBACK_DETERMINISM_TRACE=1 FEEDBACK_SPAWN_RECIPE_TRACE=1` to
observe ScenarioRunner provider single-actor requests and resolved blueprints.
Each single request emits a correlated begin, blueprint and end record, with
its full requested pose and arguments, the selected blueprint ID and typed
attribute values, the returned actor's attributes and later observed pose,
and exceptions. Blueprints selected within provider batch requests are also
observed and linked to the provider call when provider tracing is enabled.
Typed blueprint values use CARLA's `as_bool`, `as_int`, `as_float`, `as_str`
and `as_color` accessors; `str(attribute)` in this CARLA build is a descriptive
representation, not an attribute value. Float conversion is through CARLA's
float accessor rather than the original text.

`scripts/audit_benchmark_spawn_recipes.py TRACE --output REPORT` checks that
observed single requests have one corresponding blueprint and result and
compares blueprint values with returned actor attributes. It reads a closed,
loss-free trace and reports batch blueprint parent coverage separately. A
paired record is not a successful spawn or replay guarantee. The provider may
adjust the requested pose, tick before returning, choose random spawn points,
issue chained commands, or act concurrently. The returned transform is a later
observation, not a confirmed server-side spawn transform. Direct calls outside
the instrumented provider, batch RPC responses and chained command details,
Traffic Manager internals and ScenarioRunner state are not fully captured.
Tracing adds synchronous reads and can affect scheduling. The production
checkpoint guard remains enabled.

In a 2026-12-09 Town02 route 28048 VAD repetition, the corrected typed
instrumentation recorded 62 paired single-spawn requests: 13 returned actors
and 49 returned no actor. For all 13 returned actors, selected blueprint type
and observed attribute values matched the returned actor's attributes. Three
batch blueprint observations had provider-call parents. The trace closed with
zero dropped records and zero trace errors. The ego request at frames 14–15
included its full requested pose and the selected `vehicle.lincoln.mkz_2020`
blueprint, before the first policy frame. No feedback trigger was accepted in
this repetition, so this is not event-bound evidence. The trace and audit are
under `outputs/feedback_closed_loop/spawn_recipe_typed_28048_20261209/` in the
main workspace. An earlier separate run under `spawn_recipe_28048_20261209/`
used `str(attribute)` and therefore its blueprint `value` fields are
CARLA's descriptive representations, not settable attribute values; do not
use those blueprint fields as a recipe.
