# Bench2Drive determinism investigation

This is an investigation of the current local Bench2Drive/CARLA setup, not a
claim that a particular setting fixes reconstruction. The goal is to identify
the first differing simulation frame in repeated runs of the same route and
build, before attempting event-window or policy-branch reconstruction.

## Already configured

The local leaderboard evaluator sets synchronous mode and a fixed 0.05-second
step before loading each route's map with `reset_settings=False`. It enables
synchronous Traffic Manager and reseeds it after loading the world. The local
CARLA 0.9.15 `WorldSettings` constructor used by the evaluator defaults to
substepping on, a maximum substep of 0.01 seconds and ten substeps; the fixed
step satisfies the documented limit. Deterministic ragdolls are enabled.
These are configuration and code observations; effective settings should also
be captured from the running world after each reload.

The feedback launcher supports explicit `FEEDBACK_RANDOM_SEED` and separate
Traffic Manager and GNSS/IMU seeds. ScenarioRunner's data provider has a
separate NumPy `RandomState`, seeded 2000 in this checkout and reset by its
cleanup. Its value is now recorded when available. The process seed is applied
once, not independently for every route; independently constructed random
generators must be investigated separately.

The previous seeded Town07 comparison recorded the same model and seed labels,
but the saved comparison at 10.5 seconds since recorder start reported an ego
position difference of 5.65 m and an orientation difference of 30.84 degrees.
Its actor mapping and snapshot coverage were explicitly unverified, so this
is evidence of an unresolved difference, not a proven diagnosis. The later
Town02 route was compared to a published evaluation on another simulator build,
and cannot be used as a same-build repeatability test.

## Main candidate: scenario scheduling and actor lifecycle

The local `leaderboard/scenarios/scenario_manager.py` starts a scenario-building
thread that calls `build_scenarios` and `spawn_parked_vehicles`, then sleeps for
one *wall-clock* second. The tick thread advances simulation independently.
Those operations can spawn actors and modify the behavior and criteria trees;
the frame on which they take effect can depend on process scheduling and VAD
inference speed even when all random seeds match. This is a code-supported
mechanism to test, not proof that it caused the earlier divergence.

Do not simply call `build_scenarios` on the sole tick thread: runtime scenario
initialization can call `world.wait_for_tick()`, which needs another thread to
advance the world. Replacing the wall-clock worker needs an explicit
frame-based protocol that preserves the required tick handshakes, deterministic
ordering of mutations and a single designated tick owner. It changes benchmark
execution timing and must remain an opt-in experiment until validated.

The Town02 candidate run also logged 47 failed traffic spawn attempts. A failed
spawn can change the actor set and subsequent random-number consumption, but
the warnings alone do not establish why the current run differs from a
published evaluation. Log attempted blueprint, transform, response, actor
identity and simulation frame, including retries, before assigning a cause.
The provider already batches some spawn operations but also uses individual
`try_spawn_actor` and autopilot calls; batch conversion must check responses,
preserve command ordering, and avoid adding unintended ticks.

## Settings and experiments worth testing

1. Record and assert the effective sync, fixed-step and substep settings after
   map load; retain one tick owner and the per-load TM seed. Keep map, asset
   fingerprints, weather, spawn order, seeds, policy and build fixed.
2. Seed CARLA pedestrian navigation with `world.set_pedestrians_seed` after
   each world load for scenarios that use walker navigation. This is separate
   from deterministic ragdolls and does not serialize walker state.
3. Compare the existing TM hybrid-physics mode with it disabled. Hybrid mode
   changes whether distant traffic has full physics; disabling it can cost
   performance and can change benchmark behavior. It is a controlled
   sensitivity test, not an established fix.
4. In the custom CARLA build, test `-CheckpointFixedNoSleep` consistently in
   source and replay. It changes the vehicle physics sleep threshold, has been
   useful in restricted checkpoint probes, and is not passed by the normal
   Bench2Drive launcher. It changes physics behavior and is not a general
   determinism guarantee.
5. Isolate model effects: save the exact observations and compare repeated VAD
   outputs offline, then compare simulator runs using the same verified ego
   control sequence. `torch.use_deterministic_algorithms(True)` and an
   appropriate pre-CUDA cuBLAS workspace configuration are diagnostic options;
   custom VAD CUDA operations may not be covered or may fail under this mode.

## Suggested staged comparison

First instrument the unmodified benchmark to log, by simulation frame and
stable actor identity, scenario initialization, actor spawn/destroy attempts
and responses, traffic-light state, TM settings, ego commands and observed
controls. Preserve logs without changing the scenario worker. Run at least two
fresh same-build, same-route, same-seed repetitions and locate the first
divergence, separating actor-set/timing differences from ego control and
sensor differences. A recorded control sequence must be verified against the
actual application path before calling it an applied-control replay.

Then change one factor at a time: first an opt-in frame-based scenario
scheduling prototype, followed by individual hybrid-physics, walker-seed and
physics-sleep experiments where relevant. Compare the full prefix as well as
the event window. Run the same policy on both sides or apply a verified shared
control sequence; do not infer determinism from similar final positions alone.
Only after the initialization and continuation comparisons pass should the
pipeline attempt ScenarioRunner checkpoint integration.

## Town02 route 28048: instrumented experiment

Two fresh runs of the unchanged scenario worker used the same selected route,
local source build, VAD policy and seed values. Both reported synchronous
mode, 0.05-second fixed steps, substepping and deterministic ragdolls. The
process, TM and sensor-noise seeds were 0; the ScenarioRunner provider seed
was 2000. Fifteen selected input files had matching SHA-256 digests; this is
not a fingerprint of all map assets or the software environment. The launcher
selected different RPC ports for the two runs.

The trace stores frame snapshots, observed actor appearance/disappearance,
scenario-worker activity, individual provider spawn attempts and responses,
traffic-light states, input sensor hashes or numerical values, and VAD's
commands. A frame comparison uses 5 cm position, 0.05 m/s velocity, 0.5 degree
rotation and 1e-5 control tolerances. Camera hashes compare exact input bytes.
Images can differ in rendering without the underlying physical state differing.

The first camera hashes and VAD steering commands already differed in the
first observed frame; velocity exceeded its tolerance at offset 14 (0.7 s).
The first observed worker timing difference occurred at offsets 64 versus 65,
and an actor-count difference at offset 145. Those observations do not prove
what caused the initial image or control difference. The largest ego position
difference over the common prefix was approximately 4.91 m at offset 249.
The first saved front-camera preview pair also differs visibly, but those
previews went through JPEG compression and are not the raw model inputs.

The observer performs extra reads and hashing and can perturb wall-clock
thread scheduling. Actor lifecycle is inferred from frame snapshots, so an
actor appearing and disappearing between snapshots can be missed; not all
batch spawn attempts are intercepted. IDs are not matched across runs, and
the actor position comparison groups actors by type and role. Worker event
order is concurrent, and snapshot frames only bracket its work. These traces
do not capture every hidden simulator or scenario state.

Set `FEEDBACK_DETERMINISM_TRACE=1` for an opt-in trace on a single feedback
route; `scripts/compare_benchmark_traces.py --help` describes comparison and
manifest inputs. Set `FEEDBACK_FRAME_SCENARIO_SCHEDULER=1` as well to test the
experimental worker handoff. It requests a handoff on each frame when the
worker is idle and waits for acknowledgement, while allowing ticks to continue
if scenario initialization needs them. It changes benchmark timing, skips a
request while the worker is busy, and does not ensure that scenario mutations
occur on the requested frame. It is not a validated replacement for the
benchmark worker or a checkpoint reconstruction guarantee.

Two fresh runs with the prototype enabled had matching recorded settings and
17 selected input-file digests. They recorded 324 and 309 frames, with no trace
loss or snapshot races. All 323 and 308 handoffs were acknowledged on their
requested frames, respectively. The observed begin/end snapshots for worker
calls stayed within one frame, and their event sequences matched through the
common prefix. This is specific to this route and does not guarantee when a
mutation takes effect or whether another scenario blocks across ticks.

Despite that alignment, camera hashes and VAD steering differed at offset 0;
ego velocity exceeded its tolerance at offset 15. A corresponding spawn
attempt occurred at offsets 93 and 92, and actor counts differed at offset
93. The maximum ego position difference in the common prefix was 6.38 m at
offset 130. This does not isolate a cause or establish that the scheduler
increased divergence: the camera and policy outputs already differed, and two
repetitions are not a statistical comparison. It does show the prototype is
insufficient for reproducing this route. One prototype run dropped 63 recorder
frames due to the raw-byte budget; this did not affect the separate frame trace.
The drop counter is cumulative. A subsequent audit of its collision window
found 91 consecutive frames and complete 2.5-second before / 2-second after
coverage, while a separate lane window ended early and was marked failed.

The comparison reports and original trace files are under the ignored
`outputs/feedback_closed_loop/benchmark_trace_28048_*_20261126` directories.
For a more controlled follow-up, retain the exact model inputs and test VAD
repeatedly on identical inputs, and separately use a verified shared ego
control sequence in fresh simulator runs. These tests distinguish model or
rendering differences from simulation and scenario scheduling effects.

The opt-in trace now also reports selected ScenarioRunner provider batch and
removal method boundaries. See [the provider trace notes](README_benchmark_provider_trace.md)
for coverage, the controlled live test and its limitations. The older traces
above predate this instrumentation; provider boundaries are not a complete
actor-lifecycle journal.
