# Fresh benchmark replay with recorded ego controls

This opt-in experiment runs the normal Bench2Drive scenario in a fresh CARLA
process and feeds the source trace's recorded wrapper-returned ego controls to
the agent wrapper. It does not initialize from a simulator checkpoint, restore
ScenarioRunner/TM state, or run the original VAD policy again. It requires a
closed, loss-free trace with a complete submitted-control audit, matching route,
map, repetition, seeds, synchronous fixed-step and physics settings. Controls
are mapped by consecutive relative frames, and the run stops after the selected
last source frame. Window collection is disabled so diagnostic replay output
cannot be mistaken for original training data. The source digest and
source-to-target frame markers are recorded in the target trace.

Set `FEEDBACK_DETERMINISM_TRACE=1 FEEDBACK_CAPTURE_WINDOWS=0`,
`FEEDBACK_CONTROL_REPLAY_TRACE=/path/to/source.jsonl` and optionally
`FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME=SOURCE_FRAME`. Use the same route, seeds,
CARLA build and relevant trace settings as the source. The optional
`FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME=SOURCE_FRAME` saves synchronized camera
inputs for that one source-aligned frame in `replay_candidate_images/`; it
copies images before an asynchronous PNG write and can affect timing. This is
diagnostic evidence, not an event window or training data.

`scripts/audit_benchmark_control_replay.py SOURCE TARGET --output REPORT`
checks the planned stream and submitted commands and compares source/target
frames, sensors, actors, lights and observed controls. Its additional actor
summary compares matching episode-local IDs, types and roles; those IDs alone
are not proof of identity. Camera hashes require exact byte equality. Scenario
worker event ordering is reported separately from first per-frame differences.
No result from this script marks an anchor accepted.

On 2026-12-09, a Town02 source VAD run recorded a vehicle collision at frame
24273 and candidate 24251. Its source window has 91 consecutive frames,
1.4 seconds of history and 3.1 seconds of continuation; artifact hashes
verified. In a separate fresh benchmark, all 191 recorded controls from source
frames 24121–24311 were submitted and audited without trace errors or dropped
records. The collision was recorded at target frame 23765, corresponding to
the same relative source frame. Across 13,574 same-ID/type/role actor pairs,
the observed position, rotation, velocity, angular velocity and acceleration
matched exactly for all 191 frames; no actor-ID set differences were observed.
This includes static props and does not prove hidden state or actor identity.
The six camera hashes and overhead hash differed from the first compared frame;
numeric navigation observations, weather and observed traffic-light state did
not exceed the comparison thresholds. The scenario worker's observed event
order differed. At the candidate, the common-start gate rejects the six camera
hash differences and unvalidated scenario state. The source and target trace,
source event bundle and reports are in the main workspace under
`outputs/feedback_closed_loop/weather_event_28048_20261209/` and
`outputs/feedback_closed_loop/control_replay_weather_28048_20261209/`.

A second fresh recorded-control replay saved the seven actual camera inputs at
source candidate 24251 (target frame 159) and completed the same 191-control
stream. Its observed same-ID/type/role actor poses and motion again matched
exactly across the compared frames, and the same vehicle collision occurred at
the aligned frame. The candidate PNGs were decoded and their raw bytes checked
against both source and target trace hashes before comparison. Across the six
model cameras, mean absolute BGR differences ranged from 1.32 to 11.83 on the
0–255 scale; 74.1%–86.1% of pixels had at least one differing channel. The
overhead mean BGR difference was 2.19, with 59.1% of pixels differing. These
figures describe one frame and do not establish training equivalence. The
side-by-side images show the same layout with differences in rain and surface
rendering; they do not prove the cause of those differences. Images, metrics,
trace and reports are under
`outputs/feedback_closed_loop/control_replay_images_28048_20261209/` in the
main workspace. The exact-camera and unvalidated-scenario gates still reject
the candidate.

An additional fresh replay on 2026-12-09 sampled the ScenarioRunner tree at the
source candidate using `FEEDBACK_CONTROL_REPLAY_TREE_FRAME=24251`. Its 33-node
topology, names and statuses matched the source sample. The observed running
ScenarioTriggerer and DriveDistance fields, and the coupled ScenarioTimeout /
ActorBlockedTest fields, also matched within the report's numeric tolerance.
Thirty-one nodes lack individual state observations, including background,
criteria, weather and light behaviors; the worker was unlocked in both reads.
The report therefore leaves scenario-state validation false. In the same
191-frame replay, 191 background speed observations and 66 observed Traffic
Manager calls matched by frame and order under the same-ID/type/role assumption.
Neither observation covers all background or TM internal state. The tree and
background reports, source-aligned candidate images and replay trace are under
`outputs/feedback_closed_loop/control_replay_tree_28048_20261209/` in the main
workspace. `scripts/compare_benchmark_scenario_inventory.py` verifies the
source preflight artifact before comparing, and
`scripts/compare_replay_background_trace.py` compares paired observed calls.
