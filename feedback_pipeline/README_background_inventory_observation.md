# Partial background behavior observation

The same optional inventory also records selected route-light state, route
weather progress, route timeout progress and the values read by junction
blackboard wait nodes. These observations are marked `partial`: for example,
the route definitions, complete light-manager state, criteria and behavior
tree worker state are not captured. The observer distinguishes an absent
blackboard key from a present key whose value is `None`, and returns an error
for unsupported values. Old event artifacts cannot be retroactively filled
with these fields; a newly recorded source and corresponding replay are needed
for a source-versus-replay comparison.

A running `ScenarioTimeout` whose blocked-test switch has been consumed and
set to `None` is also recorded as `partial`. Its timer and switch can be
observed, but the paired blocked-test state is required to reason about
restoration. Older samples reported this normal consumed-switch state as an
error; those samples remain unchanged.

For `INVALID` DriveDistance and ScenarioTimeout nodes, the observer records
selected current fields as partial observations. `INVALID` alone does not
prove a node is fresh: it may have been reset after running. The observation
does not authorize restoring the node, and old event reports are unchanged.

A running `ActorBlockedTest` with no prior result or events is now sampled as
partial state, including its configuration, actor ID, active flag, timer and
the presence and value of its blackboard switch. On a 2026-12-10 Town02
collision capture and fresh recorded-control repetition, these compared fields
matched at candidate frame 24788. The full scenario was not validated: 32
nodes remained unobserved, and the coupled timeout/blocked-test observer did
not apply because the timeout was inactive. Source and replay reports are in
`town02_24944_blocked_observer_source_20261210/` and
`town02_24944_blocked_observer_replay_20261210/` under the main workspace's
`outputs/feedback_closed_loop/` directory.

A fresh replay of the existing Town02 collision source on 2026-12-09 reached
candidate frame 24251 and emitted these observations without trace errors.
The scenario route blackboard key was present and true, weather and timeout
route indices were both 21 of 70, and previous night mode was true. The
background observer also returned partial state. The tree was read within the
candidate frame but was not locked. The 131 submitted source controls passed
the replay audit; 9,153 same-ID/type/role actor observations had identical
recorded motion, without establishing identity or hidden state. The original
event did not record these new fields, so no comparison of them is possible.
The trace and audit are in
`outputs/feedback_closed_loop/scenario_observer_replay_28048_20261209/`.

A newly captured Town02 vehicle collision on 2026-12-09 now contains the
expanded observations in its own selected pre-trigger inventory. The source
episode was stopped after recording the event; its trace has a closed footer
with zero trace drops. The first collision window was complete and consecutive,
with 1.30 seconds before candidate frame 159 and 3.20 seconds after it; all
artifact digests passed the window audit. The window reports 50 cumulative
recorder drops, so that count should not be mistaken for loss in this
consecutive window. Other later event windows were incomplete and rejected.

A fresh recorded-control replay matched all 191 submitted controls through
source frame 219. Its 13,551 same-ID/type/role actor observations had zero
recorded pose and motion differences, and the 191 observed background-speed
calls and 78 observed TM calls matched by frame and order. The source and
replay candidate inventories matched on topology and all recorded partial
fields, including the seven partial nodes for route lights, weather,
background, blackboard waits and timeout. Camera byte hashes differed from the
first paired frame. Same-frame reads are not atomic, actor IDs do not prove
identity, and 31 nodes remain without complete individual state observation;
hidden simulator and TM state remain unverified. Thus the anchor is still
pending and this comparison does not authorize takeover or training.
Source artifacts are in `outputs/feedback_closed_loop/scenario_observer_source_28048_20261209/`
and the replay and comparison reports are in
`outputs/feedback_closed_loop/scenario_observer_pair_replay_28048_20261209/`.

When `FEEDBACK_SCENARIO_NODE_STATE=1`, the scenario inventory also observes
selected `BackgroundBehavior` fields: route and ego indices, road and opposite
sources, junction structures, actor lists, speed bookkeeping and the provider
random generator state. Collection and mapping iteration order are preserved,
and route waypoints/options are hashed. The observation is marked `partial`:
it is not a restoration recipe or complete background/TM state. The tree and
worker are not locked; actor IDs are episode-local and hidden simulator state
is not observed. Collection limits or unsupported values are reported as
observation errors rather than silently omitted.

A 2026-12-09 Town02 VAD run completed without an accepted trigger. Its latest
retained sample at frame 334 was in road mode, with route index 68, one road
source, six background actors and no active junction. The partial background
observation succeeded. A separate fresh run replayed 306 source controls and
sampled the tree at the aligned boundary. The selected tree and partial
background fields, including random state, matched within the comparison's
numeric tolerance. The trace also recorded 306 matching background speed calls
and 569 matching observed TM calls under same-ID/type/role pairing. These are
non-event observations and do not validate active junctions, the full scenario
or hidden state. The retained latest-sample file is not cryptographically
linked to the source trace; the comparison verifies its frame/time and records
both digests, but the linkage relies on the run artifacts.

The source sample and trace are under
`outputs/feedback_closed_loop/background_state_event_28048_20261209/`; the
fresh replay and reports are under
`outputs/feedback_closed_loop/background_state_replay_28048_20261209/` in the
main workspace. `scripts/compare_benchmark_inventory_sample.py` compares a
retained non-event sample; event-bound comparisons use the verified feedback
artifact instead. Neither comparison sets `scenario_state_validated` true.

`scripts/compare_event_candidate_inventory.py` also compares a verified,
trigger-bound preflight artifact when the window is incomplete. It checks the
candidate's stored frame, time and commands against the source trace and the replay
marker, but the event record does not contain the source trace digest, so this
association still relies on the run artifacts. The comparison is diagnostic:
it does not change window status or establish replay support.

On 2026-12-09 a second Town02 VAD run recorded an outside-route-lanes trigger
at frame 338 and sampled the candidate at frame 314. The route ended before the
window was complete. The saved 60 consecutive frames contain 1.3 seconds of
history and 1.65 seconds after the candidate, less than the required three
seconds. Artifact digests passed verification, but the window and candidate
remain failed. Its artifacts and window audit are under
`outputs/feedback_closed_loop/background_state_event2_28048_20261209/` in
the main workspace. A matching inventory alone cannot make this window usable.

A fresh recorded-control replay of that run submitted all 319 source controls.
At source candidate 314 (replay frame 118904), the sampled tree and observed
partial background fields, including random state, matched. The candidate
was in road mode with six recorded background actors and no active junction.
Across all 319 frames, 22,658 same-ID/type/role actor observations matched pose
and motion exactly, while 319 background-speed calls and 649 observed Traffic
Manager calls matched by frame and order. The episode-local ID pairing is not
proof of identity; hidden TM and scenario state remain unobserved, 31 tree
nodes lack complete individual state observations, and camera hashes differed
from the first replayed frame. The failed window remains rejected, and this
does not validate a common start or establish checkpoint support. The trace and
reports are under `outputs/feedback_closed_loop/background_state_event2_replay_28048_20261209/`
in the main workspace.

The diagnostic image comparison supports `--source-trace TRACE --anchor ID`
for incomplete windows. It checks the stored preflight digest and candidate
frame, time and commands, the replay source digest and alignment marker, and
the decoded source and replay image bytes against their trace hashes. For this
event's candidate, the mean absolute BGR differences were 0.97–2.15/255 across
the six model cameras, with 53.5%–70.5% of pixels differing in at least one
channel. The overhead camera's mean difference was 0.54/255. Side-by-side PNGs
and per-camera metrics are in the replay's `candidate_comparison/` directory.
They show the same layout with differences in the rendered rain and wet surface;
this visual observation does not establish a cause or model-input equivalence.
The local CARLA `AWeather::CheckWeatherPostProcessEffects` applies a screen
drop material to scene-capture cameras when precipitation is positive, and
`ApplyWeather` also calls the weather blueprint. Those are possible places to
investigate render-state differences, not evidence that either caused this
particular mismatch.
