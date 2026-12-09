# Partial background behavior observation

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
