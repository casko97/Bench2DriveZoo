# Real benchmark event source bundle

`export_benchmark_event_source.py` joins a closed, loss-free trace to a complete
feedback event window. It verifies artifact digests and checks that every stored
window frame matches the trace's frame time, policy command and submitted
command. It exports the consecutive trace ticks from the first observed frame
through the end of the window, all other trace records in their observed
sequence, the diagnostic candidate, and event/window/frame records with artifact
references. Image bytes remain in the separately retained feedback store. The
export refuses missing commands, gaps, mismatched records and invalid candidate
links. Its `replayable` flag is always false: observed trace events are neither
complete nor an atomic RPC ordering.

For the 2026-12-09 Town02 vehicle collision, the exported bundle is
`outputs/feedback_closed_loop/submitted_controls_28048_20261209/event_source_bundle_with_frames.json`
under the main workspace. Its 194 ticks cover frames 29–222, including candidate
159 and collision 182. The original trace includes earlier lifecycle records:
the ego spawn attempt/result span frames 14–15. The first sampled world frame
and submitted command are frame 29. The ego spawn trace records a requested
location and resulting actor type, but not the requested rotation, resolved
blueprint attributes or exact server-side mutation boundary. Consequently it
cannot be used as a complete initial actor recipe; this is an early concrete
blocker before attempting to reproduce the collision. Later provider and TM
trace records likewise cover selected wrappers rather than every mutation.

For a different event, retain its feedback store and run:

```sh
python scripts/export_benchmark_event_source.py --trace /path/to/determinism_trace.jsonl \
  --feedback-data /path/to/feedback_data --anchor ANCHOR_ID --output /path/to/new-bundle.json
```
