# Audit existing benchmark event windows

`scripts/audit_benchmark_window.py` inspects a saved event window around an
anchor without creating or modifying feedback records. It reports continuity,
the history and continuation duration around the anchor, recorded six-camera
and GPS/IMU/speed synchronization, availability of the newer control fields,
and whether the anchor carries a simulator checkpoint and replay-verification
metadata. `--verify-artifacts` reads and checks stored artifact digests; without
it, artifact references are inspected but their bytes are not verified.
The diagnostic preflight report is always read and digest-checked when
assessing candidate-relative coverage; this does not verify camera artifacts
unless `--verify-artifacts` is supplied.
For a sampled candidate, `preflight_capability` exposes the report's actor
counts, unsupported reasons, unknown conditions, read errors and limitations.
The audit checks the report digest, candidate identity and reported capability
status before displaying these fields. A malformed or mismatched report is
reported as an error; absent fields remain unknown. This is diagnostic
evidence, not a simulator snapshot or a guarantee of restore support.

```sh
python scripts/audit_benchmark_window.py --feedback-data /path/to/feedback_data \
  --anchor ANCHOR_ID --verify-artifacts --output /tmp/window-audit.json
```

This is an evidence inventory, not a replay, training-readiness decision,
policy safety check or proof that ScenarioRunner state can be restored. Camera
digest verification does not compare pixels across runs. A `complete` window
only satisfies its original recording duration; it does not guarantee the
longer history and continuation needed for the current comparison goal.
Recorded drop counts are cumulative recorder counters and do not necessarily
indicate dropped frames inside the particular window.

In the 2026-11-26 offline audit, two genuine lane-event windows and one genuine
vehicle-collision window from the 2026-11-19 VAD benchmark runs each contained
14 consecutive frames. All six camera artifacts and GPS, IMU and speed records
were present and synchronized, and artifact digests verified. Each had only
0.25 seconds before the anchor and 0.4 seconds after it; all 14 frames lacked
the newer recorded policy-command and observed-control fields. None of the
three anchors carried a simulator checkpoint or was replay-verified. These
records therefore cannot supply the requested one-second pre-anchor history,
three-second continuation and checkpoint-based PDM rollout on their own.

## Town02 collision captures

A later Town02 route `28048` retry with the original scenario worker and
VAD produced a benchmark-accepted `COLLISION_STATIC` event. Its complete
window contains 91 consecutive frames: 1.25 seconds before its selected
anchor and 3.25 seconds afterward. All six cameras and GPS, IMU and speed
records are synchronized, and stored artifact digests verified. Every one of
the 90 policy-command / next-observed-control pairs agreed. This comparison
does not prove which controls were applied or that the scene can be replayed.
The recorder reported 38 cumulative drops at persistence, but none caused
a missing frame in this window. The second static collision was captured in a
separate window.

An earlier experiment with the frame-scheduled prototype captured a genuine
`COLLISION_VEHICLE` event against an Audi. Its separate 91-frame window also
has the required time around its anchor, synchronized camera and navigation
records, and verified artifact digests. That run used the experimental worker
and should not be conflated with the original-worker retry. Neither anchor
contains a simulator checkpoint or is replay-verified; neither event can yet
be used as a validated checkpoint-based PDM-Lite rollout.

`scripts/render_feedback_window.py` reads a complete collision window without
modifying the store and produces H.264 footage from the recorded camera
artifacts. `--layout six` renders a six-camera montage; `--layout front`
renders the front camera at 1600×900. The labels show time relative to the
anchor and collision. These are source VAD images, not a reconstruction.

```sh
python scripts/render_feedback_window.py --feedback-data /path/to/feedback_data \
  --anchor ANCHOR_ID --layout six --output /tmp/collision.mp4
```
