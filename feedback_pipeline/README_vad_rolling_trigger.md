# Controlled VAD rolling-trigger checkpoint

`scripts/probe_vad_rolling_trigger.py` runs the real VAD model in the
restricted six-camera, two-vehicle scene. It sends a **synthetic** lane-event
callback through `CarlaTriggerAdapter`, the existing trigger policy and
`CheckpointEvents`. At the callback, the coordinator selects and pins the
latest previously captured rolling checkpoint no later than the requested
lookback; it copies the recipe before releasing the pin. This tests the real
trigger plumbing, but the event is injected and is not an observed infraction.

The checkpoint buffer captures the complete ego-control prefix, native vehicle
checkpoint blobs, the controlled Traffic Manager setup, and the experimental
camera/navigation configuration. The separate reconstruction and PDM probes
currently reconstruct the simulator **by replaying the prefix**; they do not
restore the native vehicle blobs or sensor internals. The source records a
bounded number of VAD frames directly to the feedback store. Once the callback
has selected the anchor, it selects a contiguous window with the requested
pre-anchor history and post-anchor continuation, persists the synthetic
trigger, and associates the saved dense route with the anchor. This is a
bounded controlled capture, not yet a production rolling image buffer.

If the callback is missing, checkpoint selection fails, the checkpoint digest
is wrong, or the selected window lacks history or continuation, the probe fails
instead of marking the event complete. It does not create ScenarioRunner state
or enable checkpoint capture in the production VAD launcher.

## Controlled result on 2026-11-25

A real VAD rollout injected one synthetic lane-event callback at tick 50. With
a requested 1.0-second lookback and 0.5-second checkpoint cadence, the adapter
selected a checkpoint 1.35 seconds before the callback. Its selected window
contains 20 VAD observations before the anchor, the anchor, and 60 subsequent
observations. The one-second pre-anchor history and three-second continuation
were selected after the callback, rather than preselecting an anchor.

In a reloaded-world test, replaying the selected 31-tick prefix reproduced the
anchor's sampled boundary, state, and navigation exactly. PDM-Lite then ran for
60 ticks using the source's saved dense route. All 852 selected VAD and expert
camera PNGs were decoded and checked at 1600×900. The comparison video contains
81 H.264 frames at 20 Hz: VAD alone before the anchor, then VAD and PDM-light
side by side, with the synthetic trigger marked. Their maximum sampled position
separation was 6.61 m; this is not a safety or preference assessment. The
correction remains pending and the data are not marked training-ready.

```sh
python scripts/probe_vad_rolling_trigger.py --port 55000 --tm-port 10500 \
  --checkpoint /path/to/vad_b2d_base.pth --lookback-seconds 1 \
  --checkpoint-interval-seconds .5 --event-tick 50 --history-ticks 20 \
  --continuation-ticks 60 --total-vad-ticks 90 --output /tmp/vad-rolling-source
# Validate the returned anchor using validate_vad_controlled_anchor.py, then:
python scripts/probe_vad_to_pdm_checkpoint.py --port 55000 --tm-port 10500 \
  --feedback-data /tmp/vad-rolling-source/feedback_data --anchor ANCHOR_ID \
  --ticks 60 --output /tmp/vad-rolling-pdm
```

The next step is a bounded production-capable image buffer and a real
benchmark-origin trigger in a scenario whose ScenarioRunner and actor lifecycle
state can be reconstructed. This test does not establish those capabilities.

A separate [real lane-criterion probe](README_lane_criterion_checkpoint.md)
now tests the callback with an actual standalone Bench2Drive criterion. The
recorded VAD-control replay produced no criterion event in the tested window; a
separate manually steered branch produced one and selected a checkpoint. It is
not a full Bench2Drive or VAD-origin infraction.
