# Real lane criterion in a restricted checkpoint scene

`scripts/probe_lane_criterion_checkpoint.py` exercises Bench2Drive's actual
`OutsideRouteLanesTest` in the restricted six-camera checkpoint scene. The
probe initializes the criterion at a reconstructed anchor and forwards a real
`TrafficEvent.set_dict` update through `CarlaTriggerAdapter` and
`CheckpointEvents`, following the evaluator's update-frame convention. The
rolling coordinator can then select a checkpoint before the criterion event.

There are two explicitly different modes:

- `recorded-vad-controls` replays controls from the recorded VAD source. It
  does not rerun VAD. Every sampled simulator state is compared with the source.
- `manual-steering` applies deliberate fixed controls to exercise the criterion.
  This branch is not VAD driving and is not a full Bench2Drive evaluation.

When an event is accepted, the probe stores the selected checkpoint recipe and
its reference sampled state and navigation. `validate_lane_criterion_checkpoint.py`
checks their digests and reconstructs the selected checkpoint on a reloaded
world, comparing its boundary, sampled state and navigation. Reconstruction
uses the recorded prefix: native vehicle/sensor snapshots and the lane
criterion's internal state are not restored. No full ScenarioRunner state,
actor lifecycle, real benchmark scenario or production event-window capture
is covered by this test.

In the recorded VAD-control branch tested on 2026-11-26, all 60 sampled states
matched the recording, and the standalone lane criterion emitted no event.
A first deliberately steered branch also produced no event and was retained as
a failed test. A second steering configuration produced a wrong-lane condition
and an actual `OUTSIDE_ROUTE_LANES_INFRACTION` criterion event. The trigger
adapter selected a rolling checkpoint approximately 1.2 seconds before that
event. The event is real for the standalone criterion but was induced by the
manual control; it is not an infraction observed in the VAD rollout.

Run against a dedicated checkpoint-enabled CARLA server, with the custom CARLA
Python egg and Bench2Drive scenario-runner dependencies:

```sh
python scripts/probe_lane_criterion_checkpoint.py --feedback-data /path/to/source/feedback_data \
  --anchor ANCHOR_ID --port 55000 --tm-port 10500 --mode recorded-vad-controls \
  --ticks 60 --output /tmp/lane-vad-replay
python scripts/probe_lane_criterion_checkpoint.py --feedback-data /path/to/source/feedback_data \
  --anchor ANCHOR_ID --port 55000 --tm-port 10500 --mode manual-steering \
  --manual-steer -0.25 --manual-throttle 0.75 --ticks 100 --output /tmp/lane-manual
python scripts/validate_lane_criterion_checkpoint.py --source /tmp/lane-manual \
  --port 55000 --tm-port 10500 --output /tmp/lane-checkpoint-replay
```

For the final manual-steering run, the criterion produced one wrong-lane
`OUTSIDE_ROUTE_LANES_INFRACTION` update after 24 controlled ticks. The
coordinator selected a checkpoint 1.20 seconds before that event and saved its
reference observations from the same run. On a separate world reload, replaying
the 31-tick prefix reproduced the selected boundary, sampled state and
navigation exactly. The front-camera video is captured from the simulator during
the manual branch, not from the original VAD run. The selected checkpoint is
stored as an experiment artifact; this probe does not yet create a production
event window or PDM correction for that real criterion event.
