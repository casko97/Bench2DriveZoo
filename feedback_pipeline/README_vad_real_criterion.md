# Live VAD with the standalone lane criterion

`scripts/probe_vad_real_criterion.py` runs VAD in the restricted two-vehicle
Town01 scene and evaluates Bench2Drive's actual `OutsideRouteLanesTest` after
each synchronous tick. The criterion's event updates go through the normal
trigger adapter, rolling checkpoint selection, and bounded window recorder.
The VAD agent supplies every ego control after the initial stationary warmup;
there is no manual steering or synthetic trigger. The route and surrounding
scene are controlled and synthetic, and this does not run ScenarioRunner or
capture a full Bench2Drive scenario.

The experiment stops after the requested number of ticks if the criterion
does not fire. In that case the report says `no criterion event observed` and
does not create a trigger, event window, or anchor. If a trigger fires, the
probe continues for two seconds to complete the event window and checks that
it includes the selected checkpoint and enough source frames for the expert
comparison. Early events, missing history, dropped frames, or an incomplete
window fail rather than being labeled usable. Checkpoints remain unverified
until the separate anchor reconstruction succeeds. The run's outputs and any
event are still controlled experiment data, not training-ready examples.

Run on a dedicated custom CARLA server, with the VAD environment and CARLA
Python egg configured:

```sh
python scripts/probe_vad_real_criterion.py --checkpoint /path/to/vad_b2d_base.pth \
  --port 55000 --tm-port 10500 --ticks 90 --output /tmp/vad-lane-criterion
```

When a complete event is captured, use `validate_vad_controlled_anchor.py`
followed by `probe_vad_to_pdm_checkpoint.py` as in
[the controlled VAD source instructions](README_vad_controlled_checkpoint.md).
The source record identifies the standalone criterion, and the PDM comparison
validates its lane-event evidence and labels the trigger accordingly. It does
not require the mixed-source opt-in used for manual intervention tests.

This probe does not relax the production checkpoint guard. Prefix replay does
not restore ScenarioRunner, criterion state, actor lifecycle, or native sensor
state, and a successful controlled event is not proof that a real benchmark
event can be reconstructed.

In the 2026-11-26 test, VAD ran for 90 ticks (91 observation frames). The
standalone lane criterion emitted no events, the recorder dropped no frames,
and no trigger, anchor, or event window was created. Peak admitted raw image
bytes were 25,920,000 out of a 128 MiB budget. This negative result only
applies to the tested controlled scene and route.
