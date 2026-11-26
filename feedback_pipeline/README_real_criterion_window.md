# Bounded window and PDM continuation for a lane criterion event

`scripts/probe_real_criterion_window.py` exercises a controlled end-to-end
path from an actual `OutsideRouteLanesTest` event to a bounded event window.
It replays recorded VAD controls to an existing anchor, compares the sampled
history and navigation with the original recording, then applies deliberate
manual steering until the standalone criterion fires. This is a mixed-control
test on a synthetic route, not an event observed while VAD was driving and not
a full Bench2Drive scenario. Its data is not ready for training.

The criterion event is forwarded through `CarlaTriggerAdapter` and the rolling
checkpoint selector to `AsyncWindowRecorder`. In the 2026-11-26 test, the
event occurred 1.2 seconds after the selected anchor. The complete source
window contained 85 frames, including 20 before the anchor, with no dropped
frames. Its raw image admission budget was 128 MiB and its peak admitted raw
image bytes were 129,600,000. This is not a bound on total process memory.
The probe waits for the writer without advancing the synchronous simulator;
the production capture path remains nonblocking. An earlier attempt without
that wait dropped frames and also hit the controlled scene's vehicle-distance
guard; its incomplete window was retained as a failure.

The selected checkpoint was independently reconstructed on a reloaded world:
boundary, sampled simulator state, and navigation matched exactly. Six-camera
images were captured again but were not required to match pixel-for-pixel.
This reconstruction replays a prefix; it does not restore native sensor,
criterion, or full ScenarioRunner state.

`scripts/probe_vad_to_pdm_checkpoint.py` can then run the PDM-Lite expert for
60 ticks from this verified anchor. A mixed-control source is rejected unless
`--allow-mixed-source` is explicitly supplied. The comparison video labels the
pre-anchor VAD-control replay and the manual source continuation separately.
The first successful capture recorded some manual controls without default
fields; comparison fills those fields from the next observed CARLA control
only after checking the recorded fields agree, and reports how many were
completed. New captures record complete commands.

Example, using a dedicated checkpoint-enabled CARLA server and the custom
CARLA Python egg (the original VAD source must already exist):

```sh
python scripts/probe_real_criterion_window.py --feedback-data /path/to/vad/feedback_data \
  --anchor SOURCE_ANCHOR --port 55000 --tm-port 10500 --output /tmp/criterion-window
python scripts/validate_vad_controlled_anchor.py --feedback-data /tmp/criterion-window/feedback_data \
  --anchor NEW_ANCHOR --port 55000 --tm-port 10500 --output /tmp/criterion-anchor-check
python scripts/probe_vad_to_pdm_checkpoint.py --feedback-data /tmp/criterion-window/feedback_data \
  --anchor NEW_ANCHOR --port 55000 --tm-port 10500 --ticks 60 --allow-mixed-source \
  --output /tmp/criterion-pdm
```

The video includes one second before the anchor and three seconds afterward.
The real criterion fires during the manual source continuation, not during the
PDM continuation. The expert trajectory and safety have not been validated,
and the correction and training labels remain pending.
