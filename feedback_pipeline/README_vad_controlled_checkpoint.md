# Controlled VAD checkpoint source

`scripts/probe_vad_checkpoint_source.py` drives the restricted six-camera,
two-vehicle Town01 setup with the actual VAD checkpoint and existing live VAD
inference path. It is not a Bench2Drive evaluation: the route is generated
from local map waypoints, the trigger is synthetic, metric collection is
stubbed, and there is no ScenarioRunner. The sensor backend supplies six RGB
cameras, GNSS, IMU and speed. CARLA's BGR camera observations are converted to
BGRA with an opaque alpha channel to match the live VAD input representation;
no additional preprocessing change is made to VAD.

The script first settles the controlled scene with eight braking ticks before
building a route from the actual ego location. It checks the route starts near
the ego, then lets VAD drive for configurable warm-up ticks. It freezes the
recorded control prefix and creates a checkpoint anchor before a synthetic
trigger. Source frames, lossless camera artifacts, navigation, applied controls,
VAD outputs, prior controls, and a dense GPS/world route are saved in the
feedback store. The checkpoint remains pending and initially unverified. Its
prefix reconstructs a restricted simulator episode; it is not a native
serialized simulator or sensor state.

`scripts/validate_vad_controlled_anchor.py` reconstructs that anchor on a
reloaded world using its recorded controls. It compares the checkpoint
boundary, sampled state, synchronized navigation and six RGB images. It accepts
only the scope of the anchor's sampled state and navigation; image differences
are reported but do not decide acceptance. It does not rerun VAD, validate a
subsequent policy trajectory or restore its hidden state. The saved anchor's
verification flag and rerun record explicitly carry this restricted scope.

## Result on 2026-11-25

The corrected source ran the real VAD model for three warm-up controls and
captured 11 subsequent observations, with a synthetic trigger 0.25 simulated
seconds after the anchor. Its dense route starts 0.873 m from the ego. All 66
full-resolution camera artifacts were decoded successfully. In a separate
reloaded-world reconstruction, the 11-action prefix reproduced the saved
anchor boundary, sampled state and navigation exactly. Per-camera mean RGB
absolute error ranged from 0.829 to 0.949 on the 0–255 scale. These results
cover a single controlled scene and one anchor.

The first source attempt was rejected: the route was built before CARLA had
populated the spawned ego's location, and a mutable prefix changed after
checkpoint selection. Its anchor is marked failed. The corrected probe checks
route proximity after initial ticks and stores an independent, JSON-safe copy
of the prefix. The regression test checks that later edits cannot change that
copy.

Run with the locally built CARLA Python egg, VAD dependencies, model checkpoint
and dedicated GPU-rendered checkpoint server:

```sh
python scripts/probe_vad_checkpoint_source.py --port 55000 --tm-port 10500 \
  --checkpoint /path/to/vad_b2d_base.pth --output /tmp/vad-controlled-source
python scripts/validate_vad_controlled_anchor.py --port 55000 --tm-port 10500 \
  --feedback-data /tmp/vad-controlled-source/feedback_data \
  --anchor ANCHOR_ID --output /tmp/vad-controlled-anchor-replay
```

The next integration is to load the saved dense route into the isolated
PDM-Lite environment, reconstruct this verified anchor, and record its
continuation alongside this actual VAD source. This still will not establish
reconstruction of a full Bench2Drive event or dataset training compatibility.

## PDM-Lite continuation from the VAD source

`scripts/probe_vad_to_pdm_checkpoint.py` runs separately in the isolated
PDM-Lite environment. It requires a verified controlled VAD anchor, checks the
source window, model/config provenance, camera-frame alignment, and saved dense
route, and rejects continuations longer than the recorded source window. It
reconstructs the anchor again from the saved control prefix and checks the
boundary, sampled state and navigation before starting the expert. The saved
GPS/world route is converted to the receiving environment's `RoadOption` and
CARLA transform classes; it is not regenerated. VAD hidden state is neither
restored nor needed for PDM-Lite. The expert uses an explicitly empty scenario
list appropriate only to this controlled scene.

Source and expert PNGs remain in the same feedback store. The correction and
rerun remain pending, and the report compares positions and controls aligned
with the ticks they produced. A six-camera side-by-side video is generated from
those saved images. The expert stream holds one frame at a time plus bounded
metadata; it does not retain the full uncompressed continuation. The server
and sensor queues use additional memory.

In the 2026-11-25 controlled test, PDM-Lite ran for ten ticks (0.5 seconds)
from the anchor selected 0.25 seconds before the synthetic trigger. The
boundary, sampled state and navigation matched exactly at handoff, and all 132
source and expert camera PNGs were decoded at full 1600×900 resolution. The
source moved 0.033 m and the expert 0.090 m over the short interval; their final
positions were 0.067 m apart. The largest absolute control differences were
0.249 steering, 0.25 throttle and 0 brake. These measurements do not establish
whether either action is safe or preferable; the source and expert are almost
stationary and the interval is short.

```sh
python scripts/probe_vad_to_pdm_checkpoint.py \
  --feedback-data /path/to/vad-source/feedback_data --anchor ANCHOR_ID \
  --port 55000 --tm-port 10500 --ticks 10 --output /tmp/vad-to-pdm
```

This is still not a full Bench2Drive event: route and trigger are synthetic,
ScenarioRunner is absent, and the checkpoint reconstructs a prefix rather than
restoring native simulator and sensor state. Longer source windows, actual
benchmark scenarios and trigger selection, meaningful correction evaluation,
and dataset-compatible annotations remain outstanding.

## Longer controlled comparison

The source probe now accepts up to 100 post-anchor ticks and reports progress
for longer runs. In the 2026-11-25 longer run, VAD controlled the ego for 20
warm-up ticks, then recorded 60 ticks (3.0 simulated seconds) from an anchor
one second before a synthetic trigger. The anchor's 28-tick initialization and
VAD-control prefix reconstructed with exact sampled boundary, state and
navigation. PDM-Lite then ran for the same 60 ticks on the same recorded route.
All 732 source and expert camera PNGs were decoded and checked at 1600×900.

Over the three seconds, VAD's ego displacement was 14.55 m and PDM-Lite's was
20.78 m. The maximum separation between their sampled positions was 7.50 m at
2.65 seconds after the anchor; the final separation was 6.23 m. VAD applied
brake above 0.05 on 5 of the 60 compared ticks, and PDM-Lite on 25. These are
observations in a single controlled synthetic scene, not a collision, route
adherence or preference assessment. The correction remains pending and is not
training-ready. A full Bench2Drive event still requires scenario-state support
and the actual trigger pipeline.

```sh
python scripts/probe_vad_checkpoint_source.py --port 55000 --tm-port 10500 \
  --checkpoint /path/to/vad_b2d_base.pth --warmup-vad-ticks 20 \
  --lookback-ticks 20 --post-anchor-ticks 60 --output /tmp/vad-long-source
# Validate the saved anchor using validate_vad_controlled_anchor.py, then:
python scripts/probe_vad_to_pdm_checkpoint.py --port 55000 --tm-port 10500 \
  --feedback-data /tmp/vad-long-source/feedback_data --anchor ANCHOR_ID \
  --ticks 60 --output /tmp/vad-long-pdm
```

## Recording VAD before the anchor

The controlled source probe accepts `--history-ticks`, bounded by its VAD
warm-up duration. It persists those observations as an event-window prefix and
links them in `Anchor.observation_history`; the expert loader checks their
continuity and camera synchronization before accepting them. The comparison
video shows these source-only frames with the PDM panels blank, then shows VAD
and PDM side by side starting at the anchor. It labels elapsed time and the
synthetic trigger. Videos are encoded as H.264 with `yuv420p` and fast-start
metadata for wider playback compatibility.

In the 2026-11-25 history test, the source recorded 20 frames (1.0 second)
before the anchor and 61 from the anchor through 3.0 seconds afterward. The
synthetic trigger was 1.0 second after the anchor. PDM-Lite recorded 61 aligned
observations from the anchor through 3.0 seconds afterward. All 852 camera
artifacts decoded at 1600×900. The resulting 81-frame, 20-fps video was decoded
successfully and its PDM panels were checked to start at the anchor. At handoff,
the reconstructed anchor's sampled boundary, state, and navigation matched
exactly. PDM-light and VAD positions ended 6.06 m apart and were at most 7.31 m
apart over the compared continuation; this is not a safety or preference score.

```sh
python scripts/probe_vad_checkpoint_source.py --port 55000 --tm-port 10500 \
  --checkpoint /path/to/vad_b2d_base.pth --warmup-vad-ticks 20 \
  --history-ticks 20 --lookback-ticks 20 --post-anchor-ticks 60 \
  --output /tmp/vad-history-source
```

This controlled probe selects its synthetic anchor and trigger in advance. It
does not yet implement a rolling pre-anchor buffer for unforeseen production
triggers, nor does it enable checkpoint capture for real Bench2Drive scenarios.

A subsequent [rolling-trigger probe](README_vad_rolling_trigger.md) uses the
existing trigger adapter and checkpoint coordinator to select the anchor after
a synthetic callback, retaining pre-anchor VAD history and a PDM continuation.
It does not yet connect production Bench2Drive triggers or ScenarioRunner.
