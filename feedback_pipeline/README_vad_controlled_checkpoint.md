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
