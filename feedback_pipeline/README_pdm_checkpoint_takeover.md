# Controlled PDM-Lite checkpoint takeover

The target workflow is a VAD-controlled original rollout, followed by a
reconstructed simulator checkpoint and a PDM-Lite-controlled continuation.
Reproducing VAD's original hidden state or actions is not a requirement for
that PDM-Lite continuation. Original and expert recordings need training data
compatible with the open-loop dataset; camera observations alone do not supply
all the metadata and labels required by the dataset.

`scripts/probe_pdm_checkpoint_takeover.py` exercises the handoff on the
restricted checkpoint experiment. It is deliberately not a Bench2Drive or VAD
run: the source is scripted, the route is generated from map waypoints, and
there is no ScenarioRunner state. It requires a previously replay-verified
controlled anchor, reconstructs its state by replaying the saved setup prefix on
a fresh world, and verifies the state boundary again before initializing
PDM-Lite. This probe does not restore a serialized native simulator snapshot. The expert gets a synchronized IMU sample from the
anchor without advancing the world during initialization. The ego then uses
PDM-Lite controls, while the other vehicle remains Traffic Manager controlled.
It records the trajectory and two simulated camera views, including side-by-side
videos, and creates pending rerun and correction records. The correction contains
a lossless PNG for each camera at the anchor and every continuation tick, plus
an `observation_manifest` linking each image to its replay frame, corresponding
source frame, timestamp, navigation, vehicle state and applied control. The
source frame is a temporal correspondence, not a claim that the two scenes
remain identical after the policies diverge. The correction is not
validated for training, safety, or route completion.

This probe uses the isolated CARLA Garage checkout and PDM-Lite environment
from the `pdm-light` branch. It checks the exact Garage revision and rejects
tracked local modifications. It uses the experimental CARLA checkpoint scripts
and a dedicated checkpoint-enabled server; paths can be overridden with
`CARLA_GARAGE_ROOT` and `CARLA_CHECKPOINT_ROOT`. The saved route is a controlled
probe route and must not be mistaken for a recovered Bench2Drive route.

## Result on 2026-11-25

In the Town01 two-vehicle experiment, the boundary matched exactly, the expert
ran for 120 ticks at 20 Hz, and the ego moved 21.16 m. The minimum recorded
actor-center distance was 8.99 m; this alone is not a collision or safety
validation. Both videos contain camera images actually captured by CARLA. The
source had two 640×360 cameras, not the six 1600×900 cameras needed for the
open-loop model. The data store's correction and rerun remain pending. Observation artifacts
were added after this initial run; an older correction does not contain them.
A second 30-tick run produced a pending correction with 31 synchronized
observations and 62 camera PNGs, including the anchor. All images were read
back and decoded; the saved timeline also passed the tightened input checks.

## Open-loop camera observation preview

`scripts/export_openloop_camera_sample.py` exports a single synchronized
six-camera VAD observation. It verifies the source artifact digests, preserves
the six-camera order and writes lossless PNGs that decode to BGR, as expected
by the open-loop image loader. The dataset uses JPEG, so this avoids additional
compression rather than reproducing JPEG bytes. Its manifest explicitly marks
the output as **not training-ready**. It does not supply camera calibrations,
pose, route/command metadata, past/future trajectories, actor labels, or a
Bench2Drive info pickle. The open-loop transforms, including RGB conversion,
resize and padding, still need to be applied by the dataset pipeline. The
export does not change VAD's live preprocessing or original rollout.

```sh
python scripts/export_openloop_camera_sample.py \
  --feedback-data /path/to/feedback_data --window WINDOW_ID \
  --frame-index 0 --output /tmp/openloop-camera-preview
```

The remaining work is to capture and reconstruct an actual Bench2Drive event,
including route and live scenario state; run the expert from its checkpoint;
record all six cameras and the state needed for supervised labels; and implement
and verify the dataset records against the actual minisplit loader. The
experimental checkpoint backend currently rejects unsupported production
scenarios instead of claiming those reconstructions are valid.

## Six-camera interface follow-up

The CARLA branch now has a separate experimental six-camera backend matching
VAD's camera poses, fields of view and full 1600×900 resolution. In one short
scripted Town01 capture and fresh-world replay, the anchor boundary and four
sampled state/navigation observations matched exactly. RGB mean absolute error
per camera and frame ranged from 0.338 to 1.232 on the 0–255 scale. This tests
camera synchronization and controlled reconstruction only; the PDM-Lite
feedback probe above still records two reduced-resolution cameras. Connecting
its feedback storage to the six-camera backend and bounding full-resolution
buffer memory remain subsequent work.

## Streaming six-camera PDM feedback probe

`scripts/probe_six_camera_pdm_feedback.py` now connects that restricted
six-camera backend to the feedback store and PDM-Lite. It records a scripted
source from a synthetic zero-lookback trigger, reconstructs its anchor by
replaying the initialization prefix, checks the sampled boundary and
navigation, and runs PDM-Lite on a synthetic route. It writes source and expert
camera PNGs as they are captured, rather than retaining the full uncompressed
video in Python memory. The expert writer keeps one camera observation at a
time plus frame metadata and artifact references; the probe caps continuation
length at 100 ticks. CARLA's sensor queues and the server have their own memory
use. This is not a measured overall process-memory limit.

In the 2026-11-25 controlled run, the anchor and its sampled navigation matched,
and both source and expert saved 21 frame-aligned observations at 20 Hz. All
252 PNGs were decoded and checked at 1600×900. The expert moved 0.789 m over
the 20-tick continuation. A six-camera source/PDM comparison video is generated
from the stored images. The anchor uses an experimental prefix recipe, not a
serialized native sensor snapshot; the source is scripted, the trigger and
route are synthetic, and the correction remains pending. A VAD-origin event,
ScenarioRunner reconstruction, a meaningful correction evaluation, and the
open-loop dataset's training metadata and labels remain outstanding.

Run in the isolated PDM-Lite environment with a dedicated GPU-rendered custom
CARLA server, as described for the earlier takeover probe:

```sh
python scripts/probe_six_camera_pdm_feedback.py --port 55000 --tm-port 10500 \
  --ticks 20 --output /tmp/six-camera-pdm-feedback
```

The separate [controlled VAD source](README_vad_controlled_checkpoint.md)
now records actual VAD inference and a pre-trigger anchor in a restricted
scene. A source-anchor reconstruction passed its scoped checks. The next step
is to connect that stored source and dense route to PDM-Lite; this is distinct
from the scripted-source takeover above.

The [controlled VAD source](README_vad_controlled_checkpoint.md) now also has
a PDM-Lite continuation using its saved dense route and checkpoint. The
controlled test records both policies with all six cameras. Its short duration
and synthetic scene do not validate a full Bench2Drive correction.
