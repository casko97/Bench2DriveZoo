# Controlled VAD continuation with reactive traffic

The recorded lifecycle and road-speed probe accepts `--vad-checkpoint` together
with `--record-vad-cameras`, `--record-navigation` and the reactive batch-road
options. It warms the real VAD agent on the 21 scripted prefix observations,
then uses its decisions for the continuation. A synthetic route is constructed
from the ego's location. Each inference reads the PNGs and navigation sample
for the current world frame and must finish before the next tick. The bridge
converts BGR PNGs to BGRA as in the other controlled VAD source probe.

The first 20 proposed warm-up actions are not applied: the planned scripted
actions drive the prefix, and those actual actions replace the proposals in
VAD's previous-control cache. Its temporal and PID state have nevertheless been
warmed on that scripted trajectory and predicted controls. At the final prefix
frame, the predicted action starts the VAD continuation. Every subsequent
observation produces the next action. The decision log includes frame IDs,
model outputs, and the exact controls applied to the continuation. The fresh
episode replays these controls; it does not rerun or restore VAD.

This is a controlled synthetic route, actor lifecycle, partial provider batch,
and road behavior. The prefix is not a native simulator checkpoint or a VAD
rollout; the sensor speed is sampled synchronously rather than by the
leaderboard's threaded speedometer. There is no benchmark trigger, full
ScenarioRunner state, PDM continuation, or training data in this experiment.
Pixel-identical rendering is not assumed. The six-camera and navigation audits
must be run separately; the state comparison alone does not validate images.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --record-vad-cameras --record-navigation --suffix-frames 60 \
  --vad-checkpoint /path/to/vad_b2d_base.pth --confirm-dedicated-server \
  --output-dir /path/to/run
python scripts/compare_controlled_navigation.py --run-dir /path/to/run \
  --output /path/to/run/navigation_comparison.json
python scripts/compare_vad_camera_reconstruction.py --run-dir /path/to/run \
  --video /path/to/run/six_camera_source_vs_replay.mp4 --output /path/to/run/camera_comparison.json
```

Use the matching CARLA egg, ScenarioRunner, checkpoint workspace scripts, VAD
environment and compiled MMCV extensions, and a dedicated rendered server. The
probe reloads the world and spawns and destroys actors and sensors.

## Recording the controlled continuation mutations

`--record-continuation-journal` extends the existing controlled mutation
recorder past the original boundary. For each source continuation tick it
records the two explicitly routed road-speed calls, the ego control batch and
its acknowledgement, and the resulting frame. It projects the combined
prefix and continuation into the restricted journal and checks that the
original prefix is unchanged and the projected continuation controls and
speeds match the source observations. The files are
`source_extended_observations.json` and `projected_extended_journal.json`.
This option requires the reactive two-traffic-actor setup.

The saved journal covers only calls explicitly routed through the controlled
harness. The ordinary same-control reconstruction still reruns the restricted
road behavior; it does not yet reconstruct from a continuation candidate or
replay this extended journal. It does not record arbitrary benchmark scenario
mutations, complete TM or simulator state, sensor queues, or collision state.

In `outputs/feedback_closed_loop/vad_continuation_journal_20261207/`, the
extended journal covers the 21-tick controlled prefix and 60 VAD continuation
ticks. Reconstructing the boundary and applying the same VAD controls produced
exact sampled prefix and continuation states, road-speed and traffic-control
observations, and provider values for this run. Navigation observations also
matched; all 120 requested controls matched their next-frame readings. The
six-camera audit and `vad_source_reconstructed.mp4` compare actual rendered
frames; pixel-identical rendering is not assumed. This remains a controlled
scene and does not establish full simulator or benchmark determinism.

## Replay the controlled continuation journal

Add `--replay-continuation-journal` together with
`--record-continuation-journal --persist-controlled-boundary` to reload the
saved extended journal in the fresh episode. Each continuation tick applies
the saved ego control and saved speed commands. The restricted live road
worker still runs: its two calls must match the recorded actor order and speed
values before they are forwarded. The report records a SHA-256 digest of the
loaded journal. This mode currently excludes synthetic triggers and PDM
takeover; it does not restore arbitrary ScenarioRunner or simulator state.

In `outputs/feedback_closed_loop/vad_continuation_journal_replay_20261208/`,
the recorded journal was loaded and used to apply 60 VAD controls and 120
road-speed commands in a fresh episode. The checked worker calls, sampled
prefix and continuation states, traffic controls, provider observations and
navigation values matched. All 120 next-frame ego-control readings matched
their requests. The six-camera audit decoded and digest-checked 972 images;
sensor poses and timestamps matched, but no paired images were pixel-identical
and per-camera mean absolute RGB error was 2.42–10.05 on a 0–255 scale. The
video is `vad_journal_replay.mp4`. This remains one controlled synthetic run.

## Controlled candidate during the continuation

`--continuation-candidate-ticks N` captures one candidate after N source
continuation ticks. It requires `--vad-prefix-control --observe-ego-controls`,
the persisted boundary, and continuation journal recording and replay. The
candidate contains the partial restricted journal, sampled actors, provider
cache and road inputs at that frame. The probe verifies it extends the earlier
boundary with the recorded controls, rebuilds it in a fresh episode, and
applies the remaining saved continuation commands. Camera and navigation
phase labels preserve the original source timeline.

This explicitly timed candidate is not yet selected by a trigger or used for
PDM takeover. It captures only this controlled scene's declared state and
does not provide a complete simulator or ScenarioRunner checkpoint.

In `outputs/feedback_closed_loop/vad_continuation_candidate_20261208/`, VAD
drove for 20 continuation ticks before candidate capture, then another 60
ticks. Replaying the saved history into a fresh episode reproduced all 41
sampled frames through the candidate. The remaining 60 journal-driven ticks
matched the sampled actor states, traffic controls, road-speed commands and
provider observations. GNSS, IMU and sampled speed matched across all 101
frames. The camera audit checked 1,212 images and matched camera poses and
timestamps; rendered pixels differed. `vad_continuation_candidate.mp4` marks
the candidate and shows two seconds of recorded history followed by three
seconds of same-control continuation. This is a controlled synthetic result,
not evidence that arbitrary benchmark events can be restored.

## Controlled result on 2026-12-07

In `outputs/feedback_closed_loop/vad_tm_reconstruction_20261207/`, the agent
processed 21 scripted prefix observations, then drove 60 ticks (3 seconds).
The saved action log passed the preceding-frame alignment check. The ego moved
9.29 m between its first and last continuation samples. On reconstruction
from a fresh world and replay of the saved controls, all sampled prefix and
continuation states, traffic controls, road behavior and provider observations
matched exactly. The sampled auxiliary batch actor also matched. GNSS, IMU and
sampled speed were identical across all 81 observations. These findings are
for this one controlled scenario, not a guarantee of general determinism.

The audit decoded and digest-checked all 972 source and replay images. The
per-camera mean absolute RGB error was 0.367–4.362 on a 0–255 scale; none of
the corresponding images was pixel-identical. Camera timestamps and poses
matched. The output contains these PNGs, a side-by-side video, the route and
model decisions, and separate navigation and camera audits. Matching sampled
physics does not imply pixel-identical rendering.
