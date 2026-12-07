# Saved controlled reactive boundary inputs

`probe_recorded_tm_lifecycle_speed_prefix.py` accepts the opt-in flag
`--persist-controlled-boundary` with `--batch-road-reactive`. At the end of
the controlled prefix, it saves `controlled_boundary.json`, containing the
projected mutation journal, sampled prefix, source actor IDs and auxiliary
actor ID, selected provider-cache values, restricted road membership and
speed inputs, selected build identity, fixed-prop information, weather and
actor attributes. New version-2 records also carry the boundary simulation
time; existing version-1 records remain readable but cannot be selected by
the timed buffer. The journal has a content digest; the entire canonical
record is hashed and checked again after it is read back.

Before setting up the fresh episode, the same probe loads the saved record and
uses its journal, sampled prefix, actor mapping, provider and road data,
weather, selected identity and actor attributes for the existing controlled
reconstruction checks. The record is not a native simulator checkpoint, a
complete ScenarioRunner state, a production trigger buffer or a portable
standalone replay format. The test still relies on the harness's setup and
batch instrumentation. Validation checks the envelope, IDs and journal
integrity; the existing replay functions validate the detailed provider and
road inputs. The record contains no policy state or sensor internals.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --suffix-frames 20 --persist-controlled-boundary --confirm-dedicated-server \
  --output-dir /path/to/run
```

The probe mutates and reloads the world; use a dedicated CARLA server and the
matching ScenarioRunner and checkpoint-enabled CARLA client environment.

## Controlled test on 2026-12-07

The headless scripted run at
`outputs/feedback_closed_loop/persisted_reactive_boundary_20261207/` saved and
reloaded a 21-frame restricted boundary. The fresh episode reproduced the
sampled prefix and all 20 following same-control samples exactly, including
the sampled provider and traffic behavior. The test does not include VAD,
PDM-Lite, cameras, a trigger, or a full benchmark scenario. It does not show
that the saved record alone can reconstruct an event in a separate process.

## Synthetic trigger selection

The opt-in `--synthetic-trigger-after-ticks N` injects one synthetic lane
callback through `CarlaTriggerAdapter` and `CheckpointEvents` after N
continuation ticks. With `--persist-controlled-boundary`, a bounded buffer
holds explicitly captured boundary candidates. It selects and pins a
candidate no later than the trigger time minus `--trigger-lookback-seconds`,
then the probe verifies its digest and reconstructs the selected bytes. It
fails if the callback is missing or the candidate is too recent. The buffer
supports multiple explicit candidates with bounded storage and pinning. This
harness captures one by default; `--earlier-candidate-ticks` optionally adds a
second candidate 1–7 prefix ticks earlier, with its own journal, provider cache
and road inputs. This is not a general rolling capture or a benchmark-origin
trigger. Earlier-candidate replay currently supports scripted or VAD-driven
same-control runs, optionally with cameras and navigation. The probe reconstructs the earlier candidate,
restores its limited provider and road inputs, and recomputes controlled road
updates across the intervening recorded controls. It rejects intervening
lifecycle or TM-setting mutations and requires the sampled states and desired
speeds to match before continuing. The controlled VAD/PDM path can also start
PDM directly at the earlier candidate; it aligns the five intervening VAD
prefix samples to the PDM continuation instead of advancing PDM through them
with the source controls. This path requires observed-control recording and a
VAD-driven prefix.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --suffix-frames 20 --persist-controlled-boundary --synthetic-trigger-after-ticks 20 \
  --trigger-lookback-seconds 1 --confirm-dedicated-server --output-dir /path/to/run
```

In the 2026-12-07 headless scripted test at
`outputs/feedback_closed_loop/synthetic_trigger_reactive_boundary_20261207/`,
the callback selected the candidate 1.000000015 seconds before the trigger.
Its digest matched the saved record, and replay of the selected bytes matched
all 21 sampled prefix and 20 same-control continuation ticks. The callback was
injected, not an observed infraction; this run contained no VAD, PDM or images.

## Two explicit candidates

In `outputs/feedback_closed_loop/multiple_controlled_candidates_20261207/`,
the headless scripted probe captured candidates five ticks (0.25 seconds)
apart. A synthetic callback 20 ticks after the later candidate, with a
one-second lookback, selected that later candidate. Replaying it reproduced the
21 sampled prefix and 20 same-control continuation ticks exactly. In the
separate `multiple_controlled_candidates_earlier_20261207/` run, a 1.2-second
lookback selected the earlier candidate 1.25 seconds before the callback and
the then-current probe stopped with an unsupported-replay error.

In `outputs/feedback_closed_loop/earlier_controlled_boundary_replay_20261207/`,
the same longer lookback selected and reconstructed the earlier candidate.
All 16 sampled prefix frames matched. The five intervening ticks matched the
original samples and desired speeds while road updates were recomputed from
the earlier boundary, and the following 20 same-control ticks also matched.
This headless scripted result does not test camera, VAD or PDM handoff, other
intervening mutations, a real benchmark trigger or full simulator state.

In `outputs/feedback_closed_loop/vad_earlier_boundary_same_control_20261207/`,
the VAD-driven source used the same two candidates and a synthetic callback.
The selected earlier boundary, five intervening ticks and 20 following
same-control ticks matched sampled state and road-speed requests. GNSS, IMU
and sampled speed matched across all 41 frames; the 20 source and replay
continuation commands each matched their next-frame CARLA control readings.
All 492 images were decoded and digest-checked. Mean RGB error per camera
ranged from 3.429 to 6.476 on the 0–255 scale, with no pixel-identical pairs.
The video marks the selected boundary and the synthetic callback. This window
has 0.75 seconds of recorded history before that earlier boundary and 1.25
seconds after it; it does not meet the intended one-second history and
three-second continuation. It does not include PDM or a benchmark event.

In `outputs/feedback_closed_loop/vad_pdm_earlier_takeover_20261207/`, the
synthetic callback selected the earlier candidate 1.25 seconds before the
callback. The fresh episode matched the 16-frame selected prefix and boundary
navigation, then PDM controlled the ego for 60 ticks. The comparison aligns
the first five VAD continuation actions with their original prefix frames and
the next 55 with the recorded continuation. Its selected window has 0.75 seconds
of VAD history before the boundary and three seconds after it. All 120 compared
requests matched their next-frame CARLA control readings, and 912 selected camera
images were decoded and digest-checked. Maximum ego separation was 5.37 m,
and final separation was 4.52 m. These measurements do not establish safety,
preference or a complete simulator state; the trigger and route are synthetic.
