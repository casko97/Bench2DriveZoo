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
holds the one explicitly captured boundary candidate. It selects and pins a
candidate no later than the trigger time minus `--trigger-lookback-seconds`,
then the probe verifies its digest and reconstructs the selected bytes. It
fails if the callback is missing or the candidate is too recent. The buffer
supports multiple explicit candidates with bounded storage and pinning, but
this harness captures only one: it does not yet implement a rolling capture or
demonstrate a benchmark-origin trigger.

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
