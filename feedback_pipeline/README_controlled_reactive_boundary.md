# Saved controlled reactive boundary inputs

`probe_recorded_tm_lifecycle_speed_prefix.py` accepts the opt-in flag
`--persist-controlled-boundary` with `--batch-road-reactive`. At the end of
the controlled prefix, it saves `controlled_boundary.json`, containing the
projected mutation journal, sampled prefix, source actor IDs and auxiliary
actor ID, selected provider-cache values, restricted road membership and
speed inputs, selected build identity, fixed-prop information, weather and
actor attributes. The journal has a content digest; the entire canonical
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
