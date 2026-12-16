# Event-window recording

The feedback launcher records data around accepted benchmark triggers. Recording is enabled by default when feedback triggers are enabled and currently supports `VadAgent` only. It does not change the standard evaluation launcher or vehicle control.

```bash
./scripts/run_feedback_closed_loop_vad_v004.sh --one-scenario
```

## Configuration

Edit [`window_config.json`](window_config.json) to set the window duration, recording limits, and data saved per frame:

| Field | Default | Meaning |
| --- | --- | --- |
| `before_seconds`, `after_seconds` | `1.0`, `1.0` | Duration before and after the benchmark trigger frame. Both may be zero. |
| `max_buffer_mib` | `256` | Limit for the compressed rolling history and pending windows. |
| `writer_queue_frames` | `2` | Maximum number of frames waiting for the background writer. |
| `max_writer_queue_mib` | `128` | Limit on raw camera pixel bytes admitted to the writer queue and active encoder. Older configurations without this field use `max_buffer_mib`. |
| `writer_backpressure_timeout_seconds` | omitted | Optional positive timeout for waiting until the writer can admit each frame. Requires a synchronous CARLA world. |
| `max_pending_events` | `4` | Maximum number of windows awaiting completion. |
| `actor_radius_m` | `60.0` | Radius around the ego vehicle for actor and traffic-light state. |
| `record.cameras` | All seven cameras | Select any of `CAM_FRONT`, `CAM_FRONT_LEFT`, `CAM_FRONT_RIGHT`, `CAM_BACK`, `CAM_BACK_LEFT`, `CAM_BACK_RIGHT`, and `bev`. The latter is CARLA's overhead RGB camera. |
| `record.sensors` | `GPS`, `IMU`, `SPEED` | Select which sensor values to save. |
| `record.ego_state`, `record.actor_states`, `record.traffic_lights` | `true` | Save ego state, nearby actor states, and traffic-light states, respectively. |
| `record.policy_outputs`, `record.previous_controls` | `true` | Save the agent's policy metadata and previous controls, respectively. |

When ego state is selected, `policy_context.ego_control_observed` records
CARLA's ego control at the same world snapshot as the frame. When policy
outputs are selected, `policy_context.policy_command` records the control
returned by `run_step` for the next tick. Bench2Drive subsequently forces
automatic gear shifting; `policy_context.benchmark_submitted_command` records
the wrapper return value that ScenarioManager passes to `apply_control`.
Scenario behaviors run afterwards and can modify control, so this field is
not proof of the control ultimately applied by physics. Older windows do not
contain it. The next
frame's observed control is useful evidence but does not by itself prove a
complete control history or a reconstructible simulator state.

For a saved event window, `python scripts/analyze_feedback_controls.py
--feedback-data /path/to/feedback_data --window WINDOW_ID` compares each
saved policy command against the next frame's observed steer, throttle and
brake. It reports differences and rejects missing controls or frame gaps.
Agreement is evidence of alignment, not proof of the control applied by the
simulator or of replayability.
The benchmark-window audit also compares the wrapper's submitted commands
with the next observations when all frames contain the newer field, and
reports how many frames have a changed or missing wrapper command.

Use empty lists or `false` to omit data. All fields are required; invalid values and unknown names are rejected. Selection affects event-window recording only, not VAD inputs or benchmark behavior. Omitting data can make a window unsuitable for training or reconstruction.

To use a separate configuration file:

```bash
FEEDBACK_WINDOW_CONFIG=/path/to/my-window-config.json \
  ./scripts/run_feedback_closed_loop_vad_v004.sh --one-scenario
```

Relative config paths are resolved from the launcher's invocation directory. Set `FEEDBACK_CAPTURE_WINDOWS=0` to disable recording, or `FEEDBACK_ROUND_ID` to specify the shared round ID; otherwise the launch run ID is used.

## Opt-in reconstruction source profile

`scripts/run_feedback_event_collection.sh` selects
[`window_config_event_pair.json`](window_config_event_pair.json) and enables
the observations used by the real-event experiments: six VAD cameras and
the overhead view, LiDAR, navigation, actor state, sensor headers, the
benchmark trace, selected actor and Traffic Manager call observations,
scenario-tree node observations, and rolling preflight anchor selection. It also opts into exporting verified
event-source bundles after the run. The profile uses a 3.5-second history,
two seconds after the trigger, a 1,536 MiB compressed-window budget, a
90-second writer backpressure timeout, and a 120 m three-dimensional actor
radius. It defaults to a one-second pre-trigger lookback and seed zero;
existing environment overrides remain available. For example, with the
matching local CARLA build and Python environment configured:

```bash
FEEDBACK_STOP_AFTER_COMPLETE_WINDOW=1 \
  ./scripts/run_feedback_event_collection.sh --routes /path/to/route.xml
```

The 3.5-second history provides margin for the default one-second lookback,
the 20-frame preflight sampling cadence, and preceding LiDAR half-sweeps.
Anchor alignment extends a window
when needed, subject to the rolling buffer and frame availability. A 120 m
three-dimensional selection does not guarantee complete actor coverage within
every horizontal radius; audit each event against its source trace. The
instrumentation and backpressure can affect wall-clock scenario scheduling.
The exported source bundles still have `replayable: false`: this profile
does not capture a complete simulator checkpoint, restore ScenarioRunner,
run PDM, or approve training data. Unsupported events need to be rejected by
the downstream reconstruction checks.

Each automatic export manifest also reports `diagnostic_reconstruction_inputs`.
It checks the necessary -22 through +60 source frames, sampled camera and
navigation availability, LiDAR and sensor-header alignment, observed
actor-mutation support, dynamic actor coverage and source scenario inventory.
Collision events also require a supported collision-criterion state.
An `eligible_for_diagnostic_probe` result only means
those input checks passed; the diagnostic probe must still reject unsupported
scenario and simulator state. An event can be exported successfully while its
diagnostic inputs are `ineligible`; the report gives the reasons.

For an eligible event, `scripts/run_event_recorded_replay.py` can run the next
diagnostic step using the exported bundle, the source trace and feedback
store, and the original single-route XML. It rechecks the bundle and its
artifacts, carries forward the recorded seeds and trace options, and audits
the replayed controls and dense route afterward. Use `--dry-run` to validate
the inputs before launching CARLA. A completed replay is still a full
benchmark rerun, not a restored checkpoint or accepted counterfactual.

```bash
python scripts/run_event_recorded_replay.py \
  --bundle /path/to/event_sources/event.json \
  --trace /path/to/determinism_trace.jsonl \
  --feedback-data /path/to/feedback_data \
  --route /path/to/single-route.xml \
  --output-dir /path/to/new-replay-directory --dry-run
```

Remove `--dry-run` to launch the replay. The route ID and town are checked
before launch; its dense route, replay settings and controls, and observed
candidate scenario fields are checked after the run. When the overhead view
was recorded, the launcher also saves side-by-side candidate camera images
and reports pixel differences without treating small differences as an
automatic failure. Actor and scenario results need independent acceptance
checks.

## Output and limitations

Each run saves records to `feedback_data/feedback.sqlite3` and camera PNGs to `feedback_data/blobs/` inside the run directory. Records include the round and checkpoint identity, scenario, trigger, window, frames, and a candidate pre-trigger anchor. Camera PNGs preserve the original four CARLA image channels. The anchor is the captured pre-trigger frame closest to the midpoint of the requested pre-trigger interval; it is not yet verified for replay.

The background writer drops frames when its queue is full or admitting a frame would exceed the raw pixel byte limit. The limit includes queued frames and the frame being encoded. Its accounting uses each array’s `nbytes`; it is not a whole-process memory limit and does not include the producer’s current copies, encoding temporaries, Python metadata, CARLA sensor queues, or the server. `max_buffer_mib` separately bounds compressed image bytes and checkpoint recipes held by rolling and pending windows. A window is marked `failed` if its coverage is insufficient, simulation frames or selected sensor data are missing, or selected sensors are out of sync. Failed windows remain inspectable. Drop counts are reported at shutdown and included in window metadata, including `raw_budget_dropped_frames` for drops caused by the byte limit, `raw_budget_bytes`, and the peak admitted `peak_raw_bytes` observed by the time the window is persisted. Pending windows are flushed on graceful shutdown; a crash or forced stop can leave a partial run.

When diagnostic preflight alignment is enabled, the assembler extends the
trigger-relative window as needed to include one second before and three
seconds after the selected candidate. The original trigger-relative durations
remain minimums. This can increase memory use and delay persistence. It only
uses frames still available in the bounded buffer; insufficient history,
missing frames or the memory limit still fail the appropriate window or anchor.
It does not turn the candidate into a simulator checkpoint.

When a pending window and its reports compete with older rolling-only frames
for this budget, the recorder evicts the oldest unneeded rolling frames first.
This can reduce the history available to a later trigger; windows that cannot
fit within the limit are still marked failed.

For synchronous collection where consecutive frames matter, setting
`writer_backpressure_timeout_seconds` opts into waiting for the writer instead
of dropping frames. The simulator does not advance through the evaluator while
the wait is in progress. This increases wall-clock time and can affect
wall-clock-driven scenario workers or watchdogs; choose a timeout compatible
with the evaluator's agent watchdog. A frame larger than the raw byte budget,
a writer failure, or a timeout stops collection with an error. Shutdown logs
the number, total duration, and longest duration of waits. This option does not
make an asynchronous scenario worker deterministic.

A Town02 route 28048 VAD run with a 128 MiB raw budget, four queue slots,
and a 90-second wait timeout completed 314 capture frames with zero drops
and zero waits. It had no accepted trigger, so it did not test pressure
during event persistence. A separate controlled test blocks persistence,
fills the queue and confirms that capture waits and resumes without a drop.
An earlier Town02 event run without backpressure had 63 cumulative raw
budget drops, despite its saved event window being consecutive. Those
cumulative counts do not establish when the drops occurred.
Shutdown logging now also reports save durations and the number of frames
dropped while a save was active, allowing later runs to test that hypothesis.

`scripts/probe_real_payload_backpressure.py` provides a controlled stress test
using seven cameras and LiDAR read from a recorded window. It feeds 14 frames,
generates two artificial events and adds three seconds to each persistence call;
its output is diagnostic, not a simulator run. One test produced two complete
five-frame windows, zero drops and 14.3 seconds of cumulative backpressure
waiting. This does not establish that a live scenario tolerates those waits.

Collision events may be processed later than their benchmark frame; windows match the recorded frame, not callback time. The launcher stops at the first accepted collision by default, which can prevent post-trigger capture. Set `SUSTAINED_COLLISION_FRAMES=0` to disable that early stop, subject to other benchmark termination conditions.

The overhead camera is distinct from VAD's internal temporal BEV state, which is **not** recorded. Exact policy replay and simulator-state reconstruction remain unverified; this stage does not generate or validate expert corrections.

On 2026-11-26, a VAD run of Town07 `RouteScenario_24948` using the local
source-built CARLA completed the route with the recorder enabled, a 2.5-second
before / 2-second after window and zero dropped frames. It produced no lane or
collision trigger, so no event window was persisted and the new control fields
were not verified in a genuine saved event. The previous real-event windows
have no simulator checkpoint and do not contain these fields. Traffic Manager
and sensor-noise seeds were set to zero; Python and NumPy global generators
were not explicitly seeded for this run, which is not a reproducibility
comparison. This test used an isolated copy of the benchmark evaluator with a
longer source-build startup wait and scoped server cleanup.

For the experimental controlled trigger-to-simulator-checkpoint integration,
see [README_checkpoint_events.md](README_checkpoint_events.md). The current
CARLA checkpoint backend does not support VAD's sensors or ScenarioRunner;
normal VAD feedback runs do not capture simulator checkpoints.

## Controlled six-camera budget test

`scripts/probe_vad_bounded_window.py` exercises the asynchronous recorder with
real VAD inference in the restricted two-vehicle checkpoint scene. A synthetic
lane-event callback goes through the existing trigger adapter and rolling
checkpoint coordinator. The test uses a 128 MiB raw-image limit, a separate
1,536 MiB compressed-window limit, four queued frames, and a 2.5-second
before / 2-second after event window. These are test settings, not new defaults.

In the 2026-11-25 run, the recorder saved a complete 91-frame VAD window with
zero drops. Peak admitted raw image data was 25,920,000 bytes; this does not
measure total process or CARLA-server memory. The callback selected an anchor
1.35 seconds before the synthetic event. A separate reconstruction matched its
sampled boundary, state, and navigation, and a PDM-Lite continuation recorded
61 aligned observations. All 912 source and expert images were read back and
decoded at 1600×900. The correction remains pending. This controlled test does
not establish throughput for other machines or scenarios and does not enable
production simulator-checkpoint capture.
