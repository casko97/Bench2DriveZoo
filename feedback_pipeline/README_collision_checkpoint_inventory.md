# Town02 collision checkpoint inventory

This inventory identifies the evidence recorded at the first collision anchor
in the 2026-11-26 Town02 route `28048` retry and compares it with the local
CARLA branch's experimental checkpoint workflows. It is not a live preflight,
a checkpoint, or a claim of replayability. The benchmark used the original
scenario worker and VAD; the collision was a benchmark-accepted static
collision. The anchor is frame 7489, 1.25 seconds before collision frame 7514.

The complete 91-frame window records ego pose, velocity, acceleration,
angular velocity and bounding box; the same sampled fields for nearby actors;
nearby traffic-light ID, location and visible state; seven camera images;
GNSS, IMU and speed observations; policy commands and observed ego controls.
At the anchor, the 60-metre observation radius contained eight vehicles,
45 `static.prop.mesh` actors and eight traffic lights, in addition to the ego.
The agent configuration lists six forward/rear RGB cameras, an overhead RGB
camera, IMU, GNSS and a speedometer. The speedometer is a benchmark input and
need not be a CARLA sensor actor. The window shows 29 actor appearances and
four disappearances between observations, but radius crossings and missed
reads cannot be distinguished from actual lifecycle events from these records.

| Component | Evidence in this window | Gap for a restorable checkpoint |
| --- | --- | --- |
| Vehicles and props | Nearby sampled actor state and type | No complete world actor inventory, blueprint attributes, spawn history, full physics state, or proof of a stable atomic snapshot. CARLA's experimental manual-vehicle/prop slots cover only selected validated cases. |
| Traffic Manager | Seed recorded | Registration, routes, per-vehicle settings, controller state and random state are not recorded. The reactive API reconstructs TM by replaying a declared complete prefix in a restricted setup; it does not serialize TM internals. |
| Sensors | Configuration and recorded observations | Sensor queues, timing and internal state are not serialized. The current manual capture preflight rejects `sensor.*` actors. Capturing images in a separate controlled probe did not establish checkpoint support for live VAD sensors. |
| Traffic lights | Nearby ID, location and displayed state | Controller phase and timing, full light inventory and behavior are not in the window. CARLA has an optional portable traffic-light checkpoint in restricted experiments; it has not been integrated into this benchmark capture. |
| ScenarioRunner | Route identity, global plan and trigger evidence | Scenario construction/activation state, behavior trees, criteria, actor references and pending operations are absent. These are Python-side state, outside the CARLA physics slots. |
| History and controls | One bounded event window, plus model commands and observed ego controls | No complete episode prefix, actor lifecycle journal, or verified control-application journal. Agreement with the next observed ego control does not prove the applied controls. |
| Simulator boundary | Sampled frame/time and 0.05-second setting | No full simulator clock, contact/solver caches or proof of identical hidden state. Contact behavior and future collisions need separate validation. |
| Anchor artifact | No simulator checkpoint; `replay_verified` is false | The existing collision recording cannot be upgraded into a checkpoint after the fact. A new run must capture a supported checkpoint before the trigger. |

The source backend documentation is
`checkpoint-workspace/scripts/checkpoint_tm_reconstruction_api.md` and
`checkpoint-workspace/scripts/checkpoint_live_vehicles.md` in the CARLA
worktree. Its reactive workflow requires a dedicated synchronous episode,
one manual ego, seeded TM vehicles with limited settings, fixed props and
weather, and a complete controlled prefix. Sensors, walkers, lifecycle
changes, ScenarioRunner and recent collisions are outside that workflow.
The manual capture path separately supports selected experimental walker,
prop and traffic-light cases; those tests do not establish full benchmark
support. The normal feedback launcher deliberately rejects
`FEEDBACK_CAPTURE_CHECKPOINTS=1` for VAD/ScenarioRunner.

## Next implementation boundary

The first CARLA-branch extension should be a **read-only capability/preflight
interface**, not an instruction to bypass the sensor guard. At a specified
synchronous frame it should report the world identity and settings, the full
visible actor inventory and categories, the active checkpoint features and
specific unsupported or unknown conditions. It should report the before/after
frame and reject or flag a racing snapshot. Where the API cannot establish
whether a vehicle is TM-controlled or identify hidden controller state, the
answer must be unknown rather than assumed safe. This interface must not
change actor state, own ticks or create a checkpoint.

The feedback branch can then store that report with an attempted anchor and
fail closed if the backend cannot support the scene. Test the interface first
in a controlled Town02 scene that adds the VAD camera/sensor configuration to
the existing restricted vehicle setup. Separately design and validate sensor
reattachment, actor lifecycle and ScenarioRunner state; an allowlist alone is
not evidence those states restore correctly. For the PDM continuation, TM must
respond to changed ego behavior, so replaying recorded TM controls is only a
diagnostic reference, not a substitute for reactive TM restoration.

Recreate the recorded-data portion of this inventory without modifying the
store:

```sh
python scripts/inventory_benchmark_checkpoint.py --feedback-data /path/to/feedback_data \
  --anchor ANCHOR_ID --output /tmp/checkpoint-inventory.json
```

The output includes counts and field names only; it cannot identify actors
outside the recording radius or inspect the original running simulator.
