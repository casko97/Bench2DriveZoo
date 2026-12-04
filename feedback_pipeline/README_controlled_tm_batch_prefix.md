# Controlled batch inside the lifecycle and TM prefix

`probe_recorded_tm_lifecycle_speed_prefix.py --include-settings --include-batch`
adds one partially successful, autopilot-enabled provider batch to the existing
controlled lifecycle, TM settings and road-speed prefix. This is a dedicated
experiment, not a production checkpoint or a replayable benchmark journal.

The controlled source inserts the batch after that tick's lifecycle operations
and before its settings, speed operations and acknowledged ego control batch.
The first spawn is intentionally blocked by the expert vehicle; the second is
at a distant map spawn point and is controlled by TM. A recorder marker is
linked by call ID and same-frame observations to the guarded provider's batch
trace. `controlled_tm_batch_prefix.project` validates that marker and trace,
projects the captured commands and responses, and delegates the rest of the
prefix to the existing lifecycle/settings/speed validators. It rejects
unsupported order, incomplete batch evidence and unexpected response patterns.
Same-frame readings do not establish atomicity against another client.

The fresh-world replay reconstructs the recorded blueprints and spawn
transforms through the guarded provider path at the recorded position in the
prefix. It checks response and registration mappings with the same projector,
including new actor IDs. The auxiliary batch actor is observed separately; it
is not inserted into the synthetic road behavior or the existing lifecycle
actor catalog. Its TM setup uses the provider's chained autopilot command and
TM defaults, not a captured benchmark settings history. The existing restricted
road/provider restoration and 80-tick continuation run with that actor present.
Source and replay observations include its sampled physics, controls and
provider cache; all sampled actor values are compared across both phases.

On 2026-12-04 the dedicated headless run at
`outputs/feedback_closed_loop/combined_tm_batch_prefix_20261204/` recorded a
21-tick prefix with one partially successful batch, six lifecycle operations,
eight TM setting calls, 27 road-speed calls and 21 acknowledged ego control
batches. Source and replay projected to the same journal with different batch
actor IDs (138 and 253). The sampled prefix and 80-tick continuation matched
exactly, including the auxiliary actor; it moved approximately 26.46 m during
the continuation. The existing expert/traffic minimum sampled center distance
was about 9.47 m and is not a collision test. Read the report and saved source
and replay traces; successful process exit by itself is not a general proof of
reconstruction.

The setup and route state are scripted, and only explicitly routed operations
are recorded. The auxiliary actor is distant from the synthetic road actors;
this test does not establish interactions with them. It does not capture
concurrent benchmark worker activity, the full ScenarioRunner tree, sensors,
policy state, arbitrary actor lifecycles, contact history or hidden TM state.
The current benchmark checkpoint guard remains in effect.

Use a dedicated checkpoint-enabled CARLA server and configure `PYTHONPATH` with
local ScenarioRunner, CARLA Python agents and egg, and CARLA's checkpoint
workspace scripts. The probe reloads the world, spawns and destroys actors, and
attempts cleanup:

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py \
  --port 36000 --tm-port 8600 --include-settings --include-batch \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

## Batch actor in the synthetic road and its lifecycle

Adding `--batch-road-lifecycle` places the successful batch actor at a
waypoint approximately 15 m ahead of the expert. The controlled source adds it
to the synthetic `probe-lane` membership and passes it through the real
`_update_road_actors` and `_set_actors_speed` methods along with the other
traffic. At a scripted later prefix tick, the harness records autopilot disable
and a successful actor destruction, removes provider bookkeeping, and removes
the actor from road membership. This is a controlled harness operation; it is
not interception or replay of the benchmark's `_destroy_actor` method.

The extended projector validates the auxiliary actor ID from the batch
response, rejects speed calls outside its lifetime and duplicate auxiliary
speed calls in the same tick, and requires a same-frame successful disable then
destruction. Replay issues the recorded speed and lifecycle calls in their
restricted order. It reconstructs the limited road membership for observation;
it does not rerun the road worker during replay. The remaining road/provider
state is restored after the auxiliary actor has been destroyed.

The 2026-12-04 headless run at
`outputs/feedback_closed_loop/batch_road_lifecycle_20261204/` included the
batch-created actor in road membership for 11 sampled frames and recorded 11
speed requests for it. It disabled and destroyed the actor at prefix tick 18.
The 21-tick prefix and subsequent 80-tick continuation matched the sampled
source state exactly; actor IDs differed between episodes. The smallest sampled
expert-to-auxiliary center distance was about 15.01 m, and the auxiliary actor
moved only about 0.19 m during its 11 sampled frames. Proximity does not prove
an interaction, a collision outcome or reactive behavior. No sensors, real
benchmark worker concurrency, full behavior-tree state or hidden TM state were
validated.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py \
  --port 36000 --tm-port 8600 --include-settings --include-batch \
  --batch-road-lifecycle --confirm-dedicated-server --output-dir /path/to/new-output
```

## Longer reactive-road continuation

`--batch-road-reactive` (with the batch and road-lifecycle options) keeps the
batch-created actor alive at the prefix boundary. The actor is placed about
5.25 m behind the expert, in the same synthetic road membership as the other
traffic. The boundary captures its provider-cache entry and membership; a
fresh-world replay remaps its new actor ID and restores those restricted fields.
The continuation calls the real road-speed methods for both road actors and
samples the batch actor's controls, physics, desired-speed request and cached
provider values. `--suffix-frames` selects up to 200 ticks. `--stationary-expert`
holds the expert's brake throughout the continuation; without it the expert
uses throttle 0.4. The batch actor remains alive through the continuation and
is cleaned up afterward.

On 2026-12-04 the moving- and stationary-expert experiments at
`outputs/feedback_closed_loop/batch_road_reactive_moving_20261204/` and
`outputs/feedback_closed_loop/batch_road_reactive_stationary_20261204/`
each reproduced their 21-tick prefix and 160-tick continuation exactly in the
sampled fields. Their projected prefix journals and sampled source prefixes
also matched each other. In the generated comparison
`outputs/feedback_closed_loop/batch_road_reactive_stationary_20261204/expert_comparison.json`,
the batch actor's controls first differed at continuation tick 50: throttle
0.85 with the moving expert versus brake 1.0 with the stationary expert. The
batch actor traveled approximately 10.99 m in the moving case and 0.001 m in
the stationary case. This is evidence of a response in this controlled scene;
the sampled minimum center distance of 5.25 m does not establish a collision
outcome, and equal sampled prefixes do not prove equal hidden simulator state.
The runs use fresh episodes, a manually controlled expert and a synthetic road
membership, not a restored Bench2Drive event or a policy rollout.

```sh
python scripts/probe_recorded_tm_lifecycle_speed_prefix.py --port 36000 --tm-port 8600 \
  --include-settings --include-batch --batch-road-lifecycle --batch-road-reactive \
  --suffix-frames 160 --confirm-dedicated-server --output-dir /path/to/moving
# Repeat with --stationary-expert and a different output directory.
python scripts/compare_batch_road_responses.py --moving /path/to/moving \
  --stationary /path/to/stationary --output /tmp/response-comparison.json
```
