# Recorded background-speed prefix in the controlled root

`scripts/probe_root_recorded_tm_speed_prefix.py` combines the controlled
triggerer/scenario/criterion root with the restricted one-actor background
road adapter. It routes the adapter's `set_desired_speed` call and each expert
control batch through the CARLA branch's `MutationRecorder`. The projected
`controlled-tm-speed-prefix-v1` journal checks tick boundaries, the observed
control batch response and the recorded Python-level speed-call result. It
does not prove that uninstrumented calls or external mutations were absent.

The first prefix tick has no road speed command so the real provider cache can
be refreshed before constructing the controlled root and road adapter. The
root starts the scenario after that tick. For the remaining 59 prefix ticks,
the root runs before each controlled world step and its single speed request
is recorded. The source boundary contains the manually assembled running tree,
the restricted road state and its latest observation. The continuation also
ticks this controlled root before each world step.

The probe creates a fresh episode and replays the projected speed requests and
expert controls. It checks the selected asset fingerprint, fixed props and
actor attributes, independently projects the replay observations, and
compares sampled prefix boundaries and provider caches. It then maps actor
IDs and restores the supported tree, provider and restricted road subsets at
the boundary. The target tree is **not** replayed during the prefix. This is
an explicitly controlled reconstruction rather than a serialized Traffic
Manager state or an automatic benchmark journal.

In the 2026-12-08 Town02 run, 60 acknowledged control ticks and 59 speed
requests were recorded and independently revalidated from both saved raw
observation files. The speed requests ranged from about 33.06 to 35.40 km/h.
All sampled prefix boundaries and provider records matched. Across the 80
continuation samples, the restricted background, root, triggerer, scenario,
criterion, provider and sampled physics comparisons matched; the timeout event
occurred at boundary-relative frame 24 in both branches. The expert moved
about 6.07 m and the traffic actor about 5.07 m during continuation. The
minimum sampled center distance was about 10.23 m, which is not a collision
test. Source expert/traffic IDs 223/224 became 336/337. The raw observations,
projected journal, full report and comparison summary are under
`outputs/feedback_closed_loop/root_recorded_background_prefix_20261208/`.

The behavior still runs only two background road methods for one actor. The
route, trigger registry and tree are manually assembled; there is no dynamic
ScenarioRunner worker, full background update, other Traffic Manager
mutations, sensors, VAD/PDM, collision validation or actual benchmark event.
The recorder's `None` result is not a Traffic Manager acknowledgement, and
sampled equality does not prove hidden simulator or controller state equality.
The production checkpoint guard remains in place. Process success means the
experiment ran; inspect the saved report and comparisons.

With a dedicated checkpoint-enabled server, the local leaderboard and
ScenarioRunner, CARLA branch `checkpoint-workspace/scripts`,
`PythonAPI/examples`, Python agents and matching CARLA egg on `PYTHONPATH`:

```sh
python scripts/probe_root_recorded_tm_speed_prefix.py --port PORT --tm-port TM_PORT \
  --suffix-frames 80 --output-dir /path/to/new-output --confirm-dedicated-server
```
