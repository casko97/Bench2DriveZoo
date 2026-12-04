# Controlled provider batch reconstruction

`scripts/probe_provider_batch_reconstruction.py` records a source batch using
the guarded provider fix and its trace, then reconstructs its commands in a
fresh synchronous Town02 episode. The source has a manually spawned blocker and
an intentionally blocked first spawn followed by one successful spawn. The
experiment supports `tick=False`, with manually controlled actors by default; it
rejects truncated or malformed command, blueprint, response and registration
observations. The recipe is an experimental controlled projection, not a
benchmark journal or checkpoint.

The replay rebuilds each command from its recorded transform, blueprint ID and
typed attributes, including failed commands. It checks all blueprint values
against the recorded snapshot before submission, requires the same per-command
error strings, associates successful results by command index, and registers the
actor with the provider. It checks the provider's cached initial location and
applies the same scripted controls for 40 ticks. It saves the source trace,
recipe, and per-tick physics samples for both vehicles, together with a report
of exact equality and maximum component errors. Process success is not a
requirement that the physics samples match; inspect the report.

This setup is deliberately narrower than a benchmark replay. The blocker and
world setup are scripted; there is no complete lifecycle journal, ScenarioRunner,
VAD, sensor or collision continuation. The default case has no TM-controlled actor. No
hidden simulator state is compared. Attribute values are taken from typed CARLA
accessors; in particular, a float may not retain its original textual value.
A same-frame observation does not prevent other clients from mutating the
world. Do not use this experiment to enable production checkpoint capture or
claim event reconstruction.

Configure `PYTHONPATH` with the local ScenarioRunner, CARLA Python agents and
matching CARLA egg. Start an exclusively controlled checkpoint-enabled server,
then run:

```sh
python scripts/probe_provider_batch_reconstruction.py --port 36000 --tm-port 8600 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

The probe reloads Town02 twice, changes settings, creates and destroys vehicles,
and restores the original world settings when it exits. Use only a disposable
server. The 2026-12-04 run, in
`outputs/feedback_closed_loop/provider_batch_reconstruction_v2_20261204/`,
reproduced one failed and one successful response in a fresh episode. The
successful actor had a different CARLA ID, and the provider's recorded initial
locations agreed. The two vehicles' sampled position,
rotation, velocity, acceleration and angular velocity matched exactly over 40
ticks; the moving vehicle traveled approximately 1.05 m. This single,
sensor-free test does not establish a general reconstruction method.

## Traffic Manager variant

With `--reactive-tm`, the batch requests autopilot, and the fresh-world replay
uses the captured flag and port. A scripted lead vehicle is spawned ahead of
the successful batch actor. Both episodes seed synchronous TM identically and
apply the same explicit lane-change, light/sign-ignore, following-distance and
desired-speed settings. The lead accelerates and then brakes. The probe samples
the vehicles' controls as well as physics for 120 ticks. `--stationary-lead`
selects a second variant whose lead holds its brakes throughout. Each invocation
still creates its own source and replay episodes; these are not branches from a
saved production checkpoint.

In `outputs/feedback_closed_loop/provider_batch_tm_reconstruction_v2_20261204/`,
the 2026-12-04 moving-lead source and fresh replay matched all sampled fields
and controls for 120 ticks. The TM vehicle moved 7.03 m, the lead moved 3.28 m,
and the minimum sampled center distance was 8.15 m. Center distance is not a
collision test. These results cover a single controlled setup; settings are
explicit scripted inputs rather than reconstructed benchmark mutations, and
matching sampled TM controls does not prove its hidden state is identical.

In the separate stationary-lead run at
`outputs/feedback_closed_loop/provider_batch_tm_stationary_20261204/`, the
source and fresh replay also matched for 120 ticks. The two source recipes,
first sampled follower and blocker states, and first sampled lead positions
matched across the two runs. At tick 30 the moving-lead follower requested
throttle 0.85 and no brake, while the stationary-lead follower requested no
throttle and brake 0.7. Their final sampled positions differed by 3.08 m. This
is evidence of a response to the changed lead behavior in this controlled
scene, not proof that all unobserved initial state was identical.

Recompute the bounded cross-episode comparison without modifying either run:

```sh
python scripts/compare_controlled_batch_leads.py --moving /path/to/moving-run \
  --stationary /path/to/stationary-run --output /tmp/lead-comparison.json
```
