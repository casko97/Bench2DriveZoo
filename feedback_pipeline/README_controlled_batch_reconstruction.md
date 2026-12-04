# Controlled provider batch reconstruction

`scripts/probe_provider_batch_reconstruction.py` records a source batch using
the guarded provider fix and its trace, then reconstructs its commands in a
fresh synchronous Town02 episode. The source has a manually spawned blocker and
an intentionally blocked first spawn followed by one successful spawn. The
experiment supports `tick=False` and manually controlled actors only; it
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
VAD, sensor, Traffic Manager-controlled actor or collision continuation. No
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
