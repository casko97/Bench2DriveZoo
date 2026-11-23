# Local source-build CARLA environment

This setup keeps `b2d_zoo.venv` and its packaged CARLA configuration intact. It makes a separate Python 3.8 environment, `b2d_zoo-casko-carla.venv`, for the local CARLA 0.9.15 source build and its matching Unreal Engine checkout.

## Prerequisites

- The existing `b2d_zoo.venv`, including the project's VAD dependencies and checkpoint, and the sibling `Bench2Drive` checkout described in [install-details.md](../install-details.md).
- `../carla-casko` built with its Python 3.8 wheel at `PythonAPI/carla/dist/carla-0.9.15-cp38-cp38-linux_x86_64.whl`, and a source-build `CarlaUE4.sh` wrapper that launches the UE4 editor in game mode.
- `../carla-casko-engine` with an executable `Engine/Binaries/Linux/UE4Editor`, built for the CARLA project. The CARLA content must include Town01 and Town07.
- `uv` on PATH, sufficient disk space for a copy of the existing environment, and a GPU suitable for CARLA and VAD.

## Create and activate

From the repository root:

```bash
./scripts/setup_casko_carla_venv.sh
source b2d_zoo-casko-carla.venv/bin/activate
```

The setup refuses to overwrite an existing target. It copies the old environment, relocates its text entry points, removes the old packaged CARLA `carla.pth`, and installs the local wheel without changing other dependencies. The clone retains editable-install references from the original environment, so it still depends on the existing project paths and Python 3.8 interpreter. Bash activation selects `CARLA_ROOT=../carla-casko`, `UE4_ROOT=../carla-casko-engine`, and `B2D_ZOO_VENV` pointing to the new environment, using absolute paths. It restores previous values when deactivated. Use Bash activation; the copied non-Bash activation scripts do not set these CARLA variables.

For alternate locations, set `B2D_SOURCE_VENV`, `B2D_CASKO_VENV`, `CASKO_CARLA_ROOT`, and/or `CASKO_UE4_ROOT` before running the setup script. The source tree's `CarlaUE4.sh` uses `UE4_ROOT` to locate the engine. Rebuild and reinstall the wheel in the new environment if the client API changes; rebuild the server separately when server code changes.

Verify the active client:

```bash
python -c 'import carla, pkg_resources; print(carla.__file__); print(pkg_resources.get_distribution("carla"))'
printf '%s\n' "$CARLA_ROOT" "$UE4_ROOT" "$B2D_ZOO_VENV"
```

## One-scenario closed-loop evaluation

With the environment activated, from this repository:

```bash
B2D_CARLA_DISABLE_DISTANCE_FIELDS=1 ./scripts/run_closed_loop_vad_v004.sh --one-scenario
```

The override is needed for the tested local engine build and can change lighting; see below. The launcher uses `B2D_ZOO_VENV` and `CARLA_ROOT`, starts the source-build server, and evaluates route 24948 in Town07. A run log, telemetry, events and checkpoint are written under `outputs/closed_loop`. See [install-details.md](../install-details.md#closed-loop-eval) for options, output details, and the default early collision stop. The first editor startup and map load may take considerably longer than a packaged server. `deactivate` returns to the prior shell configuration.

## Validation and current limitation (20 November 2026)

The cloned environment imported the installed local CARLA 0.9.15 wheel, CUDA was available, and a client connected to the local server (`0.9.15-dirty`). The original environment still imported its packaged CARLA egg. Activation and deactivation restored previously set shell variables.

A Town07 evaluation loaded the VAD checkpoint, created sensors, ran the agent, and reached 22.84% route completion. The source server then segfaulted in Unreal Engine's `FDistanceFieldVolumeTexture::IsValidDistanceFieldVolume` during rendering. A second attempt with the generated asset cache crashed in the same function while loading Town07. These two runs did not finish the evaluation. The logs are under `outputs/closed_loop/eval_vad_v0.0.4_all_20261120_150221_370130956/` and `outputs/closed_loop/eval_vad_v0.0.4_all_20261120_151946_715048401/` on this machine. Investigate the local engine's distance-field rendering before treating the setup as stable.

The source server needed more than the evaluator's fixed 30-second startup wait. Its first client connection then waited for the evaluator's 600-second timeout before retrying successfully. Initial asset generation and evaluation also ran slowly on the GTX 1080 Ti.

## Experimental distance-field workaround

Two runs with the default renderer crashed inside Unreal's distance-field code. A process-local override can disable mesh distance-field generation, without modifying the CARLA source checkout:

```bash
B2D_CARLA_DISABLE_DISTANCE_FIELDS=1 ./scripts/run_closed_loop_vad_v004.sh --one-scenario
```

This may change ambient occlusion and lighting in camera images, so results should not be assumed comparable to runs with the default renderer. It is opt-in; an ordinary run still uses the CARLA project's configured rendering settings. The launcher keeps PythonAPI paths pointed at the selected real CARLA tree and uses a wrapper for the evaluator's server path. A standalone Town07 test with six RGB cameras completed 200 synchronous ticks with the override.

On 23 November 2026, the command above ran route 24948 and exited successfully, including GIF generation. The benchmark checkpoint reported `Finished` and one of one routes evaluated. VAD collided with a static fence and the configured collision stop ended the route at 47.02% completion, so the route status was `Failed`; this verifies the evaluation pipeline, not successful driving. The local run log and checkpoint are `outputs/closed_loop/eval_vad_v0.0.4_all_20261123_084318_504997478/run.log` and `outputs/closed_loop/eval_vad_v0.0.4_all_20261123_084318_504997478.json`.
