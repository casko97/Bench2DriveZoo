#!/usr/bin/env bash
# The evaluator insists on $CARLA_ROOT/CarlaUE4.sh. Keep its PythonAPI paths
# pointed at the real source tree and use this wrapper only for the server.
set -euo pipefail
: "${B2D_CARLA_SOURCE_ROOT:?B2D_CARLA_SOURCE_ROOT must point to the CARLA source build}"
exec "${B2D_CARLA_SOURCE_ROOT}/CarlaUE4.sh" '-ini:Engine:[/Script/Engine.RendererSettings]:r.GenerateMeshDistanceFields=False' "$@"
