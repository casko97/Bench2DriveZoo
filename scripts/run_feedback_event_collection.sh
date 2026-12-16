#!/usr/bin/env bash
# Opt-in source collection profile for real-event reconstruction experiments.
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
zoo_root="$(cd "${script_dir}/.." && pwd)"

export FEEDBACK_WINDOW_CONFIG="${FEEDBACK_WINDOW_CONFIG:-${zoo_root}/feedback_pipeline/window_config_event_pair.json}"
export FEEDBACK_TRIGGERS="${FEEDBACK_TRIGGERS:-1}"
export FEEDBACK_CAPTURE_WINDOWS="${FEEDBACK_CAPTURE_WINDOWS:-1}"
export FEEDBACK_LIDAR_CAPTURE="${FEEDBACK_LIDAR_CAPTURE:-1}"
export FEEDBACK_CAPTURE_SENSOR_HEADERS="${FEEDBACK_CAPTURE_SENSOR_HEADERS:-1}"
export FEEDBACK_DETERMINISM_TRACE="${FEEDBACK_DETERMINISM_TRACE:-1}"
export FEEDBACK_SENSOR_LIFECYCLE_TRACE="${FEEDBACK_SENSOR_LIFECYCLE_TRACE:-1}"
export FEEDBACK_SPAWN_RECIPE_TRACE="${FEEDBACK_SPAWN_RECIPE_TRACE:-1}"
export FEEDBACK_BATCH_RPC_TRACE="${FEEDBACK_BATCH_RPC_TRACE:-1}"
export FEEDBACK_BACKGROUND_TM_TRACE="${FEEDBACK_BACKGROUND_TM_TRACE:-1}"
export FEEDBACK_BACKGROUND_SPEED_TRACE="${FEEDBACK_BACKGROUND_SPEED_TRACE:-1}"
export FEEDBACK_TARGET_VELOCITY_TRACE="${FEEDBACK_TARGET_VELOCITY_TRACE:-1}"
export FEEDBACK_ACTOR_MUTATION_TRACE="${FEEDBACK_ACTOR_MUTATION_TRACE:-1}"
export FEEDBACK_WALKER_CONTROL_TRACE="${FEEDBACK_WALKER_CONTROL_TRACE:-1}"
export FEEDBACK_CHECKPOINT_PREFLIGHT="${FEEDBACK_CHECKPOINT_PREFLIGHT:-1}"
export FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT="${FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT:-1}"
export FEEDBACK_ALIGN_PREFLIGHT_ANCHOR="${FEEDBACK_ALIGN_PREFLIGHT_ANCHOR:-1}"
export FEEDBACK_SCENARIO_TREE_INVENTORY="${FEEDBACK_SCENARIO_TREE_INVENTORY:-1}"
export FEEDBACK_SCENARIO_NODE_STATE="${FEEDBACK_SCENARIO_NODE_STATE:-1}"
export FEEDBACK_AUTO_EXPORT_EVENT_SOURCES="${FEEDBACK_AUTO_EXPORT_EVENT_SOURCES:-1}"
export FEEDBACK_RANDOM_SEED="${FEEDBACK_RANDOM_SEED:-0}"
export SUSTAINED_COLLISION_FRAMES="${SUSTAINED_COLLISION_FRAMES:-0}"
export B2D_EVALUATOR_TIMEOUT_SECONDS="${B2D_EVALUATOR_TIMEOUT_SECONDS:-180}"

# Bench2Drive imports this repository by its package name even when it is a
# worktree whose directory has a different name. Bind that name to this
# checkout for the lifetime of the evaluator and any child processes.
namespace_dir="$(mktemp -d "${TMPDIR:-/tmp}/feedback-worktree-import.XXXXXXXX")"
cleanup_namespace() {
    rm -f -- "${namespace_dir}/Bench2DriveZoo"
    rmdir -- "${namespace_dir}"
}
trap cleanup_namespace EXIT
ln -s -- "${zoo_root}" "${namespace_dir}/Bench2DriveZoo"
export PYTHONPATH="${namespace_dir}${PYTHONPATH:+:${PYTHONPATH}}"
"${script_dir}/closed_loop_common.sh" feedback "$@"
