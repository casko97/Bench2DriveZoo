"""Describe observed PDM initialization differences at a takeover boundary."""

PDM_HANDOFF_FIELDS = ('speed', 'speed_limit', 'target_point', 'route', 'aim_wp', 'target_speed',
                      'vehicle_hazard', 'light_hazard', 'walker_hazard', 'stop_sign_hazard')


def compare_pdm_handoff(partial, benchmark):
    """Compare available policy inputs; this is not full policy-state validation."""
    left = partial.get('policy_diagnostic') or {}
    right = benchmark.get('policy_diagnostic') or {}
    fields = PDM_HANDOFF_FIELDS
    compared = [name for name in fields if name in left and name in right]
    missing = [name for name in fields if name not in left or name not in right]
    differences = [name for name in compared if left[name] != right[name]]
    left_alignment = left.get('planner_alignment', {})
    right_alignment = right.get('planner_alignment', {})
    left_init, right_init = left_alignment.get('initialization'), right_alignment.get('initialization')
    return {'compared_fields': compared, 'missing_fields': missing, 'differing_fields': differences,
            'partial_planner_initialization': left_init, 'benchmark_planner_initialization': right_init,
            'planner_initializations_match': left_init == right_init if left_init is not None and right_init is not None else None,
            'limitations': ['exact observed values are descriptive, not acceptance thresholds',
                            'unobserved model and simulator state is not compared']}
