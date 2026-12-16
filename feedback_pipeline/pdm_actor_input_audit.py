"""Audit the vehicle list passed to diagnostic PDM against sampled CARLA actors."""


def audit_vehicle_inputs(records):
    frames = {}
    controls = []
    for row in records:
        if row.get('kind') == 'frame':
            if row['frame'] in frames:
                raise ValueError('duplicate sampled frame')
            frames[row['frame']] = row
        elif row.get('kind') == 'diagnostic_pdm_control':
            controls.append(row)
    if not controls or any(b['frame'] != a['frame'] + 1 or b['source_frame'] != a['source_frame'] + 1
                           for a, b in zip(controls, controls[1:])):
        raise ValueError('missing or nonconsecutive PDM controls')
    initial_ids, seen, additions, mismatches = None, set(), [], []
    for control in controls:
        sampled = frames.get(control['frame'])
        if (sampled is None or sampled.get('end_frame') != sampled['frame'] or sampled.get('failures')):
            raise ValueError('missing or invalid world snapshot')
        rows = control.get('policy_diagnostic', {}).get('vehicle_inputs')
        if not isinstance(rows, list) or any(type(r.get('id')) is not int or not isinstance(r.get('type'), str) for r in rows):
            raise ValueError('missing or invalid PDM vehicle inputs')
        inputs = {r['id']: r['type'] for r in rows}
        if len(inputs) != len(rows):
            raise ValueError('duplicate PDM vehicle input')
        vehicles = [r for r in sampled['actors'] if r['type'].startswith('vehicle.')]
        world = {r['id']: r['type'] for r in vehicles}
        if len(world) != len(vehicles):
            raise ValueError('duplicate world vehicle')
        if world != inputs:
            mismatches.append({'source_frame': control['source_frame'], 'world_only': sorted(world.keys()-inputs.keys()),
                               'input_only': sorted(inputs.keys()-world.keys()),
                               'type_mismatch': sorted(i for i in world.keys() & inputs.keys() if world[i] != inputs[i])})
        if initial_ids is None:
            initial_ids = set(inputs)
        for ident in sorted(inputs.keys()-seen):
            if ident not in initial_ids:
                additions.append({'source_frame': control['source_frame'], 'target_frame': control['frame'],
                                  'id': ident, 'type': inputs[ident]})
        seen.update(inputs)
    return {'scope': 'vehicle list passed to PDM route-obstacle method; diagnostic only',
            'sampled_control_count': len(controls), 'initial_vehicle_count': len(initial_ids),
            'later_first_seen_vehicle_inputs': additions, 'world_input_differences': mismatches,
            'training_ready': False,
            'limitations': ['world and agent actor reads are not atomic',
                            'presence in the vehicle list does not prove a vehicle affected the chosen control',
                            'pedestrian inputs and dynamic scenario-specific context are not covered',
                            'the observation does not validate checkpoint reconstruction or policy safety']}
