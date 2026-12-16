"""Conservative comparison of two instrumented benchmark repetitions."""
from collections import Counter, defaultdict
from itertools import zip_longest
import json
import math


def read_trace(path):
    with open(path, encoding='utf-8') as stream:
        records = [json.loads(line) for line in stream]
    if not records or records[-1].get('kind') != 'trace_complete' or records[-1].get('dropped') != 0:
        raise ValueError('trace did not close cleanly or lost records')
    return _validate_records(records)


def read_provisional_trace_snapshot(path):
    """Read an immutable, complete-line snapshot for diagnostics only.

    The producer's final dropped-record count is unknown. This does not certify
    the trace or permit its use as an accepted event source.
    """
    with open(path, 'rb') as stream:
        data = stream.read()
    if not data or not data.endswith(b'\n'):
        raise ValueError('provisional snapshot has an incomplete line')
    records = [json.loads(line) for line in data.splitlines()]
    if any(row.get('kind') == 'trace_complete' for row in records):
        raise ValueError('provisional snapshot must not contain trace completion')
    return _validate_records(records)


def _validate_records(records):
    if [row.get('sequence') for row in records] != list(range(len(records))):
        raise ValueError('trace sequence is incomplete')
    errors = [row for row in records if row.get('kind') == 'trace_error']
    if errors:
        raise ValueError('trace recorded instrumentation errors')
    frames = [row for row in records if row.get('kind') == 'frame']
    offsets = [row['offset'] for row in frames]
    if not frames or offsets[0] != 0 or any(b <= a for a, b in zip(offsets, offsets[1:])):
        raise ValueError('trace frames are absent, duplicated or out of order')
    settings = [row for row in records if row.get('kind') == 'run_settings']
    if len(settings) != 1:
        raise ValueError('expected exactly one benchmark route per trace')
    return records, frames, settings[0]


def _position(row):
    return row['transform']['location']


def _ego(row):
    matches = [actor for actor in row['actors'] if actor['id'] == row['ego_id']]
    if len(matches) != 1:
        raise ValueError('ego is absent or ambiguous in a frame')
    return matches[0]


def _actor_counts(row):
    return Counter((actor['type'], actor['role']) for actor in row['actors'])


def _actor_positions(row):
    groups = defaultdict(list)
    for actor in row['actors']:
        groups[(actor['type'], actor['role'])].append(_position(actor))
    return {key: sorted(value) for key, value in groups.items()}


def _lights(row):
    groups = defaultdict(list)
    for light in row['traffic_lights']:
        # IDs are episode-local; report a location-key ambiguity rather than
        # claiming to have matched individual lights in the same location.
        key = (light['type'], tuple(round(v, 2) for v in _position(light)))
        groups[key].append((light['state'], light['frozen'], light['elapsed']))
    return {key: sorted(value) for key, value in groups.items()}


def compare_manifests(a, b):
    """Compare recorded file digests without claiming asset coverage is complete."""
    keys = set(a) | set(b)
    differences = {key: [a.get(key, {}).get('sha256'), b.get(key, {}).get('sha256')]
                   for key in sorted(keys) if a.get(key, {}).get('sha256') != b.get(key, {}).get('sha256')}
    missing = sorted(key for key in keys if not a.get(key, {}).get('sha256') or not b.get(key, {}).get('sha256'))
    return {'matched': bool(keys) and not differences and not missing, 'differences': differences,
            'missing_digest': missing, 'note': 'only listed files are hashed; map assets and environment are not fully covered'}


def _control_difference(a, b):
    numeric = {key: abs(a[key]-b[key]) for key in ('steer', 'throttle', 'brake')}
    discrete = {key: [a[key], b[key]] for key in ('reverse', 'hand_brake', 'manual_gear_shift', 'gear')
                if a[key] != b[key]}
    return numeric, discrete


def _first_event_difference(a, b, base_a, base_b, kinds):
    def normalized(records, base):
        result = []
        for row in records:
            if row['kind'] not in kinds:
                continue
            if row.get('frame') is None:
                raise ValueError('instrumented event has no simulation frame')
            result.append({'kind': row['kind'], 'offset': row['frame']-base,
                **{key: row.get(key) for key in ('method', 'model', 'location', 'autopilot', 'actor_type', 'error')
                   if key in row},
                **({'spawn_succeeded': row.get('actor_id') is not None} if row['kind'] == 'spawn_result' else {})})
        return result
    for index, (left, right) in enumerate(zip_longest(normalized(a, base_a), normalized(b, base_b))):
        if left != right:
            return {'event_index': index, 'a': left, 'b': right,
                    'note': 'observed concurrent event order; actor IDs are excluded'}
    return None


def summarize_worker(records, settings):
    """Summarize observed handoffs and work spans after route setup."""
    runtime = [row for row in records if row.get('sequence', 0) > settings.get('sequence', -1)]
    handoffs = [row for row in runtime if row.get('kind') == 'scenario_frame_handoff']
    mismatch = [row for row in handoffs if row['frame'] != row['requested_frame']]
    pending = defaultdict(list)
    spans = defaultdict(list)
    unmatched_ends = 0
    for row in runtime:
        kind, method = row.get('kind'), row.get('method')
        if kind == 'scenario_worker_begin':
            pending[method].append(row['frame'])
        elif kind == 'scenario_worker_end':
            if pending[method]:
                start = pending[method].pop(0)
                spans[method].append(row['frame'] - start)
            else:
                unmatched_ends += 1
    return {'handoffs': len(handoffs), 'handoff_frame_mismatches': len(mismatch),
        'worker_methods': {method: {'completed': len(values),
            'spanned_later_frames': sum(value > 0 for value in values),
            'max_frame_span': max(values, default=0)} for method, values in spans.items()},
        'unmatched_starts': sum(len(values) for values in pending.values()),
        'unmatched_ends': unmatched_ends,
        'note': 'worker begin/end snapshot frames bracket work; they do not identify the mutation frame'}


def compare_traces(records_a, frames_a, settings_a, records_b, frames_b, settings_b,
                   position_tolerance=.05, rotation_tolerance=.5, velocity_tolerance=.05,
                   control_tolerance=1e-5):
    keys = ('scenario', 'map', 'synchronous_mode', 'fixed_delta_seconds', 'substepping',
            'max_substep_delta_time', 'max_substeps', 'deterministic_ragdolls',
            'traffic_manager_seed', 'sensor_noise_seed', 'process_seed', 'python_hash_seed', 'scenario_seed')
    settings_difference = {key: [settings_a.get(key), settings_b.get(key)] for key in keys
                           if settings_a.get(key) != settings_b.get(key)}
    missing_settings = [key for key in keys if settings_a.get(key) is None or settings_b.get(key) is None]
    scheduler_modes = [settings_a.get('scenario_scheduler', 'wall_clock'),
                       settings_b.get('scenario_scheduler', 'wall_clock')]
    if scheduler_modes[0] != scheduler_modes[1]:
        settings_difference['scenario_scheduler'] = scheduler_modes
    hybrid_modes = [settings_a.get('diagnostic_tm_hybrid_disabled', False),
                    settings_b.get('diagnostic_tm_hybrid_disabled', False)]
    if any(type(mode) is not bool for mode in hybrid_modes) or hybrid_modes[0] != hybrid_modes[1]:
        settings_difference['diagnostic_tm_hybrid_disabled'] = hybrid_modes
    observations_a = {row['frame']: row for row in records_a if row.get('kind') == 'observation'}
    observations_b = {row['frame']: row for row in records_b if row.get('kind') == 'observation'}
    if len(observations_a) != sum(row.get('kind') == 'observation' for row in records_a) or \
       len(observations_b) != sum(row.get('kind') == 'observation' for row in records_b):
        raise ValueError('duplicate observation frames')
    differences = {}
    ego_errors = []
    def first(category, offset, detail):
        if category not in differences:
            differences[category] = {'offset': offset, 'detail': detail}
    initial_a, initial_b = frames_a[0]['elapsed_seconds'], frames_b[0]['elapsed_seconds']
    if abs(initial_a-initial_b) > 1e-6:
        first('initial_episode_time', 0, {'a': initial_a, 'b': initial_b})
    by_offset_a = {row['offset']: row for row in frames_a}
    by_offset_b = {row['offset']: row for row in frames_b}
    shared = len(set(by_offset_a) & set(by_offset_b))
    last_common_offset = min(frames_a[-1]['offset'], frames_b[-1]['offset'])
    for offset in range(last_common_offset + 1):
        a, b = by_offset_a.get(offset), by_offset_b.get(offset)
        if a is None or b is None:
            first('missing_frame', offset, {'a_missing': a is None, 'b_missing': b is None})
            continue
        if a['end_frame'] != a['frame'] or b['end_frame'] != b['frame']:
            first('snapshot_race', offset, {'a_end_frame': a['end_frame'], 'b_end_frame': b['end_frame']})
            continue
        if a['failures'] or b['failures']:
            first('snapshot_failures', offset, {'a': a['failures'], 'b': b['failures']})
        if abs(a['relative_seconds'] - b['relative_seconds']) > 1e-6:
            first('simulation_time', offset, {'a': a['relative_seconds'], 'b': b['relative_seconds']})
        ea, eb = _ego(a), _ego(b)
        position_error = math.dist(_position(ea), _position(eb))
        velocity_error = math.dist(ea['velocity'], eb['velocity'])
        rotations = [abs((x-y+180) % 360-180) for x, y in zip(ea['transform']['rotation'], eb['transform']['rotation'])]
        ego_errors.append({'offset': offset, 'position_error_m': position_error,
                           'velocity_error_mps': velocity_error, 'max_rotation_error_deg': max(rotations)})
        if position_error > position_tolerance or velocity_error > velocity_tolerance or max(rotations) > rotation_tolerance:
            first('ego_state', offset, {'position_error_m': position_error, 'velocity_error_mps': velocity_error,
                                       'rotation_error_deg': rotations})
        da, discrete = _control_difference(ea['observed_control'], eb['observed_control'])
        if discrete or any(value > control_tolerance for value in da.values()):
            first('observed_ego_control', offset, {'absolute_difference': da, 'discrete_difference': discrete})
        counts_a, counts_b = _actor_counts(a), _actor_counts(b)
        if counts_a != counts_b:
            first('actor_counts', offset, {'only_a': [[list(k), v] for k, v in (counts_a-counts_b).items()],
                                           'only_b': [[list(k), v] for k, v in (counts_b-counts_a).items()]})
        else:
            pa, pb = _actor_positions(a), _actor_positions(b)
            for key in pa:
                if any(math.dist(x, y) > position_tolerance for x, y in zip(pa[key], pb[key])):
                    first('actor_position_groups', offset, {'type': key[0], 'role': key[1],
                        'note': 'positions sorted within group; individual actor identities not verified'})
                    break
        la, lb = _lights(a), _lights(b)
        if set(la) != set(lb) or any(len(la[k]) != len(lb[k]) for k in set(la) & set(lb)):
            first('traffic_light_membership', offset, {'count_a': len(a['traffic_lights']), 'count_b': len(b['traffic_lights'])})
        else:
            for key in la:
                if any(x[:2] != y[:2] or abs(x[2]-y[2]) > 1e-4 for x, y in zip(la[key], lb[key])):
                    first('traffic_light_state', offset, {'location': list(key[1]), 'a': la[key], 'b': lb[key]})
                    break
        oa, ob = observations_a.get(a['frame']), observations_b.get(b['frame'])
        if oa is None or ob is None:
            first('missing_observation', offset, {'a_missing': oa is None, 'b_missing': ob is None})
            continue
        sa, sb = oa['sensors'], ob['sensors']
        if set(sa) != set(sb):
            first('sensor_set', offset, {'a': sorted(sa), 'b': sorted(sb)})
        for name in sorted(set(sa) & set(sb)):
            va, vb = dict(sa[name]), dict(sb[name])
            va['frame'] -= a['frame']
            vb['frame'] -= b['frame']
            if va != vb:
                first('sensor:' + name, offset, {'a': va, 'b': vb})
        ca, cb = oa['policy_command'], ob['policy_command']
        delta, discrete = _control_difference(ca, cb)
        if discrete or any(value > control_tolerance for value in delta.values()):
            first('policy_command', offset, {'absolute_difference': delta, 'discrete_difference': discrete})
    if frames_a[-1]['offset'] != frames_b[-1]['offset']:
        first('trace_length', last_common_offset + 1,
              {'frames_a': len(frames_a), 'frames_b': len(frames_b),
               'last_offset_a': frames_a[-1]['offset'], 'last_offset_b': frames_b[-1]['offset']})
    max_position = max(ego_errors, key=lambda row: row['position_error_m']) if ego_errors else None
    max_velocity = max(ego_errors, key=lambda row: row['velocity_error_mps']) if ego_errors else None
    return {'scope': 'observed instrumented baseline; frame offsets relative to first recorded frame',
        'comparable_settings': not settings_difference and not missing_settings,
        'settings_difference': settings_difference, 'missing_settings': missing_settings,
        'scenario_scheduler_modes': scheduler_modes,
        'frames_a': len(frames_a), 'frames_b': len(frames_b), 'shared_frames': shared,
        'tolerances': {'position_m': position_tolerance, 'rotation_deg': rotation_tolerance,
                       'velocity_mps': velocity_tolerance, 'control': control_tolerance},
        'first_differences': differences,
        'ego_error_summary': {'last_compared': ego_errors[-1] if ego_errors else None,
                              'max_position': max_position, 'max_velocity': max_velocity},
        'scenario_worker_first_difference': _first_event_difference(records_a, records_b,
            frames_a[0]['frame'], frames_b[0]['frame'], {'scenario_worker_begin', 'scenario_worker_end'}),
        'spawn_attempt_first_difference': _first_event_difference(records_a, records_b,
            frames_a[0]['frame'], frames_b[0]['frame'], {'spawn_attempt', 'spawn_result'}),
        'worker_summary_a': summarize_worker(records_a, settings_a),
        'worker_summary_b': summarize_worker(records_b, settings_b),
        'limitations': ['observation-only instrumentation can affect wall-clock scheduling',
            'actor IDs are not matched between episodes; grouped positions are approximate',
            'sensor image hashes require exact bytes and can differ without physical divergence',
            'matching observed state does not prove identical hidden state']}
