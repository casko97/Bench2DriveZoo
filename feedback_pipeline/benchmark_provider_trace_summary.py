"""Summarize provider trace observations and coarse run timing, not replay coverage."""
from collections import Counter, defaultdict


def _has_truncation(value):
    if isinstance(value, dict):
        return value.get('truncated') is True or any(_has_truncation(item) for item in value.values())
    if isinstance(value, list):
        return any(_has_truncation(item) for item in value)
    return False


def summarize_provider_trace(records, frames, settings):
    begins, ends = {}, {}
    for row in records:
        kind = row.get('kind')
        if kind not in ('provider_mutation_begin', 'provider_mutation_end'):
            continue
        target = begins if kind.endswith('_begin') else ends
        call_id = row.get('call_id')
        if type(call_id) is not int or call_id in target:
            raise ValueError('invalid or duplicate provider call ID')
        target[call_id] = row
    entries, counts = [], defaultdict(Counter)
    for call_id in sorted(begins.keys() & ends.keys()):
        begin, end = begins[call_id], ends[call_id]
        if (begin.get('method') != end.get('method') or begin.get('parent_call_id') != end.get('parent_call_id') or
                begin.get('sequence', -1) >= end.get('sequence', -1)):
            raise ValueError('inconsistent provider call boundaries')
        frame_a, frame_b = begin.get('frame'), end.get('frame')
        frame_span = frame_b - frame_a if type(frame_a) is int and type(frame_b) is int else None
        time_a, time_b = begin.get('wall_time_ns'), end.get('wall_time_ns')
        wall_seconds = ((time_b - time_a) / 1e9 if type(time_a) is int and type(time_b) is int and time_b >= time_a
                        else None)
        method = begin['method']
        request = begin.get('request')
        requested_tick = request.get('tick') if isinstance(request, dict) else None
        if type(requested_tick) is not bool:
            requested_tick = None
        item = {'call_id': call_id, 'parent_call_id': begin.get('parent_call_id'), 'method': method,
                'frame_before': frame_a, 'frame_after': frame_b, 'frame_span': frame_span,
                'wall_seconds': wall_seconds, 'requested_tick': requested_tick, 'error': end.get('error'),
                'truncated': _has_truncation(begin.get('request')) or _has_truncation(begin.get('pool_before')) or
                             _has_truncation(end.get('actors_returned')) or _has_truncation(end.get('pool_after')),
                'actors_returned_count': ((end.get('actors_returned') or {}).get('count'))}
        entries.append(item)
        counts[method]['calls'] += 1
        if requested_tick is not None:
            counts[method]['tick_true' if requested_tick else 'tick_false'] += 1
        counts[method]['errors'] += end.get('error') is not None
        counts[method]['truncated'] += item['truncated']
        counts[method]['spanned_frames'] += frame_span is not None and frame_span > 0
        counts[method]['unknown_or_negative_frame_spans'] += frame_span is None or frame_span < 0
    if not frames:
        raise ValueError('no sampled frames')
    first, last = frames[0], frames[-1]
    first_wall, last_wall = first.get('wall_time_ns'), last.get('wall_time_ns')
    seconds = ((last_wall - first_wall) / 1e9 if type(first_wall) is int and type(last_wall) is int and
               last_wall > first_wall else None)
    gaps = sum(b['frame'] != a['frame'] + 1 for a, b in zip(frames, frames[1:]))
    single_results = [row for row in records if row.get('kind') == 'spawn_result']
    single_spawn = {'attempt_records': sum(row.get('kind') == 'spawn_attempt' for row in records),
                    'result_records': len(single_results),
                    'results_with_actor_id': sum(row.get('actor_id') is not None for row in single_results),
                    'results_without_actor_id': sum(row.get('actor_id') is None for row in single_results),
                    'exception_results': sum(bool(row.get('error')) for row in single_results)}
    return {'scope': 'provider call boundary summary', 'replayable_journal': False,
            'existing_single_spawn_trace': single_spawn,
            'route': settings.get('scenario'), 'provider_mutation_trace': settings.get('provider_mutation_trace'),
            'frame_timing': {'frame_count': len(frames), 'first_frame': first['frame'], 'last_frame': last['frame'],
                'frame_intervals': len(frames) - 1, 'wall_seconds_first_to_last': seconds,
                'sampled_intervals_per_wall_second': (len(frames) - 1) / seconds if seconds else None,
                'nonconsecutive_frame_intervals': gaps,
                'racing_snapshots': sum(frame.get('end_frame') != frame['frame'] for frame in frames),
                'snapshots_with_failures': sum(bool(frame.get('failures')) for frame in frames)},
            'method_counts': {method: dict(values) for method, values in sorted(counts.items())},
            'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()),
            'orphaned_parent_call_ids': sorted({row['parent_call_id'] for row in begins.values()
                                                if type(row.get('parent_call_id')) is int and
                                                row['parent_call_id'] not in begins}),
            'calls': entries,
            'limitations': ['call boundaries do not capture exact CARLA mutation timing or raw batch responses',
                'nested calls are reported separately and must not be summed as distinct operations',
                'wall-time call spans include provider execution and scheduling, not instrumentation overhead',
                'whole-run throughput includes policy, rendering, scenario and trace costs',
                'sampled frame timing and provider observations do not establish completeness or atomic state']}


def compare_provider_throughput(control, enabled, settings_control, settings_enabled):
    """Report observational throughput; one run per mode cannot isolate overhead."""
    keys = ('scenario', 'map', 'synchronous_mode', 'fixed_delta_seconds', 'substepping',
            'max_substep_delta_time', 'max_substeps', 'deterministic_ragdolls', 'traffic_manager_seed',
            'sensor_noise_seed', 'process_seed', 'python_hash_seed', 'scenario_seed', 'scenario_scheduler',
            'background_destruction_trace', 'background_rpc_trace', 'parked_mutation_trace')
    diffs = {key: [settings_control.get(key), settings_enabled.get(key)] for key in keys
             if settings_control.get(key) != settings_enabled.get(key)}
    missing = [key for key in keys if settings_control.get(key) is None or settings_enabled.get(key) is None]
    control_rate = control['frame_timing']['sampled_intervals_per_wall_second']
    enabled_rate = enabled['frame_timing']['sampled_intervals_per_wall_second']
    ratio = enabled_rate / control_rate if control_rate and enabled_rate is not None else None
    return {'control_provider_trace': settings_control.get('provider_mutation_trace'),
            'enabled_provider_trace': settings_enabled.get('provider_mutation_trace'),
            'recorded_setting_differences': diffs, 'missing_recorded_settings': missing,
            'control_intervals_per_second': control_rate, 'enabled_intervals_per_second': enabled_rate,
            'enabled_over_control_throughput_ratio': ratio,
            'interpretation': 'descriptive only; one repetition per mode and potentially different scenario behavior do not isolate tracing overhead'}
