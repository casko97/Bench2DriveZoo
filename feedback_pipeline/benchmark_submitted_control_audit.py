"""Audit the observed policy-to-wrapper command stream, not simulator execution."""
from collections import Counter
import math


def audit_submitted_control_prefix(records, frames, last_frame):
    """Audit all control observations through an explicit source boundary."""
    if type(last_frame) is not int:
        raise ValueError('invalid prefix boundary')
    prefix_records = [row for row in records if row.get('kind') in ('observation', 'submitted_control')
                      and (type(row.get('frame')) is not int or row['frame'] <= last_frame)]
    prefix_frames = [row for row in frames if row['frame'] <= last_frame]
    return audit_submitted_controls(prefix_records, prefix_frames)


def audit_submitted_controls(records, frames):
    observations = [row for row in records if row.get('kind') == 'observation']
    submitted = [row for row in records if row.get('kind') == 'submitted_control']
    def index(rows):
        counts = Counter(row['frame'] for row in rows if type(row.get('frame')) is int)
        return {row['frame']: row for row in rows if type(row.get('frame')) is int}, counts
    obs, obs_counts = index(observations)
    commands, command_counts = index(submitted)
    frame_values = [row['frame'] for row in frames]
    obs_frames, command_frames = set(obs), set(commands)
    mismatches = sorted(frame for frame in obs_frames & command_frames
                        if obs[frame].get('policy_command') != commands[frame].get('policy_command'))
    duplicates = sorted(frame for frame, count in (obs_counts + command_counts).items()
                        if obs_counts[frame] > 1 or command_counts[frame] > 1)
    missing_obs = sorted(command_frames - obs_frames)
    missing_commands = sorted(obs_frames - command_frames)
    missing_world_frames = sorted(obs_frames - set(frame_values))
    missing_policy_frames = sorted(set(frame_values) - obs_frames)
    command_order = [row['frame'] for row in submitted if type(row.get('frame')) is int]
    out_of_order = any(b <= a for a, b in zip(command_order, command_order[1:]))
    invalid_frames = sum(type(row.get('frame')) is not int for row in observations + submitted)
    def valid_control(value):
        return (isinstance(value, dict) and
                all(type(value.get(k)) in (int, float) and math.isfinite(value[k])
                    for k in ('steer', 'throttle', 'brake')) and
                all(type(value.get(k)) is bool for k in ('reverse', 'hand_brake', 'manual_gear_shift')) and
                type(value.get('gear')) is int)
    invalid_controls = sorted(row['frame'] for row in submitted if type(row.get('frame')) is int
                              and (not valid_control(row.get('policy_command')) or
                                   not valid_control(row.get('submitted_command'))))
    gaps = [(a, b) for a, b in zip(sorted(command_frames), sorted(command_frames)[1:]) if b != a + 1]
    world_by_frame = {row['frame']: row for row in frames}
    following_count = exact_count = 0
    differences = Counter()
    unavailable = []
    for frame, row in commands.items():
        following = world_by_frame.get(frame + 1)
        if following is None:
            continue
        matches = [actor.get('observed_control') for actor in following.get('actors', [])
                   if actor.get('id') == following.get('ego_id')]
        if len(matches) != 1 or not valid_control(matches[0]) or not valid_control(row.get('submitted_command')):
            unavailable.append(frame)
            continue
        following_count += 1
        expected, observed = row['submitted_command'], matches[0]
        changed = [key for key in ('steer', 'throttle', 'brake', 'gear', 'reverse', 'hand_brake', 'manual_gear_shift')
                   if expected[key] != observed[key]]
        if not changed:
            exact_count += 1
        differences.update(changed)
    valid = bool(obs_frames) and not any((duplicates, missing_obs, missing_commands,
                                           missing_world_frames, missing_policy_frames, mismatches, invalid_frames, invalid_controls, gaps, out_of_order))
    return {'scope': 'trace-only wrapper return audit; does not prove CARLA applied a command or establish replayability',
            'valid': valid, 'observation_count': len(observations), 'submitted_control_count': len(submitted),
            'first_frame': min(command_frames) if command_frames else None,
            'last_frame': max(command_frames) if command_frames else None,
            'missing_observation_frames': missing_obs, 'missing_submitted_frames': missing_commands,
            'missing_world_frames': missing_world_frames, 'missing_policy_frames': missing_policy_frames,
            'submitted_out_of_order': out_of_order, 'duplicate_frames': duplicates,
            'policy_mismatch_frames': mismatches, 'invalid_frame_records': invalid_frames,
            'invalid_control_frames': invalid_controls,
            'submitted_frame_gaps': gaps,
            'following_observed_control': {'compared': following_count, 'exact_matches': exact_count,
                'different_fields': dict(differences), 'unavailable_frames': sorted(unavailable),
                'note': 'observed control is not proof of command execution; automatic gear may differ'}}
