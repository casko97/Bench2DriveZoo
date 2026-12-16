"""Select a strictly supported bootstrap for the current partial reconstruction."""
from .benchmark_background_bootstrap import validate_continuation, validate_observed_prefix_coverage
from .benchmark_failed_spawn_batch import project_failed_spawn_batch
from .controlled_ticking_spawn import project_ego_spawn
from .navigation_start_plan import plan_navigation_start


def select_partial_reconstruction(records, frames, bundle):
    candidate = bundle.get('candidate_frame')
    markers = [row for row in records if row.get('kind') == 'replayed_control' and row.get('source_frame') == candidate]
    if len(markers) != 1 or type(markers[0].get('frame')) is not int:
        raise ValueError('candidate replay mapping missing or ambiguous')
    replay_candidate = markers[0]['frame']
    batches = [row for row in records if row.get('kind') == 'batch_rpc_begin' and row.get('commands') and
               type(row.get('frame')) is int and row['frame'] < replay_candidate]
    if len(batches) != 1:
        raise ValueError('partial reconstruction requires one observed nonempty prefix batch')
    begin = batches[0]
    ends = [row for row in records if row.get('kind') == 'batch_rpc_end' and row.get('call_id') == begin['call_id']]
    if len(ends) != 1:
        raise ValueError('prefix batch completion missing or ambiguous')
    batch = project_failed_spawn_batch(begin, ends[0])
    ego = project_ego_spawn(records)
    delay = batch['source_frame'] - ego['source_end_frame']
    follow = replay_candidate - batch['source_frame'] + 59
    if not 1 <= delay <= 400 or not 1 <= follow <= 200:
        raise ValueError('unsupported partial reconstruction frame range')
    mapping = {row['frame']: row['source_frame'] for row in records if row.get('kind') == 'replayed_control'}
    if (replay_candidate - 22 < batch['source_frame'] + 2 or
            any(mapping.get(replay_candidate + offset) != candidate + offset for offset in range(-22, 61))):
        raise ValueError('event window mapping incomplete')
    validate_continuation(frames, records, batch_frame=batch['source_frame'], follow_frames=follow)
    coverage = validate_observed_prefix_coverage(records, frames, batch_begin=begin, batch_end=ends[0],
                                                  stop_frame=replay_candidate)
    navigation = plan_navigation_start(bundle, replay_candidate, ego['source_end_frame'], batch['source_frame'])
    return {'batch_call_id': begin['call_id'], 'batch_replay_frame': batch['source_frame'],
            'candidate_source_frame': candidate, 'candidate_replay_frame': replay_candidate,
            'follow_frames': follow, 'prefix_coverage': coverage, 'navigation_start': navigation,
            'training_ready': False, 'scope': 'supported partial bootstrap, not a simulator checkpoint'}
