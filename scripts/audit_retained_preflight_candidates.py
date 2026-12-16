#!/usr/bin/env python3
"""Audit retained candidate artifacts and their event-window time coverage."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.preflight_candidate_reports import load_retained_candidate
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', type=Path, required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        anchor = store.get(args.anchor)
        if anchor.kind != 'anchor':
            raise ValueError('record is not an anchor')
        trigger = store.get(anchor.trigger_id)
        metadata = trigger.metadata.get('checkpoint_preflight_candidates')
        if not isinstance(metadata, dict) or metadata.get('status') != 'sampled':
            raise ValueError('retained candidates unavailable')
        windows = [store.get(i) for i in store.list_ids('event_window')]
        windows = [w for w in windows if w.trigger_id == trigger.id]
        if len(windows) != 1:
            raise ValueError('event window missing or ambiguous')
        window = windows[0]
        frames = [store.get(i) for i in window.frame_ids]
        if (not frames or any(b.frame_number != a.frame_number + 1 or
                              b.simulation_time_seconds <= a.simulation_time_seconds
                              for a, b in zip(frames, frames[1:]))):
            raise ValueError('window frames missing, nonconsecutive or nonmonotonic')
        anchor_frame = store.get(anchor.frame_id).frame_number
        results = []
        for item in metadata['samples']:
            frame, _, envelope = load_retained_candidate(store, trigger, item['frame'])
            inventory = envelope.get('scenario_tree_inventory')
            present = (isinstance(inventory, dict) and inventory.get('matches_candidate_frame') is True and
                       not inventory.get('errors') and not inventory.get('truncated'))
            history = frame.simulation_time_seconds - frames[0].simulation_time_seconds
            continuation = frames[-1].simulation_time_seconds - frame.simulation_time_seconds
            results.append({'frame': frame.frame_number, 'is_stored_anchor': frame.frame_number == anchor_frame,
                'capability_status': item['capability_status'], 'scenario_inventory_present_same_frame': present,
                'history_seconds': history, 'continuation_seconds': continuation,
                'has_one_second_history': history + 1e-6 >= 1.,
                'has_three_second_continuation': continuation + 1e-6 >= 3., 'sha256': item['sha256']})
    output = {'scope': 'retained preflight artifacts and time coverage; diagnostic only', 'training_ready': False,
              'anchor_id': anchor.id, 'stored_anchor_frame': anchor_frame, 'window_id': window.id,
              'window_status': window.status, 'retention_metadata': metadata, 'candidates': results,
              'limitations': ['coverage is not simulator checkpoint or scenario reconstruction validation',
                  'scenario inventory is partial and worker observations are not atomic',
                  'no source-trace association, policy compatibility or PDM safety validation is performed']}
    with args.output.open('x') as out:
        json.dump(output, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'candidates': len(results), 'window_status': window.status, 'training_ready': False}))


if __name__ == '__main__':
    main()
