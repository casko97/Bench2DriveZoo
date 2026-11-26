#!/usr/bin/env python3
"""Inspect recorded commands and next observed controls in one event window."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.control_alignment import compare_observed_controls
from feedback_pipeline.store import FeedbackStore


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--window', required=True)
    parser.add_argument('--tolerance', type=float, default=1e-5)
    args = parser.parse_args()
    with FeedbackStore(args.feedback_data) as store:
        window = store.get(args.window)
        if window.kind != 'event_window':
            raise ValueError('expected an event window')
        frames = [store.get(frame_id) for frame_id in window.frame_ids]
        result = compare_observed_controls(frames, args.tolerance)
        result.update(window_id=window.id, window_status=window.status,
                      window_reason=window.reason, trigger_id=window.trigger_id)
        print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
