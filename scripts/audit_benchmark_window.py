#!/usr/bin/env python3
"""Inspect a saved benchmark event window and its continuation prerequisites."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_window_audit import audit_benchmark_window
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--anchor', required=True)
    parser.add_argument('--verify-artifacts', action='store_true',
                        help='read and verify artifact digests; may be slow for camera images')
    parser.add_argument('--output', help='write JSON report without overwriting an existing file')
    args = parser.parse_args()
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        report = audit_benchmark_window(store, args.anchor, verify_artifacts=args.verify_artifacts)
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if args.output:
        with Path(args.output).open('x', encoding='utf-8') as handle:
            handle.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
