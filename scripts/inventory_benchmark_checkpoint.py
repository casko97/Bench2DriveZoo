#!/usr/bin/env python3
"""Inventory recorded anchor evidence for checkpoint-integration planning."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.checkpoint_inventory import inventory_anchor
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--anchor', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        result = inventory_anchor(store, args.anchor)
    text = json.dumps(result, indent=2, allow_nan=False) + '\n'
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
