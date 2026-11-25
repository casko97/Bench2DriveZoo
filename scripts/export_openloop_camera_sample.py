#!/usr/bin/env python3
"""Export one recorded six-camera sample for open-loop input comparison."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_camera_export import export_camera_sample

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--feedback-data', required=True)
p.add_argument('--window', required=True)
p.add_argument('--frame-index', type=int, default=0)
p.add_argument('--output', required=True)
args = p.parse_args()
print(json.dumps(export_camera_sample(args.feedback_data, args.window, args.frame_index, args.output), indent=2))
