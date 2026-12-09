#!/usr/bin/env python3
"""Compare a source event candidate with a reconstructed trace boundary."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import compare_common_start
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--target-frame', required=True, type=int)
parser.add_argument('--actor-mapping', required=True, type=Path)
parser.add_argument('--light-mapping', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
source = json.loads(args.source_bundle.read_text())
if source.get('schema') != 'feedback-benchmark-event-source-v1':
    raise ValueError('unsupported event source bundle')
selected = [row for row in source['ticks'] if row['frame'] == source['candidate_frame']]
if len(selected) != 1:
    raise ValueError('source candidate is missing or ambiguous')
source_digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
if source.get('trace_sha256') != source_digest:
    raise ValueError('source trace digest differs from the event bundle')
source_records, source_frames, _ = read_trace(args.source_trace)
source_world = [row for row in source_frames if row.get('frame') == source['candidate_frame']]
source_observations = [row for row in source_records if row.get('kind') == 'observation' and row.get('frame') == source['candidate_frame']]
if len(source_world) != 1 or len(source_observations) != 1 or selected[0]['world'] != source_world[0] or selected[0]['observation'] != source_observations[0]:
    raise ValueError('source bundle candidate differs from the original trace')
records, frames, _ = read_trace(args.target_trace)
world = [row for row in frames if row.get('frame') == args.target_frame]
observations = [row for row in records if row.get('kind') == 'observation' and row.get('frame') == args.target_frame]
if len(world) != 1 or len(observations) != 1:
    raise ValueError('target frame or observation is missing or ambiguous')
def mapping(path):
    raw = json.loads(path.read_text())
    if not isinstance(raw, dict):
        raise ValueError('mapping must be a JSON object')
    result = {}
    for key, value in raw.items():
        if not isinstance(key, str) or not key.isdecimal() or type(value) is not int:
            raise ValueError('mapping must contain decimal source IDs and integer target IDs')
        number = int(key)
        if number in result:
            raise ValueError('duplicate normalized source ID')
        result[number] = value
    return result
# There is not yet a full benchmark scenario-state verifier; never mark this
# invocation accepted merely on the basis of actor and sensor observations.
report = compare_common_start(selected[0]['world'], world[0], selected[0]['observation'], observations[0],
                              mapping(args.actor_mapping), mapping(args.light_mapping))
report.update(source_candidate_frame=source['candidate_frame'], target_frame=args.target_frame,
              source_bundle=str(args.source_bundle), target_trace=str(args.target_trace))
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'status': report['status'], 'reasons': report['reasons'], 'output': str(args.output)}))
sys.exit(0 if report['status'] == 'accepted' else 1)
