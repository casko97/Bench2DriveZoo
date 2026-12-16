#!/usr/bin/env python3
"""Compare original and reconstructed event GNSS and IMU measurements."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.navigation_value_compare import compare_navigation_values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('bundle', 'sensor-manifest', 'probe', 'replay-trace', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    bundle_raw, sensor_raw, probe_raw, replay_raw = (path.read_bytes() for path in
        (args.bundle, args.sensor_manifest, args.probe, args.replay_trace))
    bundle, sensors, probe = (json.loads(raw) for raw in (bundle_raw, sensor_raw, probe_raw))
    sha = lambda raw: hashlib.sha256(raw).hexdigest()
    _, _, settings = read_trace(args.replay_trace)
    if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or
            probe.get('status') != 'completed' or probe.get('training_ready') is not False or
            probe.get('source_trace_sha256') != sha(replay_raw) or
            settings.get('control_replay_source_sha256') != bundle.get('trace_sha256') or
            sensors.get('status') != 'complete' or sensors.get('training_ready') is not False or
            sensors.get('candidate_original_frame') != bundle.get('candidate_frame') or
            Path(probe.get('event_sensors', {}).get('manifest', '')).resolve() != args.sensor_manifest.resolve() or
            probe.get('camera_capture', {}).get('target_frame') != sensors.get('candidate_target_frame')):
        raise ValueError('incompatible navigation comparison provenance')
    candidate, target_candidate = bundle['candidate_frame'], sensors['candidate_target_frame']
    frames = sensors.get('frames', [])
    if ([row.get('original_source_frame') for row in frames] != list(range(candidate-21, candidate+61)) or
            any(row.get('target_frame') != target_candidate + row['original_source_frame'] - candidate or
                row.get('source_replay_frame') != sensors['candidate_source_frame'] + row['original_source_frame'] - candidate
                for row in frames)):
        raise ValueError('navigation sample window or mapped frames are incomplete')
    result = compare_navigation_values(bundle['window_records'], sensors['frames'], bundle['candidate_frame'])
    result.update(scope='recorded navigation values at mapped frames; diagnostic only', training_ready=False,
                  bundle_sha256=sha(bundle_raw), sensor_manifest_sha256=sha(sensor_raw),
                  probe_sha256=sha(probe_raw), replay_trace_sha256=sha(replay_raw),
                  limitations=['equal samples do not establish serialized or restored sensor RNG state',
                               'after different ego controls, sensor readings need not match',
                               'scenario and full dataset validation remain incomplete'])
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: result[key] for key in ('samples', 'samples_through_candidate', 'exact_matches',
                                                    'exact_matches_through_candidate', 'max_absolute_errors')}))


if __name__ == '__main__':
    main()
