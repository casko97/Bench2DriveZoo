#!/usr/bin/env python3
"""Audit and render a controlled VAD source and reconstructed PDM continuation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.controlled_vad_policy import validate_applied_decisions, validate_vad_prefix_decisions
from feedback_pipeline.policy_control_comparison import compare_policy_controls
from feedback_pipeline.controlled_control_observation import summarize_control_observations
from feedback_pipeline.synthetic_trigger_audit import audit_synthetic_trigger, candidate_filenames
from feedback_pipeline.earlier_policy_alignment import selected_source_rows, continuation_candidate_rows
from feedback_pipeline.controlled_reactive_boundary import validate_boundary, digest as boundary_digest
from feedback_pipeline.vad_camera_marker import NAMES
from scripts.compare_controlled_camera_frames import read_image
from scripts.compare_controlled_navigation import validate_recording
from scripts.compare_vad_camera_reconstruction import load_manifest, metadata


def compare(run_dir, video):
    def load(name):
        return json.loads((run_dir / name).read_text())
    report = load('report.json')
    if report.get('failure') is not None or report.get('replay_policy') != 'PDM-Lite' or report.get('prefix_first_difference', 'missing') is not None:
        raise ValueError('expected completed VAD/PDM run with matching reconstructed prefix')
    configs = report['vad_camera_configurations']
    if report['source_camera_attributes'] != report['replay_camera_attributes']:
        raise ValueError('source and PDM camera attributes differ')
    manifests = [load_manifest(run_dir / name, configs) for name in ('source_cameras', 'replay_cameras')]
    navs = [load(name) for name in ('source_navigation.json', 'replay_navigation.json')]
    if navs[0]['config'] != navs[1]['config'] or navs[0]['attributes'] != navs[1]['attributes']:
        raise ValueError('navigation configurations differ')
    rows = [validate_recording(nav, manifest) for nav, manifest in zip(navs, manifests)]
    all_source, b = rows
    prefix = report['prefix_ticks']
    earlier = report.get('earlier_pdm_takeover', False)
    continuation_candidate = report.get('continuation_pdm_takeover', False)
    source_prefix = report.get('source_capture_prefix_ticks', prefix)
    if (type(prefix) is not int or prefix < 1 or type(source_prefix) is not int or source_prefix < 1 or
            (not continuation_candidate and source_prefix < prefix) or (earlier and continuation_candidate) or
            not report['source_suffix'] or len(all_source) < len(b) or len(b) != prefix + len(report['source_suffix']) or
            len(report['replay_suffix']) != len(report['source_suffix']) or (not earlier and len(all_source) != len(b))):
        raise ValueError('observation and trajectory lengths differ')
    a = (continuation_candidate_rows(all_source, b, prefix, source_prefix, len(report['source_suffix']))
         if continuation_candidate else selected_source_rows(all_source, b, prefix, source_prefix, len(report['source_suffix'])))
    if continuation_candidate:
        candidate = validate_boundary(load('continuation_controlled_boundary.json'))
        alignment = report.get('pdm_provenance', {}).get('route_alignment')
        if (candidate['frame'] != report.get('continuation_candidate_frame') or
                candidate['frame'] != a[prefix - 1]['frame'] or
                candidate['elapsed_seconds'] != a[prefix - 1]['elapsed_seconds'] or
                boundary_digest(candidate) != report.get('continuation_candidate_sha256') or
                len(candidate['journal']['frames']) != prefix or
                report.get('continuation_candidate_ticks') != prefix - source_prefix or
                not isinstance(alignment, dict) or alignment.get('scope') != 'controlled route suffix, not a recovered benchmark route' or
                type(alignment.get('removed_waypoints')) is not int or alignment['removed_waypoints'] < 0 or
                type(alignment.get('aligned_start_distance_m')) not in (int, float) or
                not math.isfinite(alignment['aligned_start_distance_m']) or not 0 <= alignment['aligned_start_distance_m'] < 2.):
            raise ValueError('continuation candidate does not match the recorded source boundary')
    for left, right in zip(a, b):
        if abs((left['elapsed_seconds'] - a[0]['elapsed_seconds']) -
               (right['elapsed_seconds'] - b[0]['elapsed_seconds'])) > 1e-4:
            raise ValueError('branch phase or relative time differs')
    for key in ('GPS', 'IMU'):
        if a[prefix-1][key]['values'] != b[prefix-1][key]['values']:
            raise ValueError('boundary navigation differs')
    if a[prefix-1]['speed_mps'] != b[prefix-1]['speed_mps']:
        raise ValueError('boundary speed differs')
    vad = load('vad_decisions.json')
    validate_applied_decisions(vad['decisions'], vad['applied_continuation'], all_source)
    vad_prefix = report.get('vad_prefix_control', False)
    if vad_prefix:
        validate_vad_prefix_decisions(vad['decisions'], load('projected_journal.json')['frames'], all_source)
    source_actions = load('source_selected_actions.json')['actions'] if earlier or continuation_candidate else vad['applied_continuation']
    if (len(source_actions) != len(b) - prefix or source_actions !=
            [row['action'] for row in vad['decisions'][prefix-1:prefix-1+len(source_actions)]] or
            [row['frame'] for row in vad['decisions'][prefix-1:prefix-1+len(source_actions)]] !=
            [row['frame'] for row in a[prefix-1:-1]]):
        raise ValueError('source controls do not match selected observation frames')
    pdm = load('pdm_decisions.json')['decisions']
    if len(pdm) != len(b) - prefix or [r['frame'] for r in pdm] != [r['frame'] for r in b[prefix-1:-1]]:
        raise ValueError('PDM decisions are not aligned to the preceding observations')
    policy_controls = compare_policy_controls(source_actions, [row['action'] for row in pdm])
    trigger = None
    if 'trigger_scope' in report:
        candidates = None
        if 'trigger_candidates' in report:
            names = candidate_filenames(report)
            candidates = {name: load(name) for name in names}
        selected_file = ('earlier_controlled_boundary.json' if earlier else 'controlled_boundary.json')
        if candidates is not None:
            matches = [value for value in candidates.values() if value.get('frame') == report.get('trigger_selected_frame')]
            if len(matches) != 1:
                raise ValueError('selected controlled candidate is missing or ambiguous')
            selected_boundary = matches[0]
        else:
            selected_boundary = load(selected_file)
        trigger = audit_synthetic_trigger(report, load('synthetic_trigger_selection.json'),
                                          selected_boundary, all_source, prefix, candidates)
    observed_control_summary = None
    if 'ego_control_observations' in report:
        observed_control_summary = {}
        for label, nav, expected in (('source', a, source_actions),
                                      ('replay', b, [row['action'] for row in pdm])):
            control_file = ('source_selected_ego_controls.json' if label == 'source' and (earlier or continuation_candidate)
                            else label + '_ego_controls.json')
            recorded = load(control_file)['observations']
            summary = summarize_control_observations(recorded)
            if (summary != report['ego_control_observations'][label] or
                    [row['requested'] for row in recorded] != expected or
                    [row['command_frame'] for row in recorded] != [row['frame'] for row in nav[prefix-1:-1]] or
                    [row['observed_frame'] for row in recorded] != [row['frame'] for row in nav[prefix:]]):
                raise ValueError('observed controls do not match decisions and navigation frames')
            observed_control_summary[label] = summary
    if video.exists():
        raise FileExistsError(video)
    ffmpeg = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '1440x1080', '-r', '20', '-i', '-', '-an', '-c:v', 'libx264',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(video)], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        for i, (left, right) in enumerate(zip(manifests[0]['frames'], manifests[1]['frames'])):
            images = [[], []]
            for name in NAMES:
                for branch, (dirname, row) in enumerate((('source_cameras', left), ('replay_cameras', right))):
                    info = row['images'][name]
                    image = read_image(run_dir / dirname, info, (1600, 900))
                    if abs(metadata(info)['timestamp'] - row['elapsed_seconds']) > 1e-4:
                        raise ValueError('camera timestamp differs from world frame')
                    panel = cv2.resize(image, (480, 270), interpolation=cv2.INTER_AREA)
                    if branch == 1 and i < prefix - 1:
                        panel[:] = 0
                        label = 'PDM STARTS AT BOUNDARY'
                    else:
                        label = ('SCRIPTED PREFIX' if branch == 0 and i < prefix-1 and not vad_prefix
                                 else 'VAD' if branch == 0 else 'PDM-LITE')
                    text = '{} {} t={:+.2f}s'.format(label, name, left['elapsed_seconds'] - a[prefix-1]['elapsed_seconds'])
                    cv2.putText(panel, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(panel, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (255, 255, 255), 1, cv2.LINE_AA)
                    if continuation_candidate and i == prefix - 1:
                        cv2.putText(panel, 'CONTINUATION CANDIDATE', (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 3, cv2.LINE_AA)
                        cv2.putText(panel, 'CONTINUATION CANDIDATE', (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 255), 1, cv2.LINE_AA)
                    if branch == 0 and trigger is not None and left['frame'] == trigger['trigger_frame']:
                        cv2.putText(panel, 'SYNTHETIC CALLBACK', (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 3, cv2.LINE_AA)
                        cv2.putText(panel, 'SYNTHETIC CALLBACK', (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 255), 1, cv2.LINE_AA)
                    images[branch].append(panel)
            canvas = np.vstack([np.hstack(images[branch][offset:offset+3]) for branch in (0, 1) for offset in (0, 3)])
            ffmpeg.stdin.write(canvas.tobytes())
        ffmpeg.stdin.close()
        error = ffmpeg.stderr.read().decode('utf-8', errors='replace')
        if ffmpeg.wait() != 0:
            raise RuntimeError('ffmpeg failed: ' + error)
    except Exception:
        if ffmpeg.stdin and not ffmpeg.stdin.closed:
            ffmpeg.stdin.close()
        ffmpeg.wait()
        raise
    source, replay = report['source_suffix'], report['replay_suffix']
    separations = [math.dist(x['states']['expert']['location'], y['states']['expert']['location']) for x, y in zip(source, replay)]
    aux_separations = [math.dist(x['batch_aux']['state']['location'], y['batch_aux']['state']['location'])
                       for x, y in zip(source, replay)]
    aux_speed_errors = [abs(x['batch_aux']['desired_speed'] - y['batch_aux']['desired_speed'])
                        for x, y in zip(source, replay)]
    return {'scope': 'controlled synthetic VAD source and PDM-Lite continuation', 'frames': len(a),
            'prefix_frames': prefix, 'continuation_frames': len(pdm), 'boundary_navigation_exact': True,
            'history_seconds': a[prefix-1]['elapsed_seconds'] - a[0]['elapsed_seconds'],
            'continuation_seconds': a[-1]['elapsed_seconds'] - a[prefix-1]['elapsed_seconds'],
            'vad_driven_prefix': vad_prefix,
            'continuation_candidate_frame': report.get('continuation_candidate_frame') if continuation_candidate else None,
            'synthetic_trigger': trigger,
            'policy_control_comparison': policy_controls,
            'ego_control_observations': observed_control_summary,
            'images_decoded_and_digest_verified': len(a) * len(NAMES) * 2,
            'max_ego_separation_m': max(separations), 'final_ego_separation_m': separations[-1],
            'auxiliary_traffic_max_separation_m': max(aux_separations),
            'auxiliary_traffic_max_desired_speed_difference_kmh': max(aux_speed_errors),
            'auxiliary_traffic_first_state_difference_tick': next((i + 1 for i, (x, y) in enumerate(zip(source, replay))
                if x['batch_aux']['state'] != y['batch_aux']['state']), None),
            'video': str(video), 'video_sha256': hashlib.sha256(video.read_bytes()).hexdigest(),
            'limitations': [('scripted settling and first prefix tick, synthetic route; no benchmark trigger or full ScenarioRunner state'
                             if vad_prefix else 'scripted prefix and synthetic route; no benchmark trigger or full ScenarioRunner state'),
                            'boundary validation covers sampled state and navigation, not complete simulator state',
                            'no evaluation of safety, preference or training readiness']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True, type=Path)
    parser.add_argument('--video', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = compare(args.run_dir, args.video)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
