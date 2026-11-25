#!/usr/bin/env python3
"""Reconstruct a controlled real-VAD anchor from recorded controls, not VAD state."""
import argparse
import json
from pathlib import Path
import uuid

from probe_vad_checkpoint_source import carla, cv2, np, navigation, reactive, six, multi, NAMES
import checkpoint_fixed_props as fixed_props
from checkpoint_rolling_same_control_probe import first_difference
from feedback_pipeline.contracts import Rerun, Validation
from feedback_pipeline.store import FeedbackStore


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    args = p.parse_args()
    with FeedbackStore(args.feedback_data) as store:
        anchor = store.get(args.anchor)
        if anchor.kind != 'anchor' or anchor.status != 'pending' or 'dense_route' not in anchor.artifacts:
            raise ValueError('expected a pending controlled VAD anchor and route')
        source = store.get(anchor.frame_id)
        checkpoint_digest = anchor.artifacts['simulator_checkpoint'].digest
        recipe = json.loads(store.read_artifact(anchor.artifacts['simulator_checkpoint']))
        source_images = {}
        for name in NAMES:
            if source.metadata.get('sensor_frames', {}).get(name) != source.frame_number:
                raise ValueError('unsynchronized source camera')
            image = cv2.imdecode(np.frombuffer(store.read_artifact(source.artifacts[name]), dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape != (900, 1600, 3):
                raise ValueError('invalid source image')
            source_images[name] = image
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    six.validate_camera_configs(recipe.get('experimental_cameras'))
    navigation.validate_navigation_config(recipe.get('experimental_navigation'))
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm = {}, {}, None
    report = {'scope': 'controlled VAD anchor reconstructed by recorded control prefix',
              'anchor_id': args.anchor, 'checkpoint_sha256': checkpoint_digest, 'failure': None,
              'limitations': ['anchor boundary and sampled observations only', 'not a Bench2Drive event',
                              'no VAD hidden state or ScenarioRunner restoration', 'RGB equality not required']}
    try:
        print('Reconstructing VAD-controlled prefix', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, recipe['experimental_cameras'],
                                                               recipe['experimental_navigation'], six)
        for action in recipe['prefix']:
            observed, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
        slot = navigation.NavigationCheckpoint(client, world, tm, actors, guard)
        slot.capture()
        boundary = reactive.boundary(world, actors, reactive.traffic_labels(specs))
        if boundary != recipe['boundary']:
            raise RuntimeError('checkpoint boundary differs')
        difference = first_difference(source.policy_context['sampled_simulation'], observed)
        source_nav = source.policy_context['navigation']
        nav_exact = all(source_nav[name]['frame'] == source.frame_number and source_nav[name]['values'] == values[name]
                        for name in values)
        if difference is not None or not nav_exact:
            raise RuntimeError('sampled state or navigation differs: {}'.format(difference))
        errors, panels = {}, []
        for name in NAMES:
            reference, replay = source_images[name], pixels[name]
            errors[name] = float(np.abs(reference.astype(np.int16) - replay.astype(np.int16)).mean())
            images = []
            for image, label in ((reference, 'VAD SOURCE'), (replay, 'RECONSTRUCTED')):
                image = cv2.resize(image, (320, 180), interpolation=cv2.INTER_AREA)
                cv2.rectangle(image, (0, 0), (319, 23), (0, 0, 0), -1)
                cv2.putText(image, name + ' ' + label, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, .39, (255, 255, 255), 1)
                images.append(image)
            panels.append(np.hstack(images))
        sheet = np.vstack((np.hstack(panels[:3]), np.hstack(panels[3:])))
        if not cv2.imwrite(str(output / 'six_camera_anchor_comparison.png'), sheet):
            raise RuntimeError('could not write camera comparison')
        report.update(boundary_exact=True, sampled_state_exact=True, navigation_exact=True,
                      camera_mean_absolute_error_0_255=errors, prefix_ticks=len(recipe['prefix']))
        report_bytes = json.dumps(report, indent=2, allow_nan=False).encode('utf-8')
        with FeedbackStore(args.feedback_data) as store:
            anchor = store.get(args.anchor)
            if anchor.artifacts['simulator_checkpoint'].digest != checkpoint_digest:
                raise RuntimeError('anchor checkpoint changed during reconstruction')
            anchor.metadata['replay_verified'] = True
            anchor.metadata['replay_verification_scope'] = report['scope'] + '; anchor boundary, sampled state and navigation only'
            rerun = Rerun(uuid.uuid4().hex, anchor_id=anchor.id, status='complete',
                state_match=Validation(status='accepted', metrics={'boundary_exact': True, 'sampled_state_exact': True,
                    'navigation_exact': True, 'camera_mean_absolute_error_0_255': errors}),
                simulator={'map': recipe['map'], 'scope': report['scope']}, seeds={'traffic_manager': recipe['tm_seed']},
                metadata={'limitations': report['limitations']}, artifacts={'report': store.put_artifact(report_bytes, 'application/json')})
            store.save(anchor, rerun)
            report['rerun_id'] = rerun.id
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
