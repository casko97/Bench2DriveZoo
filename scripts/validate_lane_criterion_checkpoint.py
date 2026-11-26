#!/usr/bin/env python3
"""Reconstruct a checkpoint selected by the standalone real lane criterion."""
import argparse
import json
from pathlib import Path

from probe_vad_checkpoint_source import carla, cv2, navigation, reactive, six, multi
import checkpoint_fixed_props as fixed_props
from checkpoint_rolling_same_control_probe import first_difference
from feedback_pipeline.criterion_checkpoint import load_criterion_checkpoint


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    args = p.parse_args()
    source = Path(args.source)
    source_report, event, recipe, reference = load_criterion_checkpoint(source)
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    six.validate_camera_configs(recipe['experimental_cameras'])
    navigation.validate_navigation_config(recipe['experimental_navigation'])
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=False)
    report = {'scope': 'controlled checkpoint selected by a real lane criterion; prefix reconstruction',
              'failure': None, 'source_mode': source_report['mode'], 'checkpoint_sha256': event['checkpoint']['sha256'],
              'limitations': ['standalone criterion, not a full Bench2Drive event',
                              'native vehicle and sensor snapshots are not restored',
                              'criterion and ScenarioRunner internal state are not restored']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm = {}, {}, None
    try:
        print('Reconstructing real-criterion selected checkpoint', flush=True)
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
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('selected checkpoint boundary differs')
        difference = first_difference(reference['state'], observed)
        navigation_exact = reference['navigation'] == values
        if difference is not None or not navigation_exact:
            raise RuntimeError('selected checkpoint state or navigation differs: {}'.format(difference))
        if not cv2.imwrite(str(output / 'reconstructed_front.png'), pixels['CAM_FRONT']):
            raise RuntimeError('could not save reconstructed camera image')
        report.update(boundary_exact=True, sampled_state_exact=True, navigation_exact=True,
                      reference_origin=source_report.get('selected_reference_origin'), prefix_ticks=len(recipe['prefix']),
                      trigger_frame=event['frame'], selected_source_frame=event['checkpoint']['frame'],
                      lookback_seconds=event['checkpoint']['actual_before_seconds'],
                      navigation=values)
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
