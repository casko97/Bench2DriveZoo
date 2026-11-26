#!/usr/bin/env python3
"""Record a real criterion event with bounded windows in a mixed-control test.

The source replays recorded VAD controls before a deliberate manual override.
It is not a VAD-only rollout or a full Bench2Drive scenario.
"""
import argparse
import json
from pathlib import Path
import uuid

from probe_vad_checkpoint_source import carla, np, six, navigation, reactive, multi, CarlaDataProvider, NAMES
import checkpoint_fixed_props as fixed_props
import checkpoint_rolling
from checkpoint_rolling_same_control_probe import first_difference
from agents.navigation.local_planner import RoadOption
from srunner.scenariomanager.scenarioatomics.atomic_criteria import OutsideRouteLanesTest
from srunner.scenariomanager.timer import GameTime
from srunner.scenariomanager.traffic_events import TrafficEvent
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.controlled_route import deserialize_dense_route
from feedback_pipeline.controlled_backpressure import enqueue_with_backpressure
from feedback_pipeline.contracts import CollectionRun, TrainingRound
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.vad_checkpoint_source import load_vad_source
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame


def make_transform(location, rotation):
    return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    args = p.parse_args()
    with FeedbackStore(args.feedback_data) as source_store:
        source_anchor, _, training, history, source, recipe, route_data = load_vad_source(
            source_store, args.anchor, 1, NAMES)
        route_artifact = source_anchor.artifacts['dense_route']
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    six.validate_camera_configs(recipe['experimental_cameras'])
    navigation.validate_navigation_config(recipe['experimental_navigation'])
    _, route = deserialize_dense_route(route_data, make_transform, RoadOption)
    references = history + source[:1]
    start_index = len(recipe['prefix']) - len(references)
    if len(history) < 20 or start_index < 0:
        raise ValueError('source prefix lacks the required pre-anchor history')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    original_set_dict = TrafficEvent.set_dict
    actors, sensors, tm, coordinator, recorder = {}, {}, None, None, None
    report = {'scope': 'controlled mixed-policy source: VAD-control replay then deliberate manual intervention',
              'failure': None, 'training_ready': False, 'source_anchor_id': args.anchor,
              'limitations': ['not a VAD-only rollout', 'manual steering induces the criterion event',
                  'standalone criterion and synthetic route, not a full Bench2Drive scenario',
                  'criterion and ScenarioRunner state are not restored',
                  'controlled replay waits for the bounded writer; production capture remains nonblocking',
                  'prefix reconstruction, not native sensor snapshot', 'anchor not yet replay verified']}
    try:
        print('Reconstructing VAD controls and starting bounded recorder', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        configs, nav_config = recipe['experimental_cameras'], recipe['experimental_navigation']
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
        reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
        original_prepare = reactive.prepare_running_checkpoint
        def prepare_with_sensors(*positional, **keyword):
            result, slot = original_prepare(*positional, **keyword)
            result['experimental_cameras'], result['experimental_navigation'] = configs, nav_config
            return result, slot
        reactive.prepare_running_checkpoint = prepare_with_sensors
        backend = checkpoint_rolling.ReactivePrefixBuffer(world, interval_seconds=.5, before_seconds=1.,
            max_checkpoints=12, max_bytes=128 * 1024 * 1024)
        run_id, round_id = uuid.uuid4().hex, uuid.uuid4().hex
        round_data = TrainingRound(round_id, policy_checkpoint=dict(training.policy_checkpoint),
            configuration={'config_sha256': training.configuration['config_sha256'], 'scope': report['scope'],
                           'source_mode': 'vad_replay_then_manual'})
        run_data = CollectionRun(run_id, round_id=round_id, simulator={'map': recipe['map']},
            seeds={'traffic_manager': recipe['tm_seed']}, scenario={'controlled': True, 'manual_override': True})
        recorder = AsyncWindowRecorder(output / 'feedback_data', round_data, run_data,
            before=2.2, after=2., max_bytes=1536 * 1024 * 1024,
            max_raw_bytes=128 * 1024 * 1024, queue_size=4, max_pending=2)
        events = []
        def emit(event):
            events.append(event)
            recorder.trigger(event)
        coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
            'actors': actors, 'guard': guard, 'specs': specs, 'seed': recipe['tm_seed'],
            'initial_weather': recipe['initial_weather'], 'tm_config': recipe.get('tm_config')}, emit)
        manual = {'throttle': .75, 'steer': -.25, 'brake': 0.0, 'hand_brake': False,
                  'reverse': False, 'manual_gear_shift': False, 'gear': 0}
        post_event = {'throttle': .75, 'steer': 0.0, 'brake': 0.0, 'hand_brake': False,
                      'reverse': False, 'manual_gear_shift': False, 'gear': 0}
        for index, action in enumerate(recipe['prefix']):
            observed, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            coordinator.observe(action)
            if index >= start_index:
                reference = references[index-start_index]
                difference = first_difference(reference.policy_context['sampled_simulation'], observed)
                nav = reference.policy_context['navigation']
                if difference is not None or any(nav[name]['values'] != values[name] for name in values):
                    raise RuntimeError('VAD-control history differs at offset {}: {}'.format(index-start_index, difference))
                snapshot = world.get_snapshot()
                at_anchor = index == len(recipe['prefix']) - 1
                next_action = manual if at_anchor else reference.policy_context['action_for_next_tick']
                context = {'sampled_simulation': observed, 'applied_control': action,
                    'action_for_next_tick': next_action, 'display_label': 'MANUAL OVERRIDE' if at_anchor else 'VAD CONTROLS REPLAY',
                    'source_mode': 'manual_override' if at_anchor else 'vad_control_replay',
                    'navigation': {name: {'frame': snapshot.frame, 'values': value} for name, value in values.items()}}
                enqueue_with_backpressure(recorder, CapturedFrame(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                    observed['states']['expert'], [observed['states']['traffic']], [], context,
                    {name: (snapshot.frame, pixels[name]) for name in NAMES}))
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('VAD source anchor boundary differs')
        expected_anchor_frame = world.get_snapshot().frame
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        for actor in actors.values():
            CarlaDataProvider.register_actor(actor)
        CarlaDataProvider.on_carla_tick()
        GameTime.restart()
        GameTime.on_carla_tick(world.get_snapshot().timestamp)
        criterion = OutsideRouteLanesTest(actors['expert'], route)
        class ProbeEvents(list):
            def append(self, event):
                super().append(event)
                event._checkpoint_probe_event = True
        criterion.events = ProbeEvents()
        adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
        adapter.reset({'scenario': 'controlled-real-criterion', 'manual_override': True})
        adapter.on_trigger = coordinator.trigger
        def criterion_set_dict(event, dictionary):
            original_set_dict(event, dictionary)
            if getattr(event, '_checkpoint_probe_event', False):
                snap = world.get_snapshot()
                adapter.benchmark_event(event, 'updated', GameTime.get_frame(), snap.timestamp.elapsed_seconds)
        TrafficEvent.set_dict = criterion_set_dict
        print('Running manual override until the real criterion triggers', flush=True)
        for index in range(1, 121):
            action = post_event if events else manual
            observed, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            coordinator.observe(action)
            CarlaDataProvider.on_carla_tick()
            snapshot = world.get_snapshot()
            GameTime.on_carla_tick(snapshot.timestamp)
            criterion.update()
            next_action = post_event if events else manual
            context = {'sampled_simulation': observed, 'applied_control': action, 'action_for_next_tick': next_action,
                'display_label': 'MANUAL OVERRIDE', 'source_mode': 'manual_override',
                'navigation': {name: {'frame': snapshot.frame, 'values': value} for name, value in values.items()}}
            enqueue_with_backpressure(recorder, CapturedFrame(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                observed['states']['expert'], [observed['states']['traffic']], [], context,
                {name: (snapshot.frame, pixels[name]) for name in NAMES}))
            if index % 10 == 0:
                print('Manual branch tick {}'.format(index), flush=True)
            if events and snapshot.frame >= events[0]['frame'] + 40:
                break
        if not events:
            raise RuntimeError('manual override did not generate a criterion event')
        if events[0].get('_checkpoint', {}).get('status') != 'captured':
            raise RuntimeError('criterion event did not select a checkpoint')
        coordinator.close(); coordinator = None
        recorder.close()
        dropped, peak, budget_dropped = recorder.dropped_frames, recorder.peak_raw_bytes, recorder.raw_budget_dropped_frames
        recorder = None
        with FeedbackStore(output / 'feedback_data') as store:
            triggers, anchors, windows = (store.list_ids(kind) for kind in ('trigger', 'anchor', 'event_window'))
            if len(triggers) != 1 or len(anchors) != 1 or len(windows) != 1:
                raise RuntimeError('expected one real criterion trigger, anchor, and window')
            trigger, anchor, window = store.get(triggers[0]), store.get(anchors[0]), store.get(windows[0])
            selection = trigger.metadata.get('simulator_checkpoint', {})
            if (dropped or window.status != 'complete' or anchor.status != 'pending' or
                    selection.get('status') != 'captured' or selection['frame'] != expected_anchor_frame or
                    trigger.evidence.get('source') != 'OUTSIDE_ROUTE_LANES_INFRACTION'):
                raise RuntimeError('criterion window or selected source anchor is incomplete')
            frame_ids = window.frame_ids
            anchor_index = frame_ids.index(anchor.frame_id)
            if anchor_index < 20 or len(frame_ids) - anchor_index - 1 < 60:
                raise RuntimeError('criterion window lacks required history or continuation')
            route_bytes = json.dumps(route_data, allow_nan=False).encode()
            saved_route = store.put_artifact(route_bytes, 'application/json')
            if saved_route.digest != route_artifact.digest:
                raise RuntimeError('source route changed')
            anchor.artifacts['dense_route'] = saved_route
            anchor.metadata['lookback_seconds'] = selection['actual_before_seconds']
            store.save(anchor)
            report.update(anchor_id=anchor.id, trigger_id=trigger.id, window_id=window.id,
                actual_criterion_events=len(criterion.events), accepted_triggers=len(events),
                selected_anchor_frame=selection['frame'], trigger_frame=store.get(trigger.frame_id).frame_number,
                actual_lookback_seconds=selection['actual_before_seconds'], history_frames=len(anchor.observation_history),
                window_frames=len(frame_ids), dropped_frames=dropped, raw_budget_dropped_frames=budget_dropped,
                max_raw_bytes=128 * 1024 * 1024, peak_raw_bytes=peak,
                checkpoint_sha256=anchor.artifacts['simulator_checkpoint'].digest,
                source_route_sha256=saved_route.digest, anchor_replay_verified=False)
            (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
            print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        TrafficEvent.set_dict = original_set_dict
        if coordinator is not None:
            coordinator.close()
        if recorder is not None:
            recorder.close()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
