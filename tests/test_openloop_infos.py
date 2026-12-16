import json
import math
from pathlib import Path
import pickle
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_infos import (CAMERA_FOLDERS, build_info, build_meta, command_index, downsample,
                                              has_target, near_commands, source_actor, trace_actor)

ROOT = Path(__file__).resolve().parents[1]
BOX = {'location': {'x': 0., 'y': 0., 'z': .7}, 'extent': {'x': 2., 'y': 1., 'z': .7}}


def specs():
    result = {name: {'id': name, 'type': 'sensor.camera.rgb', 'x': .8, 'y': 0., 'z': 1.6, 'roll': 0., 'pitch': 0.,
                     'yaw': 0., 'width': 1600, 'height': 900, 'fov': 70} for name in CAMERA_FOLDERS}
    result['LIDAR_TOP'] = {'id': 'LIDAR_TOP', 'type': 'sensor.lidar.ray_cast', 'x': -.39, 'y': 0., 'z': 1.84,
                           'roll': 0., 'pitch': 0., 'yaw': 0.}
    return result


def actor(number, kind, x, y, z=0., yaw=0., velocity=(0., 0., 0.)):
    return {'id': number, 'type': kind, 'location': {'x': x, 'y': y, 'z': z},
            'rotation': {'pitch': 0., 'yaw': yaw, 'roll': 0.}, 'velocity': list(velocity), 'box': BOX}


def info(others=(), ego=None, compass=math.pi / 2):
    ego = ego or actor(1, 'vehicle.lincoln.mkz_2020', 10., 5.)
    sensors = {'IMU': {'value': [0., 0., 9.8, 0., 0., .1, compass]}, 'SPEED': {'value': {'speed': 4.}}}
    return build_info(folder='clip', index=3, town='Town01', specs=specs(), ego=ego, actors=[ego, *others],
                      sensors=sensors, steer=.1, command=4)


def test_car_ahead_is_on_positive_y_with_its_own_speed():
    record = info([actor(2, 'vehicle.audi.tt', 30., 5., velocity=(3., 0., 0.))])
    assert record['gt_ids'].tolist() == [2] and record['num_points'].tolist() == [-1]
    x, y = record['gt_boxes'][0][:2]
    assert x == pytest.approx(0., abs=.01) and y == pytest.approx(20.39, abs=.01)
    assert np.linalg.norm(record['gt_boxes'][0][7:]) == pytest.approx(3.)


def test_only_vehicles_and_pedestrians_at_road_level_are_labelled():
    record = info([actor(2, 'walker.pedestrian.0001', 15., 8.), actor(3, 'traffic.stop', 15., 8.),
                   actor(4, 'vehicle.audi.tt', 15., 8., z=-500.)])
    assert record['gt_names'].tolist() == ['walker.pedestrian.0001']


def test_empty_scene_keeps_array_shapes():
    record = info()
    assert record['gt_boxes'].shape == (0, 9) and record['npc2world'].shape == (0, 4, 4)


def test_duplicate_actor_is_refused():
    with pytest.raises(ValueError, match='duplicate'):
        info([actor(2, 'vehicle.audi.tt', 15., 8.)] * 2)


def test_missing_compass_reading_does_not_break_the_record():
    assert math.isfinite(info(compass=float('nan'))['ego_yaw'])


def test_both_recording_formats_give_the_same_actor():
    place = {'x': 1., 'y': 2., 'z': 3.}
    turn = {'pitch': 0., 'yaw': 4., 'roll': 0.}
    recorded = source_actor({'id': 7, 'type': 'vehicle.audi.tt', 'location': [1., 2., 3.],
                             'rotation_degrees': [0., 4., 0.], 'velocity_mps': [5., 6., 7.], 'bounding_box': BOX})
    traced = trace_actor({'id': 7, 'type': 'vehicle.audi.tt', 'transform': {'location': place, 'rotation': turn},
                          'velocity': [5., 6., 7.]}, {7: BOX})
    a, b = [info([dict(x, id=7)])['gt_boxes'] for x in (recorded, traced)]
    assert np.allclose(a, b)


def test_planning_targets_need_history_and_future():
    assert [i for i in range(45) if has_target(i, 45)] == list(range(10, 15))


def test_meta_counts_are_cumulative():
    assert build_meta([('a', 5), ('b', 7)], 'infos') == {
        'infos_dir_name': 'infos', 'routes_names': ['a', 'b'], 'divide_nums': [5, 12]}


def test_command_follows_the_route():
    # Lane following, then a left turn (1) after 60 m.
    route = [{'location': {'x': float(x), 'y': 0., 'z': 0.}, 'road_option': 4 if x < 60 else 1} for x in range(0, 120)]
    commands = near_commands(route, [(float(x), 0.) for x in range(0, 100, 2)])
    assert commands[0] == 4 and commands[-1] == 1
    assert command_index(4) == 3 and command_index(-1) == 3
    points = [([r['location'][k] for k in 'xyz'], r['road_option']) for r in route]
    assert downsample(points)[0] == 0 and downsample(points)[-1] == len(route) - 1


def test_images_use_the_dataset_jpeg_quality_and_gaps_are_refused(tmp_path):
    cv2 = pytest.importorskip('cv2')
    from scripts.export_openloop_pair import save_image, write_clip
    picture = np.random.RandomState(0).randint(0, 255, (64, 64, 3), dtype=np.uint8)
    cv2.imwrite(str(tmp_path / 'a.png'), picture)
    save_image(tmp_path / 'a.png', tmp_path / 'x/a.jpg')
    assert (tmp_path / 'x/a.jpg').read_bytes() == cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 20])[1].tobytes()
    with pytest.raises(ValueError, match='continuous'):
        write_clip(tmp_path, 'clip', 'Town01', specs(), [{'relative_frames': 0}, {'relative_frames': 4}])


def test_replayed_actors_keep_their_recorded_ids():
    pytest.importorskip('cv2')
    from scripts.export_openloop_pair import recorded_ids
    actors = [{'id': n} for n in (1, 6, 5, 8)]
    assert [a['id'] for a in recorded_ids(actors, {'6': 5}, {5})] == [1, 5, 1000005, 8]
    assert recorded_ids(actors, {}, set()) == actors
