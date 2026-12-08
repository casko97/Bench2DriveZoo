from types import SimpleNamespace

import pytest

from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance


def classes(monkeypatch):
    carla = pytest.importorskip('carla')
    module = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions')
    py_trees = pytest.importorskip('py_trees')
    monkeypatch.setattr(module.CarlaDataProvider, 'get_location', lambda actor: actor.location)
    return carla, module.DriveDistance, py_trees


def test_running_node_restores_distance_and_tick_lifecycle(monkeypatch):
    carla, DriveDistance, py_trees = classes(monkeypatch)
    actor = SimpleNamespace(location=carla.Location(x=0))
    source = DriveDistance(actor, 2.5)
    source.tick_once()
    actor.location = carla.Location(x=1)
    source.tick_once()
    snapshot = capture_drive_distance(source)
    assert snapshot['accumulated_distance'] == 1.0
    target_actor = SimpleNamespace(location=carla.Location(x=1))
    restored = DriveDistance(target_actor, 2.5)
    naive = DriveDistance(target_actor, 2.5)
    restore_drive_distance(restored, snapshot, carla.Location)
    assert restored.status == py_trees.common.Status.RUNNING
    actor.location = target_actor.location = carla.Location(x=2)
    source.tick_once()
    restored.tick_once()
    naive.tick_once()
    assert capture_drive_distance(source) == capture_drive_distance(restored)
    assert naive._distance == 0.0  # A fresh tick reinitialises the previous location.
    actor.location = target_actor.location = carla.Location(x=3)
    source.tick_once()
    restored.tick_once()
    assert source.status == restored.status == py_trees.common.Status.SUCCESS
    assert source._distance == restored._distance == 3.0


def test_rejects_incompatible_or_already_started_target(monkeypatch):
    carla, DriveDistance, _ = classes(monkeypatch)
    actor = SimpleNamespace(location=carla.Location(x=0))
    source = DriveDistance(actor, 2.5)
    with pytest.raises(ValueError, match='running'):
        capture_drive_distance(source)
    source.tick_once()
    snapshot = capture_drive_distance(source)
    target = DriveDistance(actor, 3.0)
    with pytest.raises(ValueError, match='incompatible'):
        restore_drive_distance(target, snapshot, carla.Location)
    assert target._distance == 0 and target._location is None
    target = DriveDistance(actor, 2.5)
    target.tick_once()
    with pytest.raises(ValueError, match='fresh'):
        restore_drive_distance(target, snapshot, carla.Location)


def test_rejects_corrupted_snapshot_without_mutating_target(monkeypatch):
    carla, DriveDistance, _ = classes(monkeypatch)
    actor = SimpleNamespace(location=carla.Location(x=0))
    source = DriveDistance(actor, 2.5)
    source.tick_once()
    snapshot = capture_drive_distance(source)
    target = DriveDistance(actor, 2.5)
    with pytest.raises(ValueError):
        restore_drive_distance(target, {**snapshot, 'previous_location': [0, float('nan'), 0]}, carla.Location)
    assert target._distance == 0 and target._location is None
