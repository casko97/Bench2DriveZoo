from pathlib import Path
import runpy
import subprocess
import sys


def test_vehicle_debug_flag_only_modifies_carla_launcher(monkeypatch):
    calls = []
    monkeypatch.setenv('FEEDBACK_DEBUG_VEHICLE_CHECKPOINT', '1')
    monkeypatch.setenv('CARLA_ROOT', '/carla')
    monkeypatch.setattr(subprocess, 'Popen', lambda args, *a, **k: calls.append(args))
    monkeypatch.setattr(runpy, 'run_path', lambda *a, **k: None)
    monkeypatch.setattr(sys, 'argv', ['wrapper'])
    path = Path(__file__).resolve().parents[1] / 'scripts/run_feedback_evaluator.py'
    exec(compile(path.read_text(), str(path), 'exec'), {'__file__': str(path), '__name__': '__main__'})
    subprocess.Popen('/carla/CarlaUE4.sh -carla-rpc-port=2000', shell=True)
    subprocess.Popen('other -carla-rpc-port=2000', shell=True)
    assert calls == ['/carla/CarlaUE4.sh -carla-rpc-port=2000 -CheckpointDebugVehicleSave',
                     'other -carla-rpc-port=2000']
