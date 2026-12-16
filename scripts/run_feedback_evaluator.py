"""Feedback closed-loop evaluator entry point."""
import os
import runpy
import subprocess
import sys
from pathlib import Path

debug = os.environ.get('FEEDBACK_DEBUG_VEHICLE_CHECKPOINT', '0')
if debug not in ('0', '1'):
    raise ValueError('FEEDBACK_DEBUG_VEHICLE_CHECKPOINT must be 0 or 1')
if debug == '1':
    original_popen = subprocess.Popen
    launcher = os.path.join(os.environ['CARLA_ROOT'], 'CarlaUE4.sh')
    def diagnostic_popen(args, *popen_args, **popen_kwargs):
        if (isinstance(args, str) and args.startswith(launcher + ' ') and
                ' -carla-rpc-port=' in args and popen_kwargs.get('shell') is True):
            args += ' -CheckpointDebugVehicleSave'
            print('[feedback] enabled opt-in CARLA vehicle checkpoint diagnostics', flush=True)
        return original_popen(args, *popen_args, **popen_kwargs)
    subprocess.Popen = diagnostic_popen

sys.argv.insert(1, "--feedback-pipeline")
runpy.run_path(str(Path(__file__).with_name("closed_loop_evaluator.py")), run_name="__main__")
