"""Feed recorded submitted ego controls to a fresh benchmark repetition.

This reconstructs no hidden simulator, traffic or ScenarioRunner state. It is
an experimental way to locate divergence while the real benchmark runs.
"""
import hashlib

from .benchmark_trace_compare import read_trace
from .benchmark_submitted_control_audit import audit_submitted_controls, audit_submitted_control_prefix


class BenchmarkControlReplay:
    def __init__(self, path, *, until_frame=None):
        with open(path, 'rb') as stream:
            digest = hashlib.sha256(stream.read()).hexdigest()
        records, frames, settings = read_trace(path)
        with open(path, 'rb') as stream:
            if hashlib.sha256(stream.read()).hexdigest() != digest:
                raise ValueError('source trace changed while reading')
        controls = [row for row in records if row.get('kind') == 'submitted_control']
        if until_frame is not None:
            if type(until_frame) is not int or until_frame not in {row.get('frame') for row in controls}:
                raise ValueError('requested last source frame is absent')
            # A stopped run can end between a world observation and policy
            # return. Audit the entire requested prefix, while keeping any
            # unscoped malformed records so they cannot silently pass.
            audit = audit_submitted_control_prefix(records, frames, until_frame)
        else:
            audit = audit_submitted_controls(records, frames)
        if not audit['valid']:
            raise ValueError('source trace has incomplete submitted controls')
        if until_frame is not None:
            controls = [row for row in controls if row['frame'] <= until_frame]
        if not controls:
            raise ValueError('source control stream is empty')
        if any(row['submitted_command']['manual_gear_shift'] is not False for row in controls):
            raise ValueError('benchmark agent wrapper cannot replay manual gear shifting')
        self.sha256, self.settings, self.controls = digest, settings, controls
        self.index, self.target_first_frame = 0, None

    def validate_route(self, *, scenario, route_index, repetition, map_name, fixed_delta_seconds,
                       process_seed, python_hash_seed, traffic_manager_seed, sensor_noise_seed, scenario_seed,
                       synchronous_mode, substepping, max_substep_delta_time, max_substeps, deterministic_ragdolls):
        expected = {'scenario': scenario, 'route_index': route_index, 'repetition': repetition,
                    'map': map_name, 'fixed_delta_seconds': fixed_delta_seconds,
                    'process_seed': process_seed, 'python_hash_seed': python_hash_seed,
                    'traffic_manager_seed': traffic_manager_seed,
                    'sensor_noise_seed': sensor_noise_seed, 'scenario_seed': scenario_seed,
                    'synchronous_mode': synchronous_mode, 'substepping': substepping,
                    'max_substep_delta_time': max_substep_delta_time, 'max_substeps': max_substeps,
                    'deterministic_ragdolls': deterministic_ragdolls}
        mismatched = [key for key, value in expected.items() if value is None or self.settings.get(key) != value]
        if synchronous_mode is not True or not isinstance(fixed_delta_seconds, (int, float)) or fixed_delta_seconds <= 0:
            mismatched.append('synchronous fixed timestep')
        if mismatched:
            raise ValueError('source and target benchmark settings differ: {}'.format(', '.join(mismatched)))

    @property
    def done(self):
        return self.index == len(self.controls)

    def next(self, target_frame, control_factory):
        if self.done:
            raise RuntimeError('source control stream exhausted')
        if type(target_frame) is not int:
            raise ValueError('invalid target frame')
        if self.target_first_frame is None:
            self.target_first_frame = target_frame
        row = self.controls[self.index]
        source_first = self.controls[0]['frame']
        if target_frame - self.target_first_frame != row['frame'] - source_first:
            raise RuntimeError('target frame sequence differs from source control sequence')
        control = control_factory(**row['submitted_command'])
        self.index += 1
        return row['frame'], control
