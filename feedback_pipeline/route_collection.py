"""Work through benchmark routes unattended: record, replay, check, export.

Every route has its own directory with a status file, so an interrupted
collection continues where it stopped. Nothing outside that directory is
changed or removed.
"""
from collections import Counter
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import pickle
import shutil
import socket
import sqlite3
import subprocess
import time
import xml.etree.ElementTree as ET

from .correction_label import describe
from .pdm_resolution import DEFAULT_LIMIT_SECONDS
from .stall_guard import STALLED, TIMED_OUT, run_guarded, stop_tree

PATH_SETTINGS = ('carla_root', 'carla_python_egg', 'unreal_root', 'bench2drive_root', 'vad_venv', 'pdm_python',
                 'garage_root')
# A failed route is tried again by the next run; the others are finished.
FINISHED = ('accepted', 'needs_correction', 'rejected', 'no_event', 'unusable_event')
CAMERAS = 6


def load_settings(path):
    settings = json.loads(Path(path).read_text())
    if set(settings) != set(PATH_SETTINGS):
        raise ValueError('settings must contain exactly: {}'.format(', '.join(PATH_SETTINGS)))
    settings = {k: os.path.expandvars(os.path.expanduser(v)) for k, v in settings.items()}
    missing = ['{}: {}'.format(k, v) for k, v in settings.items() if not os.path.exists(v)]
    if missing:
        raise ValueError('missing on this machine: {}'.format('; '.join(missing)))
    return settings


def read_routes(path):
    return [{'id': r.get('id'), 'town': r.get('town'), 'scenarios': [s.get('type') for s in r.iter('scenario')]}
            for r in ET.parse(str(path)).getroot().findall('route')]


def plan_routes(routes, wanted=None, shard=(1, 1)):
    """Select routes and keep each town together, so its files stay cached.

    Shards are consecutive parts of that order, so towns are split as little
    as possible. The result depends only on the arguments.
    """
    known = {r['id'] for r in routes}
    if len(known) != len(routes):
        raise ValueError('duplicate route ids')
    if wanted is not None:
        unknown = sorted(set(wanted) - known)
        if unknown:
            raise ValueError('unknown routes: {}'.format(', '.join(unknown)))
        routes = [r for r in routes if r['id'] in set(wanted)]
    part, parts = shard
    if not 1 <= part <= parts:
        raise ValueError('shard must be I/N with 1 <= I <= N')
    ordered = sorted(routes, key=lambda r: (r['town'], int(r['id'])))
    return ordered[len(ordered) * (part - 1) // parts:len(ordered) * part // parts]


def run_command(command, log, env=None):
    """Run one step in its own log and never leave its processes behind."""
    with open(str(log), 'a') as stream:
        process = subprocess.Popen([str(c) for c in command], stdout=stream, stderr=subprocess.STDOUT, env=env)
        try:
            return process.wait()
        finally:
            if process.poll() is None:
                stop_tree(process)


def write_json(path, value):
    temporary = Path(str(path) + '.new')
    temporary.write_text(json.dumps(value, indent=1) + '\n')
    os.replace(str(temporary), str(path))


def unusable_reason(recording):
    """Why the saved event window cannot be used."""
    try:
        database = sqlite3.connect('file:{}?mode=ro'.format(recording / 'feedback_data/feedback.sqlite3'), uri=True)
        try:
            rows = [r[0] for r in database.execute("SELECT payload FROM records WHERE kind = 'event_window'")]
        finally:
            database.close()
        reasons = {json.loads(r).get('reason') for r in rows} - {None}
    except (sqlite3.Error, ValueError):
        reasons = set()
    return '; '.join(sorted(reasons)) or 'the event could not be exported; see recording.log'


class LowDiskSpace(Exception):
    pass


def lock(path, wait=True):
    """Return the open lock file, or None if another process holds it. Closing it ends the lock."""
    stream = open(str(path), 'w')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
    except BlockingIOError:
        stream.close()
        return None
    return stream


@contextmanager
def locked(path):
    with lock(path):
        yield


class Work:
    """One route in progress; it keeps the route locked until it is closed."""
    def __init__(self, folder, stream):
        self.folder, self.stream, self.status = folder, stream, {}


class RouteCollector:
    def __init__(self, root, output, routes_file, settings, port=45000, tm_port=46000, gpu=0, max_seconds=3600.,
                 keep_raw=False, min_free_gb=20., lossless=False, run=run_command, guarded=run_guarded,
                 pdm_max_seconds=DEFAULT_LIMIT_SECONDS):
        self.root, self.output, self.routes_file = Path(root), Path(output).resolve(), Path(routes_file).resolve()
        self.settings, self.port, self.tm_port, self.gpu = settings, port, tm_port, gpu
        self.max_seconds, self.keep_raw, self.min_free_gb = max_seconds, keep_raw, min_free_gb
        self.pdm_max_seconds = pdm_max_seconds
        self.lossless, self.run, self.guarded = lossless, run, guarded

    def environment(self):
        s = self.settings
        env = {k: v for k, v in os.environ.items()
               if not k.startswith(('FEEDBACK_', 'STANDIN_', 'TEAM_', 'SAVE_', 'B2D_', 'SUSTAINED_'))}
        env.update(CARLA_ROOT=s['carla_root'], CARLA_PYTHON_EGG=s['carla_python_egg'], UE4_ROOT=s['unreal_root'],
                   BENCH2DRIVE_ROOT=s['bench2drive_root'], B2D_ZOO_VENV=s['vad_venv'], CARLA_GARAGE_ROOT=s['garage_root'],
                   CARLA_CHECKPOINT_ROOT=s['carla_root'],
                   PYTHON_EGG_CACHE=str(self.output / 'egg_cache_{}'.format(self.port)), GPU_RANK=str(self.gpu),
                   PORT=str(self.port), TM_PORT=str(self.tm_port),
                   FEEDBACK_LOSSLESS_IMAGES=str(int(self.lossless)))
        return env

    def status(self, route):
        path = self.output / 'routes' / route['id'] / 'status.json'
        return json.loads(path.read_text()) if path.is_file() else {}

    def collect(self, route):
        """Process one route completely; return None if another process has or had it."""
        work = self.simulate(route)
        return None if work is None else self.finish(work)

    def simulate(self, route):
        """Do the part that needs CARLA. Pass the result to ``finish``, at most once and from any thread."""
        folder = self.output / 'routes' / route['id']
        folder.mkdir(parents=True, exist_ok=True)
        stream = lock(folder / 'lock', wait=False)
        if stream is None:
            return None
        try:
            if self.status(route).get('outcome') in FINISHED:
                stream.close()
                return None
            if shutil.disk_usage(str(folder)).free < self.min_free_gb * 1e9:
                raise LowDiskSpace('less than {} GB free'.format(self.min_free_gb))
            work = Work(folder, stream)
            # Stages finished by an interrupted run are kept, a half-done one is repeated.
            work.status = {k: v for k, v in self.status(route).items()
                           if k in ('recorded', 'simulated', 'replayed', 'seconds')}
            work.status.update(route=route, machine=socket.gethostname(), seconds=work.status.get('seconds', {}))
            self.run_stages(work, self.record, self.replay)
            return work
        except BaseException:
            stream.close()
            raise

    def finish(self, work):
        """Check and export. This needs no GPU, so the next route can already drive."""
        with work.stream:
            status = work.status
            if 'outcome' not in status:
                self.run_stages(work, self.check, self.export)
            if not self.keep_raw and status['outcome'] in FINISHED:
                self.trim(work.folder, status['outcome'])
            status['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
            write_json(work.folder / 'status.json', status)
            return status

    def run_stages(self, work, *stages):
        folder, status = work.folder, work.status
        for stage in stages:
            began = time.monotonic()
            name = stage.__name__
            try:
                outcome = stage(folder, status)
            except (OSError, ValueError, KeyError) as exc:  # One bad route must not end the collection.
                outcome = 'failed', '{}: {}: {}'.format(name, type(exc).__name__, exc)
            if time.monotonic() - began > 1 or name not in status['seconds']:
                status['seconds'][name] = round(time.monotonic() - began, 1)
            if outcome:
                status['outcome'], status['reason'] = outcome
                return
            write_json(folder / 'status.json', status)

    def record(self, folder, status):
        if status.get('recorded'):
            return None
        source, log = folder / 'recording', folder / 'recording.log'
        env = self.environment()
        env.update(SAVE_PATH=str(source), SAVE_VIEWS='', FEEDBACK_STOP_AFTER_COMPLETE_WINDOW='1',
                   FEEDBACK_TRIGGER_CONFIG=str(self.root / 'feedback_pipeline/trigger_config_event_once.json'))
        single = folder / 'route.xml'
        match = [r for r in ET.parse(str(self.routes_file)).getroot().findall('route')
                 if r.get('id') == status['route']['id']]
        tree = ET.Element('routes')
        tree.extend(match)
        ET.ElementTree(tree).write(str(single), encoding='utf-8', xml_declaration=True)
        for attempt in range(2):
            if source.exists():
                shutil.rmtree(str(source))  # An unfinished recording of this route.
            code = self.guarded(['bash', '-c', 'exec bash "$0" --routes "$1" >> "$2" 2>&1',
                                 str(self.root / 'scripts/run_feedback_event_collection.sh'), str(single), str(log)],
                                source / 'determinism_trace.jsonl', env=env, max_seconds=self.max_seconds)
            if code != STALLED:
                break
            status['recording_stalls'] = attempt + 1
        events = list((source / 'event_sources').glob('event_*.json'))
        triggers = source / 'feedback_triggers.jsonl'
        if code == 0 and len(events) == 1:
            status['recorded'] = True
            return None
        if triggers.is_file() and triggers.read_text().strip() and code not in (STALLED, TIMED_OUT):
            return 'unusable_event', unusable_reason(source)
        if code == 0 and not events:
            return 'no_event', 'VAD finished the route without a failure'
        return 'failed', {STALLED: 'CARLA stalled twice', TIMED_OUT: 'recording time limit'}.get(
            code, 'recording exited with status {}'.format(code))

    def pair(self, folder):
        # Also the name of the exported clips, so it must be unique.
        return folder / 'route_{}'.format(folder.name)

    def replay_command(self, folder, *options):
        command = [self.settings['vad_venv'] + '/bin/python', self.root / 'scripts/run_event_replay_pair.py',
                   '--source-run', folder / 'recording', '--routes', self.routes_file, '--output-dir', self.pair(folder),
                   '--pdm-python', self.settings['pdm_python'], '--port', self.port, '--tm-port', self.tm_port,
                   '--pdm-max-seconds', self.pdm_max_seconds]
        return command + ['--lossless'] * self.lossless + list(options)

    def background(self, command, log):
        """Run a step beside the simulator of the next route: no GPU, low priority."""
        return self.run(['nice', '-n', '10'] + command, log, env=dict(self.environment(), CUDA_VISIBLE_DEVICES=''))

    def replay(self, folder, status):
        if status.get('simulated') or status.get('replayed'):
            return None
        pair = self.pair(folder)
        for old in [pair, *folder.glob(pair.name + '_attempt*')]:
            if old.exists():
                shutil.rmtree(str(old))
        code = self.run(self.replay_command(folder, '--simulate-only'), folder / 'replay.log', env=self.environment())
        if code:
            return 'failed', 'replay exited with status {}; see replay.log'.format(code)
        status['simulated'] = True
        return None

    def check(self, folder, status):
        if not status.get('replayed'):
            checks = self.pair(folder) / 'pair'
            if checks.exists():
                shutil.rmtree(str(checks))  # An interrupted or failed check; the simulation is kept.
            code = self.background(self.replay_command(folder, '--reuse-run'), folder / 'check.log')
            result = checks / 'result.json'
            if code == 2:
                status.pop('simulated', None)  # The simulation itself was not usable, so repeat it.
            if code not in (0, 1, 3) or not result.is_file():
                return 'failed', 'check exited with status {}; see check.log and pair/result.json'.format(code)
            result = json.loads(result.read_text())
            status['replayed'] = {k: result.get(k) for k in ('status', 'reasons', 'correction', 'trigger_type', 'earlier_attempts')}
        if status['replayed']['status'] == 'rejected':
            return 'rejected', '; '.join(status['replayed']['reasons'])
        return None

    def export(self, folder, status):
        clips = folder / 'clips'
        if clips.exists():
            shutil.rmtree(str(clips))
        code = self.background([self.settings['vad_venv'] + '/bin/python', self.root / 'scripts/export_openloop_pair.py',
                                self.pair(folder), '--output', clips, '--allow-needs-correction'], folder / 'export.log')
        if code:
            return 'failed', 'export exited with status {}; see export.log'.format(code)
        report = verify_clips(clips)
        status['pdm_samples'] = sum(s.get('training', s['driver'] == 'pdm' and s['planning_target']) for c in report.values()
                                    if c['branch'] == 'pdm' for s in c['samples'])
        if status['replayed']['status'] == 'needs_correction':
            return 'needs_correction', describe(status['replayed']['correction'])
        return 'accepted', ''

    def trim(self, folder, outcome):
        """Remove the large raw images. Traces, results and videos stay.

        An event that needs a better correction keeps its whole recording, so
        that another takeover can be tried and checked. A rejected route keeps
        everything, so that the rejection itself can be checked.
        """
        if outcome == 'rejected':
            return
        source = [] if outcome == 'needs_correction' else [folder / 'recording']
        for run in [*source, self.pair(folder), *folder.glob(self.pair(folder).name + '_attempt*')]:
            for name in ('feedback_data/blobs', 'diagnostic_multicamera', 'pdm_extension', 'replay_candidate_images',
                         'pair/merged_lidar'):
                if (run / name).is_dir():
                    shutil.rmtree(str(run / name))


def verify_clips(clips):
    """Check that every listed frame has its record and all images."""
    report = json.loads((clips / 'clips.json').read_text())
    for name, clip in report.items():
        infos = pickle.loads((clips / 'infos' / (name + '.pkl')).read_bytes())
        images = [clips / s['data_path'] for i in infos for k, s in i['sensors'].items() if k.startswith('CAM')]
        if len(infos) != len(clip['samples']) or len(images) != CAMERAS * len(infos) or any(
                not p.is_file() or not p.stat().st_size for p in images):
            raise ValueError('incomplete clip {}'.format(name))
    return report


def combine(output, outcome='accepted', name='dataset'):
    """Present all routes with this outcome as one dataset, using links instead of copies."""
    output = Path(output).resolve()
    target, names, lengths, report = output / name, [], [], {}
    (target / 'infos').mkdir(parents=True, exist_ok=True)
    # Processes that share the output take turns.
    with locked(output / (name + '.lock')):
        return _combine(output, outcome, target, names, lengths, report)


def _combine(output, outcome, target, names, lengths, report):
    import numpy as np
    for path in sorted((output / 'routes').glob('*/status.json')):
        if json.loads(path.read_text()).get('outcome') != outcome:
            continue
        clips = path.parent / 'clips'
        for name, clip in json.loads((clips / 'clips.json').read_text()).items():
            for link, source in ((target / name, clips / name),
                                 (target / 'infos' / (name + '.pkl'), clips / 'infos' / (name + '.pkl'))):
                if link.is_symlink():
                    link.unlink()
                link.symlink_to(os.path.relpath(str(source), str(link.parent)))
            names.append(name)
            lengths.append(len(clip['samples']))
            report[name] = clip
    # The loader wants an absolute path, so run this again after moving the folder.
    (target / 'infos_meta.pkl').write_bytes(pickle.dumps({
        'infos_dir_name': str(target / 'infos'), 'routes_names': names, 'divide_nums': np.cumsum(lengths).tolist()}))
    write_json(target / 'clips.json', report)
    return len(names)


def summarize(output):
    rows = [json.loads(p.read_text()) for p in sorted((Path(output) / 'routes').glob('*/status.json'))]
    rows = [r for r in rows if 'outcome' in r]
    total = Counter()
    for row in rows:
        total.update(row['seconds'])
    scenarios = {}
    for row in rows:
        scenarios.setdefault('+'.join(row['route']['scenarios']), Counter())[row['outcome']] += 1
    causes = Counter(c for r in rows if r['outcome'] == 'needs_correction'
                     for c in {x['code'] for x in r['replayed']['correction']['reasons']})
    return {'routes': len(rows), 'needs_correction_because': dict(causes), 'outcomes': dict(Counter(r['outcome'] for r in rows)),
            'pdm_samples': sum(r.get('pdm_samples', 0) for r in rows),
            'hours': {k: round(v / 3600., 2) for k, v in total.items()},
            'by_scenario': {k: dict(v) for k, v in sorted(scenarios.items())},
            'not_accepted': {r['route']['id']: '{}: {}'.format(r['outcome'], r['reason']) for r in rows
                             if r['outcome'] != 'accepted'}}
