import json
from pathlib import Path
import pickle
import sys

import pytest

from feedback_pipeline.route_collection import (LowDiskSpace, RouteCollector, combine, load_settings, lock, locked, plan_routes,
                                                read_routes, run_command, summarize)
from feedback_pipeline.stall_guard import STALLED, TIMED_OUT

ROOT = Path(__file__).resolve().parents[1]
ROUTES = [('10', 'Town05'), ('9', 'Town05'), ('3', 'Town12'), ('7', 'Town01'), ('8', 'Town12')]


@pytest.fixture
def routes_file(tmp_path):
    path = tmp_path / 'routes.xml'
    path.write_text('<routes>{}</routes>'.format(''.join(
        '<route id="{}" town="{}"><scenarios><scenario type="Cut"/></scenarios></route>'.format(*r) for r in ROUTES)))
    return path


def ids(routes):
    return [r['id'] for r in routes]


def test_towns_stay_together_and_shards_cover_everything_once(routes_file):
    routes = read_routes(routes_file)
    assert ids(plan_routes(routes)) == ['7', '9', '10', '3', '8']
    parts = [ids(plan_routes(routes, shard=(i, 3))) for i in (1, 2, 3)]
    assert sum(parts, []) == ['7', '9', '10', '3', '8'] and all(parts)
    assert ids(plan_routes(routes, ['8', '7'])) == ['7', '8']
    for bad in ({'wanted': ['99']}, {'shard': (0, 2)}, {'shard': (3, 2)}):
        with pytest.raises(ValueError):
            plan_routes(routes, **bad)


class Fake:
    """Stands in for CARLA, the replay and the exporter."""
    def __init__(self, recordings=(0,), events=1, pair='accepted', export=0):
        self.recordings, self.events, self.pair, self.export = list(recordings), events, pair, export
        self.calls = []

    def guarded(self, command, watch, env, max_seconds):
        self.calls.append('record')
        run = Path(env['SAVE_PATH'])
        assert not run.exists() and env['SAVE_VIEWS'] == '' and 'TEAM_AGENT' not in env
        (run / 'feedback_data/blobs').mkdir(parents=True)
        code = self.recordings.pop(0)
        if code == 0:
            (run / 'event_sources').mkdir()
            for i in range(self.events):
                (run / 'event_sources/event_{}.json'.format(i)).write_text('{}')
                (run / 'feedback_triggers.jsonl').write_text('{}\n')
        return code

    def run(self, command, log, env=None):
        command = [str(c) for c in command]
        if any(c.endswith('run_event_replay_pair.py') for c in command):
            pair = Path(command[command.index('--output-dir') + 1])
            if '--simulate-only' in command:
                self.calls.append('replay')
                (pair / 'diagnostic_multicamera').mkdir(parents=True)
                return 0
            assert command[:3] == ['nice', '-n', '10'] and env['CUDA_VISIBLE_DEVICES'] == '' and '--reuse-run' in command
            self.calls.append('check')
            (pair / 'pair').mkdir()
            (pair / 'pair/result.json').write_text(json.dumps(
                {'status': self.pair, 'reasons': [] if self.pair == 'accepted' else ['PDM collided'], 'trigger_type': 'x',
                 'correction': {'label': 'unsafe', 'reasons': [
                     {'code': 'near_miss', 'detail': '0.03 m from car', 'seconds_after_takeover': 1.}]}}))
            return {'accepted': 0, 'rejected': 1, 'needs_correction': 3}.get(self.pair, 2)
        self.calls.append('export')
        clips, pair = Path(command[command.index('--output') + 1]), Path(command[command.index('--output') - 1])
        if self.export:
            return self.export
        report = {}
        for branch in ('vad', 'pdm'):
            name = '{}_{}'.format(pair.name, branch)
            (clips / name).mkdir(parents=True)
            (clips / 'infos').mkdir(exist_ok=True)
            sensors = {}
            for camera in range(6):
                (clips / name / '{}.jpg'.format(camera)).write_bytes(b'x')
                sensors['CAM_{}'.format(camera)] = {'data_path': '{}/{}.jpg'.format(name, camera)}
            (clips / 'infos' / (name + '.pkl')).write_bytes(pickle.dumps([{'sensors': sensors}]))
            report[name] = {'branch': branch, 'samples': [{'driver': branch, 'planning_target': True}]}
        (clips / 'clips.json').write_text(json.dumps(report))
        return 0


def collector(tmp_path, routes_file, fake, **options):
    settings = dict.fromkeys(('carla_root', 'carla_python_egg', 'unreal_root', 'bench2drive_root', 'vad_venv',
                              'pdm_python', 'garage_root'), '/x')
    options.setdefault('min_free_gb', 0)
    return RouteCollector(ROOT, tmp_path / 'out', routes_file, settings, run=fake.run, guarded=fake.guarded, **options)


def route(routes_file, wanted='7'):
    return next(r for r in read_routes(routes_file) if r['id'] == wanted)


def test_accepted_route_is_trimmed_combined_and_not_repeated(tmp_path, routes_file, monkeypatch):
    monkeypatch.setenv('TEAM_AGENT', 'other')
    fake = Fake()
    c, r = collector(tmp_path, routes_file, fake), route(routes_file)
    status = c.collect(r)
    folder = tmp_path / 'out/routes/7'
    assert status['outcome'] == 'accepted' and status['pdm_samples'] == 1
    assert fake.calls == ['record', 'replay', 'check', 'export']
    assert not (folder / 'recording/feedback_data/blobs').exists() and not (folder / 'route_7/diagnostic_multicamera').exists()
    assert (folder / 'route_7/pair/result.json').is_file()
    assert c.collect(r) is None
    for _ in range(2):  # Can be repeated.
        assert combine(tmp_path / 'out') == 2
    data = tmp_path / 'out/dataset'
    meta = pickle.loads((data / 'infos_meta.pkl').read_bytes())
    assert meta['routes_names'] == ['route_7_vad', 'route_7_pdm'] and meta['divide_nums'] == [1, 2]
    assert (data / 'route_7_pdm/0.jpg').is_file() and (data / 'infos/route_7_vad.pkl').is_file()
    assert summarize(tmp_path / 'out')['outcomes'] == {'accepted': 1}


@pytest.mark.parametrize('options,outcome,calls', [
    ({'events': 0}, 'no_event', 1), ({'pair': 'rejected'}, 'rejected', 3), ({'recordings': (2,)}, 'failed', 1),
    ({'recordings': (TIMED_OUT,)}, 'failed', 1), ({'recordings': (STALLED, STALLED)}, 'failed', 2),
    ({'recordings': (STALLED, 0)}, 'accepted', 5), ({'pair': 'failed'}, 'failed', 3)])
def test_outcomes(tmp_path, routes_file, options, outcome, calls):
    fake = Fake(**options)
    assert collector(tmp_path, routes_file, fake).collect(route(routes_file))['outcome'] == outcome
    assert len(fake.calls) == calls


def test_failed_export_keeps_data_and_continues_there(tmp_path, routes_file):
    fake = Fake(export=1)
    c, r = collector(tmp_path, routes_file, fake), route(routes_file)
    assert c.collect(r)['outcome'] == 'failed'
    assert (tmp_path / 'out/routes/7/recording/feedback_data/blobs').exists()
    fake.export = 0
    assert c.collect(r)['outcome'] == 'accepted'
    assert fake.calls == ['record', 'replay', 'check', 'export', 'export']


def test_interrupted_recording_is_repeated_and_an_error_only_fails_its_route(tmp_path, routes_file):
    fake = Fake()
    c, r = collector(tmp_path, routes_file, fake), route(routes_file)
    (tmp_path / 'out/routes/7/recording').mkdir(parents=True)  # Left by a killed run.
    normal, c.run = c.run, lambda *a, **k: (_ for _ in ()).throw(OSError('disk'))
    assert c.collect(r)['reason'] == 'replay: OSError: disk'
    c.run = normal
    assert c.collect(r)['outcome'] == 'accepted'


def test_busy_route_is_skipped_and_low_space_stops(tmp_path, routes_file):
    c, r = collector(tmp_path, routes_file, Fake()), route(routes_file)
    (tmp_path / 'out/routes/7').mkdir(parents=True)
    with locked(tmp_path / 'out/routes/7/lock'):
        assert c.collect(r) is None
    with pytest.raises(LowDiskSpace):
        collector(tmp_path, routes_file, Fake(), min_free_gb=1e9).collect(r)


def test_command_is_logged_and_settings_are_checked(tmp_path):
    assert run_command([sys.executable, '-c', 'print("hello"); raise SystemExit(3)'], tmp_path / 'log') == 3
    assert 'hello' in (tmp_path / 'log').read_text()
    example = json.loads((ROOT / 'scripts/collection_settings.example.json').read_text())
    for value in (dict.fromkeys(example, str(tmp_path / 'absent')), {}):
        (tmp_path / 's.json').write_text(json.dumps(value))
        with pytest.raises(ValueError):
            load_settings(tmp_path / 's.json')
    (tmp_path / 's.json').write_text(json.dumps(dict.fromkeys(example, str(tmp_path))))
    assert load_settings(tmp_path / 's.json')['carla_root'] == str(tmp_path)


def test_unusable_event_reports_the_stored_reason(tmp_path):
    from feedback_pipeline import FeedbackStore
    from feedback_pipeline.route_collection import unusable_reason
    assert 'recording.log' in unusable_reason(tmp_path)
    with FeedbackStore(tmp_path / 'feedback_data') as store:
        store.connection.execute("INSERT INTO records VALUES ('w', 'event_window', ?)",
                                 (json.dumps({'reason': 'route ended'}),))
        store.connection.commit()
    assert unusable_reason(tmp_path) == 'route ended'


def test_unsafe_correction_is_kept_with_its_reason_but_not_for_training(tmp_path, routes_file):
    c, r = collector(tmp_path, routes_file, Fake(pair='needs_correction')), route(routes_file)
    status = c.collect(r)
    assert status['outcome'] == 'needs_correction' and status['reason'] == 'near_miss after 1.0 s: 0.03 m from car'
    assert (tmp_path / 'out/routes/7/recording/feedback_data/blobs').is_dir()  # Needed for a better correction.
    assert combine(tmp_path / 'out') == 0 and combine(tmp_path / 'out', 'needs_correction', 'needs_correction') == 2
    assert summarize(tmp_path / 'out')['needs_correction_because'] == {'near_miss': 1}
    assert c.collect(r) is None


def test_interrupted_check_keeps_the_simulation_but_an_unusable_one_is_repeated(tmp_path, routes_file):
    fake = Fake()
    c, r = collector(tmp_path, routes_file, fake), route(routes_file)
    normal = c.run

    def interrupted(command, log, env=None):
        if '--reuse-run' not in command:
            return normal(command, log, env=env)
        (tmp_path / 'out/routes/7/route_7/pair').mkdir()
        return -15
    c.run = interrupted
    assert c.collect(r)['outcome'] == 'failed'
    c.run, fake.pair = normal, 'failed'
    assert c.collect(r)['outcome'] == 'failed'
    fake.pair = 'accepted'
    assert c.collect(r)['outcome'] == 'accepted'
    assert fake.calls == ['record', 'replay', 'check', 'replay', 'check', 'export']


def test_route_stays_locked_until_its_background_work_ends(tmp_path, routes_file):
    c, r = collector(tmp_path, routes_file, Fake()), route(routes_file)
    work = c.simulate(r)
    assert c.simulate(r) is None
    assert c.finish(work)['outcome'] == 'accepted'
    assert c.simulate(r) is None  # Finished.
    assert lock(tmp_path / 'out/routes/7/lock', wait=False) is not None


def test_next_route_drives_while_the_previous_one_is_checked(tmp_path, routes_file, monkeypatch, capsys):
    import threading
    from scripts import collect_route_pairs as script
    second_drives, events = threading.Event(), []

    class Collector:
        def __init__(self, *args, **options):
            pass

        def status(self, route):
            return {}

        def simulate(self, route):
            events.append(('drive', route['id']))
            if route['id'] == '9':
                second_drives.set()
            return route

        def finish(self, route):
            assert second_drives.wait(5)  # Would time out if the first route blocked the second.
            events.append(('finish', route['id']))
            return {'outcome': 'failed' if route['id'] == '9' else 'accepted', 'reason': '', 'seconds': {}}

    monkeypatch.setattr(script, 'RouteCollector', Collector)
    monkeypatch.setattr(script, 'load_settings', lambda path: {})
    monkeypatch.setattr(script.signal, 'signal', lambda *args: None)
    (tmp_path / 'out/routes').mkdir(parents=True)
    monkeypatch.setattr(sys, 'argv', ['x', '--settings', 'x', '--routes', str(routes_file), '--output', str(tmp_path / 'out'),
                                      '--route-ids', '7', '9'])
    assert script.main() == 1
    assert sorted(events) == [('drive', '7'), ('drive', '9'), ('finish', '7'), ('finish', '9')]
    assert '[1/2] 7' in capsys.readouterr().out
