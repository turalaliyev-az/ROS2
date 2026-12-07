import datetime
import json
import os

from rover_web import versions
from rover_web.eventlog import EventLog


def test_journal_writes_one_json_line_per_entry(tmp_path):
    log = EventLog(str(tmp_path))
    log.write('event', level='error', text='Sol təkər hərəkət etmir')
    log.write('command', cmd='goto', x=1.5, y=2.0)
    log.close()
    day = datetime.date.today().isoformat()
    lines = open(log.path(day), encoding='utf-8').read().splitlines()
    entries = [json.loads(line) for line in lines]
    assert [e['kind'] for e in entries] == ['event', 'command']
    assert entries[0]['text'] == 'Sol təkər hərəkət etmir' and entries[1]['x'] == 1.5
    assert all('t' in e and 'time' in e for e in entries)
    assert log.days() == [day]


def test_journal_keeps_a_field_named_kind(tmp_path):
    # 2026-11-25: a drive fault {'kind': 'stall', ...} raised TypeError here and
    # the panel never showed the fault.
    log = EventLog(str(tmp_path))
    log.write('drive_fault', kind='stall', wheel='left', time=5.0)
    log.close()
    entry = json.loads(open(log.path(datetime.date.today().isoformat())).read())
    assert entry['kind'] == 'drive_fault' and entry['field_kind'] == 'stall'
    assert entry['field_time'] == 5.0 and entry['wheel'] == 'left'


def test_journal_prunes_old_days_and_rejects_odd_names(tmp_path):
    old = (datetime.date.today() - datetime.timedelta(days=100)).isoformat()
    recent = (datetime.date.today() - datetime.timedelta(days=10)).isoformat()
    for day in (old, recent):
        (tmp_path / f'{day}.jsonl').write_text('{}\n')
    (tmp_path / 'notes.txt').write_text('keep me')
    log = EventLog(str(tmp_path), keep_days=90)
    assert not (tmp_path / f'{old}.jsonl').exists()
    assert (tmp_path / f'{recent}.jsonl').exists() and (tmp_path / 'notes.txt').exists()
    assert log.path('../../etc/passwd') is None and log.path('2026-13-40') is None
    assert log.path(recent) is not None


def test_journal_day_is_capped(tmp_path):
    log = EventLog(str(tmp_path), max_day_bytes=2000)
    for i in range(200):
        log.write('event', level='error', text=f'repeating fault {i}')
    log.close()
    path = log.path(datetime.date.today().isoformat())
    assert os.path.getsize(path) < 2300
    last = json.loads(open(path, encoding='utf-8').read().splitlines()[-1])
    assert last['kind'] == 'journal' and 'limit' in last['text']


def test_workspace_of_an_install_prefix():
    assert versions.workspace_of('/home/x/ROS2/install/rover_web') == '/home/x/ROS2'
    assert versions.workspace_of('/opt/ros/jazzy') is None


def test_software_version_without_git_is_unknown(tmp_path):
    assert versions.software_version(str(tmp_path)) == 'unknown'
    assert versions.software_version(None) == 'unknown'


def test_python_env_check_against_a_lock(tmp_path):
    import aiohttp
    lock = tmp_path / 'python.lock'
    lock.write_text(f'# comment\naiohttp=={aiohttp.__version__}\nNumPy==0.0.1\n')
    problems = versions.python_env_problems(str(lock), critical=('aiohttp', 'numpy', 'qrcode'))
    assert not any(p.startswith('aiohttp') for p in problems)
    assert any(p.startswith('numpy: installed') and 'locked 0.0.1' in p for p in problems)
    assert 'qrcode: not in the lock file' in problems
    assert versions.python_env_problems(str(tmp_path / 'missing.lock'))[0].startswith('lock file')
