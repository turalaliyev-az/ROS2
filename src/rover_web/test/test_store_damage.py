"""The robot's data files after a power cut: the panel starts, and says what was damaged."""
import time

import pytest
from rover_web import server, store

GOOD = {
    'settings.yaml': 'access_key: KEY\nactive_map: hall\nnav_speed: 0.3\n',
    'home.yaml': 'hall: {x: 1.0, y: 2.0, yaw: 0.0}\n',
    'last_pose.yaml': 'hall: {x: 1.0, y: 2.0, yaw: 0.0}\n',
    'tables/hall.yaml': 'Masa 1: {x: 1.0, y: 1.0, yaw: 0.0}\n',
    'table_candidates/hall.yaml': '[]\n',
}


@pytest.fixture
def home(tmp_path, monkeypatch):
    monkeypatch.setattr(store, 'ROOT', tmp_path)
    for folder in ('maps', 'tables', 'table_candidates'):
        (tmp_path / folder).mkdir()
    (tmp_path / 'maps/hall.yaml').write_text('image: hall.pgm\n')
    for name, text in GOOD.items():
        (tmp_path / name).write_text(text)
    return tmp_path


def use(s):
    """Read all the panel reads."""
    s.save_last_pose('other', 1.0, 1.0, 1.0)
    return s.home('hall'), s.last_pose('hall'), s.tables('hall'), s.candidates('hall')


@pytest.mark.parametrize('name', GOOD)
@pytest.mark.parametrize('content', [b'', b'\0' * 120, b'hall: {x: 1'],
                         ids=['empty', 'zeros', 'cut'])
def test_the_panel_starts_whatever_file_is_damaged(home, name, content):
    (home / name).write_bytes(content)
    s = store.Store()
    use(s)
    if name != 'settings.yaml':
        assert s.settings['access_key'] == 'KEY' and s.settings['active_map'] == 'hall'


@pytest.mark.parametrize('content', [b'', b'\0' * 120], ids=['empty', 'zeros'])
def test_what_matters_comes_back_and_is_told(home, content):
    before = use(store.Store())
    for name in ('settings.yaml', 'home.yaml', 'tables/hall.yaml'):
        (home / name).write_bytes(content)
    s = store.Store()
    assert s.settings['access_key'] == 'KEY' and s.settings['nav_speed'] == 0.3
    assert use(s) == before
    told = {'settings.yaml': 'restored', 'home.yaml': 'restored', 'hall.yaml': 'restored'}
    assert s.damaged_files() == told
    texts = [server.damaged_text(name, how) for name, how in told.items()]
    assert 'Ayarlar' in texts[0] and 'Ev' in texts[1] and 'Masalar (hall)' in texts[2]
    assert use(store.Store()) == before   # and whole again for the next start


def test_without_a_copy_it_says_so(home):
    (home / 'settings.yaml').write_bytes(b'')
    s = store.Store()
    assert s.settings['access_key'] not in (None, '', 'KEY')
    assert s.damaged_files() == {'settings.yaml': 'lost'}
    assert 'QR' in server.damaged_text('settings.yaml', 'lost')   # the phones' key is gone


def test_a_profile_restored_by_the_launch_files_is_told_too(home, monkeypatch):
    (home / 'robot.yaml.damaged').write_bytes(b'')
    (home / 'robot.yaml.bak').write_text('platform: {}\n')
    s = store.Store()
    assert s.damaged_files() == {'robot.yaml': 'restored'}
    later = time.time() + store.DAMAGE_NEWS_S + 1
    monkeypatch.setattr(store.time, 'time', lambda: later)
    assert s.damaged_files() == {}   # old news
