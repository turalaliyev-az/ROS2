"""The panel's side of the robot's own Wi-Fi (the keeper itself is C++: rover_wifi)."""
import json
import os
import stat

import pytest

server = pytest.importorskip('rover_web.server')

STATE = {'updated': 1000.0, 'mode': 'auto', 'link': 'robot', 'ssid': 'Rover-E9B4',
         'password': 'abcdefghjkmn', 'address': '10.42.0.1', 'phones': 1}


def write_state(directory, state):
    with open(os.path.join(directory, 'state.json'), 'w') as f:
        json.dump(state, f)


def test_a_fresh_report_is_read(tmp_path):
    write_state(tmp_path, STATE)
    assert server.wifi_state(str(tmp_path), now=1010.0)['ssid'] == 'Rover-E9B4'


def test_a_keeper_that_stopped_reporting_counts_as_not_running(tmp_path):
    write_state(tmp_path, STATE)
    assert server.wifi_state(str(tmp_path), now=1000.0 + server.WIFI_STALE + 1) is None
    assert server.wifi_state(str(tmp_path / 'nowhere'), now=1000.0) is None
    (tmp_path / 'state.json').write_text('{"updated": ')   # torn: not possible, but harmless
    assert server.wifi_state(str(tmp_path), now=1000.0) is None


def test_requests_are_whole_private_and_only_the_known_ones(tmp_path):
    directory = str(tmp_path / 'wifi')
    server.wifi_request('mode robot', directory)
    path = os.path.join(directory, 'request')
    with open(path) as f:
        assert f.read() == 'mode robot\n'
    assert stat.S_IMODE(os.stat(path).st_mode) == 0o600
    server.wifi_request('probe', directory)   # a newer one replaces it
    with open(path) as f:
        assert f.read() == 'probe\n'
    assert os.listdir(directory) == ['request']
    with pytest.raises(ValueError):
        server.wifi_request('mode client', directory)


def test_the_join_code_escapes_what_the_format_reserves():
    assert server.wifi_qr_text('Rover-E9B4', 'abcdefghjkmn') == \
        'WIFI:T:WPA;S:Rover-E9B4;P:abcdefghjkmn;;'
    assert server.wifi_qr_text('a;b,c', 'p:q"r\\s') == \
        'WIFI:T:WPA;S:a\\;b\\,c;P:p\\:q\\"r\\\\s;;'
