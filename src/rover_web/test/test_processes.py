import logging
import os
import signal
import threading
import time

from rover_web.processes import _group_alive, ProcessManager

LOG = logging.getLogger('test_processes')


def wait_gone(pgid, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and _group_alive(pgid):
        time.sleep(0.05)
    return not _group_alive(pgid)


def reaped(proc):
    """Reap `proc` when it exits, as systemd does for the orphans of a dead web server."""
    threading.Thread(target=proc.wait, daemon=True).start()


def test_a_new_manager_stops_what_a_dead_one_left_running(tmp_path):
    old = ProcessManager(str(tmp_path), LOG)
    # A "launch" whose child lives on in the same group (like a Nav2 node).
    old.start('navigation', ['sh', '-c', 'sleep 60 & exec sleep 60'])
    pgid = old.procs['navigation'].pid
    reaped(old.procs['navigation'])
    assert (tmp_path / 'navigation.tag').exists()
    # The web server dies without stopping anything; its replacement starts.
    ProcessManager(str(tmp_path), LOG)
    assert wait_gone(pgid)
    assert not (tmp_path / 'navigation.tag').exists()


def test_leftover_found_after_the_launch_process_died(tmp_path):
    old = ProcessManager(str(tmp_path), LOG)
    old.start('mapping', ['sh', '-c', 'sleep 60 & sleep 60 & wait'])
    leader = old.procs['mapping']
    pgid = leader.pid
    time.sleep(0.3)
    os.kill(leader.pid, signal.SIGKILL)  # only the "launch" process dies
    leader.wait()
    assert _group_alive(pgid)            # its nodes are still running
    ProcessManager(str(tmp_path), LOG)
    assert wait_gone(pgid)


def test_unrelated_processes_are_left_alone(tmp_path):
    # A tag file whose processes are gone, and a process of someone else.
    (tmp_path / 'navigation.tag').write_text('navigation-0123456789abcdef')
    import subprocess
    other = subprocess.Popen(['sleep', '30'], start_new_session=True)
    try:
        ProcessManager(str(tmp_path), LOG)
        assert other.poll() is None
        assert not (tmp_path / 'navigation.tag').exists()
    finally:
        other.kill()
        other.wait()


def test_stop_removes_the_tag(tmp_path):
    pm = ProcessManager(str(tmp_path), LOG)
    pm.start('explorer', ['sleep', '60'])
    pm.stop('explorer', timeout=5.0)
    assert not (tmp_path / 'explorer.tag').exists()
    assert not pm.running('explorer')


def test_overgrown_log_is_cut_to_its_tail_while_still_written(tmp_path):
    pm = ProcessManager(str(tmp_path), LOG)
    pm.MAX_LOG_BYTES, pm.KEEP_LOG_BYTES = 20_000, 5_000
    pm.start('navigation', ['sh', '-c', 'i=0; while [ $i -lt 4000 ]; do echo "line $i"; '
                                        'i=$((i+1)); done; sleep 0.5; echo after-trim; sleep 60'])
    time.sleep(0.3)
    path = tmp_path / 'navigation.log'
    assert path.stat().st_size > pm.MAX_LOG_BYTES
    pm.trim_logs()
    time.sleep(0.6)  # the process keeps writing after the cut
    data = path.read_bytes()
    assert len(data) < pm.KEEP_LOG_BYTES + 200
    assert data.startswith(b'[... earlier output removed')
    assert b'line 3999\n' in data and b'line 10\n' not in data
    assert data.rstrip().endswith(b'after-trim')
    assert b'\0' not in data  # appended at the new end, no hole
    pm.stop_all(timeout=3.0)
