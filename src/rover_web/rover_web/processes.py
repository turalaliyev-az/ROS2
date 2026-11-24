"""Start/stop the ROS launch processes behind each operating mode."""
import glob
import os
import signal
import subprocess
import threading
import time
import uuid


def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def _signal_group(pgid, sig):
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass


def _stop_group(pgid, timeout, poll=None):
    """SIGINT, then SIGTERM, then SIGKILL a process group; True once it is gone."""
    for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        _signal_group(pgid, sig)
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            if poll is not None:
                poll()  # reap the launch process so a zombie doesn't look alive
            if not _group_alive(pgid):
                return True
            time.sleep(0.1)
    return False


def _tagged_groups(tag):
    """Get the process groups with a process carrying ROVER_MODE_TAG=`tag` in its environment."""
    marker = f'ROVER_MODE_TAG={tag}'.encode()
    groups = set()
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open(f'/proc/{entry}/environ', 'rb') as f:
                if marker not in f.read().split(b'\0'):
                    continue
            with open(f'/proc/{entry}/stat', 'rb') as f:
                stat = f.read()
            # after "pid (comm) ": state, ppid, pgrp, ...
            groups.add(int(stat[stat.rindex(b')') + 2:].split()[2]))
        except (OSError, ValueError, IndexError):
            continue  # gone meanwhile, or not ours to read
    return groups


class ProcessManager:

    # A mode's log is cut back to its last KEEP_LOG_BYTES once it passes
    # MAX_LOG_BYTES: a Nav2 stack left running for days with a sensor
    # unplugged wrote 37 MB in four hours.
    MAX_LOG_BYTES = 50_000_000
    KEEP_LOG_BYTES = 5_000_000

    def __init__(self, logs_dir, logger):
        self.logs_dir = logs_dir
        self.logger = logger
        self.procs = {}
        self._lock = threading.Lock()
        self._stop_leftovers()

    def _tag_file(self, name):
        """Path of the file holding a running mode's ROVER_MODE_TAG."""
        return os.path.join(self.logs_dir, f'{name}.tag')

    def _stop_leftovers(self):
        """
        Stop mode processes a previous web server left behind.

        Each mode runs in its own session, so when the web server dies
        without cleaning up (it is respawned), its Nav2 stack lives on; the
        new server would start a second one next to it, both driving the robot.
        """
        for path in glob.glob(os.path.join(self.logs_dir, '*.tag')):
            try:
                with open(path) as f:
                    tag = f.read().strip()
            except OSError:
                tag = ''
            # Found by a tag in the environment, which every process of the
            # tree inherits: not fooled by a reused pid, and still found when
            # the launch process itself has died and only its nodes are left.
            for pgid in (_tagged_groups(tag) if tag else ()):
                name = os.path.basename(path)[:-len('.tag')]
                self.logger.warning(f'stopping {name} left running by a previous web server')
                _stop_group(pgid, timeout=10.0)
            try:
                os.remove(path)
            except OSError:
                pass

    def start(self, name, cmd):
        with self._lock:
            self._stop_locked(name)
            path = os.path.join(self.logs_dir, f'{name}.log')
            open(path, 'w').close()
            # Append mode: when trim_logs() shortens the file, the process keeps
            # writing at its new end instead of leaving a hole of zeros.
            log = open(path, 'a')
            # Own session so a stop signal reaches the whole launch tree (launch
            # process, its nodes, the Nav2 container) and nothing else.
            tag = f'{name}-{uuid.uuid4().hex}'
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True,
                                    env=dict(os.environ, ROVER_MODE_TAG=tag))
            log.close()
            self.procs[name] = proc
            try:
                with open(self._tag_file(name), 'w') as f:
                    f.write(tag)
            except OSError:
                pass
        self.logger.info(f'started {name}: {" ".join(cmd)}')

    def trim_logs(self):
        """Cut overgrown mode logs back to their tail."""
        for path in glob.glob(os.path.join(self.logs_dir, '*.log')):
            try:
                size = os.path.getsize(path)
                if size <= self.MAX_LOG_BYTES:
                    continue
                with open(path, 'r+b') as f:
                    f.seek(size - self.KEEP_LOG_BYTES)
                    f.readline()  # start at a line boundary
                    tail = f.read()
                    f.seek(0)
                    f.truncate()
                    f.write(b'[... earlier output removed to save space ...]\n' + tail)
            except OSError:
                pass

    def running(self, name):
        proc = self.procs.get(name)
        return proc is not None and proc.poll() is None

    def stop(self, name, timeout=15.0):
        with self._lock:
            self._stop_locked(name, timeout)

    def stop_all(self, timeout=8.0):
        """Stop every mode process at once (shutdown must fit launch's kill timeout)."""
        with self._lock:
            groups = []
            procs = list(self.procs.values())
            for proc in procs:
                proc.poll()
                pgid = proc.pid  # start_new_session: pgid == pid
                if _group_alive(pgid):
                    _signal_group(pgid, signal.SIGINT)
                    groups.append(pgid)
            self.procs.clear()
            for path in glob.glob(os.path.join(self.logs_dir, '*.tag')):
                try:
                    os.remove(path)
                except OSError:
                    pass
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and any(_group_alive(g) for g in groups):
                for proc in procs:
                    proc.poll()  # reap exited launch processes so they don't count as alive
                time.sleep(0.1)
            for pgid in groups:
                _signal_group(pgid, signal.SIGKILL)

    def _stop_locked(self, name, timeout=15.0):
        proc = self.procs.pop(name, None)
        try:
            os.remove(self._tag_file(name))
        except OSError:
            pass
        if proc is None:
            return
        proc.poll()
        pgid = proc.pid  # start_new_session: pgid == pid
        if not _group_alive(pgid):  # the launch may be gone while its nodes live on
            return
        # SIGINT first so nodes shut down cleanly; escalate only for a process
        # tree that hangs (the Nav2 container has been seen to).
        if not _stop_group(pgid, timeout, proc.poll):
            self.logger.warning(f'{name} did not exit cleanly')
