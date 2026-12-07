"""
The robot's event journal ("black box"): every operator event and command, on disk.

One JSON line per entry in <dir>/YYYY-MM-DD.jsonl, so what happened before
an incident can be read afterwards, also after a restart. Days older than
keep_days are deleted; a day is cut off at max_day_bytes (a fault that
repeats in a loop must not fill the disk).
"""
import datetime
import json
import os
import threading
import time


class EventLog:

    def __init__(self, directory, keep_days=90, max_day_bytes=20_000_000):
        self.dir = directory
        self.keep_days = keep_days
        self.max_day_bytes = max_day_bytes
        self.lock = threading.Lock()
        self._day = None
        self._file = None
        self._full = False
        os.makedirs(self.dir, exist_ok=True)
        self.prune()

    def _open(self, day):
        if self._file is not None:
            self._file.close()
        path = os.path.join(self.dir, f'{day}.jsonl')
        self._file = open(path, 'a', encoding='utf-8')
        self._day = day
        self._full = self._file.tell() >= self.max_day_bytes

    def write(self, kind, /, **fields):
        """
        Append one entry: kind ('event', 'command', 'start', ...) plus its fields.

        A field named like an entry's own key ('t', 'time', 'kind': a drive
        fault has a 'kind') is kept as 'field_<name>', never replaces it.
        """
        now = time.time()
        day = datetime.date.fromtimestamp(now).isoformat()
        entry = {'t': round(now, 3),
                 'time': datetime.datetime.fromtimestamp(now).isoformat(timespec='milliseconds'),
                 'kind': kind}
        for key, value in fields.items():
            entry[f'field_{key}' if key in ('t', 'time', 'kind') else key] = value
        line = json.dumps(entry, ensure_ascii=False, default=str) + '\n'
        with self.lock:
            try:
                if day != self._day:
                    self._open(day)
                    self.prune()
                if self._full:
                    return
                if self._file.tell() + len(line) > self.max_day_bytes:
                    self._full = True
                    line = json.dumps({'t': entry['t'], 'time': entry['time'], 'kind': 'journal',
                                       'text': 'day limit reached, later entries dropped'}) + '\n'
                self._file.write(line)
                self._file.flush()
            except OSError:
                # A full or read-only disk must not take the web server down.
                pass

    def prune(self):
        cutoff = datetime.date.today() - datetime.timedelta(days=self.keep_days)
        try:
            names = os.listdir(self.dir)
        except OSError:
            return
        for name in names:
            if not name.endswith('.jsonl'):
                continue
            try:
                day = datetime.date.fromisoformat(name[:-6])
            except ValueError:
                continue
            if day < cutoff:
                try:
                    os.remove(os.path.join(self.dir, name))
                except OSError:
                    pass

    def days(self):
        """Journal days on disk, newest first."""
        try:
            return sorted((n[:-6] for n in os.listdir(self.dir) if n.endswith('.jsonl')),
                          reverse=True)
        except OSError:
            return []

    def path(self, day):
        """File of one day (YYYY-MM-DD), or None if there is none or the name is not a day."""
        try:
            datetime.date.fromisoformat(day)
        except (TypeError, ValueError):
            return None
        p = os.path.join(self.dir, f'{day}.jsonl')
        return p if os.path.isfile(p) else None

    def close(self):
        with self.lock:
            if self._file is not None:
                self._file.close()
                self._file = None
                self._day = None
