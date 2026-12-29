"""Persistent robot data under ~/.rover: maps, tables and home per map, settings, last pose."""
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import time

from rover_bringup.profile import load_yaml, TABLE_GAP_MIN, write_yaml

# ROVER_HOME lets a test instance run without touching the robot's real data.
ROOT = Path(os.environ.get('ROVER_HOME', Path.home() / '.rover'))
# A file found damaged this long ago or less is news from this start.
DAMAGE_NEWS_S = 900.0
NAME_RE = re.compile(r'^[A-Za-z0-9_\-]{1,40}$')

DEFAULT_SETTINGS = {
    'active_map': None,
    'nav_speed': 0.2,
    'manual_speed': 0.15,
    'access_key': None,
    'auto_home': True,          # drive home when the PC battery runs low
    'auto_home_level': 20,      # percent
    'people_guard': True,       # slow down near people, wait for them to pass
    'table_approach': True,     # camera-guided final approach at a table
    'table_gap': 0.40,          # m between robot front and table after it (>= TABLE_GAP_MIN)
}
# Settings no longer used, dropped from settings.yaml. manual_reversed (a
# panel switch turning the joystick's forward round, 2026-12-18): "forward"
# is now always the camera's side, set by the robot profile.
RETIRED_SETTINGS = ('manual_reversed',)


def _save(path, data, sync=True):
    write_yaml(path, data, sync=sync, allow_unicode=True, sort_keys=True)


def valid_name(name):
    return bool(NAME_RE.match(name or ''))


class Store:

    def __init__(self, seed_map_yaml=None):
        self.maps_dir = ROOT / 'maps'
        self.tables_dir = ROOT / 'tables'
        self.logs_dir = ROOT / 'logs'
        self.candidates_dir = ROOT / 'table_candidates'
        for d in (self.maps_dir, self.tables_dir, self.logs_dir, self.candidates_dir):
            d.mkdir(parents=True, exist_ok=True)

        self.damaged = []   # (file name, 'restored' | 'lost'): what a power cut broke
        self._tables = {}
        self._homes = self._load(ROOT / 'home.yaml', {})
        self.settings_path = ROOT / 'settings.yaml'
        self.settings = dict(DEFAULT_SETTINGS)
        self.settings.update(self._load(self.settings_path, {}))
        for key in RETIRED_SETTINGS:
            self.settings.pop(key, None)
        if not self.settings['access_key']:
            self.settings['access_key'] = secrets.token_urlsafe(9)
        # The collision monitor stops the robot 30 cm before anything ahead
        # (FrontStop): a table approach must end further off than that.
        self.settings['table_gap'] = max(self.settings['table_gap'], TABLE_GAP_MIN)

        if not self.list_maps() and seed_map_yaml and Path(seed_map_yaml).exists():
            self._import_map(Path(seed_map_yaml))
        if self.settings['active_map'] not in self.list_maps():
            maps = self.list_maps()
            self.settings['active_map'] = maps[0] if maps else None
        self.save_settings()

    def damaged_files(self):
        """
        Files a power cut damaged, as {name: 'restored' | 'lost'}, for the operator.

        Most are met here; the robot profile is read first by the launch
        files, which put its copy back: only <file>.damaged tells of it.
        """
        found = dict(self.damaged)
        for path in ROOT.glob('*.damaged'):
            name = path.name[:-len('.damaged')]
            if name not in found and time.time() - path.stat().st_mtime < DAMAGE_NEWS_S:
                found[name] = 'restored' if (ROOT / f'{name}.bak').exists() else 'lost'
        return found

    def _load(self, path, default, backup=True):
        data, problem = load_yaml(path, default, backup)
        if problem and backup:
            self.damaged.append((path.name, problem))
        return data

    # ---------------- settings ----------------

    def save_settings(self):
        _save(self.settings_path, self.settings)

    def set(self, key, value):  # noqa: A003 - store.set(key, value) reads well
        self.settings[key] = value
        self.save_settings()

    # ---------------- maps ----------------

    def _import_map(self, yaml_path):
        meta = self._load(yaml_path, {}, backup=False)
        image = yaml_path.parent / meta['image']
        name = yaml_path.stem
        shutil.copy(image, self.maps_dir / image.name)
        shutil.copy(yaml_path, self.maps_dir / yaml_path.name)
        self.settings['active_map'] = name

    def list_maps(self):
        return sorted(p.stem for p in self.maps_dir.glob('*.yaml'))

    def map_yaml(self, name):
        return str(self.maps_dir / f'{name}.yaml')

    def map_prefix(self, name):
        return str(self.maps_dir / name)

    # ---------------- tables ----------------

    def tables(self, map_name):
        # Read on every state broadcast (5 Hz), so keep a copy in memory.
        if not map_name:
            return {}
        if map_name not in self._tables:
            self._tables[map_name] = self._load(self.tables_dir / f'{map_name}.yaml', {})
        return dict(self._tables[map_name])

    def _write_tables(self, map_name, tables):
        _save(self.tables_dir / f'{map_name}.yaml', tables)
        self._tables[map_name] = tables

    def set_table(self, map_name, name, x, y, yaw, center=None):
        """(x, y, yaw): where the robot stops; center: the table itself, if known."""
        tables = self.tables(map_name)
        tables[name] = {'x': round(float(x), 3), 'y': round(float(y), 3),
                        'yaw': round(float(yaw), 3)}
        if center is not None:
            tables[name]['center'] = [round(float(center[0]), 3), round(float(center[1]), 3)]
        self._write_tables(map_name, tables)
        return tables

    def delete_table(self, map_name, name):
        tables = self.tables(map_name)
        tables.pop(name, None)
        self._write_tables(map_name, tables)
        return tables

    # ---------------- table candidates (found by the camera) ----------------

    def candidates(self, map_name):
        return (self._load(self.candidates_dir / f'{map_name}.yaml', [], backup=False)
                if map_name else [])

    def save_candidates(self, map_name, candidates):
        if map_name:
            _save(self.candidates_dir / f'{map_name}.yaml', candidates, sync=False)

    # ---------------- home (charging spot) ----------------

    def home(self, map_name):
        pose = self._homes.get(map_name)
        if pose and all(k in pose for k in ('x', 'y', 'yaw')):
            return dict(pose)
        return None

    def set_home(self, map_name, x, y, yaw):
        self._homes[map_name] = {'x': round(float(x), 3), 'y': round(float(y), 3),
                                 'yaw': round(float(yaw), 4)}
        _save(ROOT / 'home.yaml', self._homes)

    # ---------------- last pose ----------------

    def last_pose(self, map_name):
        # No copy kept of it: written every few seconds, and only a hint to
        # where the scan is matched first.
        data = self._load(ROOT / 'last_pose.yaml', {}, backup=False)
        pose = data.get(map_name)
        if pose and all(k in pose for k in ('x', 'y', 'yaw')):
            return pose
        return None

    def save_last_pose(self, map_name, x, y, yaw):
        if not map_name or not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        data = self._load(ROOT / 'last_pose.yaml', {}, backup=False)
        data[map_name] = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4)}
        _save(ROOT / 'last_pose.yaml', data, sync=False)
