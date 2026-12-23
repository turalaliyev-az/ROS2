"""
Which software is this robot running? No ROS here.

The workspace's git commit (and whether the build has changes not in a
commit), and whether the Python packages are the locked, tested ones.
"""
import os
import subprocess

try:
    from importlib import metadata
except ImportError:  # pragma: no cover
    import importlib_metadata as metadata


def workspace_of(package_prefix):
    """/ws/install/<pkg> (or /ws/install with a merged install) -> /ws."""
    path = os.path.abspath(package_prefix)
    while path != os.path.dirname(path):
        if os.path.basename(path) == 'install':
            return os.path.dirname(path)
        path = os.path.dirname(path)
    return None


def software_version(workspace):
    """'b8e5760' or 'b8e5760-dirty' (uncommitted changes), 'unknown' without git."""
    if not workspace:
        return 'unknown'
    try:
        out = subprocess.run(['git', '-C', workspace, 'describe', '--always', '--dirty', '--tags'],
                             capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return 'unknown'
    return out.stdout.strip() if out.returncode == 0 and out.stdout.strip() else 'unknown'


def read_lock(path):
    """name==version lines of a pip freeze file -> {normalised name: version}."""
    locked = {}
    try:
        with open(path, encoding='utf-8') as f:
            for line in f:
                line = line.split('#', 1)[0].strip()
                if '==' in line:
                    name, version = line.split('==', 1)
                    locked[normalise(name)] = version.strip()
    except OSError:
        return None
    return locked


def normalise(name):
    return name.strip().lower().replace('_', '-').replace('.', '-')


def installed_versions(names):
    found = {}
    for name in names:
        try:
            found[name] = metadata.version(name)
        except metadata.PackageNotFoundError:
            found[name] = None
    return found


CRITICAL = ('numpy', 'scipy', 'torch', 'torchvision', 'ultralytics', 'opencv-python',
            'openvino', 'aiohttp', 'qrcode', 'matplotlib', 'transforms3d')


def python_env_problems(lock_path, critical=CRITICAL):
    """
    Compare the importable packages with the lock file.

    Only the packages the robot's software imports (critical) are checked: a
    stray extra package doesn't change the robot, a different numpy does.
    Returns a list of 'name: installed X, locked Y' strings ([] = all as locked).
    """
    locked = read_lock(lock_path)
    if locked is None:
        return [f'lock file missing: {lock_path}']
    problems = []
    for name, have in installed_versions(critical).items():
        want = locked.get(normalise(name))
        if want is None:
            problems.append(f'{name}: not in the lock file')
        elif have != want:
            problems.append(f'{name}: installed {have or "none"}, locked {want}')
    return problems
