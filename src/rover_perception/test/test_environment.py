"""
The Python environment the detector runs in.

The detector reports a missing or broken YOLO only as a status ("error: ..."),
the robot keeps driving without people avoidance. In November 2026 a package
installed for other work (jax) pulled NumPy 2 into ~/.local, which broke the
system matplotlib that ultralytics imports: recognition was off for days and
every other test still passed. This catches that.
"""
import importlib.util
import os

import pytest

MODEL = os.path.expanduser('~/.rover/models/yolo11n.pt')


@pytest.mark.skipif(importlib.util.find_spec('ultralytics') is None,
                    reason='ultralytics not installed on this machine')
def test_yolo_imports():
    try:
        from ultralytics import YOLO  # noqa: F401
    except Exception as exc:  # noqa: B902 - any import failure is the finding
        pytest.fail(f'ultralytics installed but YOLO does not import: {exc!r}. '
                    'Look for packages in ~/.local built for another NumPy.')


@pytest.mark.skipif(importlib.util.find_spec('ultralytics') is None or not os.path.exists(MODEL),
                    reason='ultralytics or the model file not on this machine')
def test_model_runs_on_a_blank_image():
    import numpy as np
    from ultralytics import YOLO
    result = YOLO(MODEL).predict(np.zeros((480, 640, 3), dtype=np.uint8), device='cpu',
                                 verbose=False)[0]
    assert len(result.boxes) == 0
