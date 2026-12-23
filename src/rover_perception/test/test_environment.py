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


# ---------------- where YOLO runs (OpenVINO, 2026-12-22) ----------------

@pytest.mark.parametrize('requested, cuda, devices, ov_device, expected', [
    # The NVIDIA card first: faster than anything else, and no CPU used.
    ('auto', True, ['CPU', 'GPU'], 'auto', ('torch', 0, 'ok')),
    # No card: OpenVINO, on the Intel graphics when its driver is there.
    ('auto', False, ['CPU', 'GPU'], 'auto', ('openvino', 'intel:gpu', 'ok (OpenVINO GPU)')),
    ('auto', False, ['CPU', 'GPU.0', 'GPU.1'], 'auto',
     ('openvino', 'intel:gpu', 'ok (OpenVINO GPU)')),
    ('auto', False, ['CPU'], 'auto', ('openvino', 'intel:cpu', 'ok (OpenVINO CPU)')),
    ('auto', False, ['CPU', 'GPU'], 'cpu', ('openvino', 'intel:cpu', 'ok (OpenVINO CPU)')),
    ('auto', False, ['CPU'], 'gpu', ('openvino', 'intel:cpu', 'ok (OpenVINO CPU)')),
    # No OpenVINO installed: PyTorch on the CPU, as before.
    ('auto', False, None, 'auto', ('torch', 'cpu', 'ok (CPU)')),
    # Asked for OpenVINO: even with a card; without OpenVINO, PyTorch.
    ('openvino', True, ['CPU'], 'auto', ('openvino', 'intel:cpu', 'ok (OpenVINO CPU)')),
    ('openvino', True, None, 'auto', ('torch', 0, 'ok')),
    ('openvino', False, None, 'auto', ('torch', 'cpu', 'ok (CPU)')),
    # Asked for PyTorch: never OpenVINO.
    ('torch', False, ['CPU', 'GPU'], 'auto', ('torch', 'cpu', 'ok (CPU)')),
    ('torch', True, ['CPU'], 'auto', ('torch', 0, 'ok')),
])
def test_where_yolo_runs(requested, cuda, devices, ov_device, expected):
    from rover_perception.detector import choose_backend
    assert choose_backend(requested, cuda, devices, ov_device) == expected


def test_the_openvino_copy_is_made_again_for_a_new_model_or_camera_size(tmp_path):
    from rover_perception.detector import openvino_model_stale
    pt = tmp_path / 'yolo11n.pt'
    pt.write_bytes(b'weights')
    model = tmp_path / 'yolo11n_openvino_model'
    assert openvino_model_stale(str(model), str(pt), [480, 640])        # none yet
    model.mkdir()
    (model / 'yolo11n.xml').write_text('<net/>')
    (model / 'metadata.yaml').write_text('imgsz:\n- 480\n- 640\n')
    old = pt.stat().st_mtime - 10
    os.utime(pt, (old, old))
    assert not openvino_model_stale(str(model), str(pt), [480, 640])
    assert openvino_model_stale(str(model), str(pt), [720, 1280])        # another camera
    os.utime(pt, None)
    os.utime(model / 'yolo11n.xml', (old, old))
    assert openvino_model_stale(str(model), str(pt), [480, 640])        # a newer .pt
    (model / 'metadata.yaml').write_text('imgsz: [480\n')                # broken file
    assert openvino_model_stale(str(model), str(pt), [480, 640])


def test_letterbox_keeps_the_shape_and_centres_it():
    import numpy as np
    from rover_perception.detector import letterbox
    img, gain, pad = letterbox(np.zeros((480, 640, 3), np.uint8), 480, 640)
    assert img.shape == (480, 640, 3) and gain == 1.0 and pad == (0, 0)
    img, gain, pad = letterbox(np.full((720, 1280, 3), 7, np.uint8), 480, 640)
    assert img.shape == (480, 640, 3) and gain == 0.5 and pad == (0, 60)
    assert img[59, 320, 0] == 114 and img[60, 320, 0] == 7 and img[420, 320, 0] == 114


@pytest.mark.skipif(importlib.util.find_spec('ultralytics') is None
                    or importlib.util.find_spec('openvino') is None or not os.path.exists(MODEL),
                    reason='ultralytics, openvino or the model file not on this machine')
@pytest.mark.parametrize('size', [(640, 480), (1280, 720)])
def test_openvino_without_torch_finds_the_same_people_as_pytorch(tmp_path, size):
    import cv2
    import ultralytics
    from rover_perception.detector import CLASSES, export_openvino_in_child, OpenVinoYolo
    from rover_perception.detector import TorchYolo
    img = cv2.resize(cv2.imread(os.path.join(os.path.dirname(ultralytics.__file__),
                                             'assets', 'bus.jpg')), size)
    out = str(tmp_path / 'yolo11n_openvino_model')
    export_openvino_in_child(MODEL, out, [480, 640])
    assert not [p for p in os.listdir(tmp_path) if p.startswith('.openvino-export-')]
    ref_boxes, ref_cls, _ = TorchYolo(MODEL, 'cpu').detect(img, 0.45, CLASSES)
    boxes, cls, scores = OpenVinoYolo(out, 'CPU', 2).detect(img, 0.45, CLASSES)
    assert len(boxes) == len(ref_boxes) >= 3     # the people on the bus picture
    assert sorted(cls.tolist()) == sorted(ref_cls.tolist())
    # 6 pixels of the model's image: for 1280x720 PyTorch pads to 384 x 640 rows,
    # the OpenVINO model to 480 x 640 (8.5 px of 1280 apart on 2026-12-22).
    tolerance = 6.0 * size[0] / 640
    for a, b in zip(sorted(ref_boxes.tolist()), sorted(boxes.tolist())):
        assert max(abs(x - y) for x, y in zip(a, b)) < tolerance
