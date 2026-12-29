"""검출기 backend 선택과 YOLO 출력 변환 (가짜 ultralytics, 12-28)."""
import sys
import types

import numpy as np
import pytest

from robot_perception.detectors import (
    DetectorConfig, PersonDetector, PpeDetector)


class _Boxes:

    def __init__(self, rows):
        a = np.array(rows, float).reshape(-1, 6)
        self.xyxy, self.conf, self.cls = a[:, :4], a[:, 4], a[:, 5]


def _fake_yolo(monkeypatch, names, rows):
    calls = []

    class YOLO:

        def __init__(self, weights, task):
            self.names = names

        def predict(self, image, **kwargs):
            calls.append((image, kwargs))
            return [types.SimpleNamespace(boxes=_Boxes(rows))]

    monkeypatch.setitem(
        sys.modules, 'ultralytics', types.SimpleNamespace(YOLO=YOLO))
    return calls


def test_yolo_person_keeps_only_person_and_sends_bgr(monkeypatch):
    calls = _fake_yolo(monkeypatch, {0: 'person', 1: 'bicycle'},
                       [[1, 2, 3, 4, 0.9, 0], [5, 6, 7, 8, 0.8, 1]])
    det = PersonDetector(DetectorConfig(
        backend='yolo', weights='x', person_class_id=0,
        input_width=416, input_height=320))
    rgb = np.zeros((480, 640, 3), np.uint8)
    rgb[..., 0] = 255
    out = det.detect(rgb)
    assert [(d.label, d.box) for d in out] == [('person', (1, 2, 3, 4))]
    image, kwargs = calls[0]
    assert image[0, 0].tolist() == [0, 0, 255]
    assert kwargs['imgsz'] == (320, 416)
    assert kwargs['conf'] == 0.5


def test_yolo_ppe_uses_model_class_names(monkeypatch):
    _fake_yolo(monkeypatch, {0: 'head', 1: 'helmet'},
               [[1, 2, 3, 4, 0.9, 1]])
    det = PpeDetector(DetectorConfig(backend='yolo', weights='x'))
    out = det.detect(np.zeros((4, 4, 3), np.uint8))
    assert [d.label for d in out] == ['helmet']


def test_ppe_rejects_weights_without_head_classes(monkeypatch):
    _fake_yolo(monkeypatch, {0: 'person'}, [])
    with pytest.raises(ValueError):
        PpeDetector(DetectorConfig(backend='yolo', weights='x'))


@pytest.mark.parametrize('cfg', [
    DetectorConfig(backend='yolo'),
    DetectorConfig(backend='other', weights='x'),
])
def test_bad_config_is_rejected(cfg):
    with pytest.raises(ValueError):
        PersonDetector(cfg)


@pytest.mark.parametrize('names, class_id', [
    ({0: 'head', 1: 'helmet'}, 0),     # 사람 자리에 안전모 모델
    ({0: 'person', 1: 'bicycle'}, 1),  # 번호가 틀림
    ({0: 'person'}, 5),
])
def test_person_rejects_wrong_classes(monkeypatch, names, class_id):
    _fake_yolo(monkeypatch, names, [])
    with pytest.raises(ValueError):
        PersonDetector(DetectorConfig(
            backend='yolo', weights='x', person_class_id=class_id))


def test_ppe_needs_both_head_and_helmet(monkeypatch):
    _fake_yolo(monkeypatch, {0: 'helmet'}, [])
    with pytest.raises(ValueError):
        PpeDetector(DetectorConfig(backend='yolo', weights='x'))
