"""
사람·안전모 검출기 (RF-DETR 또는 YOLO).

person_detector  COCO 사전학습 RF-DETR의 person 클래스 (상세설계서 6.4절,
                 12-13 B 제안). rfdetr는 COCO 원래 번호를 내므로 person은 1.
ppe_detector     12-13 학습한 head·helmet 모델 (rfdetr_s_v1). 클래스 이름은
                 체크포인트의 class_names를 따른다.

backend가 yolo이면 Ultralytics YOLO를 쓴다 (Raspberry Pi 5용, NCNN 폴더 또는
.pt, 12-28). COCO 사람 번호는 0이므로 person_class_id를 0으로 준다.
Ultralytics는 AGPL-3.0이다.

rfdetr·ultralytics·torch는 별도 가상환경에만 있으므로 여기서만
늦게 불러온다. association 등 다른 모듈은 이 모듈 없이 시험할 수 있다.
입력 영상은 RGB numpy 배열 (H, W, 3) uint8.
"""

from dataclasses import dataclass
import os

from robot_perception.association import Detection


@dataclass
class DetectorConfig:
    """검출기 설정. 값은 YAML에서 받는다."""

    backend: str = 'rfdetr'           # rfdetr 또는 yolo
    model: str = 'RFDETRSmall'        # rfdetr 클래스 이름 (yolo는 안 씀)
    weights: str = ''                 # 빈 문자열이면 COCO 사전학습 가중치
    threshold: float = 0.5
    person_class_id: int = 1          # COCO person (rfdetr 1, yolo 0)
    input_width: int = 0              # yolo 입력 크기. 0이면 모델 기본값
    input_height: int = 0


class _RfdetrModel:
    """RF-DETR: RGB 영상 → (박스, 클래스 번호, 신뢰도)."""

    def __init__(self, cfg):
        import rfdetr
        cls = getattr(rfdetr, cfg.model)
        if cfg.weights:
            self.model = cls(
                pretrain_weights=os.path.expanduser(cfg.weights))
        else:
            self.model = cls()
        self.threshold = cfg.threshold

    @property
    def class_names(self):
        return list(self.model.class_names)

    def predict(self, rgb):
        d = self.model.predict(rgb, threshold=self.threshold)
        return zip(d.xyxy.tolist(), d.class_id.tolist(),
                   d.confidence.tolist())


class _YoloModel:
    """Ultralytics YOLO: RGB 영상 → (박스, 클래스 번호, 신뢰도)."""

    def __init__(self, cfg):
        if not cfg.weights:
            raise ValueError('yolo backend needs weights (NCNN dir or .pt)')
        from ultralytics import YOLO
        self.model = YOLO(os.path.expanduser(cfg.weights), task='detect')
        self.kwargs = {'conf': cfg.threshold, 'device': 'cpu',
                       'verbose': False}
        if cfg.input_width > 0 and cfg.input_height > 0:
            self.kwargs['imgsz'] = (cfg.input_height, cfg.input_width)

    @property
    def class_names(self):
        names = self.model.names
        return [names[i] for i in range(len(names))]

    def predict(self, rgb):
        # Ultralytics는 numpy 영상을 BGR로 읽는다
        boxes = self.model.predict(rgb[:, :, ::-1].copy(),
                                   **self.kwargs)[0].boxes
        return zip(boxes.xyxy.tolist(), boxes.cls.tolist(),
                   boxes.conf.tolist())


_BACKENDS = {'rfdetr': _RfdetrModel, 'yolo': _YoloModel}


def _load(cfg):
    if cfg.backend not in _BACKENDS:
        raise ValueError(f'unknown detector backend: {cfg.backend!r}')
    return _BACKENDS[cfg.backend](cfg)


class PersonDetector:
    """사람 영역 검출."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.model = _load(cfg)
        # 안전모 모델이 사람 자리에 들어가면 head를 사람으로 읽는다 (12-29 Pi)
        # yolo는 번호가 곧 이름 순서. rfdetr COCO는 번호(person 1)와 순서가 다르다
        names = self.model.class_names
        if cfg.backend == 'yolo':
            i = cfg.person_class_id
            found = 0 <= i < len(names) and names[i] == 'person'
        else:
            found = 'person' in names
        if not found:
            raise ValueError(
                f'person weights have no person class at id '
                f'{cfg.person_class_id}: {cfg.weights!r} {names[:5]}')

    def detect(self, rgb):
        return [Detection('person', float(s), tuple(b))
                for b, c, s in self.model.predict(rgb)
                if int(c) == self.cfg.person_class_id]


class PpeDetector:
    """머리(head)·안전모 쓴 머리(helmet) 검출."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.model = _load(cfg)
        self.names = self.model.class_names
        if not {'head', 'helmet'} <= set(self.names):
            raise ValueError(
                f'ppe weights need head and helmet classes: '
                f'{cfg.weights!r} {self.names[:5]}')

    def detect(self, rgb):
        out = []
        for b, c, s in self.model.predict(rgb):
            if 0 <= int(c) < len(self.names):
                out.append(Detection(self.names[int(c)], float(s), tuple(b)))
        return out
