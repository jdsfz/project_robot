"""
사람·안전모 검출기 (RF-DETR).

person_detector  COCO 사전학습 RF-DETR의 person 클래스 (상세설계서 6.4절,
                 12-13 B 제안). rfdetr는 COCO 원래 번호를 내므로 person은 1.
ppe_detector     12-13 학습한 head·helmet 모델 (rfdetr_s_v1). 클래스 이름은
                 체크포인트의 class_names를 따른다.

rfdetr·torch는 학습용 가상환경(~/venvs/ppe-train)에만 있으므로 여기서만
늦게 불러온다. association 등 다른 모듈은 이 모듈 없이 시험할 수 있다.
입력 영상은 RGB numpy 배열 (H, W, 3) uint8.
"""

from dataclasses import dataclass
import os

from robot_perception.association import Detection


@dataclass
class DetectorConfig:
    """검출기 설정. 값은 YAML에서 받는다."""

    model: str = 'RFDETRSmall'
    weights: str = ''                 # 빈 문자열이면 COCO 사전학습 가중치
    threshold: float = 0.5
    person_class_id: int = 1          # COCO person


def _load(cfg):
    import rfdetr
    cls = getattr(rfdetr, cfg.model)
    if cfg.weights:
        return cls(pretrain_weights=os.path.expanduser(cfg.weights))
    return cls()


def _boxes(d):
    return zip(d.xyxy.tolist(), d.class_id.tolist(), d.confidence.tolist())


class PersonDetector:
    """사람 영역 검출."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.model = _load(cfg)

    def detect(self, rgb):
        d = self.model.predict(rgb, threshold=self.cfg.threshold)
        return [Detection('person', float(s), tuple(b))
                for b, c, s in _boxes(d) if int(c) == self.cfg.person_class_id]


class PpeDetector:
    """머리(head)·안전모 쓴 머리(helmet) 검출."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.model = _load(cfg)
        self.names = list(self.model.class_names)

    def detect(self, rgb):
        d = self.model.predict(rgb, threshold=self.cfg.threshold)
        out = []
        for b, c, s in _boxes(d):
            if 0 <= int(c) < len(self.names):
                out.append(Detection(self.names[int(c)], float(s), tuple(b)))
        return out
