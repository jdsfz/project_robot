"""
한 프레임의 사람별 안전모 판정 (검출 → 연결 → 판정).

설정은 perception.yaml의 perception_node.ros__parameters.recognition에서
읽는다. ROS 노드 연결(추적 ID·메시지 발행)은 12-15 tracker와 함께 한다.
"""

from dataclasses import dataclass, fields
import time

from robot_perception.association import associate, AssociationConfig
from robot_perception.detectors import (
    DetectorConfig, PersonDetector, PpeDetector)


def _pick(cls, d):
    names = {f.name for f in fields(cls)}
    return cls(**{k: v for k, v in (d or {}).items() if k in names})


@dataclass
class PipelineConfig:
    """person_detector·ppe_detector·association 설정 묶음."""

    person: DetectorConfig
    ppe: DetectorConfig
    association: AssociationConfig

    @classmethod
    def from_dict(cls, d):
        return cls(_pick(DetectorConfig, d.get('person_detector')),
                   _pick(DetectorConfig, d.get('ppe_detector')),
                   _pick(AssociationConfig, d.get('association')))

    @classmethod
    def from_yaml(cls, path):
        import yaml
        with open(path, encoding='utf-8') as f:
            root = yaml.safe_load(f)
        return cls.from_dict(
            root['perception_node']['ros__parameters']['recognition'])


class PpePipeline:
    """검출기 두 개와 연결 규칙을 묶은 처리기."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.person = PersonDetector(cfg.person)
        self.ppe = PpeDetector(cfg.ppe)

    def process(self, rgb):
        """RGB 영상 한 장 → (FrameResult, 처리 시간 초)."""
        t0 = time.perf_counter()
        persons = self.person.detect(rgb)
        heads = self.ppe.detect(rgb)
        result = associate(persons, heads, self.cfg.association)
        return result, time.perf_counter() - t0
