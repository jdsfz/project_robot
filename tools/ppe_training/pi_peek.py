#!/usr/bin/env python3
"""
카메라 프레임 1장에서 검출기 원본 상자(사람에 붙이기 전)를 출력한다.

"머리를 못 찾음"과 "찾았는데 사람에 못 붙임"을 구분하는 진단용. 설정·디코딩·검출은
설치된 robot_perception 것을 그대로 쓴다. 프레임은 메모리에만 두고 저장하지 않는다.
사용법: README 12절.
"""

import argparse
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from robot_perception.detectors import PersonDetector, PpeDetector
from robot_perception.ppe_pipeline import PipelineConfig
from robot_perception.video_input import compressed_msg_to_array
from sensor_msgs.msg import CompressedImage
import yaml


def merge(a, b):
    """ROS가 --params-file을 겹치는 것처럼 b의 값만 a에 덮어쓴다."""
    for k, v in b.items():
        a[k] = merge(a.get(k, {}), v) if isinstance(v, dict) else v
    return a


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    ap.add_argument('--params-file', action='append', default=[],
                    help='perception_pi.yaml 뒤에 덮어쓸 설정 (예: helmet416.yaml)')
    ap.add_argument('--conf', type=float, default=0.1)
    ap.add_argument('--timeout', type=float, default=10.0, help='초')
    args = ap.parse_args()

    share = Path(get_package_share_directory('robot_perception')) / 'config'
    params = {}
    for f in [share / 'perception.yaml', share / 'perception_real.yaml',
              share / 'perception_pi.yaml', *args.params_file]:
        text = Path(f).expanduser().read_text(encoding='utf-8')
        merge(params, yaml.safe_load(text)['perception_node']['ros__parameters'])
    cfg, topic = PipelineConfig.from_dict(params['recognition']), params['image_topic']

    rclpy.init()
    node = rclpy.create_node('pi_peek')
    ok, msg = wait_for_message(CompressedImage, node, topic,
                               qos_profile=qos_profile_sensor_data,
                               time_to_wait=args.timeout)
    node.destroy_node()
    rclpy.try_shutdown()
    if not ok:
        sys.exit(f'실패: {args.timeout:g}초 동안 {topic} 프레임이 없음 '
                 '(카메라 실행, ROS_DOMAIN_ID 확인)')
    bgr = compressed_msg_to_array(msg)
    if bgr is None:
        sys.exit(f'실패: {topic} 프레임을 해석하지 못함')
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    print(f'{topic} {rgb.shape[1]}x{rgb.shape[0]}')

    for name, cls, c in (('person', PersonDetector, cfg.person),
                         ('ppe', PpeDetector, cfg.ppe)):
        threshold, c.threshold = c.threshold, args.conf
        found = cls(c).detect(rgb)
        print(f'[{name}] {c.weights} conf>{args.conf} '
              f'노드 threshold={threshold}: {len(found)}개')
        for d in sorted(found, key=lambda d: -d.score):
            print(f'  {d.label:6} {d.score:.3f} '
                  f'{"통과" if d.score > threshold else "미달"} '
                  f'xyxy=({", ".join(f"{v:.0f}" for v in d.box)}) '
                  f'짧은변={min(d.width, d.height):.0f}px')


if __name__ == '__main__':
    main()
