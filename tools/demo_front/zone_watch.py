#!/usr/bin/env python3
"""
시연 진단: B 관측의 위험구역 이벤트(zone_event·zone_id)를 듣고 기록만 한다 (B 협업요청 C-7 #4).

  python3 zone_watch.py <events.jsonl> <summary.json>      (run.sh가 ZONES_FILE을 줬을 때만 띄움)

C 임무 노드와 떨어진 별도 프로세스다. 출동·취소·안전 판단에 쓰이지 않고, 아무 토픽도 내지 않는다.
ENTERED·EXITED는 한 줄씩 바로 적고, INSIDE는 개수만 센다. 끝날 때(Ctrl+C) 요약을 쓴다.
구역 좌표와 파일 모양은 B 임시 값이다 (A 확인 전).
"""
from collections import Counter
import json
import signal
import sys
import time

NAMES = {0: 'NONE', 1: 'ENTERED', 2: 'INSIDE', 3: 'EXITED'}


class ZoneLog:
    """관측 배열 → 기록할 줄. ROS 타입은 속성 이름으로만 읽는다."""

    def __init__(self):
        self.frames = 0
        self.counts = Counter()
        self.odd = 0                      # 이름과 구역이 맞지 않는 값

    def feed(self, msg):
        self.frames += 1
        rows = []
        for o in msg.observations:
            name = NAMES.get(o.zone_event)
            if name is None or (name == 'NONE') != (o.zone_id == ''):
                self.odd += 1
                continue
            if name == 'NONE':
                continue
            self.counts[(o.zone_id, name)] += 1
            if name != 'INSIDE':
                rows.append({
                    'event': name, 'zone_id': o.zone_id, 'track_id': o.track_id,
                    'camera_id': msg.camera_id, 'session_id': msg.session_id,
                    'observation_id': o.observation_id,
                    'stamp': round(msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, 3),
                    'position': [round(o.position.x, 2), round(o.position.y, 2)],
                    'position_valid': bool(o.position_valid)})
        return rows

    def summary(self):
        zones = {}
        for (zone, name), n in sorted(self.counts.items()):
            zones.setdefault(zone, {})[name] = n
        return {'frames': self.frames, 'zones': zones, 'odd_values': self.odd,
                'note': '진단 전용. C 판단에 쓰이지 않음. 구역은 B 임시 값(A 확인 전)'}


def main(argv):
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy
    from rclpy.executors import ExternalShutdownException
    log = ZoneLog()
    with open(argv[1], 'x', encoding='utf-8') as out:
        rclpy.init()
        node = rclpy.create_node('demo_zone_watch')

        def on_frame(msg):
            for row in log.feed(msg):
                text = json.dumps({'wall': round(time.time(), 3)} | row, ensure_ascii=False)
                out.write(text + '\n')
                out.flush()
                print(f'ZONE {text}', flush=True)
        node.create_subscription(TargetObservationArray, '/perception/observations', on_frame, 10)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)     # 요약을 쓰는 중에 끊기지 않게
            with open(argv[2], 'w', encoding='utf-8') as f:
                json.dump(log.summary(), f, ensure_ascii=False, indent=1)
            print(f'ZONE 요약 {json.dumps(log.summary(), ensure_ascii=False)}', flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
