"""
비상 정지 키: 미리 띄워 둔 노드에서 키 한 번으로 /safety/estop 을 낸다.

`ros2 topic pub --once` 는 뜨는 데만 2.7~3.8 s 걸려(12-21 리허설) 비상 정지가 그만큼 늦음.

키  e 또는 스페이스 = 비상 정지 켬,  r = 해제 (y 로 한 번 더 확인),  q = 종료
출력  /safety/estop (std_msgs/Bool) — safety_monitor 구독과 같은 형식·QoS (safety_monitor.py:107)

- 켬 상태에서는 1 s마다 True 를 다시 냄: safety_monitor 는 받은 값을 기억만 하고(safety_monitor.py:125)
  다시 시작하면 False 로 돌아가며(:101) 기본 QoS 라 지난 메시지를 못 받음.
- 해제(False)는 키를 누를 때 한 번만 냄: 다른 곳(CLI·대시보드)에서 켠 비상 정지를 이 도구가 풀면 안 됨.
- 시작할 때와 끝날 때(q, Ctrl+C, 노드 종료)는 아무것도 내지 않음: 켜진 채 끝나면 켜진 상태 유지.
"""
import os
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

REPEAT_SEC = 1.0
CONFIRM = '정말 해제할까요? y = 해제, 다른 키 = 취소'


def on_key(state, confirming, key):
    """
    키 하나를 처리하는 순수 함수.

    state: True(켬) / False(해제) / None(이 도구가 아직 아무것도 안 냄)
    confirming: 해제 확인을 기다리는 중인지
    반환: (새 state, 새 confirming, 낼 값 True/False/None, 종료 여부, 안내 문구)
    """
    key = key.lower()
    if confirming:
        if key == 'y':
            return False, False, False, False, '해제했습니다'
        return state, False, None, False, '해제를 취소했습니다'
    if key in ('e', ' '):
        return True, False, True, False, '비상 정지를 켰습니다'
    if key == 'r':
        return state, True, None, False, CONFIRM
    if key == 'q':
        return state, False, None, True, '끝냅니다 (상태는 바꾸지 않음)'
    return state, False, None, False, 'e/스페이스 = 켬, r = 해제, q = 종료'


def banner(state):
    if state is True:
        return '\033[1;41;97m   ■■  비상 정지 켜짐 (ESTOP ON)  ■■   \033[0m'
    if state is False:
        return '\033[1;42;30m   비상 정지 해제됨 (ESTOP OFF)   \033[0m'
    return '\033[1;43;30m   아직 보낸 것 없음 (상태 모름)   \033[0m'


class EstopKey(Node):
    def __init__(self):
        super().__init__('estop_key')
        self.pub = self.create_publisher(Bool, 'safety/estop', 10)
        self.state = None
        self.confirming = False
        self.create_timer(REPEAT_SEC, self.repeat)

    def send(self, value):
        self.pub.publish(Bool(data=value))

    def repeat(self):
        if self.state is True:
            self.send(True)

    def on_input(self, key):
        self.state, self.confirming, out, quit_, text = on_key(self.state, self.confirming, key)
        if out is not None:
            self.send(out)
            self.get_logger().warn(f'/safety/estop {out} 보냄')
        show(self.state, text)
        return quit_


def show(state, text):
    sys.stdout.write(f'\r\n{banner(state)}\r\n  {text}\r\n')
    sys.stdout.flush()


def main():
    rclpy.init()
    node = EstopKey()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd) if os.isatty(fd) else None
    try:
        if old is not None:
            tty.setcbreak(fd)  # 엔터 없이 키 한 번으로
        show(node.state, 'e/스페이스 = 켬, r = 해제, q = 종료')
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            ready, _, _ = select.select([fd], [], [], 0.02)
            if not ready:
                continue
            ch = os.read(fd, 1).decode(errors='ignore')
            if not ch:  # 입력이 닫힘(파이프 끝)
                break
            if ch in '\r\n':
                continue
            if node.on_input(ch):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if old is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
