"""A 노드 종료 신호: 첫 SIGINT·SIGTERM 은 KeyboardInterrupt 로 바꿔 finally 정리를 돌리고, 그 뒤 신호는 무시."""
import signal


def _stop(signum, frame):
    # 시연 스크립트·launch 가 신호를 두 번 보내면 정리(destroy_node) 도중 두 번째가 터져 Traceback 이 남음
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def install():
    """백그라운드(&)로 떠서 SIGINT 가 '무시'로 물려와도 Ctrl+C 를 받게 함."""
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
