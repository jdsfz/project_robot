import os
import signal

import pytest

from raspbot_bringup import stop_signals


def test_first_signal_interrupts_then_ignored():
    """첫 신호는 정리로, 정리 중 두 번째 신호는 무시 (시연 스크립트가 두 번 보냄)."""
    old = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    try:
        stop_signals.install()
        with pytest.raises(KeyboardInterrupt):
            os.kill(os.getpid(), signal.SIGTERM)
        os.kill(os.getpid(), signal.SIGINT)  # 무시돼야 함
        os.kill(os.getpid(), signal.SIGTERM)
    finally:
        signal.signal(signal.SIGINT, old[0])
        signal.signal(signal.SIGTERM, old[1])
