"""Exercise the installed C inference path with synthetic inputs. No ROS or external API."""
import json
import os
import socket
import time
from pathlib import Path

from robot_mission.onboard_inference import LOCAL_TIMEOUT_SEC, WAIT_SEC, OnboardInference


def scenario(judge, mission, camera, expected, count, port):
    ctx = dict(mission_id=mission, phase='operator_wait', at_base=False,
               cctv_ok=camera, advice_allowed=True)
    start = time.monotonic()
    while True:
        result = judge.update(ctx, simulated_internet=False, api_enabled=False)
        elapsed = time.monotonic() - start
        if result['local'] != 'unavailable' or elapsed > WAIT_SEC + LOCAL_TIMEOUT_SEC + 1:
            break
        time.sleep(.1)
    if (result['local'], result['local_reason'], judge.local_requests) != ('hold', expected, count):
        raise RuntimeError(result)
    # A connection recovery invalidates the result. A second outage in the
    # same mission may not start another request, even after the wait period.
    online = judge.update(ctx, simulated_internet=True, api_enabled=False)
    judge.update(ctx, simulated_internet=False, api_enabled=False)
    time.sleep(WAIT_SEC + .1)
    repeated = judge.update(ctx, simulated_internet=False, api_enabled=False)
    with socket.socket() as sock:
        closed = sock.connect_ex(('127.0.0.1', port)) != 0
    if (not closed or online['local'] != 'unavailable' or repeated['local'] != 'unavailable'
            or judge.local_requests != count):
        raise RuntimeError('unexpected retry, stale result or live port')
    print(json.dumps(dict(scenario=mission, local=result['local'], reason=result['local_reason'],
                          elapsed_s=round(elapsed, 2), requests=judge.local_requests,
                          port_closed=closed, duplicate_requests=0), ensure_ascii=False), flush=True)


def main():
    if not Path(os.environ['ONBOARD_MODEL_FILE']).is_file():
        raise FileNotFoundError('ONBOARD_MODEL_FILE')
    port = int(os.environ['ONBOARD_LOCAL_PORT'])
    judge = OnboardInference(probe=lambda: False)
    try:
        ctx = dict(mission_id='stand', phase='moving', at_base=False,
                   cctv_ok=False, advice_allowed=True)
        judge.update(ctx, simulated_internet=False, api_enabled=False)
        time.sleep(WAIT_SEC + .1)
        judge.update(ctx, simulated_internet=False, api_enabled=False)
        if judge.local_requests:
            raise RuntimeError('unexpected request during motion')
        print(json.dumps(dict(scenario='moving', requests=0)), flush=True)
        scenario(judge, 'offline', True, '인터넷 연결 확인 필요', 1, port)
        scenario(judge, 'offline_and_camera', False, '인터넷과 CCTV 입력 확인 필요', 2, port)
    finally:
        judge.close()


if __name__ == '__main__':
    main()
