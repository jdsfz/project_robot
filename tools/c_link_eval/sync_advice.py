"""Pi-only advisory checks on simulated stopped states. No ROS or motion outputs.

Select --api for the existing authenticated relay or --local for the on-demand
operator checklist. No images, operational IDs or credentials are logged.
"""
# Sync 01은 CCTV와 자동 출동을 실행하지 않으므로, LLM 자문만 주행과 떼어 정지 상태의 모의 입력으로 확인한다.
# API 중계는 'CCTV 없음·기지 정지'에 hold가 오는지, 로컬 모델은 운영자 대기 점검 문구가 요청 한 건으로 오는지 본다.
# 인터넷·CCTV 상태는 넣어 준 값일 뿐 실제로 끊지 않는다. 모델 답은 기록만 하고 바퀴나 임무에 쓰지 않는다.
import argparse
from contextlib import contextmanager
import json
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

from robot_mission import local_process, onboard_inference as ai


class _TrialServer(subprocess.Popen):
    """Only ask the trial's own llama-server to shut down gracefully."""

    def terminate(self):
        self.send_signal(signal.SIGINT)

    def kill(self):
        print(f'waiting for trial llama-server PID {self.pid}', file=sys.stderr, flush=True)
        self.wait()


@contextmanager
def graceful_trial():
    # Confined to this standalone interpreter. Preserve the installed server
    # validation, port ownership check, arguments and request format.
    previous = local_process.subprocess
    local_process.subprocess = SimpleNamespace(
        Popen=_TrialServer, DEVNULL=subprocess.DEVNULL, TimeoutExpired=subprocess.TimeoutExpired)
    try:
        yield
    finally:
        local_process.subprocess = previous


def check(judge, model, *, clock=time.monotonic, sleep=time.sleep):
    online = model == 'api'
    context = dict(mission_id='' if online else 'sync-check', candidate_id='',
                   phase='none' if online else 'operator_wait', at_base=online,
                   advice_allowed=not online, stopped=True, cctv_ok=False)
    expected = (ai.CHOICES['hold_cctv_lost'][1] if online else '인터넷과 CCTV 입력 확인 필요')
    start = clock()
    timeout = ai.API_TIMEOUT_SEC if online else ai.WAIT_SEC + ai.LOCAL_TIMEOUT_SEC
    before = judge.local_requests
    while True:
        result = judge.update(context, simulated_internet=online, api_enabled=online)
        verdict, reason = result[model], result[model + '_reason']
        elapsed = clock() - start
        if (verdict != ai.UNAVAILABLE or elapsed >= timeout + 1
                or reason not in ('판단을 기다리는 중', '운영자 대기 상태 확인 중')):
            break
        sleep(.1)
    count = judge.local_requests - before
    valid = verdict == 'hold' and reason == expected and count == int(not online)
    return dict(scenario='sync_01_advice', simulated_inputs=True, model=model,
                simulated_internet=online, stopped=True, cctv_ok=False,
                phase=context['phase'], at_base=context['at_base'],
                decision=verdict, reason=reason, expected_reason=expected,
                accepted_model_response=verdict != ai.UNAVAILABLE,
                local_request_count=count, elapsed_s=round(elapsed, 3),
                motion_output=False, passed=valid)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--api', action='store_true', help='use the existing paid API relay')
    parser.add_argument('--local', action='store_true', help='test offline operator advice')
    parser.add_argument('--existing-local-port', type=int, choices=range(1, 65536),
                        metavar='PORT', help='consult an existing loopback model without managing it')
    args = parser.parse_args(argv)
    if not (args.api or args.local):
        parser.error('explicitly select --api and/or --local')
    passed = True
    with graceful_trial():
        if args.existing_local_port:
            if not args.local:
                parser.error('existing local server requires --local')
            judge = ai.OnboardInference(api=ai.relay_api, local=lambda facts, call:
                                        ai.operator_advice(facts, call, args.existing_local_port))
        else:
            judge = ai.pi_inference()
        try:
            for model in ('api', 'local'):
                if not getattr(args, model):
                    continue
                report = check(judge, model)
                print(json.dumps(report, ensure_ascii=False), flush=True)
                passed &= report['passed']
        finally:
            judge.close()
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
