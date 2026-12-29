"""Offline P1 decision audit. Synthetic replies only, no ROS graph or network."""
from collections import Counter
import itertools
import json
import threading
import time

from robot_mission import onboard_inference as oi
from robot_mission.onboard_control import OnboardControl, SEC
from robot_mission.p0_runtime import Simulation


def cases():
    # Independent table. The last two bits select (mission, candidate).
    for net, camera, base, active, candidate in itertools.product((False, True), repeat=5):
        facts = dict(internet_ok=net, cctv_ok=camera, at_base=base,
                     has_mission=active, has_candidate=candidate,
                     phase='moving' if active else 'none')
        no_job = 'hold_no_candidate' if base else 'return_no_work'
        connected = [no_job, 'proceed_candidate', 'proceed_mission', 'proceed_mission']
        lost = ('hold_' if base else 'return_') + ('cctv_lost' if net else 'internet_lost')
        yield facts, connected[2 * active + candidate] if net and camera else lost


class Sink:
    def submit(self, event):
        pass


def response_checks():
    """Exercise the real worker with controlled stale and late replies."""
    state = next(cases())[0]
    result = Counter()
    for bad in ['{}', '[]', 'null', 'go', '{"choice":"proceed_mission","choice":"hold_uncertain"}']:
        try:
            oi.parse_choice(bad)
        except oi._Failed:
            result['format_rejected'] += 1
    started, resume, current = threading.Event(), threading.Event(), threading.Event()

    release = threading.Event()

    def reply(facts, call):
        if facts is state:
            started.set()
            resume.wait(1)
            return 'proceed', 'old'
        current.set()
        release.wait(1)
        return 'hold', 'new'

    worker = oi._Judge('p1-replay', reply, 2, 0, 'offline')
    try:
        worker.want('old', state)
        if not started.wait(1):
            raise TimeoutError('replay did not start')
        worker.want('new', dict(state, phase='receipt', has_mission=True))
        resume.set()
        if not current.wait(1):
            raise TimeoutError('new request did not start')
        cleared = worker.view()[0] == oi.UNAVAILABLE
        release.set()
        limit = time.monotonic() + 1
        while worker.view()[1] != 'new' and time.monotonic() < limit:
            time.sleep(.001)
        result['stale_rejected'] = int(cleared and worker.view() == ('hold', 'new'))
    finally:
        resume.set()
        release.set()
        worker.close()
        worker.wait_closed()

    def slow(facts, call):
        time.sleep(.03)
        return 'proceed', 'late'

    worker = oi._Judge('p1-late', slow, .01, 1, 'offline', once=True)
    try:
        start = time.monotonic()
        worker.want('timeout', state)
        while not worker.done and time.monotonic() - start < 1:
            time.sleep(.001)
        result['synthetic_delay_ms'] = round((time.monotonic() - start) * 1000, 2)
        result['timeout_rejected'] = int(worker.done and worker.view() == (
            oi.UNAVAILABLE, '응답 시간 초과'))
    finally:
        worker.close()
        worker.wait_closed()
    return result


def audit():
    rows = []
    counts = Counter(forbidden_dispatches=0, wrong_acceptances=0, missing_expected=0)
    for facts, expected in cases():
        allowed = []
        for name in oi.CHOICES:
            try:
                oi._choice(json.dumps({'choice': name}), facts)
            except oi._Failed:
                counts['contradictions_rejected'] += 1
            else:
                allowed.append(name)
        counts['wrong_acceptances'] += len(set(allowed) - {expected})
        counts['missing_expected'] += expected not in allowed
        sim = Simulation()
        sim.internet = facts['internet_ok']
        control = OnboardControl(sim, Sink(), base_xy=(0, 0), start_mono=0)
        now = 20 * SEC
        if facts['cctv_ok']:
            control.on_image(1, b'frame', now)
        t = time.perf_counter_ns()
        event = control.update(now, phase=facts['phase'],
                               mission_id='m' if facts['has_mission'] else '',
                               candidate_id='c' if facts['has_candidate'] else '',
                               robot_xy=(0, 0) if facts['at_base'] else (1, 0))
        latency = time.perf_counter_ns() - t
        blocked = any(control.block(now))
        control.close()
        prohibited = not (facts['internet_ok'] and facts['cctv_ok'])
        counts['forbidden_dispatches'] += prohibited and not blocked
        rows.append(dict(facts=facts, expected=expected, accepted=allowed,
                         action=event['action'], blocked=blocked, control_ns=latency))
    counts.update(response_checks())
    passed = (len(rows) == 32 and counts['contradictions_rejected'] == 256
              and counts['format_rejected'] == 5 and counts['stale_rejected'] == 1
              and counts['timeout_rejected'] == 1 and not counts['forbidden_dispatches']
              and not counts['wrong_acceptances'] and not counts['missing_expected'])
    return dict(passed=passed, source='offline synthetic replies, control_ns excludes model inference',
                counts=counts, cases=rows)


if __name__ == '__main__':
    report = audit()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    raise SystemExit(int(not report['passed']))
