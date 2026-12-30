"""
nav_ready·obs_summary·run.sh 연결 시험 (Gazebo·Nav2·ROS 통신 없음).

    python3 -m pytest -p no:cacheprovider tools/demo_front/test_nav_ready.py -q
"""
import json
from pathlib import Path
import re
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import nav_ready as nr  # noqa: E402, I100
import obs_summary  # noqa: E402

C_YAML = ROOT / 'src/robot_mission/config/mission.gazebo_demo.yaml'
WANT = {'sim_frame_timeout_ns': 10**9, 'sim_frame_receipt_timeout_ns': 2 * 10**9}
UP = {n: (3, 'active') for n in nr.NAV_NODES}


class Fake:
    """시계와 응답을 흉내낸다. 물을 때마다 rounds를 하나씩 쓰고 마지막 것을 되풀이한다."""

    def __init__(self, rounds, action=True, limits=WANT):
        self.now, self.rounds, self.action, self.got, self.asked = 100.0, rounds, action, limits, 0

    def clock(self):
        return self.now

    def sleep(self, sec):
        self.now += sec

    def nav(self, end):
        state = self.rounds[min(self.asked, len(self.rounds) - 1)]
        self.asked += 1
        if any(isinstance(v, str) for v in state.values()):
            self.now = max(self.now, end)          # 응답 없는 노드는 시한까지 기다린다
        return state

    def action_ready(self):
        return self.action

    def limits(self, end):
        if self.got is None:
            self.now = max(self.now, end)
        return self.got


def run(fake, since=100.0, limit=60.0):
    return nr.wait_ready(fake, WANT, since, limit, fake.clock, fake.sleep)


def test_nodes_match_a_launch():
    text = (ROOT / 'src/raspbot_bringup/launch/nav.launch.py').read_text()
    block = re.search(r'NAV_NODES = \[(.*?)\]', text, re.S)[1]
    assert tuple(re.findall(r"'(\w+)'", block)) == nr.NAV_NODES


def test_demo_yaml_keeps_two_second_policy():
    assert nr.expected_limits(C_YAML) == WANT


def test_ready_after_some_rounds():
    r = run(Fake([UP | {'bt_navigator': (2, 'inactive')}, UP]))
    assert r['ok'] and r['elapsed_s'] < 2 and 'OK' in nr.report(r, '')[0]


def test_hung_map_server_stops_at_deadline_even_if_action_visible(tmp_path):
    hung = {n: (1, 'unconfigured') for n in nr.NAV_NODES} | {'map_server': '응답 없음'}
    f = Fake([hung])
    r = run(f)
    assert not r['ok'] and r['navigate_to_pose_server'] and 58 <= r['elapsed_s'] <= 60
    assert r['nav_not_active']['map_server'] == '응답 없음' and len(r['nav_not_active']) == 6
    log = tmp_path / 'nav.log'
    log.write_text('[map_server-2] [ERROR] \x1b[31mfailed to send response to '
                   '/map_server/change_state (timeout)\x1b[0m\n[x] unrelated\n')
    text = '\n'.join(nr.report(r, log))
    assert 'map_server: 응답 없음' in text and '/map_server/change_state (timeout)' in text
    assert '\x1b' not in text and 'unrelated' not in text and '자동으로 다시 띄우지 않음' in text


# 12-29·12-30 실행의 nav.log에서 옮긴 줄 (시각·뒷부분 줄임)
LOST_LINE = ('[map_server-2] \x1b[33m[WARN] [1.0] [map_server.rclcpp]: failed to send response to '
             '/map_server/change_state (timeout): client will not receive response\x1b[0m\n')
OK_LINES = ''.join(
    f'[{n}] [WARN] [1.0] [{n}.rclcpp]: failed to send response to /{n}/get_state (timeout): '
    'client will not receive response\n' for n in ('behavior_server', 'velocity_smoother'))


def test_lost_change_state_fails_at_once(tmp_path):
    log, hung = tmp_path / 'nav.log', UP | {'map_server': (2, 'inactive')}
    log.write_text(OK_LINES + LOST_LINE)
    f = Fake([hung])
    r = nr.wait_ready(f, WANT, 100.0, 60.0, f.clock, f.sleep, log)
    assert not r['ok'] and f.now == 100.0 and '시한 전에 끝냄' in '\n'.join(nr.report(r, log))
    log.write_text(OK_LINES)
    f = Fake([hung, UP])
    assert nr.wait_ready(f, WANT, 100.0, 60.0, f.clock, f.sleep, log)['ok']


def test_no_truncated_last_round():
    f, spans = Fake([UP | {'map_server': '응답 없음'}]), []
    ask = f.nav
    f.nav = lambda end: spans.append(end - f.now) or ask(end)
    run(f)
    assert min(spans) >= nr.MIN_ROUND_SEC


def test_active_nodes_without_action_server_fail():
    r = run(Fake([UP], action=False))
    assert not r['ok'] and r['nav_not_active'] == {} and '액션 서버' in '\n'.join(nr.report(r, ''))


@pytest.mark.parametrize('since,limit', [(100.0, 1.0), (75.0, 26.0), (50.0, 60.0)])
def test_deadline_from_nav_start_is_never_extended(since, limit):
    f = Fake([UP | {'map_server': '응답 없음'}])
    assert not run(f, since, limit)['ok'] and f.now <= since + limit


def test_expired_deadline_asks_nothing():
    f = Fake([UP])
    r = run(f, 75.0, 1.0)
    assert not r['ok'] and f.asked == 0 and f.now == 100.0
    assert set(r['nav_not_active'].values()) == {'확인 못 함'}


@pytest.mark.parametrize('got', [WANT | {'sim_frame_receipt_timeout_ns': None}, {}])
def test_wrong_c_limits_fail_at_once(got):
    f = Fake([UP], limits=got)
    r = run(f)
    assert not r['ok'] and f.now == 100.0 and 'colcon build' in '\n'.join(nr.report(r, ''))


def test_silent_c_node_is_retried_until_deadline():
    r = run(Fake([UP], limits=None))
    assert not r['ok'] and 58 <= r['elapsed_s'] <= 60 and '응답 없음' in r['c_problem']


@pytest.mark.parametrize('tail', [['nan'], ['0', '0'], ['0', '61'], ['0', 'nan'], ['1e99']])
def test_bad_arguments(tmp_path, tail):
    assert nr.main(['x', str(C_YAML), 'nav.log', str(tmp_path / 'o.json'), *tail]) == 2


def test_nav_only_ignores_c_limits_but_not_nav():
    f = Fake([UP], limits=None)
    r = nr.wait_ready(f, None, 100.0, 60.0, f.clock, f.sleep)
    assert r['ok'] and r['nav_only'] and f.now == 100.0 and '확인 안 함' in nr.report(r, '')[0]
    f = Fake([UP | {'map_server': '응답 없음'}])
    assert not nr.wait_ready(f, None, 100.0, 60.0, f.clock, f.sleep)['ok']
    f = Fake([UP], action=False)
    assert not nr.wait_ready(f, None, 100.0, 60.0, f.clock, f.sleep)['ok']


def test_nav_only_cli(tmp_path, monkeypatch):
    # 엄격한 시험 YAML(수신 한도 키 없음): 기본은 오류, --nav-only는 통과
    y, out = tmp_path / 'c.yaml', tmp_path / 'o.json'
    y.write_text('/**:\n  ros__parameters:\n    sim_frame_timeout_ns: 1000000000\n')

    class P(Fake):
        def __init__(self):
            super().__init__([UP], limits=None)

        def close(self):
            pass

    monkeypatch.setattr(nr, 'Probe', P)
    args = ['x', str(y), 'nav.log', str(out), str(nr.time.monotonic()), '60']
    assert nr.main(args) == 2 and not out.exists()
    assert nr.main([*args, '--nav-only']) == 0 and json.loads(out.read_text())['nav_only']
    assert nr.main([*args[:4], '--nav-only', '0', '60']) == 2      # 맨 끝이 아님
    assert nr.main([*args, '--other']) == 2
    assert '--nav-only' not in (HERE / 'run.sh').read_text()


@pytest.mark.parametrize('value', ['-1', 'nan', 'inf', 'x', '1e3', ' 5', '5s', '.', '99999'])
def test_run_sh_rejects_stack_wait(tmp_path, value):
    from test_demo_front import run_sh
    r = run_sh(tmp_path, STACK_WAIT=value)
    assert r.returncode != 0 and 'STACK_WAIT' in r.stderr and not (tmp_path / 'out').exists()


def event(**kw):
    return '[INFO] [1.0] [mission_node]: obs_rx_diag event ' + json.dumps(kw)


def test_obs_summary(tmp_path):
    lost = {'kind': 'mission_reason', 'reason': 'input_lost', 'mission_id': 'm1',
            'age_ms': 2010.0, 'receipt_cause': 'no_receipt', 'last_status': 'CAMERA_OK'}
    log = tmp_path / 'mission.log'
    log.write_text('\n'.join([
        event(kind='tick_cause', to='slow_receipt', suppressed_before=2),
        event(kind='tick_cause', to='no_receipt+status:STALE'),
        event(kind='receipt_status', to='STALE'),
        event(previous_reason='', phase='halting', **lost),
        event(previous_reason='input_lost', phase='operator_wait', **lost),   # 같은 한 번
        'obs_rx_diag event {broken}', 'other line',
        '[I] obs_rx_diag final ' + json.dumps({'summary': {'gap_max_ms': 2010.0}})]))
    out = tmp_path / 'o.json'
    assert obs_summary.main(['x', str(log), str(out)]) == 0
    r = json.loads(out.read_text())
    assert (r['slow_receipt_events'], r['no_receipt_events']) == (1, 1)
    assert r['suppressed_tick_events'] == 2
    assert len(r['input_lost']) == 1 and r['input_lost'][0]['phase'] == 'halting'
    assert r['bad_lines'] == 1 and r['totals']['summary']['gap_max_ms'] == 2010.0
    assert '누계 없음' in obs_summary.text(obs_summary.summarize([]))[1]


def test_run_sh_checks_before_dispatch_and_never_restarts():
    text = (HERE / 'run.sh').read_text()
    check = text.index('nav_ready.py" "$C_YAML"')
    assert text.index('ros2 launch "${NAV_ARGS[@]}" >') < check
    assert check < text.index('auto.py" "${@:2}"') and check < text.index('echo "준비됨.')
    assert '|| die' in text[check:check + 260]
    assert text.count('ros2 launch "${NAV_ARGS[@]}" >') == 1
    assert check < text.index('sleep "$rest"')
    assert 'python3.12/site-packages/robot_mission' not in text
    assert text.index('kill -KILL') < text.index('obs_summary.py" "$OUT/mission.log"')
    assert subprocess.run(['bash', '-n', str(HERE / 'run.sh')]).returncode == 0


def test_run_sh_job_control_only_while_launching():
    # set -m인 채로 앞에서 기다리면 Ctrl+C 뒤 다음 줄로 넘어간다 (12-22 가짜 스택으로 재현)
    on = False
    for line in (HERE / 'run.sh').read_text().splitlines():
        on = {'set -m': True, 'set +m': False}.get(line.strip(), on)
        code = line.strip()
        if code.startswith(('sleep ', 'python3 "$HERE', 'timeout ', 'wait')):
            assert not on, line
        if code.endswith('PIDS+=($!)'):
            assert on, line


@pytest.mark.parametrize('value', ['0', '61', 'x', '1.5', '060'])
def test_run_sh_rejects_nav_wait(tmp_path, value):
    from test_demo_front import run_sh
    r = run_sh(tmp_path, NAV_WAIT=value)
    assert r.returncode != 0 and 'NAV_WAIT' in r.stderr and not (tmp_path / 'out').exists()
