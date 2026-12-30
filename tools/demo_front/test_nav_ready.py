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
    assert '\x1b' not in text and 'unrelated' not in text and 'Nav2만 1회 다시 띄움' in text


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


def test_lost_change_state_wins_over_silent_c(tmp_path, monkeypatch):
    # 노드는 모두 active인데 유실 문구가 있고, 그 회차에 C 응답이 없음 → Nav2 실패(3)
    log, out, f = tmp_path / 'nav.log', tmp_path / 'o.json', Fake([UP], limits=None)
    f.close = lambda: None
    monkeypatch.setattr(nr, 'Probe', lambda: f)
    log.write_text(LOST_LINE)
    assert nr.main(['x', str(C_YAML), str(log), str(out)]) == 3
    r = json.loads(out.read_text())
    assert r['c_problem'] and 'Nav2 준비 안 됨' in r['report'][0]
    assert 'colcon build' not in '\n'.join(r['report'])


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


def test_run_sh_checks_before_dispatch():
    text = (HERE / 'run.sh').read_text()
    check = text.index('check_nav "$OUT/nav.log"')
    assert text.index('start_nav "$OUT/nav.log"') < check
    assert check < text.index('auto.py" "${@:2}"') and check < text.index('echo "준비됨.')
    assert check < text.index('[ "$nav_rc" = 0 ] || die') < text.index('sleep "$rest"')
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
        if code.endswith(('PIDS+=($!)', 'PIDS[NAV_I]=$!')):
            assert on, line


@pytest.mark.parametrize('value', ['0', '61', 'x', '1.5', '060'])
def test_run_sh_rejects_nav_wait(tmp_path, value):
    from test_demo_front import run_sh
    r = run_sh(tmp_path, NAV_WAIT=value)
    assert r.returncode != 0 and 'NAV_WAIT' in r.stderr and not (tmp_path / 'out').exists()


# ---- Nav2 1회 재시작: run.sh를 그대로 돌리고 ros2·sleep·nav_ready의 ROS 부분만 가짜로 바꾼다 ----
# 가짜 Nav2: FAILS번째까지는 응답 유실 줄을 남기고, SIGINT를 무시하는 자식을 둔다
FAKE_ROS2 = r'''() {
  case "$*" in
    *nav.launch.py*)
      n=$(($(cat "$T/n" 2>/dev/null || echo 0) + 1)); echo $n > "$T/n"
      if [ $n -gt 1 ] && kill -0 $(cat "$T/nav_pids") 2>/dev/null; then
        echo alive > "$T/overlap"
      fi
      if [ $n -le "$FAILS" ]; then cat "$T/lost"; fi
      (trap '' INT; exec sleep 60) & echo $! >> "$T/nav_pids"; wait ;;
    *) echo "$*" >> "$T/others"; exec sleep 60 ;;
  esac
}'''
FAKE_PYTHON = r'''() {
  case "$1" in
    */place.py) ;;
    */nav_ready.py) shift; command python3 "$T/fake_ready.py" "$@" ;;
    *) command python3 "$@" ;;
  esac
}'''
FAKE_READY = '''
import os, sys, time
sys.path.insert(0, os.environ["HERE_DIR"])
end = time.monotonic() + 20
while not os.path.exists(os.environ["T"] + "/c_up") and time.monotonic() < end:
    time.sleep(0.02)
import nav_ready as nr
class P:
    def nav(self, end):
        bad = int(open(os.environ["T"] + "/n").read()) <= int(os.environ["FAILS"])
        return {n: (2, "inactive") if bad else (3, "active") for n in nr.NAV_NODES}
    def action_ready(self): return True
    def limits(self, end):
        good = nr.expected_limits(sys.argv[1])
        return dict.fromkeys(good, 1) if os.environ["BAD_C"] else good
    def close(self): pass
nr.Probe = P
sys.exit(nr.main(sys.argv))
'''


def run_fake_stack(tmp_path, fails, approved=None, bad_c='', **extra):
    """(run.sh 결과, OUT). approved: C 임무 DB의 승인 수, None이면 C가 아직 DB를 안 만듦."""
    from test_demo_front import run_sh
    (tmp_path / 'venv/lib/python3.12/site-packages/rfdetr').mkdir(parents=True)
    (tmp_path / 'fake_ready.py').write_text(FAKE_READY)
    (tmp_path / 'lost').write_text(LOST_LINE)
    c = tmp_path / 'fake_c'                  # C: 승인이 든 DB를 만든다
    c.write_text('#!/usr/bin/env python3\nimport sqlite3, sys, time\n'
                 'path = [a for a in sys.argv if a.startswith("db_path:=")][0][9:]\n'
                 f'n = {approved!r}\nif n is not None:\n'
                 '    db = sqlite3.connect(path, isolation_level=None)\n'
                 '    db.execute("CREATE TABLE approvals(mid TEXT, obs TEXT)")\n'
                 '    [db.execute("INSERT INTO approvals VALUES (1, 1)") for i in range(n)]\n'
                 f'open({str(tmp_path / "c_up")!r}, "w").close()\ntime.sleep(60)\n')
    c.chmod(0o755)
    # 끝의 wait 대신 바로 끝나게 하고, 기다리는 sleep은 줄인다
    env = {'BASH_FUNC_ros2%%': FAKE_ROS2, 'BASH_FUNC_python3%%': FAKE_PYTHON,
           'BASH_FUNC_sleep%%': '() { if [ "$1" = 8 ]; then command sleep 0.3; '
                                'elif [ "$1" = 0.2 ]; then command sleep 0.02; '
                                'else command sleep "$@"; fi; }',
           'BASH_FUNC_wait%%': '() { [ $BASHPID != $$ ] || return 0; builtin wait "$@"; }'} | extra
    r = run_sh(tmp_path, DRY_RUN='0', D_CONSOLE='0', SIM_WAIT='0', STACK_WAIT='0', T=str(tmp_path),
               FAILS=str(fails), BAD_C=bad_c, HERE_DIR=str(HERE), MISSION_CMD=str(c),
               PPE_VENV=str(tmp_path / 'venv'), **env)
    for pid in (tmp_path / 'nav_pids').read_text().split():
        assert not Path('/proc', pid).exists(), '가짜 Nav2가 남음'
    assert not (tmp_path / 'overlap').exists(), '첫 Nav2가 남은 채로 다시 띄움'
    return r, tmp_path / 'out'


def starts(tmp_path):
    return int((tmp_path / 'n').read_text())


def test_nav_ok_first_time_is_not_restarted(tmp_path):
    r, out = run_fake_stack(tmp_path, 0)
    assert r.returncode == 0 and '준비됨.' in r.stdout, r.stderr
    assert starts(tmp_path) == 1 and not (out / 'nav_retry.log').exists()
    assert 'nav_restart=' not in (out / 'run_args.txt').read_text()


@pytest.mark.parametrize('approved', [None, 0])
def test_nav_restarted_once_and_logs_kept_apart(tmp_path, approved):
    r, out = run_fake_stack(tmp_path, 1, approved)
    assert r.returncode == 0 and '준비됨.' in r.stdout, r.stderr
    assert starts(tmp_path) == 2
    assert (out / 'nav.log').read_text() == LOST_LINE
    assert 'failed to send' not in (out / 'nav_retry.log').read_text()
    assert not json.loads((out / 'nav_ready.json').read_text())['ok']
    assert json.loads((out / 'nav_ready_retry.json').read_text())['ok']
    args = (out / 'run_args.txt').read_text()
    assert re.search(r'^nav_restart=1 .*이유: NAV_READY FAIL.*map_server/change_state', args, re.M)
    assert 'nav_restart_exit=0' in args
    others = (tmp_path / 'others').read_text().splitlines()
    assert len(others) == len(set(others)) == 2, others        # sim·B는 한 번씩만 띄움


def test_second_nav_failure_ends_without_ready(tmp_path):
    r, out = run_fake_stack(tmp_path, 9)
    assert r.returncode == 1 and '준비됨.' not in r.stdout and '준비 안 됨' in r.stderr
    assert starts(tmp_path) == 2 and 'nav_restart_exit=3' in (out / 'run_args.txt').read_text()


def test_no_restart_after_mission_approved(tmp_path):
    r, out = run_fake_stack(tmp_path, 1, approved=1)
    assert r.returncode == 1 and '재시작하지 않음' in r.stderr
    assert starts(tmp_path) == 1 and not (out / 'nav_retry.log').exists()


def test_no_restart_for_c_limits_problem(tmp_path):
    r, _ = run_fake_stack(tmp_path, 0, bad_c='1')
    assert r.returncode == 1 and '준비됨.' not in r.stdout and starts(tmp_path) == 1


def test_restart_not_recorded_when_nav_will_not_stop(tmp_path):
    r, out = run_fake_stack(        # kill -0이 늘 성공 = 프로세스가 계속 남아 보임
        tmp_path, 1, **{'BASH_FUNC_kill%%': '() { [ "$1" = -0 ] || builtin kill "$@"; }'})
    args = (out / 'run_args.txt').read_text()
    assert r.returncode == 1 and starts(tmp_path) == 1 and 'nav_restart=1' not in args
    assert re.search(r'^nav_restart=0 .*남아.*NAV_READY FAIL.*change_state', args, re.M)


def test_stop_nav_interrupts_each_node_once(tmp_path):
    # launch처럼 SIGINT를 자식에게 전달하는 가짜 Nav2. 그룹에 보내면 자식이 두 번 받는다
    child = '''(trap 'echo INT >> "$T/ints_$n"' INT; for i in {1..400}; do command sleep 0.05
        if [ -s "$T/ints_$n" ]; then command sleep 0.4; exit; fi; done) &
      c=$!; echo $c >> "$T/nav_pids"; trap 'command sleep 0.1; kill -INT $c' INT; wait; wait $c ;;'''
    old = """(trap '' INT; exec sleep 60) & echo $! >> "$T/nav_pids"; wait ;;"""
    assert old in FAKE_ROS2
    r, _ = run_fake_stack(tmp_path, 1, **{'BASH_FUNC_ros2%%': FAKE_ROS2.replace(old, child)})
    assert r.returncode == 0 and starts(tmp_path) == 2, r.stderr
    assert (tmp_path / 'ints_1').read_text() == 'INT\n'
