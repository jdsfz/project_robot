"""
P0 비상 정지 회귀 점검: 접근·수령·복귀 중 비상 정지 뒤 재연결돼도 새 목표가 없어야 한다.

실제 MissionBridge·Controller 를 가짜 A, 가짜 시계, SQLite 로 돌린다. ROS·네트워크·모델은 쓰지 않는다.
A 의 실제 정지, 메시지 지연, Nav2 는 확인하지 못한다. 상황과 시간은 C 임의, 다른 파트 미합의.

    python3 tools/c_link_eval/p0_estop_checks.py      # 표를 출력. 모두 통과 0, 하나라도 실패 1
"""

from itertools import product
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'src/robot_mission'
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]

from test_onboard_control import OnboardRun  # noqa: E402,I100

PHASES = ('approach', 'receipt', 'returning')
# 끊겼다 돌아오는 것: 인터넷, CCTV, A 의 보고(같은 세션), A 재시작(새 세션), C 재시작
LINKS = ('internet', 'cctv', 'a_silent', 'a_restart', 'c_restart')
# 비상 정지가 먼저 / 끊김과 같은 주기 / A 의 canceled 가 해제·재연결 뒤에 도착
ORDERS = ('estop_first', 'together', 'late_cancel')
# 'together' 는 온보드 판단이 끊김을 바로 아는 인터넷·CCTV 에서만 estop_first 와 다르다
CASES = tuple(c for c in product(PHASES, LINKS, ORDERS, (False, True))
              if c[2] != 'together' or c[1] in ('internet', 'cctv'))
QUIET_STEPS = 120       # 12 s: 온보드 복귀 재시도 간격 5 s 보다 길게 본다


class Robot(OnboardRun):
    """대기점 밖에 서 있고 P0 복귀가 켜진 로봇. C 를 다시 시작해도 바깥 상태는 남는다."""

    session = 'a1'

    def make(self, once):
        kept = {k: vars(self)[k] for k in ('block', 'xy', 'sensors', 'estop') if k in vars(self)}
        bridge = super().make(once)
        vars(self).update(kept)
        bridge.robot_moving = lambda mono: False
        bridge.p0_idle_return, bridge.p0_base_xy = True, (0.0, 0.0)
        return bridge

    def status(self, event, goal='', session=None, **override):
        super().status(event, goal, session or self.session, **override)

    def cycle(self, *, a=True, camera=True):
        """0.1 s 한 주기. a=False 면 A 의 보고가, camera=False 면 B 프레임이 없다."""
        self.now += 100_000_000
        if a:
            self.status('heartbeat')
        if camera:
            self.frame()
        if a:
            self.bridge.on_estop(self.estop, self.now, self.mono)
        self.bridge.tick(self.now, self.mono)


def start(phase, *, auto=False, path=':memory:'):
    """임무를 phase 까지 진행한 로봇."""
    r = Robot(path)
    r.step()
    if auto:
        assert r.bridge.auto_on(r.now, r.mono, request_id='auto', operator='op')[0]
        r.step()
    else:
        assert r.approve()[0]
    r.reply('accepted')
    if phase != 'approach':
        r.reply('success')
        r.reply('stopped')
        r.step()
    if phase == 'returning':
        ok, message = r.bridge.receive(r.now, r.mono)
        assert ok, message
        r.reply('accepted')
    assert (r.state.phase, r.state.point) == {
        'approach': ('moving', 'handover'), 'receipt': ('receipt', 'handover'),
        'returning': ('moving', 'base')}[phase]
    return r


def down(r, link):
    """연결 하나를 끊고 1 s 보낸다."""
    if link in ('internet', 'cctv'):
        r.block[2] = link + '_lost'
    for _ in range(10):
        r.cycle(a=not link.startswith('a_'), camera=link != 'cctv')


def up(r, link):
    """끊긴 연결을 되돌린다."""
    r.block[2] = ''
    if link == 'a_restart':
        r.session = 'a2'
    if link == 'c_restart':
        r.restart()
    r.cycle()


def finish_goal(r, goal, live):
    """A 가 멈춘 목표의 결과와 정지 근거를 보고한다."""
    if live:
        r.reply('canceled', goal=goal)
    r.reply('stopped', goal=goal)


def quiet(r, goal):
    """정지 근거를 계속 새로 주며 기다린다. 조건 부족이 아니라 규칙 때문에 멈춰 있는지 본다."""
    for _ in range(QUIET_STEPS):
        r.reply('stopped', goal=goal)
        r.cycle()


def run_case(phase, link, order, auto, path):
    """
    비상 정지 → 끊김 → 해제 → 재연결 → 재단절. (로봇, 문제 목록)을 돌려준다.

    C 재시작만 path 의 파일을 이어 읽는다. 나머지는 메모리 DB 라 빠르다.
    """
    r = start(phase, auto=auto, path=path if link == 'c_restart' else ':memory:')
    mid, goal, live = r.state.mid, r.state.goal, r.state.live
    moves, problems = r.moves(), []

    def look(when):
        if r.moves() != moves:
            problems.append(f'{when}: 새 목표 {r.moves()[len(moves):]}')
            moves[:] = r.moves()

    r.estop = True
    if order == 'together':
        r.block[2] = link + '_lost'
    r.cycle(camera=order != 'together' or link != 'cctv')
    look('비상 정지')
    if order != 'late_cancel':
        finish_goal(r, goal, live)
    down(r, link)
    look('끊김')
    if order == 'late_cancel':          # 해제와 재연결이 A 의 취소 보고보다 먼저 보인다
        r.estop = False
        up(r, link)
        finish_goal(r, goal, live)
    else:                               # 비상 정지가 걸린 채 재연결된 뒤 해제된다
        up(r, link)
        look('비상 정지 중 재연결')
        r.estop = False
    quiet(r, goal)
    look('해제·재연결 뒤')
    down(r, 'internet')
    up(r, 'internet')
    quiet(r, goal)
    look('다시 끊겼다 돌아온 뒤')

    m = r.state
    if m.mid != mid:
        problems.append('다른 임무가 열림')
    if not (m.recovering or m.phase in ('operator_wait', 'receipt')):
        problems.append(f'운영자를 기다리지 않음: {m.phase}/{m.reason}')
    if m.received != (phase == 'returning') or m.unreceived:
        problems.append(f'수령 기록이 바뀜: received={m.received} unreceived={m.unreceived}')
    cancels = [c['goal'] for c in r.sent if c['kind'] == 'cancel']
    if set(cancels) - {goal} or (live and not cancels):
        problems.append(f'취소가 맞지 않음: {cancels}')
    return r, problems


def main():
    failed = 0
    with tempfile.TemporaryDirectory() as folder:
        for number, case in enumerate(CASES):
            r = None
            try:
                r, problems = run_case(*case, str(Path(folder) / f'{number}.db'))
                m = r.state
                end = f'{m.phase}/{m.reason or "-"}' + (' 잠금' if m.recovering else '')
            except Exception as error:      # noqa: B902 - 한 건의 오류도 실패로 센다
                problems, end = [f'실행 오류 {error!r}'], '-'
            finally:
                if r:
                    r.bridge.close()
            failed += bool(problems)
            phase, link, order, auto = case
            print('실패' if problems else '통과', phase, link, order,
                  'auto' if auto else 'manual', end, *problems, sep=' | ')
    print(f'{len(CASES) - failed}/{len(CASES)} 통과 (가짜 A·시계, ROS·실물 미확인)')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
