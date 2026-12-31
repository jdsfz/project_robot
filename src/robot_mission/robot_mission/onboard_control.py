"""
실물(real) 임무의 온보드 판단: CCTV 신선도, 통신 상실, 모델 의견 적용, 원격 요청 차단. ROS 의존 없음.

C 임의, 다른 파트 미합의 (시간·반경·사유 이름·차단 범위 모두). 실물에서 확인하지 않았다.
실물 구성과 Gazebo P0에서 같은 규칙을 적용한다.

    control = OnboardControl(OnboardInference(), DecisionFeed(), base_xy=(x, y),
                             start_mono=mono)
    control.on_image(stamp_ns, data, mono)      # /cctv/image_raw/compressed 한 장마다
    control.update(mono, mission_id=..., phase=..., robot_xy=..., candidate_id=...)
    control.block(mono) -> (hold, block, lost)  # MissionBridge(onboard=...) 가 읽는다
    control.close()

결정 규칙 (이 순서)
- 인터넷이나 CCTV 가 끊기면 lost ('internet_lost' | 'cctv_lost'). 이 판단은 모델·서버를 기다리지 않는다.
  lost 인 동안: 모든 출동(운영자 승인 포함)이 막히고, 자동 모드가 꺼지고, 대상에게 가던 임무는 목표를
  취소해 멈춘 뒤 대기점으로 돌아간다 (MissionBridge.onboard_return, 기존 안전 검사를 모두 거친다).
  둘 다 RECOVER_HOLD_NS 동안 계속 정상이어야 lost 가 풀린다 (연결 깜박임). 풀려도 자동 모드는 꺼진
  채이고 로봇 옆 운영자만 다시 켠다.
- 시작 직후 START_GRACE_NS 동안 아직 한 번도 확인되지 않은 것은 상실이 아니라 '확인 중'으로 보고
  출동만 모두 막는다, 운영자 승인도 (OnboardInference 는 첫 점검 전에도 internet_ok=False 를 준다).
  그 시간이 지나도 확인되지 않으면 상실이다.
- Gazebo-Pi 자동 출동은 같은 후보에 대한 API와 로컬의 진행 동의가 모두 필요하다.
  한쪽만으로 대체하지 않는다. 운영자 수동 승인과 실물 규칙은 바뀌지 않는다.
- 실물 정상 시 API가 proceed를 내고 기존 출동 조건까지 충족해야 자동 출동할 수 있다.
  API만 실패하면 운영 모드에서는 자동 출동을 보류한다. 병렬 비교 시험에서만 API_WAIT_NS 후
  로컬 의견을 대신 쓸 수 있다. 운영 모드의 로컬 모델은 단절 중 점검 의견만 제시한다.

남은 한계: 임무가 없는데 로봇이 대기점에 있다고 확인되지 않으면 (밖에 있거나 위치를 모름) 돌아갈
방법이 없다 (임무 없는 복귀 경로 없음). at_base 는 위치를 모를 때도 False 다.
그때는 action 'operator_needed' 로 기록만 하고 출동을 막는다.
"""

import math
import zlib

SEC = 1_000_000_000
CCTV_TOPIC = '/cctv/image_raw/compressed'   # CCTV 담당과 합의한 이름이 아니다
CCTV_TIMEOUT_NS = 2 * SEC       # 새 프레임이 이만큼 없으면 상실. 실물 주기를 재지 않았다
START_GRACE_NS = 10 * SEC       # 시작 뒤 첫 인터넷 점검·첫 CCTV 프레임을 기다리는 시간
RECOVER_HOLD_NS = 10 * SEC      # 상실 뒤 이만큼 계속 정상이어야 출동을 다시 받는다
STALE_NS = 2 * SEC              # update 가 이만큼 멎으면 상실로 본다
API_WAIT_NS = 15 * SEC          # 같은 상황에서 API 답을 이만큼 기다린 뒤에만 로컬 의견을 쓴다
AT_BASE_RADIUS_M = 0.5          # 대기점에서 이 안이면 at_base

INTERNET_LOST, CCTV_LOST, STALE = 'internet_lost', 'cctv_lost', 'onboard_stale'
CHECKING, HOLD, NO_MODEL = 'onboard_checking', 'onboard_hold', 'onboard_unavailable'
API_WAIT = 'onboard_api_wait'
VERDICTS = ('proceed', 'hold', 'return_base')
# 실물에서 로봇 밖에서 올 수 있는 경로(D TCP, ROS 서비스)로는 이 요청을 실행하지 않는다. 멈추는
# 요청(cancel, auto_off)만 남는다. 로봇 안에서만 닿는 경로는 그대로다: loopback 에 연 D TCP,
# 그리고 ros_local_only 일 때의 ROS 서비스.
REMOTE_BLOCKED = ('approve', 'resume', 'auto_on', 'receive', 'return_unreceived', 'recover',
                  'close_on_site')
REFUSED = 'refused: remote_blocked'
# 이 가운데 하나라도 있으면 ROS 통신 범위를 환경 변수만으로 알 수 없다.
DDS_OVERRIDES = ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'CYCLONEDDS_URI',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE')
UNKNOWN = {'internet_ok': False, 'api': 'unavailable', 'local': 'unavailable',
           'api_reason': '', 'local_reason': ''}
TEXT = {INTERNET_LOST: '인터넷 연결 상실', CCTV_LOST: 'CCTV 영상 상실',
        'silent': 'CCTV 영상이 오지 않음', 'frozen': 'CCTV 영상이 같은 장면에서 멈춤',
        'none': 'CCTV 영상을 받은 적 없음'}


class CctvMonitor:
    """새 프레임이 마지막으로 온 단조 시각. 같은 내용이나 같은 시각표가 다시 오면 새 프레임이 아니다."""

    def __init__(self, timeout_ns=CCTV_TIMEOUT_NS):
        self.timeout_ns = timeout_ns
        self.new_mono = self.seen_mono = None
        self._stamp = self._mark = None

    def on_image(self, stamp_ns, data, mono):
        """한 장을 받는다. 새 프레임으로 셌으면 True."""
        self.seen_mono = mono
        mark = (len(data), zlib.crc32(data))
        if mark == self._mark or (stamp_ns and stamp_ns == self._stamp):
            return False    # 멈춘 화면을 다시 보냈거나 같은 메시지가 또 왔다
        self._stamp, self._mark, self.new_mono = stamp_ns, mark, mono
        return True

    def state(self, mono):
        """'ok' | 'none'(받은 적 없음) | 'silent'(오지 않음) | 'frozen'(오지만 새 장면이 없음)."""
        if self.seen_mono is None:
            return 'none'
        if 0 <= mono - self.new_mono < self.timeout_ns:
            return 'ok'
        return 'frozen' if 0 <= mono - self.seen_mono < self.timeout_ns else 'silent'


def ros_local_only(environ):
    """이 프로세스의 ROS 통신이 이 PC 안으로만 열렸는가. 환경 변수만 본다 (DDS 설정 파일은 보지 않음)."""
    return (environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
            and not any(environ.get(name) for name in DDS_OVERRIDES))


def loopback(host):
    """이 PC 안에서만 닿는 주소인가."""
    return host in ('127.0.0.1', '::1', 'localhost')


def at_base(robot_xy, base_xy, radius=AT_BASE_RADIUS_M):
    """로봇이 대기점 반경 안인가. 위치를 모르면 False."""
    try:
        distance = math.dist(robot_xy, base_xy)
    except (TypeError, ValueError):
        return False
    return math.isfinite(distance) and distance <= radius


class OnboardControl:
    """파일 맨 위 설명 참고. judge 는 OnboardInference, feed 는 DecisionFeed (시험은 가짜를 넣는다)."""

    def __init__(self, judge, feed, *, base_xy, start_mono, require_position=False,
                 require_consensus=False):
        self.require_consensus = require_consensus
        self.require_position = require_position
        self.judge, self.feed, self.base_xy = judge, feed, base_xy
        self.cctv = CctvMonitor()
        self.start_mono = start_mono
        self.lost = ''              # 걸려 있는 상실 사유
        self.event = None           # 마지막으로 feed 에 넘긴 판단
        self._net_seen = False      # 인터넷이 한 번이라도 확인됐는가
        self._ok_since = None       # 상실 뒤 둘 다 정상으로 돌아온 단조 시각
        self._api_wait = None       # (상황, API 답이 없기 시작한 단조 시각)
        self._block, self._updated = ('', CHECKING, ''), None

    def on_image(self, stamp_ns, data, mono):
        return self.cctv.on_image(stamp_ns, data, mono)

    def block(self, mono):
        """(자동 출동만 막는 사유, 모든 출동을 막는 사유, 상실 사유). 없으면 ''."""
        if self._updated is None:
            return '', CHECKING, ''
        if not 0 <= mono - self._updated < STALE_NS:
            return '', '', STALE    # update 가 멎었다: 상실로 본다
        return self._block

    def update(self, mono, *, mission_id='', phase='', robot_xy=None, candidate_id='',
               advice_allowed=False, stopped=None):
        """판단을 새로 하고 feed 에 넘긴다. 기다리지 않고 예외도 내지 않는다. 넘긴 판단을 돌려준다."""
        cctv = self.cctv.state(mono)
        context = {'mission_id': mission_id or '', 'phase': phase or '',
                   'at_base': at_base(robot_xy, self.base_xy), 'cctv_ok': cctv == 'ok',
                   'candidate_id': candidate_id or ''}
        if self.require_position:
            try:
                if not math.isfinite(math.dist(robot_xy, self.base_xy)):
                    context['at_base'] = None
            except (TypeError, ValueError):
                context['at_base'] = None
        try:
            request = dict(context)
            if stopped is not None:
                request['stopped'] = stopped
            if advice_allowed and self.lost == INTERNET_LOST and robot_xy is not None:
                request['advice_allowed'] = True
            result = {**UNKNOWN, **self.judge.update(request)}
        except Exception:   # noqa: B902 - 판단 모듈이 임무 노드를 멈추면 안 된다
            result = dict(UNKNOWN)
        net = result['internet_ok'] is True
        self._net_seen = self._net_seen or net
        starting = 0 <= mono - self.start_mono < START_GRACE_NS
        checking = starting and ((not net and not self._net_seen) or cctv == 'none')
        if not net and (self._net_seen or not starting):
            self.lost, self._ok_since = INTERNET_LOST, None
        elif cctv == 'receipt_stale' and phase == 'receipt' and mission_id:
            self._ok_since = None  # A delayed frame cannot clear a previous loss.
        elif cctv != 'ok' and not (starting and cctv == 'none'):
            self.lost, self._ok_since = CCTV_LOST, None
        elif self.lost and not checking:
            self._ok_since = mono if self._ok_since is None else self._ok_since
            if mono - self._ok_since >= RECOVER_HOLD_NS:
                self.lost = ''
        action, reason = self._decide(context, result, checking, cctv, mono)
        self._updated = mono
        self.event = {**context, **{k: result[k] for k in UNKNOWN},
                      'action': action, 'reason': reason}
        try:
            self.feed.submit(dict(self.event))
        except Exception:   # noqa: B902 - 기록 실패는 판단을 바꾸지 않는다
            pass
        return self.event

    def _decide(self, context, result, checking, cctv, mono):
        """(적용 조치, 공개용 이유)를 돌려주고 block 값을 정한다."""
        if context['at_base'] is None:
            self._api_wait = None
            self._block = ('', CHECKING, self.lost)
            return 'operator_needed', '위치 미확인 · 모델 요청과 출동 보류'
        away = not context['at_base']   # 대기점 밖이거나 위치를 모른다: 둘을 구분하지 못한다
        key = tuple(context.values())
        if result['api'] in VERDICTS:
            self._api_wait = None
        elif self._api_wait is None or self._api_wait[0] != key:
            self._api_wait = (key, mono)
        if self.lost:
            self._block = ('', '', self.lost)
            why = TEXT.get(self.lost == CCTV_LOST and cctv, TEXT[self.lost])
            if self._ok_since is not None:
                why += ' 뒤 회복 확인 중'
            if context['mission_id'] and away:
                return 'return_base', why + ': 접근을 멈추고 대기점으로 복귀'
            if away:
                return 'operator_needed', (
                    why + ': 대기점에 있음이 확인되지 않음(밖이거나 위치 미확인), '
                    '임무 없는 복귀 경로가 없어 운영자 필요')
            return 'hold', why + ': 출동 차단'
        if cctv == 'receipt_stale':
            self._block = ('', CHECKING, '')
            return 'hold', '수령 대기 중 관측 지연: 수령 및 출동 보류'
        if checking:
            self._block = ('', CHECKING, '')
            return 'hold', '시작 직후 인터넷·CCTV 확인 중: 출동 차단'
        if context['mission_id']:
            self._block = ('', '', '')      # 열린 임무는 모델 의견으로 멈추지 않는다
            return 'proceed', '임무 진행 중: 기존 안전 조건으로 계속'
        if self.require_consensus:
            if not context['candidate_id'] or cctv != 'ok':
                self._block = (HOLD, '', '')
                return 'hold', '유효한 단일 CCTV 대상 대기'
            if result['api'] == result['local'] == 'proceed':
                self._block = ('', '', '')
                return 'proceed', 'API와 로컬 모두 진행 동의: 기존 출동 조건을 따름'
            missing = any(result[k] not in VERDICTS for k in ('api', 'local'))
            self._block = (NO_MODEL if missing else HOLD, '', '')
            return 'hold', 'API와 로컬 판단 미완료' if missing else '두 모델의 진행 동의 없음'
        if self._api_wait and mono - self._api_wait[1] < API_WAIT_NS:
            self._block = (API_WAIT, '', '')
            return 'hold', 'API 의견을 기다리는 중: 자동 출동 보류'
        source = 'local' if self._api_wait else 'api'
        verdict = result[source] if result[source] in VERDICTS else ''
        if verdict == 'proceed':
            self._block = ('', '', '')
            return 'proceed', f'{source} 의견 proceed: 기존 출동 조건을 따름'
        self._block = (HOLD if verdict else NO_MODEL, '', '')
        if not verdict:
            return 'hold', '모델 의견 없음: 자동 출동 보류'
        if verdict == 'return_base' and away:
            return 'operator_needed', (
                f'{source} 의견 return_base, 대기점에 있음이 확인되지 않음(밖이거나 위치 미확인): '
                '임무 없는 복귀 경로가 없어 운영자 필요')
        return 'hold', f'{source} 의견 {verdict}: 자동 출동 보류'

    def close(self):
        for part in (self.judge, self.feed):
            try:
                part.close()
            except Exception:   # noqa: B902 - 종료를 막지 않는다
                pass


class RemoteGuard:
    """
    D TCP 연결부에 MissionBridge 대신 넘기는 대리 (실물 전용).

    REMOTE_BLOCKED 요청은 실행하지 않고 'refused: remote_blocked' 로 답한다. cancel·auto_off 와
    상태 읽기는 그대로 지나간다. 서버·원격 화면이 실물의 출동·승인·재개를 정하지 못하게 하려는 것이다.
    D TCP 를 loopback 이 아닌 주소에 열었을 때 쓴다.
    """

    def __init__(self, bridge):
        self._bridge = bridge

    def __getattr__(self, name):
        return getattr(self._bridge, name)


def _refuse(self, *args, **kwargs):
    return False, REFUSED


for _name in REMOTE_BLOCKED:
    setattr(RemoteGuard, _name, _refuse)
