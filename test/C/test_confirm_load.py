"""confirm_load.py 시험 (ROS·Gazebo 없음)."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import confirm_load as tool  # noqa: E402
import pytest  # noqa: E402

LOADING = {'locker_enabled': True, 'mission_id': 'demo-1', 'phase': 'loading', 'loaded': False}


class Way:
    def __init__(self, state=LOADING, accepted=True):
        self._state, self.accepted, self.sent = state, accepted, []

    def state(self, sec):
        return self._state

    def ask(self, msg, sec):
        self.sent.append(msg)
        return None if self.accepted is None else {
            'request_id': msg['request_id'], 'accepted': self.accepted}


def args(*extra, cmd='confirm'):
    base = [cmd] + (['--mission-id', 'demo-1', '--operator', 'op'] if cmd == 'confirm' else [])
    return tool.parser().parse_args(base + list(extra))


def never(prompt):
    raise AssertionError('묻지 않아야 함')


@pytest.mark.parametrize('change', [
    {'phase': 'moving'}, {'phase': 'receipt'}, {'mission_id': 'demo-2'}, {'mission_id': ''},
    {'locker_enabled': False}])
def test_nothing_is_sent_unless_that_mission_waits_for_the_load(change):
    way = Way(LOADING | change)
    assert tool.run(way, args('--loaded'), never) == 2 and way.sent == []


@pytest.mark.parametrize('typed,code,sent', [('loaded', 0, 1), ('', 2, 0), ('y', 2, 0)])
def test_operator_must_type_the_word(typed, code, sent):
    way = Way()
    assert tool.run(way, args(), lambda p: typed, interactive=True) == code
    assert len(way.sent) == sent


def test_no_terminal_needs_the_explicit_flag():
    way = Way()
    assert tool.run(way, args(), never, interactive=False) == 2 and way.sent == []
    assert tool.run(way, args('--loaded'), never, interactive=False) == 0
    [msg] = way.sent
    assert (msg['kind'], msg['mission_id'], msg['operator']) == ('confirm_load', 'demo-1', 'op')


def test_exit_codes_and_the_id_for_a_resend(capsys):
    assert tool.run(Way(accepted=False), args('--loaded')) == 3
    way = Way(accepted=None)
    assert tool.run(way, args('--loaded', '--request-id', 'r-7')) == 1
    err = capsys.readouterr().err
    assert way.sent[0]['request_id'] == 'r-7'
    assert err.index('status') < err.index('loaded가 true') < err.index('--request-id r-7')
    assert tool.run(Way(ARRIVED, accepted=None), reconfirm('--same-worker')) == 1
    err = capsys.readouterr().err
    assert err.index('status') < err.index('추적 ID 7') < err.index('--request-id')
    assert tool.run(Way(None), args(cmd='status')) == 1
    way = Way()
    assert tool.run(way, args(cmd='status')) == 0 and way.sent == []


def test_blank_operator_and_missing_mission_are_refused():
    way = Way()
    a = tool.parser().parse_args(
        ['confirm', '--mission-id', 'demo-1', '--operator', '  ', '--loaded'])
    assert tool.run(way, a) == 2 and way.sent == []
    with pytest.raises(SystemExit):
        tool.parser().parse_args(['confirm', '--operator', 'op'])


ARRIVED = LOADING | {'phase': 'operator_wait', 'point': 'handover', 'loaded': True,
                     'target': ['cam', 's0', 1]}


def reconfirm(*extra):
    return tool.parser().parse_args(['reconfirm', '--mission-id', 'demo-1', '--track-id', '7',
                                     '--operator', 'op', *extra])


@pytest.mark.parametrize('typed,code', [('7', 0), ('loaded', 2), ('1', 2), ('', 2)])
def test_reconfirm_sends_only_the_id_the_operator_typed_twice(typed, code):
    way = Way(ARRIVED)
    assert tool.run(way, reconfirm(), lambda p: typed, interactive=True) == code
    assert [(m['kind'], m['args']) for m in way.sent] == (
        [] if code else [('reconfirm_target', {'track_id': 7})])


@pytest.mark.parametrize('change', [
    {'loaded': False}, {'point': 'locker'}, {'point': 'base'}, {'mission_id': 'demo-2'}])
def test_reconfirm_is_not_sent_before_the_handover_leg(change):
    way = Way(ARRIVED | change)
    assert tool.run(way, reconfirm('--same-worker')) == 2 and way.sent == []


def test_reconfirm_has_no_default_id_and_no_tcp():
    with pytest.raises(SystemExit):
        tool.parser().parse_args(['reconfirm', '--mission-id', 'demo-1', '--operator', 'op'])
    with pytest.raises(SystemExit):
        tool.main(['--via', 'tcp', 'targets'])


def test_message_passes_the_real_protocol():
    d_link = pytest.importorskip('robot_mission.d_link')
    if not hasattr(d_link, 'CONFIRM_LOAD'):
        pytest.skip('설치된 robot_mission이 오래됨')
    line = d_link.Protocol.encode(tool.build('demo-1', '운영자', 'r1')).rstrip(b'\n')
    on = d_link.Protocol(env='mock', run_id='t', locker=True)
    off = d_link.Protocol(env='mock', run_id='t')
    again = d_link.Protocol.encode(tool.build('demo-1', '운영자', 'r2', 7)).rstrip(b'\n')
    assert on.parse(again, local=True)[1] is None and on.parse(again)[1] is not None
    assert on.parse(line)[1] is None and off.parse(line)[1]['code'] == 'unknown_kind'
