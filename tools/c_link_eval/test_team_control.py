import pytest

from team_control import Session, TeamControl


def team():
    control = TeamControl()
    people = [control.connected(member=str(i), device=f'pc{i}', verified=True) for i in range(8)]
    return control, people


def test_every_verified_member_can_take_an_explicit_turn():
    control, people = team()
    assert control.owner is None
    assert control.request(people[-1], control.epoch)
    for target in people[:-1]:
        current, epoch = control.owner, control.epoch
        assert not control.handover(current, target, epoch)
        assert control.request(target, epoch)
        assert not control.handover(target, target, epoch)
        assert control.owner is current
        assert control.handover(current, target, epoch)
        assert not control.may_command(current, epoch)
        assert not control.may_command(target, epoch)
        assert [p for p in people if control.may_command(p, control.epoch)] == [target]


def test_disconnect_does_not_promote_or_restore_control():
    control, (owner, other, *_) = team()
    assert control.request(owner, 0)
    epoch = control.epoch
    assert control.request(other, epoch)
    control.disconnected(owner)
    reconnect = control.connected(member=owner.member, device=owner.device, verified=True)
    assert control.owner is None
    assert not control.may_command(reconnect, control.epoch)
    assert not control.request(other, epoch)
    assert not control.request(owner, control.epoch)
    assert control.request(reconnect, control.epoch)
    assert not control.handover(reconnect, other, control.epoch)
    assert control.request(other, control.epoch)
    control.disconnected(other)
    assert not control.handover(reconnect, other, control.epoch)
    assert not control.release(other, control.epoch)
    assert control.release(reconnect, control.epoch)
    assert control.owner is None


def test_identity_cannot_be_recreated_from_display_fields():
    control, (person, *_) = team()
    with pytest.raises(PermissionError):
        control.connected(member='x', device='y', verified=False)
    assert not control.request(Session(person.member, person.device), 0)
    assert not control.may_command(None, 0)


def test_channel_handover_keeps_viewers_and_routes_late_replies():
    from team_control import ControlChannel
    outbound = []
    channel = ControlChannel(outbound.append)
    a, b, c, d = [channel.attach(member=str(i), device='PC'+str(i), verified=True)
                  for i in range(4)]

    def act(sid, op, **extra):
        return channel.handle(sid, dict(type='team_control', session=sid, op=op,
                                        epoch=channel.state(sid)['epoch'], **extra))

    def command(sid, rid):
        return dict(type='team_command', epoch=channel.state(sid)['epoch'], session=sid,
                    request=dict(v=1, type='request', request_id=rid, kind='approve'))

    assert act(a, 'request') == 'updated'
    old = command(a, 'r1')
    assert channel.handle(a, old) == 'submitted'
    assert channel.handle(b, old) == 'stale_control'
    assert channel.handle(b, command(b, 'r2')) == 'read_only'
    assert act(b, 'request') == 'updated'
    assert channel.state(a)['requests'][0]['session'] == b
    assert act(a, 'handover', target=b) == 'updated'
    assert channel.handle(a, old) == 'stale_control'
    assert channel.handle(b, command(b, 'r1')) == 'already_pending'
    assert channel.recipient(dict(type='c_reply', request_id='r1', a_expected=True)) == a
    assert channel.recipient(dict(type='a_result', request_id='r1')) == a
    assert channel.handle(b, command(b, 'r2')) == 'submitted'
    channel.detach(b)
    assert channel.recipient(dict(type='error', request_id='r2')) is None
    assert channel.state(c)['owner'] is channel.state(d)['owner'] is None
    assert [r['request_id'] for r in outbound] == ['r1', 'r2']


def test_channel_reconnect_does_not_accept_previous_envelope():
    from team_control import ControlChannel
    channel = ControlChannel(lambda _: pytest.fail('command forwarded'))
    with pytest.raises(PermissionError):
        channel.attach(member='a', device='b', verified=False)
    old = channel.attach(member='a', device='b', verified=True)
    channel.detach(old)
    new = channel.attach(member='a', device='b', verified=True)
    envelope = dict(type='team_control', session=old, op='request', epoch=0)
    assert channel.handle(new, envelope) == 'stale_control'
    assert channel.handle(old, envelope) == 'invalid_session'
    assert channel.state(new)['owner'] is None
