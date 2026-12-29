"""p2_recovery.verify on synthetic samples only: no ROS graph, files or network."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p2_recovery as recovery  # noqa: E402

MID, SESSION, UUID, OTHER = 'm1', 's1', 'a' * 32, 'b' * 32
BASE = MID + '/base'
MARKS = ('online_return', 'offline_return', 'restored_return', 'arrived', 'home')


def sample(event, mono, *, online=True, moving=True):
    return dict(event=event, mono=mono, mid=MID, session=SESSION, goal=UUID, valid=True,
                phase='moving' if moving else 'completed', nav=1 if moving else 2,
                speed=.2 if moving else 0., turn=0., v=.2 if moving else 0., w=0.,
                decision=dict(internet_ok=online))


class Run:
    """One return that kept its goal through a one second loss, as verify takes it."""

    def __init__(self):
        self.rows = [sample('sample', 9), sample('online_return', 10),
                     sample('sample', 10.5), sample('offline_return', 11, online=False),
                     sample('sample', 11.5, online=False), sample('restored_return', 12),
                     sample('sample', 15), sample('arrived', 20, moving=False),
                     sample('sample', 23, moving=False), sample('home', 27, moving=False)]
        self.commands = [self.command('approve', 'handover'), self.command('claim', 'handover'),
                         self.command('receive', 'base'), self.command('claim', 'base')]
        self.goals = {(MID + '/handover', SESSION): {OTHER}, (BASE, SESSION): {UUID}}

    @staticmethod
    def command(event, point):
        return dict(event=event, point=point, goal=f'{MID}/{point}', mid=MID, session=SESSION)

    def at(self, mono):
        return next(r for r in self.rows if r['mono'] == mono)

    def mark(self, name):
        return next(r for r in self.rows if r['event'] == name)

    def verdict(self):
        return recovery.verify(self.rows, self.commands, self.goals)


@pytest.fixture
def run():
    good = Run()
    assert good.verdict() is True       # every refusal below comes from its one change
    return good


def test_the_same_return_across_a_loss_passes(run):
    assert run.verdict() is True


# ---- missing evidence

@pytest.mark.parametrize('name', MARKS)
def test_each_mark_is_required(run, name):
    run.rows.remove(run.mark(name))
    assert run.verdict() is False


def test_no_samples_or_commands(run):
    assert recovery.verify([], [], {}) is False
    run.commands = []
    assert run.verdict() is False


@pytest.mark.parametrize('key', ['mid', 'goal', 'session'])
def test_empty_identity_is_not_evidence(run, key):
    for row in run.rows:
        row[key] = ''
    assert run.verdict() is False


def test_return_goal_must_be_mapped_to_a_nav_goal(run):
    del run.goals[BASE, SESSION]
    assert run.verdict() is False


@pytest.mark.parametrize('name,late', [('restored_return', 11.7), ('home', 26.9)])
def test_too_short_a_loss_or_final_stop(run, name, late):
    run.mark(name)['mono'] = late
    assert run.verdict() is False


@pytest.mark.parametrize('name,seen', [('online_return', False), ('offline_return', True),
                                       ('restored_return', False), ('offline_return', None)])
def test_the_loss_and_the_recovery_must_be_observed(run, name, seen):
    run.mark(name)['decision'] = {} if seen is None else dict(internet_ok=seen)
    assert run.verdict() is False


# ---- duplicated or altered evidence

@pytest.mark.parametrize('name', MARKS)
def test_a_repeated_mark_is_refused(run, name):
    row = run.mark(name)
    run.rows.insert(run.rows.index(row) + 1, dict(row))
    assert run.verdict() is False


def test_marks_out_of_order_in_the_file_or_in_time(run):
    run.rows.reverse()
    assert run.verdict() is False
    run.rows.reverse()
    run.mark('offline_return')['mono'] = 10
    assert run.verdict() is False


@pytest.mark.parametrize('points', [['handover'], ['base', 'handover'],
                                    ['handover', 'base', 'base'],
                                    ['handover', 'handover', 'base']])
def test_exactly_one_handover_and_one_return_claim(run, points):
    run.commands = [run.command('claim', p) for p in points]
    assert run.verdict() is False


@pytest.mark.parametrize('index', [1, 3])
@pytest.mark.parametrize('key', ['mid', 'session'])
def test_claims_belong_to_the_same_mission_and_session(run, index, key):
    run.commands[index][key] = 'other'
    assert run.verdict() is False


@pytest.mark.parametrize('mono', [10.5, 11.5, 15, 23])
@pytest.mark.parametrize('key,value', [('mid', 'm2'), ('session', 's2'), ('valid', False),
                                       ('valid', None)])
def test_mission_session_and_pose_hold_in_every_sample(run, mono, key, value):
    run.at(mono)[key] = value
    assert run.verdict() is False


# ---- a stop and a new start

@pytest.mark.parametrize('name', MARKS[:3])
@pytest.mark.parametrize('speed', [0., .02, float('nan')])
def test_standing_at_a_mark_is_not_the_same_drive(run, name, speed):
    run.mark(name)['speed'] = speed
    assert run.verdict() is False


@pytest.mark.parametrize('change', [dict(phase='halting'), dict(phase='operator_wait'),
                                    dict(nav=0), dict(nav=2)])
def test_the_goal_never_ends_during_the_loss(run, change):
    run.at(11.5).update(change)
    assert run.verdict() is False


@pytest.mark.parametrize('key,value', [('speed', .02), ('v', -.02), ('turn', -.05), ('w', .05),
                                       ('speed', float('nan')), ('phase', 'moving'), ('nav', 1)])
@pytest.mark.parametrize('mono', [20, 23, 27])
def test_leaving_again_after_the_arrival(run, mono, key, value):
    run.at(mono)[key] = value
    assert run.verdict() is False


def test_leaving_again_after_the_last_mark(run):
    run.rows.append(sample('sample', 28))
    assert run.verdict() is False


# ---- another Nav2 goal

@pytest.mark.parametrize('mono', [10.5, 11, 11.5, 12])
def test_the_nav_goal_does_not_change_until_the_recovery(run, mono):
    run.at(mono)['goal'] = OTHER
    assert run.verdict() is False


@pytest.mark.parametrize('goals', [{OTHER}, {UUID, OTHER}, set()])
def test_the_return_maps_to_exactly_the_observed_goal(run, goals):
    run.goals[BASE, SESSION] = goals
    assert run.verdict() is False


def test_a_goal_of_another_session_does_not_count(run):
    run.goals[BASE, 's2'] = run.goals.pop((BASE, SESSION))
    assert run.verdict() is False


# ---- between the recovery and the arrival, and inside the loss

@pytest.mark.parametrize('mono', [15, 20])
def test_refused_when_the_nav_goal_changes_after_the_recovery(run, mono):
    run.at(mono)['goal'] = OTHER
    assert run.verdict() is False


def test_refused_when_the_goal_ends_between_the_recovery_and_the_arrival(run):
    run.at(15).update(phase='operator_wait', nav=0, speed=0., v=0.)
    assert run.verdict() is False


def test_refused_when_the_link_flickers_inside_the_loss(run):
    run.at(11.5)['decision'] = dict(internet_ok=True)
    assert run.verdict() is False
