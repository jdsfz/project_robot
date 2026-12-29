"""D readback needs all three blocks, valid images and a matching moving mission."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p1_console_check import verified  # noqa: E402


def test_console_evidence_must_correspond_to_the_active_mission():
    rows = [dict(battery_mode=m, onboard_block='battery_' + m,
                 onboard_reasons=['battery_' + m], mission_id='')
            for m in ('unknown', 'charging', 'insufficient_return')]
    rows.append(dict(battery_mode='ready', onboard_block='', mission_id='new',
                     phase='moving', onboard_decision={'mission_id': 'new'},
                     telemetry='ok', cctv='ok'))
    images = {'map.png': 101, 'camera.jpg?robot=r1': 200, 'cctv.jpg': 300}
    assert verified(rows, images)
    assert not verified(rows[1:], images)
    assert not verified(rows, {})
    for key, value in [('telemetry', 'stale'), ('cctv', 'never'),
                       ('onboard_decision', {'mission_id': 'old'}), ('phase', 'idle')]:
        assert not verified(rows[:-1] + [dict(rows[-1], **{key: value})], images)
