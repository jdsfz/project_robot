"""P1 audit against the production response parser and the simulated control gate."""
from p1_decision import audit


def test_priority_audit():
    report = audit()
    assert report['passed'], report['counts']
    assert len(report['cases']) == 32
    assert sum(row['blocked'] for row in report['cases']
               if not row['facts']['internet_ok'] or not row['facts']['cctv_ok']) == 24
    assert all(row['accepted'] == [row['expected']] for row in report['cases'])
