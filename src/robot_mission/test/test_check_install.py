"""Offline overlay checks, including stale launch files and new CTM2 modules."""
import runpy
from pathlib import Path


check = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'tools' / 'check_install.py'))


def test_compare_overlay(tmp_path):
    """Check a missing module, an outdated launch file and a symlinked config."""
    src, modules, share = (tmp_path / name for name in ('src', 'modules', 'share'))
    modules.mkdir()
    files = ('robot_mission/telemetry_ros2.py', 'launch/pi_monitor.launch.py', 'config/a.yaml')
    for name in files:
        file = src / name
        file.parent.mkdir(parents=True)
        file.write_text('new')
    (share / 'config').mkdir(parents=True)
    (share / 'config/a.yaml').symlink_to(src / 'config/a.yaml')
    (share / 'launch').mkdir()
    launch = share / 'launch/pi_monitor.launch.py'
    launch.write_text('old')
    missing, stale = check['mismatches'](src, modules, share)
    assert '누락 robot_mission/telemetry_ros2.py' in missing
    assert '불일치 launch/pi_monitor.launch.py' in stale
    launch.write_text('new')
    (modules / 'telemetry_ros2.py').write_text('new')
    assert not list(check['mismatches'](src, modules, share))
