"""Local classroom rehearsal. Run from the repo root with isolated ROS and GZ."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from robot_mission.onboard_control import ros_local_only


def main():
    if (not ros_local_only(os.environ) or os.getenv('GZ_IP') != '127.0.0.1'
            or not os.getenv('GZ_PARTITION') or os.getenv('ROS_DOMAIN_ID', '0') == '0'):
        sys.exit('Use isolated localhost ROS and Gazebo')
    out = Path(sys.argv[1]).resolve()
    out.mkdir(parents=True)
    children = []

    def start(name, *cmd, **extra):
        with (out / (name + '.log')).open('w') as log:
            proc = subprocess.Popen(cmd, start_new_session=True, env=dict(os.environ, **extra),
                                    stdout=log, stderr=subprocess.STDOUT)
            children.append(proc)
            return proc

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        start('sim', 'ros2', 'launch', 'raspbot_bringup', 'sim.launch.py',
              'gz_flags:=-r -s --headless-rendering')
        time.sleep(12)
        place = start('place', 'python3', 'tools/demo_front/place.py')
        if place.wait(40):
            sys.exit('Placement failed')
        start('link', 'python3', 'tools/c_link_eval/p0_link.py')
        start('devices', 'python3', 'tools/c_link_eval/p0_devices.py', '--gazebo')
        nav = start('nav', 'ros2', 'launch', str(Path(__file__).with_name('p0_nav.launch.py').resolve()))
        expected_exits = {place}
        site = Path.home() / 'venvs/ppe-train/lib/python3.12/site-packages'
        for name, args in [('cctv', []), ('', ['source:=real', 'recognition:=true'])]:
            start(name or 'onboard', 'ros2', 'launch', 'robot_perception',
                  ('cctv_' if name else '') + 'perception.launch.py', 'use_sim_time:=true',
                  *args, PYTHONPATH=os.environ['PYTHONPATH'] + ':' + str(site))
        print('stack started', flush=True)
        while not (out / 'stop').exists():
            time.sleep(1)
            if (os.getenv('P0_RESILIENCE') == '1' and nav is not None
                    and (out / 'shutdown_nav').exists()):
                os.killpg(nav.pid, signal.SIGINT)
                nav.wait(timeout=20)
                (out / 'nav_exited').touch()
                expected_exits.add(nav)
                nav = None
            if any(p.poll() is not None for p in children
                   if p not in expected_exits):
                sys.exit('Unexpected child exit, see logs')
    except KeyboardInterrupt:
        pass
    finally:
        for sig, grace in [(signal.SIGINT, 9), (signal.SIGTERM, 3), (signal.SIGKILL, 0)]:
            for proc in reversed(children):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass
            time.sleep(grace)
        for proc in children:
            proc.wait()


if __name__ == '__main__':
    main()
