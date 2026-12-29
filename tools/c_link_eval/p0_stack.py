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
    expected_exits = set()
    children = []
    p2 = os.getenv('P2_GAZEBO') == '1'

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
              'gz_flags:=-r -s --headless-rendering' + (' --seed 42' if p2 else ''))
        time.sleep(12)
        place = start('place', 'python3', 'tools/demo_front/place.py')
        if place.wait(40):
            sys.exit('Placement failed')
        start('link', 'python3', 'tools/c_link_eval/p0_link.py')
        start('devices', 'python3', 'tools/c_link_eval/p0_devices.py', '--gazebo')
        nav = start('nav', 'ros2', 'launch', str(Path(__file__).with_name('p0_nav.launch.py').resolve()))
        expected_exits = {place}
        site = Path.home() / 'venvs/ppe-train/lib/python3.12/site-packages'

        def detector(name, cctv):
            args = [] if cctv else [
                'source:=real', 'recognition:=true']
            return start(name, 'ros2', 'launch', 'robot_perception',
                         ('cctv_' if cctv else '') + 'perception.launch.py', 'use_sim_time:=true',
                         *args, PYTHONPATH=os.environ['PYTHONPATH'] + ':' + str(site))

        camera = detector('cctv', True)
        detector('onboard', False)
        print('stack started', flush=True)
        while not (out / 'stop').exists():
            time.sleep(.1 if p2 else 1)
            if (os.getenv('P0_RESILIENCE') == '1' and nav is not None
                    and (out / 'shutdown_nav').exists()):
                os.killpg(nav.pid, signal.SIGINT)
                nav.wait(timeout=20)
                (out / 'nav_exited').touch()
                expected_exits.add(nav)
                nav = None
            if p2 and (out / 'delay').exists() and not (out / 'delayed').exists():
                # Suspend only our own CCTV process group. Always thaw before cleanup.
                try:
                    os.killpg(camera.pid, signal.SIGSTOP)
                    (out / 'paused').write_text(str(time.monotonic()))
                    time.sleep(1.3)
                finally:
                    os.killpg(camera.pid, signal.SIGCONT)
                (out / 'delayed').touch()
            if p2 and (out / 'restart_camera').exists() and not (out / 'relaunched').exists():
                os.killpg(camera.pid, signal.SIGINT)
                camera.wait(timeout=25)
                expected_exits.add(camera)
                camera = detector('cctv_again', True)
                (out / 'relaunched').touch()
            if any(p.poll() is not None for p in children
                   if p not in expected_exits):
                sys.exit('Unexpected child exit, see logs')
    except KeyboardInterrupt:
        pass
    finally:
        for sig, grace in [(signal.SIGINT, 9), (signal.SIGTERM, 3), (signal.SIGKILL, 0)]:
            for proc in reversed(children):
                if proc in expected_exits:
                    continue
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass
            time.sleep(grace)
        for proc in children:
            proc.wait()


if __name__ == '__main__':
    main()
