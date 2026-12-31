"""Dedicated Jazzy launcher for the C simulation peer. Never escalate SIGINT."""
# 시험 중 SIGINT 가 강제 종료로 번지지 않게, 이 실행기 안에서만 종료 승격을 끈다.
# Gazebo 통합 진단은 gazebo_peer.launch.py 실행에, Sync 01(CCTV 제외)의 A HIL 은 sync_hil.py 에서 함께 쓴다.
from contextlib import contextmanager
from pathlib import Path
import sys

from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription
from launch.actions.execute_local import ExecuteLocal
from launch.launch_description_sources import PythonLaunchDescriptionSource


@contextmanager
def graceful_only():
    # Jazzy exposes finite shutdown delays, but no public disable-escalation switch.
    # Scope this to this one launcher interpreter, including nested Nav2 actions.
    hook = '_ExecuteLocal__get_shutdown_timer_actions'
    original = getattr(ExecuteLocal, hook, None)
    if not callable(original) or hook not in ExecuteLocal._shutdown_process.__code__.co_names:
        raise RuntimeError('unsupported launch shutdown implementation')
    setattr(ExecuteLocal, hook, lambda self: [])
    try:
        yield
    finally:
        setattr(ExecuteLocal, hook, original)


def main(args):
    path = Path(__file__).with_name('gazebo_peer.launch.py').resolve()
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments=[arg.split(':=', 1) for arg in args])
    with graceful_only():
        service = LaunchService(noninteractive=True)
        service.include_launch_description(LaunchDescription([include]))
        return service.run()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
