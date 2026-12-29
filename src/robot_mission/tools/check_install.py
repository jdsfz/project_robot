"""Compare C sources with the active ROS overlay without starting nodes or opening sockets."""
import sys
from importlib.util import find_spec
from pathlib import Path


def mismatches(source, modules, share):
    """List absent or changed files from the C package in the active overlay."""
    for pattern in ('robot_mission/*.py', 'launch/*.launch.py', 'config/*.yaml', 'config/*.json'):
        for path in sorted(source.glob(pattern)):
            relative = path.relative_to(source)
            target = modules / path.name if relative.parts[0] == 'robot_mission' else (
                share / relative)
            if not target.is_file():
                yield f'누락 {relative} → {target}'
            elif target.read_bytes() != path.read_bytes():
                yield f'불일치 {relative} → {target}'


def main():
    """Report mismatches and return a process exit code."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('robot_mission'))
        spec = find_spec('robot_mission')
        if not spec or not spec.origin:
            raise ImportError('robot_mission')
        modules = Path(spec.origin).parent
        problems = list(mismatches(Path(__file__).resolve().parents[1], modules, share))
    except (ImportError, LookupError, OSError) as exc:
        problems = [f'설치 경로 확인 실패 ({exc})']
    if problems:
        print(*problems, sep='\n', file=sys.stderr)
        print('C 빌드와 환경 설정을 확인하세요. '
              'colcon build --packages-select robot_mission && source install/setup.bash',
              file=sys.stderr)
        return 1
    print(f'C 모듈·launch·설정 일치 ({modules}, {share})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
