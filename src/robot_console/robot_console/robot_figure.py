"""
로봇 카드에 넣는 로봇 모형 그림의 「낡음 검사」(순수 로직, ROS·Pillow·numpy 불필요).

그림(web/robot_figure.png)은 주행 담당의 CAD 형상 파일에서 미리 뽑아 패키지에 실어 둔 것이다.
화면·서버는 실행 중에 형상 파일을 읽지 않는다. 형상이 바뀌면 그림이 낡으므로, 그림을 뽑을 때
형상 파일 5개와 바퀴 위치의 지문을 기록(web/robot_figure.json)에 함께 적고 시험이 다시 견준다.
형상 파일은 읽기만 한다.
"""
import hashlib
import json
from pathlib import Path
import re

CHASSIS = 'chassis'
WHEELS = ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel')
MESHES = (CHASSIS,) + WHEELS
FIGURE_NAME = 'robot_figure.png'
RECORD_NAME = 'robot_figure.json'
REGENERATE = 'cd src/robot_console && python3 tools/render_robot_figure.py'


def model_dir_of(repo_root):
    """저장소 루트에서 로봇 모형 폴더(simulation/models/raspbot)의 경로를 준다."""
    return Path(repo_root) / 'simulation' / 'models' / 'raspbot'


def sha256_of(path):
    """파일 내용의 SHA-256(16진 글자)을 준다."""
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def wheel_poses(sdf_text):
    """
    모형 설명(model.sdf)에서 바퀴 4개의 자리를 읽는다.

    돌려주는 값은 {바퀴 이름: {'link': link pose 글자, 'visual': 형상 visual pose 글자}}이다.
    글자는 빈칸을 하나로 줄인 「x y z roll pitch yaw」다. 바퀴 link나 pose가 없으면 ValueError.
    """
    poses = {}
    for name in WHEELS:
        # model.sdf에는 선언 없는 접두어(gz:…)가 있어 XML 파서로 읽지 못한다. 필요한 곳만 글자로 찾는다
        block = re.search(
            r'<link\s+name="' + re.escape(name) + r'"\s*>(.*?)</link>', sdf_text, re.S)
        if block is None:
            raise ValueError(f'model.sdf에 바퀴 link가 없습니다: {name}')
        pose = re.search(r'<pose[^>]*>([^<]*)</pose>', block.group(1))
        if pose is None or not pose.group(1).strip():
            raise ValueError(f'model.sdf의 바퀴 link에 pose가 없습니다: {name}')
        visual = re.search(r'<visual\b[^>]*>\s*<pose[^>]*>([^<]*)</pose>', block.group(1))
        poses[name] = {
            'link': ' '.join(pose.group(1).split()),
            'visual': ' '.join(visual.group(1).split()) if visual else '0 0 0 0 0 0',
        }
    return poses


def fingerprint(model_dir):
    """
    형상 파일 5개와 바퀴 자리의 지문을 계산한다.

    돌려주는 값은 {'meshes': {이름: SHA-256}, 'wheel_poses': {...}, 'digest': 둘을 합친 SHA-256}이다.
    파일이 없으면 FileNotFoundError(없는 것을 있는 것처럼 넘기지 않는다).
    """
    model_dir = Path(model_dir)
    meshes = {name: sha256_of(model_dir / 'meshes' / f'{name}.glb') for name in MESHES}
    poses = wheel_poses((model_dir / 'model.sdf').read_text(encoding='utf-8'))
    body = json.dumps({'meshes': meshes, 'wheel_poses': poses}, sort_keys=True)
    return {'meshes': meshes, 'wheel_poses': poses,
            'digest': hashlib.sha256(body.encode('utf-8')).hexdigest()}


def stale_reasons(record, model_dir, figure_path=None):
    """
    기록(그림을 뽑을 때 적은 지문)과 지금 형상 파일을 견주어 다른 점을 글 목록으로 준다.

    빈 목록이면 그림이 지금 형상과 맞는다. figure_path를 주면 그림 파일이 기록된 것과 같은지도 본다.
    다른 점이 있으면 마지막 줄에 다시 뽑는 명령을 적는다.
    """
    now = fingerprint(model_dir)
    source = record.get('source') if isinstance(record, dict) else None
    if not isinstance(source, dict):
        return ['기록에 형상 지문(source)이 없습니다', f'그림을 다시 뽑으세요: {REGENERATE}']
    reasons = []
    old_meshes = source.get('meshes') or {}
    for name in MESHES:
        if old_meshes.get(name) != now['meshes'][name]:
            reasons.append(f'형상 파일이 그림을 뽑을 때와 다릅니다: meshes/{name}.glb')
    old_poses = source.get('wheel_poses') or {}
    for name in WHEELS:
        if old_poses.get(name) != now['wheel_poses'][name]:
            reasons.append(f'바퀴 자리가 그림을 뽑을 때와 다릅니다: {name} '
                           f'(기록 {old_poses.get(name)}, 지금 {now["wheel_poses"][name]})')
    if not reasons and source.get('digest') != now['digest']:
        reasons.append('형상 지문 합계(digest)가 기록과 다릅니다')
    if figure_path is not None:
        figure = record.get('figure') or {}
        if figure.get('sha256') != sha256_of(figure_path):
            reasons.append(f'그림 파일이 기록된 것과 다릅니다: {Path(figure_path).name}')
    if reasons:
        reasons.append(f'그림을 다시 뽑으세요: {REGENERATE}')
    return reasons


def load_figure(web_dir):
    """
    설치된 화면 폴더에서 그림을 읽어 (바이트, 주소)를 준다. 그림이 없으면 (None, None).

    주소 끝의 v=는 그림 내용의 지문 앞 12자다. 그림을 다시 뽑으면 주소가 달라져 브라우저가 옛 그림을 쓰지 않는다.
    """
    path = Path(web_dir) / FIGURE_NAME
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return None, None
    return data, f'{FIGURE_NAME}?v={hashlib.sha256(data).hexdigest()[:12]}'
