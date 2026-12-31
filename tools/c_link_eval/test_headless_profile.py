"""headless_profile.py CLI 와 gazebo_peer.launch.py 카메라 설정 시험. Gazebo·ROS 노드·화면을 실행하지 않는다."""
import copy
import hashlib
import os
from pathlib import Path
import re
import runpy
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

SCRIPT = Path(__file__).with_name('headless_profile.py')
ROOT = Path(__file__).resolve().parents[2]
CLASSROOM = ROOT/'simulation/examples/classroom/classroom.sdf'
PI_CONFIG = ROOT/'src/robot_perception/config/perception_pi.yaml'
# 단계별 목표 배율. C가 시험을 위해 임의로 정한 잠정 값이며 다른 파트와 합의한 값이 아니다.
RTF = {1: .6, 2: .8, 3: 1.}
PEOPLE = ('Standing person', 'Casual female')

# 생성기가 다른 프로그램(gz, ros2 등)을 실행하거나 네트워크에 접속하면 즉시 실패시킨다.
GUARD = '''
import runpy, sys
def deny(event, args):
    if event in ('subprocess.Popen', 'os.system', 'os.exec', 'os.posix_spawn', 'os.spawn',
                 'os.fork', 'os.forkpty', 'socket.connect'):
        sys.stderr.write('FORBIDDEN ' + event + ' ' + repr(args)[:200])
        sys.stderr.flush()
        import os
        os._exit(97)
sys.addaudithook(deny)
sys.argv = sys.argv[1:]
sys.path.insert(0, __import__('os').path.dirname(sys.argv[0]))
runpy.run_path(sys.argv[0], run_name='__main__')
'''


def generate(*args, script=SCRIPT):
    env = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    return subprocess.run([sys.executable, '-c', GUARD, str(script), *map(str, args)],
                          env=env, capture_output=True, text=True, timeout=30)


def parse(path):
    """원본 SDF는 gz: 접두어를 선언하지 않고 쓰므로 읽을 때만 선언을 보탠다."""
    text = path.read_text(encoding='utf-8')
    if 'xmlns:gz' not in text:
        text = re.sub(r'<sdf\b', '<sdf xmlns:gz="urn:test"', text, count=1)
    return ET.fromstring(text)


def bare_people(world):
    """안전모가 없는 사람 모델의 이름. 이름 대신 실제 메시로 판정한다."""
    result = []
    for model in world.findall('model'):
        uris = [u.text or '' for u in model.iter('uri')]
        if (any(p in u for p in PEOPLE for u in uris)
                and not any('hardhat' in u for u in uris)):
            result.append(model.get('name'))
    return result


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture(params=[1, 2, 3])
def profile(request, tmp_path):
    before = digest(CLASSROOM), digest(PI_CONFIG)
    out = tmp_path/'profile'
    done = generate('--stage', request.param, '--out', out)
    assert done.returncode == 0, done.stderr
    assert (digest(CLASSROOM), digest(PI_CONFIG)) == before
    return request.param, out


def test_world(profile):
    stage, out = profile
    root = parse(out/'classroom.sdf')
    worlds = root.findall('world')
    assert len(worlds) == 1
    world = worlds[0]
    assert len(bare_people(parse(CLASSROOM).find('world'))) == 2      # 원본은 두 명
    assert bare_people(world) == ['worker2_no_helmet']
    assert root.find('.//gui') is None
    factors = [float(x.text) for x in world.findall('physics/real_time_factor')]
    assert factors == [RTF[stage]]
    # 다른 폴더로 옮긴 월드에서도 로컬 메시를 찾을 수 있어야 한다.
    for uri in root.iter('uri'):
        if '://' not in uri.text:
            assert (out/uri.text.strip()).is_file(), uri.text


def test_recognition(profile):
    stage, out = profile
    config = yaml.safe_load((out/'recognition.yaml').read_text())
    marker = config.pop('headless_stage')
    assert type(marker) is int and marker == stage
    assert config == yaml.safe_load(PI_CONFIG.read_text())


@pytest.mark.parametrize('args', [
    ['--stage', '0'], ['--stage', '4'], ['--stage', '1.5'], ['--stage', 'x'], []])
def test_invalid_stage_writes_nothing(tmp_path, args):
    out = tmp_path/'profile'
    done = generate(*args, '--out', out)
    assert done.returncode == 2, done.stderr      # argparse 사용법 오류
    assert not out.exists() or not any(out.iterdir())


def test_out_is_required():
    assert generate('--stage', '1').returncode == 2


def test_guard_blocks_launch(tmp_path):
    """실행 차단 장치가 실제로 동작하는지 확인한다."""
    script = tmp_path/'launch.py'
    script.write_text('import subprocess\nsubprocess.Popen(["true"])\n')
    done = generate(script=script)
    assert done.returncode == 97 and 'FORBIDDEN subprocess.Popen' in done.stderr


# 아래 단계별 주기와 416x320 안전모 모델은 C가 시험을 위해 임의로 정한 잠정 값이며
# 다른 파트와 합의한 값이 아니다.
CHASSIS, CCTV = 'perception_node', 'cctv_perception_node'
SMALL = '~/ppe_runs/pi/helmet_416x320_ncnn_model'
RF_DETR = ROOT/'src/robot_perception/config/perception.yaml'


def peer():
    pytest.importorskip('launch_ros')
    return runpy.run_path(str(Path(__file__).with_name('gazebo_peer.launch.py')))


def recognition(source=PI_CONFIG, **extra):
    return {**yaml.safe_load(source.read_text()), **extra}


def detectors_of(profile):
    return profile['perception_node']['ros__parameters']['recognition']


@pytest.mark.parametrize('stage,rate', [(1, 2.), (2, 5.), (3, 5.)])
def test_stage_changes_only_chassis_helmet_model(stage, rate):
    profile = recognition(headless_stage=stage)
    before = copy.deepcopy(profile)
    original = detectors_of(before)
    select = peer()['camera_profile']
    want = copy.deepcopy(original)
    want['ppe_detector'].update(input_width=416, input_height=320, weights=SMALL)
    # 차체를 먼저 불러도 고정 CCTV 설정이 바뀌면 안 된다.
    assert select(profile, CHASSIS) == {'recognition': want, 'publish_rate_hz': rate}
    assert select(profile, CCTV) == {'recognition': original, 'publish_rate_hz': 5.}
    assert original['ppe_detector']['weights'].endswith('helmet_640_ncnn_model')
    assert profile == before


@pytest.mark.parametrize('name', [CHASSIS, CCTV])
@pytest.mark.parametrize('source', [PI_CONFIG, RF_DETR])
def test_without_stage_nothing_changes(name, source):
    profile = recognition(source)
    assert peer()['camera_profile'](profile, name) == {'recognition': detectors_of(profile)}


@pytest.mark.parametrize('stage,rate', [(1, 2.), (2, 5.), (3, 5.)])
def test_rfdetr_keeps_its_weights(stage, rate):
    """RF-DETR에는 NCNN 가중치와 YOLO 입력 크기를 넣지 않는다. 발행 주기만 단계에 따른다."""
    profile = recognition(RF_DETR, headless_stage=stage)
    original = copy.deepcopy(detectors_of(profile))
    assert original['ppe_detector']['backend'] == 'rfdetr'
    select = peer()['camera_profile']
    assert select(profile, CHASSIS) == {'recognition': original, 'publish_rate_hz': rate}
    assert select(profile, CCTV) == {'recognition': original, 'publish_rate_hz': 5.}


@pytest.mark.parametrize('name', [CHASSIS, CCTV])
@pytest.mark.parametrize('stage', [0, 4, -1, True, False, 1.0, '1', '', [1]])
def test_invalid_stage_is_refused(name, stage):
    with pytest.raises(ValueError, match='invalid headless stage'):
        peer()['camera_profile'](recognition(headless_stage=stage), name)


@pytest.mark.parametrize('stage', [None, 1, 2, 3])
def test_stack_passes_profile_to_both_cameras(monkeypatch, tmp_path, stage):
    """생성한 recognition.yaml이 launch를 거쳐 두 카메라 노드의 마지막 설정까지 전달된다."""
    setup = peer()
    from launch import LaunchContext
    path = PI_CONFIG
    if stage:
        assert generate('--stage', stage, '--out', tmp_path/'p').returncode == 0
        path = tmp_path/'p/recognition.yaml'
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'CYCLONEDDS_URI',
                'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_LOCALHOST_ONLY'):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '153')
    nodes = {}
    real = setup['stack'].__globals__['Node']

    def record(**kwargs):
        if kwargs.get('package') == 'robot_perception':
            nodes[kwargs['name']] = kwargs['parameters']
        return real(**kwargs)

    monkeypatch.setitem(setup['stack'].__globals__, 'Node', record)
    context = LaunchContext()
    context.launch_configurations.update(
        sim_domain='153', sim_battery='false', ctm2_port='', no_d='true',
        mission_file=str(ROOT/'src/robot_mission/config/mission.gazebo.yaml'),
        recognition_file=str(path))
    setup['stack'](context)
    assert set(nodes) == {CHASSIS, CCTV}
    for name, params in nodes.items():
        rate = {} if not stage else {
            'publish_rate_hz': 2. if (name, stage) == (CHASSIS, 1) else 5.}
        merged = {k: v for p in params[1:] for k, v in p.items()}
        assert {k: merged[k] for k in merged if k == 'publish_rate_hz'} == rate
        weights = merged['recognition']['ppe_detector']['weights']
        assert (weights == SMALL) == bool(stage and name == CHASSIS)
        assert merged['recognition.enabled'] is True and merged['use_sim_time'] is True
