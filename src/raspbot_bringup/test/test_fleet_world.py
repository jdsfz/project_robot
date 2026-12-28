"""로봇 여러 대 월드·브리지 만들기 시험 (실제 교실 월드 파일 사용)."""
from pathlib import Path
import xml.etree.ElementTree as ET

from raspbot_bringup.fleet_world import fleet_bridge, fleet_world
from raspbot_bringup.sim_helmet import names
import yaml

REPO = Path(__file__).resolve().parents[3]
STARTS = {'r1': (0.0, -3.2, 1.57), 'r2': (0.7, -3.2, 1.57)}


def test_world_and_bridge_use_separate_topics():
    sdf = (REPO / 'simulation/examples/classroom/classroom.sdf').read_text()
    world = ET.fromstring(fleet_world(sdf, STARTS, '/abs/models')).find('world')
    models = {m.get('name'): m for m in world.findall('model')}
    assert 'raspbot' not in models and 'cctv' in models
    gz_topics = {}
    for name in STARTS:
        assert models[name].findall('.//collision')            # 부딪히려면 충돌 형상이 있어야 함
        assert models[name].find('.//sensor[@name="lidar"]') is None
        gz_topics[name] = {e.text for e in models[name].iter()
                           if e.tag == 'topic' or e.tag.endswith('_topic')}
        assert all(t.startswith(f'/{name}/') for t in gz_topics[name])
        # 실은 안전모가 다른 로봇에 붙지 않게 이름·토픽이 로봇마다 다르고 sim_helmet 과 같아야 함
        joint = models[name].find('.//child_model/..')
        assert names(name) == tuple(
            joint.find(t).text for t in ('child_model', 'attach_topic', 'detach_topic'))
        # 대기 구역은 로봇마다 하나, 시작 위치와 같은 자리
        area = models[f'standby_area_{name}'].find('pose').text.split()
        assert area[:2] == models[name].find('pose').text.split()[:2]
    assert 'standby_area' not in models
    assert models['r2'].find('pose').text.startswith('0.7 -3.2')

    shared = yaml.safe_load((REPO / 'src/raspbot_bringup/config/bridge.yaml').read_text())
    bridge = fleet_bridge(shared, STARTS)
    ros = [b['ros_topic_name'] for b in bridge]
    assert len(ros) == len(set(ros)) and '/cmd_vel_safe' not in ros and '/clock' in ros
    for name in STARTS:
        assert f'/{name}/cmd_vel' in gz_topics[name]
        # 카메라 정보는 Gazebo 가 영상 토픽 옆에 자동으로 만들고, tf 는 모델 이름을 따름
        used = {b['gz_topic_name'] for b in bridge if b['gz_topic_name'].startswith(f'/{name}/')}
        assert used - gz_topics[name] <= {f'/{name}/camera/camera_info'}
