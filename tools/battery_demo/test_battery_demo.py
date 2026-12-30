"""배터리 상황 시연의 판단 규칙 시험 (ROS 없이)."""
import json
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from battery_demo import (body_gap, can_take, charged_enough, farther,  # noqa: E402,I100
                          is_broken, next_to_charge, paths_meet, PEOPLE, pick, required,
                          sim_speed, stop_pose)
from label_view import draw_labels, NOT_WORN, WORN  # noqa: E402,I100
from run_all import row  # noqa: E402,I100

NEAR = {'r1': 1.8, 'r2': 1.1}


def test_required_adds_waiting():
    assert required(0) == 37.0
    assert required(1) > required(0)


@pytest.mark.parametrize('level, idle, rule, want', [
    ({'r1': 80, 'r2': 80}, ['r1', 'r2'], True, 'r2'),       # 가까운 로봇
    ({'r1': 80, 'r2': 14}, ['r1', 'r2'], True, 'r1'),       # 가까워도 모자라면 다른 로봇
    ({'r1': 80, 'r2': 14}, ['r1', 'r2'], False, 'r2'),      # 규칙이 없으면 그냥 감
    ({'r1': 37, 'r2': 36.9}, ['r1', 'r2'], True, 'r1'),     # 경계값
    ({'r1': 30, 'r2': 14}, ['r1', 'r2'], True, None),
    ({'r1': 80, 'r2': 80}, [], True, None),
    ({'r1': math.nan, 'r2': 14}, ['r1', 'r2'], True, None),  # 배터리를 모르면 안 보냄
])
def test_pick(level, idle, rule, want):
    assert pick(level, idle, NEAR, 0, rule) == want


def test_lowest_charges_first():
    assert next_to_charge({'r1': 30, 'r2': 14}, ['r1', 'r2']) == 'r2'
    assert next_to_charge({'r1': 30, 'r2': 14}, ['r1']) == 'r1'
    assert next_to_charge({'r1': 80, 'r2': 80}, ['r1', 'r2']) is None


def test_robot_heading_home_can_take_a_job():
    home, charge, shelf = ('집', 0), ('충전', 0), ('선반', 0)
    assert can_take({'r1': [], 'r2': [home]}) == ['r1', 'r2']
    assert can_take({'r1': [charge, home], 'r2': [shelf, home]}) == []      # 충전·전달 중에는 안 받음


def test_stop_pose_faces_person_from_the_aisle():
    for x, y in PEOPLE.values():
        sx, sy, yaw = stop_pose(x, y)
        assert abs(sy - y) < 0.05 and 0.4 < abs(x - sx) < 1.0
        assert math.cos(yaw) * (x - sx) > 0


def test_far_or_blocked_robot_needs_more():
    assert farther((0.0, -3.54), [], 6.0) < 0.1                         # 집에서는 정해 둔 37 % 그대로
    far = {'r2': farther((-1.225, 2.3), [], 6.0)}
    assert pick({'r2': 38.7}, ['r2'], NEAR, 0, more=far) is None        # 12-29: 받았다가 충전 앞에서 꺼짐
    assert next_to_charge({'r2': 38.7}, ['r2'], far) == 'r2'
    full = farther((-2.0, -3.455), ['r1'], 6.0)                         # 충전을 마치면 막혀 있어도 받음
    assert pick({'r2': 80.0}, ['r2'], NEAR, 1, more={'r2': full}) == 'r2'


def test_body_gap_uses_heading():
    up = math.pi / 2
    assert abs(body_gap((0, 0, 0), (0.3, 0, 0)) - 0.09) < 1e-9          # 앞뒤로
    assert abs(body_gap((0, 0, up), (0.3, 0, up)) - 0.134) < 1e-9       # 나란히
    assert body_gap((0, 0, 0), (0.18, 0.05, 0.7)) == 0.0                # 닿음


def test_stop_pose_beside_a_broken_robot():
    x, y = PEOPLE['worker4_no_helmet']
    usual = stop_pose(x, y)
    assert stop_pose(x, y, [(1.225, -1.3)]) == usual            # 멀리서 고장나면 원래 자리
    for dy in (-0.1, 0.1):
        broken = (usual[0], usual[1] + dy)
        sx, sy, yaw = stop_pose(x, y, [broken])
        assert math.dist((sx, sy), broken) >= 0.6 and math.dist((sx, sy), (x, y)) < 1.0
        assert abs(math.atan2(y - sy, x - sx) - yaw) < 1e-6


def test_second_robot_waits_only_while_paths_meet():
    shelf, dock, r1, r2 = (1.8, -3.25), (-2.0, -3.46), (0.0, -3.54), (0.7, -3.54)
    assert paths_meet((r2, dock), (r1, shelf))              # 상황 5: 마주 보고 출발
    assert not paths_meet((r2, dock), ((1.4, -3.3), shelf))  # r1 이 지나간 뒤
    assert not paths_meet((r1, dock), (shelf, (1.225, 0.96)))


def test_video_captions():
    from record import battery_at, caption
    assert caption('CCTV 인식: 안전모 미착용 track1 (1.7, 0.86), 실제 w') == 'CCTV: 안전모 미착용자 발견'
    assert caption('r1 출동 → track1 (필요 37%)') == '로봇 출동 → 미착용자 (필요 37%)'
    assert caption('r1 안전모 전달 (track1)') == '로봇 안전모 전달'
    assert caption('CCTV 확인: track1 안전모 착용') == 'CCTV: 안전모 착용 확인'
    events = [{'wall': 10.0, 'battery': {'r1': 20.0}}, {'wall': 20.0, 'battery': {'r1': 80.0}}]
    assert [battery_at(events, w) for w in (5.0, 15.0, 25.0)] == [20.0, 50.0, 80.0]


def test_camera_follows_robot_without_flicker():
    from record import shot_for
    route = [((0.0, -3.2), 'back'), ((-1.9, -3.4), 'dock'), ((1.8, -3.25), 'shelf'),
             ((1.4, -2.6), 'leave'), ((1.225, -1.0), 'aisle'), ((1.225, 0.96), 'person')]
    now = 'back'
    for (x, y), want in route:
        now = shot_for(x, y, now)
        assert now == want
    assert shot_for(1.225, 0.70, 'aisle') == 'person'
    assert shot_for(1.225, 0.60, 'person') == 'person'      # 경계에서 바로 되돌아가지 않음


def test_simultaneous_events_are_all_shown():
    from record import spread
    assert spread([(5, 'a'), (80, 'CCTV'), (80, '보관'), (200, 'b')]) == {
        5: 'a', 80: 'CCTV', 120: '보관', 200: 'b'}


def test_sim_speed():
    assert sim_speed([(10.0, 100.0), (15.0, 110.0)]) == 0.5
    assert sim_speed([]) is None and sim_speed([(1.0, 1.0)]) is None


def test_result_row():
    r = {'as_expected': True, 'rule': True, 'delivered': 1, 'wanted': 1, 'seconds': 99.6,
         'dead': ['r2'], 'lowest': {'r2': 6.0, 'r1': 50.0}, 'retries': 0, 'gap_m': 0.2,
         'sim_speed': 0.98}
    good = row(11, r)
    assert '| 예상대로 | 1/1 | 100초 | r2 | 50.0% / 6.0% | 0 | 20.0 cm | 0.98배 |' in good
    assert '예상과 다름' in row(11, dict(r, as_expected=False, gap_m=None, sim_speed=None))
    assert '실행 오류' in row(11, None) and row(11, None).count('|') == good.count('|')


def test_labels_are_drawn_on_people_only():
    from PIL import Image
    image = Image.new('RGB', (300, 200))
    draw_labels(image, [(1, NOT_WORN, (10, 50, 40, 100)), (2, WORN, (110, 50, 40, 100)),
                        (3, 9, (210, 50, 40, 100)), (4, NOT_WORN, (0, 0, 0, 0))])
    red, green, gray = (image.getpixel((x, 100)) for x in (10, 110, 210))
    assert red[0] > 200 > green[1] > green[0]
    assert len(set(gray)) == 1 and gray[0]          # 모르는 상태는 '확인 중'
    assert image.getpixel((0, 0)) == (0, 0, 0)      # 박스가 없는 사람은 안 그림


def test_operator_estop_is_not_a_breakdown():
    assert not is_broken(50, True, False)           # 사람이 누른 비상 정지
    assert is_broken(50, True, True)                # 고장 흉내
    assert not is_broken(50, False, True)           # 고장 신호를 냈지만 아직 안 섬
    assert is_broken(0, False, False)


def test_charges_to_full_when_nothing_to_do():
    assert not charged_enough(95, [])
    assert charged_enough(100.0, []) and charged_enough(99.99999, [])
    assert charged_enough(80, ['worker2']) and not charged_enough(79, ['worker2'])


def test_film_follows_the_recorded_run(tmp_path):
    """촬영용 재생: 위치는 잇되 안전모를 옮긴 순간은 안 잇고, 사라진 때 작업자가 쓴 것으로 봄."""
    import film
    park = [20.0, 20.0, 0.0, 0, 0, 0, 1]
    rows = []
    for i in range(101):
        t = i / 10
        hat = [t, 0, 0.1, 0, 0, 0, 1] if t < 6 else park
        rows.append([t, 100 + 2 * t, {'r1': [t, 0, 0, 0, 0, 0, 1], 'r2': park,
                                      'carried_helmet_r1': hat, 'carried_helmet_r2': park}])
    (tmp_path / 'poses.jsonl').write_text('\n'.join(map(json.dumps, rows)))
    texts = [(0, '준비됨'), (1, 'CCTV 인식: 안전모 미착용 track3 (1, 1), 실제 worker4_no_helmet, 위치'),
             (8, 'r1 안전모 전달 (track3)'), (9, '대기 중 track3 가 안전모를 벗음 (시뮬에서 벗김)')]
    (tmp_path / 'scene10.json').write_text(json.dumps({'events': [
        {'wall': 100 + 2 * t, 'text': text, 'battery': {}} for t, text in texts]}))
    run = film.Run(tmp_path)
    assert run.at('r1', 2.05)[0] == pytest.approx(2.05)
    assert run.at('carried_helmet_r1', 5.95)[0] < 6
    assert run.hats['worker4_no_helmet'] == [[6.0, 9.0]]
