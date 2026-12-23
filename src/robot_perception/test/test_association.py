"""사람-안전모 연결·판정 시험 (ROS·모델 불필요)."""

from robot_perception.association import (
    AMBIGUOUS, associate, AssociationConfig, Detection, LOW_RESOLUTION,
    NOT_IN_SCOPE, not_in_scope, NOT_WORN, OCCLUDED, OUT_OF_VIEW, UNKNOWN,
    WORN)


def person(x1, y1, x2, y2, score=0.9):
    return Detection('person', score, (x1, y1, x2, y2))


def head(cx, cy, size=30, label='helmet', score=0.8):
    h = size / 2
    return Detection(label, score, (cx - h, cy - h, cx + h, cy + h))


CFG = AssociationConfig()


def test_single_person_helmet_worn():
    r = associate([person(100, 50, 200, 400)], [head(150, 75)], CFG)
    p = r.people[0]
    assert p.helmet.state == WORN
    assert abs(p.helmet.confidence - 0.8) < 1e-6
    assert p.helmet.reason == ''
    assert r.unassigned_heads == []


def test_single_person_head_not_worn():
    r = associate([person(100, 50, 200, 400)],
                  [head(150, 75, label='head', score=0.7)], CFG)
    assert r.people[0].helmet.state == NOT_WORN


def test_two_people_side_by_side_each_get_own_head():
    persons = [person(100, 50, 200, 400), person(300, 60, 400, 410)]
    heads = [head(350, 85, label='head'), head(150, 75)]
    r = associate(persons, heads, CFG)
    assert [p.helmet.state for p in r.people] == [WORN, NOT_WORN]


def test_head_in_lower_body_is_not_attached():
    # 손에 든 안전모처럼 사람 박스 아래쪽에 있는 머리는 붙이지 않는다
    r = associate([person(100, 50, 200, 400)], [head(150, 300)], CFG)
    assert r.people[0].helmet.state == UNKNOWN
    assert r.people[0].helmet.reason == OCCLUDED
    assert len(r.unassigned_heads) == 1


def test_overlapping_people_ambiguous_head_marks_both_unknown():
    # 두 사람 박스가 거의 겹치고 머리가 가운데 → 누구 머리인지 모름
    persons = [person(100, 50, 220, 400), person(110, 55, 230, 405)]
    r = associate(persons, [head(165, 80, label='head')], CFG)
    for p in r.people:
        assert p.helmet.state == UNKNOWN
        assert p.helmet.reason == AMBIGUOUS
        assert p.head is None
    assert len(r.ambiguous_heads) == 1


def test_overlap_with_clear_winner_is_attached():
    # 겹치지만 머리가 한 사람의 위쪽 가운데에 분명히 맞음
    persons = [person(100, 50, 200, 400), person(120, 40, 320, 450)]
    r = associate(persons, [head(150, 70)], CFG)
    assert r.people[0].helmet.state == WORN
    assert r.people[1].helmet.reason == OCCLUDED


def test_two_heads_on_one_person_is_ambiguous():
    r = associate([person(100, 50, 200, 400)],
                  [head(130, 70), head(170, 70, label='head')], CFG)
    p = r.people[0]
    assert p.helmet.reason == AMBIGUOUS
    assert len(p.candidate_heads) == 2


def test_no_head_at_top_edge_is_out_of_view():
    r = associate([person(100, 0, 200, 400)], [], CFG)
    assert r.people[0].helmet.reason == OUT_OF_VIEW


def test_cut_helmet_at_top_edge_is_unknown():
    # 머리 윗부분이 화면 밖으로 잘림: 모델이 helmet이라 불러도 착용으로 확정하지 않는다
    r = associate([person(100, 0, 200, 400)], [head(150, 10)], CFG)
    p = r.people[0]
    assert p.helmet.state == UNKNOWN
    assert p.helmet.reason == OUT_OF_VIEW
    assert p.head is not None
    # 머리 박스만 위 끝에 닿아도 마찬가지
    r = associate([person(100, 3, 200, 400)], [head(150, 12, size=30)], CFG)
    assert r.people[0].helmet.reason == OUT_OF_VIEW


def test_bare_head_at_top_edge_stays_not_worn():
    r = associate([person(100, 0, 200, 400)],
                  [head(150, 10, label='head')], CFG)
    assert r.people[0].helmet.state == NOT_WORN


def test_head_below_top_edge_is_judged():
    r = associate([person(100, 20, 200, 400)], [head(150, 45)], CFG)
    assert r.people[0].helmet.state == WORN
    r = associate([person(100, 20, 200, 400)],
                  [head(150, 45, label='head')], CFG)
    assert r.people[0].helmet.state == NOT_WORN


def test_small_head_is_low_resolution_when_enabled():
    cfg = AssociationConfig(min_head_px=20)
    r = associate([person(100, 50, 200, 400)], [head(150, 70, size=12)], cfg)
    assert r.people[0].helmet.state == UNKNOWN
    assert r.people[0].helmet.reason == LOW_RESOLUTION
    # 기준 0(기본)이면 검사하지 않는다
    r = associate([person(100, 50, 200, 400)], [head(150, 70, size=12)], CFG)
    assert r.people[0].helmet.state == WORN


def test_small_person_without_head_is_low_resolution_when_enabled():
    cfg = AssociationConfig(min_person_px=80)
    r = associate([person(100, 50, 120, 110)], [], cfg)
    assert r.people[0].helmet.reason == LOW_RESOLUTION


def test_head_slightly_above_person_box_is_allowed():
    r = associate([person(100, 60, 200, 400)], [head(150, 55)], CFG)
    assert r.people[0].helmet.state == WORN


def test_unknown_labels_are_ignored():
    r = associate([person(100, 50, 200, 400)],
                  [Detection('vest', 0.9, (120, 150, 180, 250))], CFG)
    assert r.people[0].helmet.reason == OCCLUDED
    assert r.unassigned_heads == []


def test_not_in_scope():
    s = not_in_scope()
    assert (s.state, s.confidence, s.reason) == (UNKNOWN, 0.0, NOT_IN_SCOPE)


def test_overlapping_pair_each_with_own_head_is_resolved():
    # 005843 사례: 두 사람이 겹쳐 섬. 오른쪽 머리는 오른쪽 사람만의 후보,
    # 왼쪽 머리는 두 사람 모두의 후보 → 오른쪽 사람은 이미 머리가 있으므로
    # 왼쪽 머리는 왼쪽 사람의 것
    persons = [person(247, 101, 450, 340), person(319, 105, 543, 422)]
    heads = [head(408, 140, size=60, label='helmet'),
             head(455, 140, size=60, label='head')]
    r = associate(persons, heads, CFG)
    assert [p.helmet.state for p in r.people] == [WORN, NOT_WORN]
    assert r.ambiguous_heads == []


def test_extra_head_when_all_candidates_have_heads_is_unassigned():
    persons = [person(100, 50, 200, 400), person(150, 50, 250, 400)]
    heads = [head(150, 70), head(200, 70, label='head'),
             head(175, 75, size=20)]
    r = associate(persons, heads, CFG)
    assert [p.helmet.state for p in r.people] == [WORN, NOT_WORN]
    assert len(r.unassigned_heads) == 1
