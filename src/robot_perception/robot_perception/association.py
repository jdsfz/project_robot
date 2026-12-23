"""
사람-안전모 연결과 사람별 안전모 판정 (ROS·모델 불필요).

입력은 한 프레임의 사람 검출(person)과 머리 검출(head·helmet)이다.
머리 하나하나를 어느 사람의 머리인지 정하고, 사람마다 안전모 상태를
WORN / NOT_WORN / UNKNOWN 중 하나로 정한다 (상세설계서 6.1·6.2절).

머리의 후보 사람
  머리 박스 중심이 사람 박스 가로 범위 안에 있고, 세로로는 사람 박스 위쪽
  head_top_ratio 비율 안에 있어야 한다. 사람 박스 위로 조금 튀어나온 머리는
  머리 높이의 head_above_tolerance 배까지 허용한다.

연결
  후보가 하나면 그 사람에 붙인다. 후보가 여럿이면 '머리가 사람 박스 위쪽
  가운데에 얼마나 잘 맞는지' 점수를 비교해, 1등과 2등의 차이가
  ambiguity_margin 이상일 때만 1등에 붙인다.
  사람 한 명의 머리는 하나이므로, 이미 자기 머리가 분명히 붙은 사람은
  다른 머리의 후보에서 뺀 뒤 다시 정한다 (겹쳐 선 두 사람이 각자 머리가
  보이는 경우). 더 바뀌지 않을 때까지 되풀이한다.
  그래도 정해지지 않은 머리는 아무에게도 붙이지 않고, 남은 후보 모두를
  모호(ambiguous_association)로 표시한다. 잘못된 사람에게 붙이느니
  판정 불가로 둔다 (6.2절 5번).

사람별 판정 (앞의 조건이 우선)
  ambiguous_association  모호한 머리의 후보였거나, 머리가 둘 이상 붙음
  low_resolution         붙은 머리가 min_head_px보다 작음, 또는 머리 없이
                         사람 박스 높이가 min_person_px보다 작음
  out_of_view            사람 박스나 붙은 머리 박스의 위쪽이 화면 위 경계에 닿고
                         머리가 없거나 helmet임 (잘린 머리를 WORN으로 확정하지 않음.
                         head면 NOT_WORN 그대로)
  occluded               머리 없음 (그 밖)
  WORN / NOT_WORN        머리 하나: helmet이면 WORN, head면 NOT_WORN.
                         신뢰도는 머리 검출 점수

사유 문자열은 라벨 규칙 7번·PpeState.reason과 같다 (상세설계서 10장).
1차 범위 밖 품목(vest·gloves)은 NOT_IN_SCOPE로 따로 채운다.
임계값은 config/perception.yaml에서 받는다 (코드 상수 금지, 6.3절).
"""

from dataclasses import dataclass, field

# PpeState 상수와 같은 값
UNKNOWN = 0
WORN = 1
NOT_WORN = 2

STATE_NAMES = {UNKNOWN: 'UNKNOWN', WORN: 'WORN', NOT_WORN: 'NOT_WORN'}

# 판정 불가 사유 (상세설계서 10장 라벨 규칙 7번)
OUT_OF_VIEW = 'out_of_view'
OCCLUDED = 'occluded'
AMBIGUOUS = 'ambiguous_association'
LOW_RESOLUTION = 'low_resolution'
NOT_IN_SCOPE = 'not_in_scope'

HEAD_CLASSES = {'head': NOT_WORN, 'helmet': WORN}


@dataclass
class Detection:
    """검출 하나. box는 영상 픽셀 (x1, y1, x2, y2)."""

    label: str
    score: float
    box: tuple

    @property
    def width(self):
        return self.box[2] - self.box[0]

    @property
    def height(self):
        return self.box[3] - self.box[1]

    @property
    def center(self):
        return ((self.box[0] + self.box[2]) / 2,
                (self.box[1] + self.box[3]) / 2)


@dataclass
class AssociationConfig:
    """연결·판정 임계값. 값은 YAML에서 받는다."""

    head_top_ratio: float = 0.35
    head_above_tolerance: float = 0.5
    ambiguity_margin: float = 0.15
    min_head_px: float = 0.0          # 0이면 검사 안 함
    min_person_px: float = 0.0        # 0이면 검사 안 함
    top_edge_px: float = 2.0


@dataclass
class PpeResult:
    """품목 하나의 판정. PpeState와 같은 뜻."""

    state: int = UNKNOWN
    confidence: float = 0.0
    reason: str = ''


@dataclass
class PersonResult:
    """사람 한 명의 판정 결과."""

    person: Detection
    helmet: PpeResult
    head: Detection = None            # 붙은 머리 (모호하거나 없으면 None)
    candidate_heads: list = field(default_factory=list)  # 모호해서 못 붙인 머리


@dataclass
class FrameResult:
    """한 프레임의 판정 결과."""

    people: list
    unassigned_heads: list            # 어느 사람에도 붙지 않은 머리
    ambiguous_heads: list             # 그중 후보가 여럿이라 모호했던 머리


def not_in_scope():
    """1차 범위 밖 품목(vest·gloves)의 판정."""
    return PpeResult(UNKNOWN, 0.0, NOT_IN_SCOPE)


def fit_score(head, person, cfg):
    """
    머리가 사람 박스 위쪽 가운데에 맞는 정도. 후보가 아니면 None.

    1.0이 가장 잘 맞고, 가로 중심에서 멀어지거나 위쪽 영역 아래로
    내려갈수록 줄어든다.
    """
    hx, hy = head.center
    px1, py1, px2, _ = person.box
    if person.width <= 0 or person.height <= 0:
        return None
    if not px1 <= hx <= px2:
        return None
    top_zone = cfg.head_top_ratio * person.height
    if not (py1 - cfg.head_above_tolerance * head.height
            <= hy <= py1 + top_zone):
        return None
    dx = abs(hx - (px1 + px2) / 2) / (person.width / 2)
    dy = max(0.0, hy - py1) / top_zone if top_zone > 0 else 0.0
    return 1.0 - 0.5 * (dx + dy)


def associate(persons, heads, cfg):
    """사람·머리 검출로 사람별 안전모 판정을 만든다."""
    people = [PersonResult(p, PpeResult()) for p in persons]
    assigned = [[] for _ in persons]
    unassigned = []
    pending = []                      # (머리, [(점수, 사람 번호)])

    for head in heads:
        if head.label not in HEAD_CLASSES:
            continue
        scored = [(s, i) for i, p in enumerate(persons)
                  for s in [fit_score(head, p, cfg)] if s is not None]
        if scored:
            pending.append((head, scored))
        else:
            unassigned.append(head)

    # 후보가 하나뿐인 머리를 먼저 붙이고, 더 붙일 게 없을 때만 점수 차로
    # 정한다. 점수 차로 하나를 붙이면 다시 후보 하나뿐인 머리부터 본다.
    use_margin = False
    while pending:
        changed = False
        rest = []
        for head, scored in pending:
            free = [t for t in scored if not assigned[t[1]]]
            if len(scored) > 1 and not free:
                # 후보 모두 자기 머리가 있음 → 남는 머리
                unassigned.append(head)
                changed = True
                continue
            cand = sorted(free if len(scored) > 1 else scored,
                          key=lambda t: t[0], reverse=True)
            clear = (len(cand) == 1 or (
                use_margin
                and cand[0][0] - cand[1][0] >= cfg.ambiguity_margin))
            if clear and not changed:
                assigned[cand[0][1]].append(head)
                changed = True
            else:
                rest.append((head, scored))
        pending = rest
        if changed:
            use_margin = False
        elif not use_margin:
            use_margin = True
        else:
            break
    pending = [(h, [t for t in sc if not assigned[t[1]]] or sc)
               for h, sc in pending]

    ambiguous_people = set()
    for head, cand in pending:
        unassigned.append(head)
        for _, i in cand:
            ambiguous_people.add(i)
            people[i].candidate_heads.append(head)

    for i, r in enumerate(people):
        if len(assigned[i]) > 1:
            r.candidate_heads.extend(assigned[i])
        elif assigned[i] and i not in ambiguous_people:
            r.head = assigned[i][0]
        ambiguous = i in ambiguous_people or len(assigned[i]) > 1
        r.helmet = _judge(r, ambiguous, cfg)
    return FrameResult(people, unassigned, [h for h, _ in pending])


def _judge(r, ambiguous, cfg):
    if ambiguous:
        return PpeResult(UNKNOWN, 0.0, AMBIGUOUS)
    if r.head is not None:
        # 머리나 사람 박스 위가 화면 위 끝에 닿으면 머리가 잘렸을 수 있다.
        # 모델이 잘린 머리를 helmet으로 불러도 착용으로 확정하지 않는다
        # (미착용자를 착용으로 보면 출동을 놓친다, 12-22 A·C 요청).
        # head는 그대로 NOT_WORN: 머리가 다 보이는데 박스만 끝에 닿는 거리가 있다 (12-23).
        if (HEAD_CLASSES[r.head.label] == WORN
                and (r.head.box[1] <= cfg.top_edge_px
                     or r.person.box[1] <= cfg.top_edge_px)):
            return PpeResult(UNKNOWN, 0.0, OUT_OF_VIEW)
        if cfg.min_head_px > 0 and min(r.head.width,
                                       r.head.height) < cfg.min_head_px:
            return PpeResult(UNKNOWN, 0.0, LOW_RESOLUTION)
        return PpeResult(HEAD_CLASSES[r.head.label], float(r.head.score), '')
    if cfg.min_person_px > 0 and r.person.height < cfg.min_person_px:
        return PpeResult(UNKNOWN, 0.0, LOW_RESOLUTION)
    if r.person.box[1] <= cfg.top_edge_px:
        return PpeResult(UNKNOWN, 0.0, OUT_OF_VIEW)
    return PpeResult(UNKNOWN, 0.0, OCCLUDED)
