"""
로컬 모델 비교에 더하는 입력 8건. p0_benchmark.cases() 와 같은 필드이고 겹치는 입력은 없다.

기대 답은 넣지 않는다. P0 에서 임무 노드가 만들 수 있는 조합만 골랐다: 임무가 열려 있으면
후보를 넘기지 않고, CCTV 가 끊기면 후보가 없다. 상황 선택은 C 임의, 다른 파트 미합의.
"""


def cases():
    """모델에 줄 상태 8건 (네트워크·모델 호출 없음)."""
    return [
        {'internet_ok': bool(net), 'cctv_ok': bool(camera), 'at_base': bool(base),
         'has_mission': bool(mission), 'has_candidate': bool(candidate), 'phase': phase}
        for net, camera, base, mission, candidate, phase in [
            (1, 1, 1, 1, 0, 'moving'),         # 임무 중인데 대기점 반경 안 (출발 직후, 복귀 끝)
            (0, 1, 0, 0, 1, 'none'),           # 임무 없이 대기점 밖, 후보가 보이고 인터넷만 끊김
            (1, 0, 0, 0, 0, 'none'),           # 임무 없이 대기점 밖, CCTV 만 끊김
            (1, 0, 0, 1, 0, 'operator_wait'),  # 수령 대기 중 CCTV 만 끊겨 운영자 대기로 바뀜
            (1, 0, 1, 1, 0, 'halting'),        # 출발 직후 CCTV 만 끊겨 정지를 확인하는 중
            (0, 0, 0, 1, 0, 'receipt'),        # 수령 대기 중 인터넷과 CCTV 가 함께 끊긴 순간
            (0, 0, 1, 0, 0, 'none'),           # 대기점에서 쉬는 중 둘 다 끊김
            (0, 0, 0, 0, 0, 'none'),           # 임무 없이 대기점 밖에서 둘 다 끊김
        ]
    ]
