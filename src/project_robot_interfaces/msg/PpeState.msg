# 보호장구 한 품목의 판정 결과 (초안 v0.1, B·C 합의 전)
# UNKNOWN(판정 불가)은 NOT_WORN(미착용)과 다르다. C는 UNKNOWN을 미착용으로 간주하지 않는다.

uint8 UNKNOWN=0
uint8 WORN=1
uint8 NOT_WORN=2

uint8 state
# 판정 신뢰도 0.0~1.0. 임계값은 파일럿 평가 후 합의. UNKNOWN이면 0.0
float32 confidence
# 판정 불가 사유 등 보조 설명 (예: occluded, low_resolution, track_lost). 없으면 빈 문자열
string reason

# 연속 관측으로 확정한 상태 (C-1 #5: C v0.5대로 B가 확정한다고 가정, 12-15 추가)
# 최근 시간 창의 판정 중 같은 상태가 정해진 비율 이상일 때만 WORN/NOT_WORN, 아니면 UNKNOWN.
# 트랙이 TRACKED가 아니거나 확정 전이면 UNKNOWN. 시간 창·비율은 perception.yaml tracking 절
uint8 confirmed_state
