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
