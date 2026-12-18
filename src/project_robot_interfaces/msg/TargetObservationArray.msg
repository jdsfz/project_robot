# 한 프레임(또는 한 처리 주기)의 대상 관측 목록 (초안 v0.1, B·C 합의 전)
# 토픽 후보: /perception/observations

# stamp: 영상 촬영 시각(처리 완료 시각이 아님), frame_id: 위치 좌표계 (지도 위치는 map)
std_msgs/Header header

# 영상 입력원 식별자
string camera_id
# 입력 재연결·트래커 초기화·B 노드 재시작마다 바뀌는 세션 식별자. track_id는 이 세션 안에서만 유효
# 형식(B 구현): <camera_id>-<시작마다 정하는 꼬리표>-s<번호>. 값은 통째로 비교하고 쪼개서 쓰지 않는다
string session_id

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_CAMERA_OK=1
uint8 SOURCE_STALE=2
uint8 SOURCE_DISCONNECTED=3
uint8 SOURCE_INVALID=4
uint8 source_status

# source_status가 CAMERA_OK가 아니면 비어 있다.
# CAMERA_OK에서 비어 있으면 "정상 영상에서 대상 미검출"을 뜻한다.
TargetObservation[] observations
