# 사람 한 명에 대한 관측 (초안 v0.1, B·C 합의 전)

# 한 번의 관측 결과 식별자 (camera_id/session_id/track_id/순번 조합)
string observation_id
# 카메라 세션 안에서만 유효한 임시 추적 ID. 실제 신원이 아님
uint32 track_id

uint8 TRACK_TRACKED=1
uint8 TRACK_TEMPORARILY_LOST=2
uint8 TRACK_EXPIRED=3
uint8 track_state

# 품목별 보호장구 상태
PpeState helmet
PpeState vest
PpeState gloves

# 영상 좌표의 사람 영역 (영상 좌표가 없으면 모두 0)
sensor_msgs/RegionOfInterest bbox
# 지면 위치. 좌표계는 배열 header.frame_id. position_valid=false이면 값을 사용하지 않는다
geometry_msgs/Point position
bool position_valid

# 이 트랙이 마지막으로 실제 관측된 촬영 시각
builtin_interfaces/Time last_seen
# 이 관측을 임무 판단에 쓸 수 있는 만료 시각
builtin_interfaces/Time valid_until

# 위험구역 관측 이벤트 (선택)
uint8 ZONE_NONE=0
uint8 ZONE_ENTERED=1
uint8 ZONE_INSIDE=2
uint8 ZONE_EXITED=3
uint8 zone_event
# 관련 구역 이름. 없으면 빈 문자열
string zone_id
