# A → C·D 로봇 상태 (v0.1, 2026-12-18). 토픽 /robot/status, 5 Hz
# 이동 명령은 Nav2 표준 액션 /navigate_to_pose 로 받는다. 이 메시지는 그 진행 상황과 로봇 상태를 알린다.

std_msgs/Header header            # stamp = 상태를 만든 시각, frame_id = map

string session                    # robot_status 노드가 켜질 때마다 새로 정하는 ID. 바뀌면 A 가 다시 시작된 것

# 이동 상태 (가장 최근 /navigate_to_pose 목표 기준)
uint8 NAV_IDLE=0                  # 받은 목표 없음
uint8 NAV_MOVING=1
uint8 NAV_SUCCEEDED=2
uint8 NAV_FAILED=3                # 경로 없음, 막힘 등
uint8 NAV_CANCELED=4
uint8 nav_state
string goal_id                    # 그 목표의 UUID (16진수 32자). C 는 이것으로 임무 ID 와 대응시킨다

# 안전 계층 정지 사유 (raspbot_bringup/safety_monitor.py 와 같은 값)
uint8 STOP_NONE=0
uint8 STOP_CMD_TIMEOUT=1
uint8 STOP_ESTOP=2
uint8 STOP_OBSTACLE=3
uint8 STOP_SENSOR_LOST=4
uint8 stop_reason

bool pose_valid                   # false 면 pose 를 믿지 말 것 (위치 정보 끊김)
geometry_msgs/Pose pose           # map 기준 로봇 위치

float32 battery_percent           # 0~100, 모르면 NaN (시뮬은 모의 배터리)
bool charging
