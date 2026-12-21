# C 관제 전달(telemetry) 개요

> C 임의, 다른 파트 미합의 — 통합 시연용 잠정 구성입니다. A·B·D 코드는 고치지 않습니다.

## 무엇인가

- `robot_mission.telemetry_server` (C): A·B ROS 입력 5개를 C가 한곳에서 구독해 TCP로 넘깁니다.
  카메라 영상에는 B 관측(사람 박스·안전모 상태)을 그려 JPEG으로 보냅니다.
- `robot_mission.telemetry_console` (D 어댑터, C 소유): D `robot_console.ConsoleNode`를 상속만 해서
  위 5개 입력을 ROS 직접 구독 대신 C 텔레메트리 TCP로 받습니다. D 화면·웹 API는 그대로입니다.
- 기존 C 임무 TCP(`mission.launch.py`의 `d_tcp_port`, D `mission_link:=tcp`)는 바뀌지 않습니다.
- 예외: 비상 정지 켬·해제는 지금처럼 D가 A `/safety/estop`(Bool)에 직접 냅니다.

## 전달하는 5종류

| 종류 | C가 구독하는 토픽 | 형 | C 구독 QoS | TCP로 보내는 것 |
|---|---|---|---|---|
| 1 | `/camera/image_raw` | `sensor_msgs/Image` | RELIABLE, KEEP_LAST 1 | `CompressedImage` JPEG (B 관측을 그린 영상, 원래 header 그대로) |
| 2 | `/perception/observations` | `TargetObservationArray` | RELIABLE, KEEP_LAST 10 | 원문 그대로 (bbox 포함, 줄이지 않음) |
| 3 | `/odom` | `nav_msgs/Odometry` | depth 10 | 원문 |
| 4 | `/robot/status` | `RobotStatus` | RELIABLE, KEEP_LAST 10 | 원문 |
| 5 | `/safety/stop_reason` | `std_msgs/UInt8` | depth 10 | 원문 |

로봇은 r1 하나, 토픽 접두어 없음만 지원합니다.

## 전문 형식 (`telemetry_wire.py`)

- 머리 9바이트: `struct.Struct('!4sBI')` = 표식 `b'CTM1'`, 종류(1~5), 본문 길이(1..4194304)
- 본문: `rclpy.serialization.serialize_message`로 만든 CDR
- 수신: `recv_packet(sock) -> (kind, payload)`. 연결 끝 `EOFError`, 형식 오류 `ValueError`, 소켓 오류 `OSError`

## 한도·동작

- 주소 `127.0.0.1` 고정, 포트는 환경변수 `C_TELEMETRY_PORT` (기본 18766)
- 동시 손님 최대 4. 손님은 접속한 뒤 새로 들어온 값만 받습니다 (접속 전 값은 다시 보내지 않음). 그래서 접속 직후에는
  다음 메시지가 올 때까지 해당 항목이 '수신 전'으로 보일 수 있습니다.
- 손님마다 종류별 최신 1개만 보관합니다. 느린 손님 몫은 덮어써서 버리고, ROS 콜백은 소켓을 기다리지 않습니다.
- 한 패킷 보내기가 2초를 넘게 막히거나 손님이 끊기면 그 손님만 정리합니다 (보낼 것이 없을 때도 0.5초마다 확인).
- 영상 그리기는 별도 작업자 스레드에서 최신 영상 1장만 처리합니다. 그리는 동안 온 영상은 마지막 것만 남깁니다.
- 4194304바이트를 넘는 본문은 보내지 않고 `too_large`로 셉니다.
- 5초마다(값이 바뀐 때만) 로그: 받은 영상, 그린 영상, 건너뛴 영상, 실패, 그린 박스 수, 종류별 발행 수, 손님 수

## 빌드·실행 (예시)

```bash
source /opt/ros/jazzy/setup.bash
cd <작업공간>
colcon build --packages-select project_robot_interfaces robot_perception robot_console robot_mission
source install/setup.bash

# 1) C 임무 노드 (기존 C 임무 TCP)
ros2 launch robot_mission mission.launch.py env:=gazebo d_tcp_port:=<임무 포트>

# 2) C 텔레메트리 서버
C_TELEMETRY_PORT=18766 python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true

# 3) D 관제 (어댑터)
C_TELEMETRY_PORT=18766 python3 -m robot_mission.telemetry_console --ros-args \
    --params-file src/robot_console/config/console.yaml -p use_sim_time:=true \
    -p camera_transport:=compressed -p mission_link:=tcp \
    -p mission_tcp_port:=<임무 포트> -p http_port:=<웹 포트>
```

같은 PC에서 다른 사람과 겹치지 않게 `ROS_DOMAIN_ID`와 포트를 따로 정해 쓰세요.

## 호환 범위

- D 어댑터가 지원한다고 적어 둔 D `robot_console` 판은 bfcadb3·ea62ab8입니다 (`telemetry_console.py`의
  지원 목록). 그 뒤 D가 구독 구성이나 콜백 이름을 바꾸면 어댑터가 시작을 거부하므로 다시 맞춰야 합니다.
- 화면이 새 프레임을 기다려 받는 `GET /api/camera.jpg?robot=r1&after=N` (200 + `X-Frame-Seq`, 기한 안에
  없으면 204)은 D bfcadb3(원격 main)에만 있습니다. ea62ab8 D에는 `after`가 없어 마지막 영상만 받습니다.
  15 fps 영상 경로를 쓰려면 bfcadb3 이상의 D로 빌드하세요.
- `robot_console`(D)은 `robot_mission`의 필수 의존이 아닙니다. C만 설치한 환경에서도 `telemetry_server`와
  C 임무는 동작합니다. D 어댑터 `telemetry_console`을 쓸 때만 `robot_console`을 함께 빌드·설치하세요
  (없으면 어댑터 시작 때 import 오류).
- B 인식 노드는 원래 구독(BEST_EFFORT)을 그대로 씁니다. 카메라 RELIABLE depth 1은 C 텔레메트리 구독에만 적용됩니다.

## 시험

```bash
python3 -m pytest -q src/robot_mission/test/test_telemetry_server.py
```
