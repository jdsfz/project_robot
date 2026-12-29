# C 관제 전달(telemetry) 개요

> C 임의, 다른 파트 미합의 — 통합 시연용 잠정 구성입니다. A·B·D 코드는 고치지 않습니다.

장비 기종과 상태를 확인하려면 [장비 식별과 상태 조회](DEVICE_IDENTITY.md)를 참고하세요. C 조회기를 직접 실행하거나 관제 시작 시 `devices:=true`를 지정합니다.

## 로컬 설치본 점검

워크스페이스 루트에서 ROS 환경과 `install/setup.bash`를 불러온 뒤 아래 명령을 실행합니다.

```bash
python3 src/robot_mission/tools/check_install.py
```

현재 Python에서 불러오는 C 모듈과 ROS가 찾은 C launch·YAML·JSON을 소스와 비교합니다. 누락·불일치 시 경로를 출력하고 종료 코드 1을 반환합니다.
이때 `colcon build --packages-select robot_mission && source install/setup.bash` 후 다시 확인합니다.
점검은 노드나 소켓을 열지 않으며 다른 패키지 버전과 실제 통신은 검사하지 않습니다.

별도 임무 노드의 `env=real` 설정에서 `d_tcp_enable=true`이면 YAML의 `d_tcp_port`도 1~65535여야 합니다.
기본 실물 설정은 임무 TCP가 꺼져 있습니다. 모의 노드에서 시험용 포트 0은 계속 사용할 수 있습니다.

## 판 두 가지

**기본은 CTM1**입니다. `C_TELEMETRY_VERSION=2`를 명시한 때만 **CTM2**(지도·CCTV·비상 정지·heartbeat)로 뜹니다.
아래에서 [CTM2 절](#ctm2-원격-pc용-확장-c_telemetry_version2) 밖의 「5종류」, 「r1 하나」, 「C를 거치지 않는 지도·비상 정지·CCTV」 설명은
**CTM1 기준**입니다. D 정식 수신기는 `input_link:=telemetry`와 `telemetry_version:=2`로 CTM2를 선택할 수 있습니다.
C 어댑터 `telemetry_console`은 r1 한 대를 지원합니다.

## 무엇인가

- `robot_mission.telemetry_server` (C): A·B ROS 입력 5개를 C가 한곳에서 구독해 TCP로 넘깁니다.
  카메라 영상은 그리기 없이 JPEG으로만 압축해 최대 15 fps로 보냅니다. C는 영상에 라벨·박스를 그리지 않습니다.
  라벨·박스는 D 화면이 B 관측 원문(종류 2)으로 표시합니다.
- `robot_mission.telemetry_console` (D 어댑터, C 소유): D `robot_console.ConsoleNode`를 상속만 해서
  위 5개 입력을 ROS 직접 구독 대신 C 텔레메트리 TCP로 받습니다. D 화면·웹 API는 그대로입니다.
- 기존 C 임무 TCP(`mission.launch.py`의 `d_tcp_port`, D `mission_link:=tcp`)는 바뀌지 않습니다.
- 예외: 비상 정지 켬·해제는 지금처럼 D가 A `/safety/estop`(Bool)에 직접 냅니다
  (로봇별 정지는 아래 「비상 정지 경로」).
- 예외: D #75(5601a73)의 지도 `/map`(`nav_msgs/OccupancyGrid`)은 C 텔레메트리 대상이 아니고 D가 직접 구독합니다.
  어댑터는 영상·관측·odom·상태·정지 사유 형식만 가로채므로 `/map`은 그대로 지나갑니다
  (D 5601a73으로 어댑터 노드를 만들면 직접 구독은 `/clock`, `/map` 두 개뿐).

## 전달하는 5종류

| 종류 | C가 구독하는 토픽 | 형 | C 구독 QoS | TCP로 보내는 것 |
|---|---|---|---|---|
| 1 | `/camera/image_raw` | `sensor_msgs/Image` | RELIABLE, KEEP_LAST 1 | `CompressedImage` JPEG (그리기 없음, 품질 80, 최대 15 fps, 원래 header 그대로) |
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
- 영상 압축은 별도 작업자 스레드에서 `robot_mission.telemetry_image.JpegEncoder(jpeg_quality=80).encode(image_msg)`로
  합니다. ROS 콜백과 다른 4종류 전달은 압축을 기다리지 않고, 손님마다 보내는 순서도 영상이 마지막입니다.
- **15 fps 격자 (C 임의, 다른 파트 미합의):** 단조 시계로 예정 시각 = 이전 예정 + 1/15 초. 보낸 시각이 아니라
  예정 시각에 더하므로 압축 시간이 쌓여 늦어지지 않습니다. 한 주기 넘게 늦으면 밀린 몫을 몰아 보내지 않고
  지금부터 다시 잡습니다(`resyncs`). 예정 전에 온 영상은 버리지 않고 예정 시각까지 기다렸다 보내므로,
  흔들리는(jitter) 15 Hz 카메라(A sim 카메라 15 Hz) 입력이 절반으로 줄지 않습니다. 기다리는 동안 새 영상이
  오면 최신 것만 보냅니다(`skipped`). 어느 1초 창에서도 16장 이하이고, 늦게 보낸 다음 장과의 간격은 1/15초보다
  짧을 수 있습니다.
- 같은 영상(header stamp·frame_id가 같음)은 다시 보내지 않습니다(`duplicates`). stamp가 0이면 가리지 않습니다.
- B 관측(종류 2)은 받은 그대로 직렬화해 보냅니다 (C가 고치거나 줄이지 않음).
- 4194304바이트를 넘는 본문은 보내지 않고 `too_large`로 셉니다.
- 5초마다(값이 바뀐 때만) 로그: 받은 영상, 압축한 영상, 덮인 영상, 같은 영상, 실패, 최근 fps, 격자 재설정 수,
  종류별 발행 수, 손님 수

## CTM2 (원격 PC용 확장, `C_TELEMETRY_VERSION=2`)

> C 임의. D-C4·D-C5 요청에 맞춘 C 구현이며 D 정식 수신기는 PR #146에서 CTM2 지원을 추가했습니다. PC 격리 모의만 했고
> 실물·SSH 터널은 확인하지 않았습니다.

| 환경 변수 | 기본 | 뜻 |
|---|---|---|
| `C_TELEMETRY_VERSION` | `1` | `2`면 CTM2. 그 밖의 값은 시작 거부 |
| `C_TELEMETRY_ROBOTS` | `r1` | `r1`: 실물 1대, 토픽 접두어 없음. `r1,r2`: **가상 시험 전용**, `/r1`·`/r2` 접두어 |

**머리 10바이트** `!4sBBI` = `b'CTM2'`, 종류, 로봇(0 공통, 1 r1, 2 r2), 본문 길이(한도 4194304). 본문은 CDR.

| 종류 | 토픽 | 로봇 | C 구독 QoS |
|---|---|---|---|
| 0 heartbeat | (본문 없음, 길이 0) | 0 | — |
| 1~5 | CTM1과 같은 5가지 (`{접두어}` 붙음) | 1·2 | CTM1과 같음 (카메라는 `camera_transport`) |
| 6 지도 | `/map` | 0 | RELIABLE, TRANSIENT_LOCAL, 1 |
| 7 CCTV 영상 | `/cctv/image_raw/compressed` (JPEG 그대로, 최대 15 fps) | 0 | BEST_EFFORT, 1 |
| 8 CCTV 관측 | `/perception/cctv/observations` | 0 | RELIABLE, 10 |
| 9 비상 정지 (받는 쪽 → C) | `{접두어}/safety/estop` 발행 | 0 | 발행 depth 10 |

- 9의 본문: 1바이트(0 해제, 1 켬) + ASCII 대상(빈 값 전체, `r1`, `r2`). 설정에 없는 대상은 내지 않습니다.
- 중계는 **받을 때마다 받은 값 그대로** 냅니다. 반복, 자동 해제, 시작·종료·끊김 때 발행은 하지 않습니다.
- 정지 요청 통계는 요청 단위입니다. 모든 대상에서 ROS 발행 호출이 성공하면 `delivered`, 하나라도 실패하면 `failed`를 한 번 셉니다.
  전체 요청에서 한 대상이 실패해도 남은 대상에 계속 발행하고 실패한 로봇 ID를 로그에 남깁니다.
  발행 연결부가 없거나 닫혔으면 `undelivered`, 잘못된 대상은 `rejected`, 중계 멈춤으로 폐기한 해제는 `late`입니다.
  **`delivered`만으로 정지를 확인할 수 없습니다.** D에서는 현재 연결에서 새로 받은 로봇별 `/safety/stop_reason`을 확인합니다.
- heartbeat는 보낼 것이 없을 때의 연결 확인입니다. D 제안 값(1 s 보냄, 3 s 무수신이면 끊김)은 잠정값입니다.
- 2대 구성의 관측은 `/r1`·`/r2` 접두어 토픽을 구독합니다. **B 인식 노드는 기본으로 접두어 없는 `/perception/observations`에
  냅니다.** 로봇별 `output_topic`을 주지 않으면 2대의 종류 2는 비어 있습니다.
- 코드: ROS 연결부 `telemetry_ros2.py`, 형식 `telemetry_wire.py`, 서버 `telemetry_server.py`.

### 다른 PC에서 SSH로 받기

```bash
# 로봇과 같은 망의 장비 (중계는 127.0.0.1 에만 엶)
C_TELEMETRY_VERSION=2 C_TELEMETRY_ROBOTS=r1 python3 -m robot_mission.telemetry_server \
    --ros-args -p camera_transport:=compressed
# 관제 PC, 터미널 1: 터널 (첫 줄은 자기 값으로 바꿈)
C_RELAY_SSH=user@relay-host
ssh -N -L 127.0.0.1:18766:127.0.0.1:18766 "$C_RELAY_SSH"
# 관제 PC, 터미널 2: C 어댑터 (r1 1대, D 화면)
C_TELEMETRY_VERSION=2 python3 -m robot_mission.telemetry_console --ros-args \
    --params-file src/robot_console/config/console.yaml -p camera_transport:=compressed \
    -p cctv_topic:=/cctv/image_raw/compressed -p cctv_transport:=compressed \
    -p cctv_observations_topic:=/perception/cctv/observations \
    -p mission_link:=tcp -p mission_tcp_port:=8765 -p http_port:=8080
```

- **`-p mission_link:=tcp`는 빼지 않습니다.** D 설정 기본값은 `mock`이고, 어댑터는 `tcp`가 아니면 시작을 거부합니다(종료 코드 2).
- **실물에서는 임무 포트(8765) 터널을 열지 않습니다.** 터널로 들어온 접속은 로봇에게 loopback으로 보여, 로봇 안에서만
  허용하려던 승인·재개 같은 명령이 원격에서 실행될 수 있습니다. 그래서 실물 구성에서 임무 칸은 「수신 전」이 정상입니다.
  관제 PC의 8765에 다른 모의 임무 노드가 떠 있으면 그 임무가 실물 화면에 붙으므로 끄거나 `mission_tcp_port`를 바꿉니다.
- 임무 상태까지 보려고 8765를 따로 터널로 여는 구성은 **PC 모의에서만** 씁니다.

**C 어댑터의 CTM2 (r1 1대만, 2대는 시작 거부)**

- 지도, CCTV 영상·인식 결과, heartbeat, 비상 정지를 모두 중계로 주고받습니다. CCTV 둘은 위 이름을 준 때만 화면에 보입니다.
- 비상 정지는 ROS로 직접 내지 않고 **중계로** 보냅니다. 보낼 수 없으면 503으로 거부합니다. 확인은 종류 5로만 합니다.
- **HTTP 200은 「이 PC의 소켓에 넘겼다」는 뜻뿐입니다.** 중계나 로봇이 받았다는 뜻이 아닙니다.
- **늦게 닿는 해제:** 해제가 SSH 버퍼에 들어간 뒤 망이 멈췄다가 풀리면 한참 뒤에 로봇에 닿을 수 있습니다. 중계는 자기
  읽기 루프가 2 s 이상 멈췄으면 그동안 쌓인 **해제를 버리고 연결을 끊습니다**(켬은 그대로 냄). 1 s 넘게 끝나지 않는
  정지 패킷도 넘기지 않고 끊습니다. 값은 잠정값입니다. 중계는 돌고 있는데 **터널·망 안에서 늦어진 것은 구분하지 못합니다**
  (전문에 보낸 시각이 없음).
  **터널만 멈춘 경우 늦은 해제가 로봇 쪽 토픽에 나가는 것을 PC의 가짜 프록시 시험에서 3회 중 3회 재현했습니다**
  (검토 결과, main 전달). 그래서 **실물의 원격 해제는 보류**합니다. 실물에서는 해제를 로봇 옆에서 합니다.
  **실물에 적용하기 전에 해제의 신선도 확인 방법(보낸 시각·순번·확인 응답 등)을 C·D·A가 합의해야 합니다.**
- **끊김과 「확인」 표시:** 연결이 끊겼거나 **지금 연결에서 새 종류 5를 아직 받지 못한 상태**면, 어댑터는 옛 정지 사유를
  쓰지 않습니다(`/api/state` 기준). 정지 사유 입력은 `ok` → `stale`(받은 적 없는 `never`는 그대로), 비상 정지 판정은 D가
  켬을 보내는 중이면 「미확인」(`unconfirmed`), 아니면 `none`입니다(`other`도 남기지 않음). `none`은 로봇이 정지 상태가
  아니라는 뜻이 **아닙니다.** 다시 접속해도 중계는 지난 값을 다시 보내지 않으므로 새 종류 5를 받아야 다시 판정합니다.
  단절 감지 자체는 늦을 수 있습니다(무수신 3 s). 켬 상태였다면 D의 1 s 반복은 다시 접속되면 이어집니다.
- 로봇 상태(종류 4) 안의 정지 사유는 D의 `robot_status` 기한(기본 2 s)까지 과거 값이 보일 수 있습니다. 비상 정지 확인 판정에는 쓰지 않습니다(판정은 종류 5만).
- **화면 문구 오표시:** D 화면·기록의 「비상 정지 … (로봇에 직접)」 문구는 D 코드 그대로라 이 경로에서는 사실과 다릅니다.
  실제로는 C 중계를 거칩니다. D 문구는 C가 고치지 않았습니다.
- 아래 「비상 정지 경로」의 「C를 거치지 않는다」는 CTM1 어댑터 설명입니다.

- **중계에는 인증이 없습니다.** 터널 끝이나 중계 장비의 포트에 닿는 사람은 정지 켬뿐 아니라 **해제**도 보낼 수 있습니다.
  Tailscale·LAN 주소에 직접 열지 않습니다.
- 원격 정지는 **보조 수단**입니다. 망·터널·중계에 기대며, 연결이 끊겨도 중계는 해제를 보내지 않습니다. A는 받은 마지막
  값을 기억하고 A를 재시작하면 False로 돌아갑니다. 현장 정지 수단과 `safety_monitor`가 우선입니다.
- C와 D의 기본값은 CTM1입니다. CTM2를 사용할 때 양쪽 설정을 함께 변경합니다.

## 빌드·실행 (예시)

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/project_robot"      # 자기 작업공간 경로로
colcon build --packages-select project_robot_interfaces raspbot_bringup robot_perception robot_console robot_mission
source install/setup.bash

# 1) C 임무 노드 (기존 C 임무 TCP)
ros2 launch robot_mission mission.launch.py env:=gazebo d_tcp_port:=8765

# 2) C 텔레메트리 서버
C_TELEMETRY_PORT=18766 python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true

# 3) D 관제 (어댑터)
C_TELEMETRY_PORT=18766 python3 -m robot_mission.telemetry_console --ros-args \
    --params-file src/robot_console/config/console.yaml -p use_sim_time:=true \
    -p camera_transport:=compressed -p mission_link:=tcp \
    -p mission_tcp_port:=8765 -p http_port:=8080
```

같은 PC에서 다른 사람과 겹치지 않게 `ROS_DOMAIN_ID`와 포트를 따로 정해 쓰세요.

## 실물 Pi 관제 (`pi_monitor.launch.py`)

> C 임의, 다른 파트 미합의. **실물 Pi에서는 아직 확인하지 않았습니다.** 통과해도 구동 허가가 아닙니다.

[DEC-012](../../docs/decisions/decision_log.md#L104)의 실물 구성은 AMR 한 대와 별도 CCTV입니다. `robot-pi`(Pi 5)는 센서·모터·비상 정지를, `sub-pi`(Pi 4)는 이동 연산을 맡습니다. 두 보드는 UTP로 연결되며 **같은 로봇 r1**에 속합니다. `cctv-pi`(Pi 4)는 고정 CCTV 영상을 발행합니다. CTM2의 가상 로봇 r2와 sub-pi는 서로 다른 개념입니다.

세 Pi 각각의 Tailscale 연결은 사용자가 시험했습니다. [장비별 검증 현황](DEVICE_IDENTITY.md#연결-및-검증-현황)에 기록한 대로 Tailscale을 통한 ROS 2 장비 보고와 실물 CTM2 수신은 미검증입니다.

`pi_monitor.launch.py`는 PC에서 기본적으로 C 중계와 D 화면을 띄웁니다. `devices:=true`를 지정하면 중계가 준비된 후 C 장비 조회기도 실행합니다. Pi 응답기, 모터·주행, 임무 노드, B 인식은 별도로 실행합니다. 장비 상태만 확인할 때는 `ros2 run robot_mission device_monitor`를 사용합니다.

이 launch의 C 중계는 **CTM1·r1**으로 고정되므로 셸의 `C_TELEMETRY_VERSION`과 `C_TELEMETRY_ROBOTS`를 무시합니다. D 설정은 기본 `telemetry_version: 1`을 유지하세요. CTM2를 쓰려면 C 중계를 별도로 실행하고 [D 정식 수신기](../robot_console/README.md#L215)에 `input_link:=telemetry telemetry_version:=2`를 지정합니다. 위 SSH 예시의 C 어댑터는 r1 비교용입니다.

| 입력 | 경로 |
|---|---|
| 로봇 카메라(`/camera/image_raw/compressed`)·B 관측·odom·상태·정지 사유 | C 중계 → D |
| CCTV `/cctv/image_raw/compressed`, CCTV 인식 결과 `/perception/cctv/observations` | D가 직접 구독 (`cctv:=false`면 끔) |
| 지도 `/map` | D가 직접 구독 |

**1. 빌드 (PC).** 옛 설치본이면 launch가 준비 시한(20초)을 넘겨 실패하므로 다시 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select project_robot_interfaces raspbot_bringup robot_perception robot_console robot_mission
source install/setup.bash
```

**2. 시작 전 확인**

- 직접 ROS 2 데이터를 주고받는 C PC와 각 Pi의 `ROS_DOMAIN_ID` 및 탐색 설정을 확인합니다. AMR 두 보드에서 사용한 도메인 40은 [B의 UTP 시험 기록](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md#L568)입니다.
- 같은 LAN에서 직접 탐색하는 예시는 `SUBNET`을 전제로 합니다. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 제한한 조회기는 다른 장비를 직접 탐색하지 못합니다. Tailscale 접속 여부와 별개로 각 Pi의 ROS 2 응답이 C에 도착하는지 확인합니다.
- 장비 상태 조회는 전용 ROS 토픽을 사용합니다. CTM 포트 18766의 SSH 터널만으로는 이 토픽을 전달할 수 없습니다. 조회를 위해 임무 제어 포트나 승인 범위를 변경하지 않습니다.
- Pi의 카메라·로봇 노드는 각 담당(A·B) 문서대로 먼저 띄웁니다.
- **Pi 5의 `raspbot_bringup real.launch.py`는 카메라를 기본으로 켭니다**(12-23 A 변경 #121, Pi에 `usb_cam` 필요). `mock:=true`이거나
  `camera:=false`이면 꺼지고 `/camera/image_raw/compressed`가 나오지 않습니다.
- **같은 launch가 모터 드라이버도 켭니다**(`mock` 기본값 `false`). 카메라나 연결만 확인하려고 띄우지 마세요. 띄우는 시점과 바퀴 안전
  조치는 A와 정합니다.

**3. Pi 입력 점검 (구독만 함)**

```bash
python3 tools/c_link_eval/pi_link_check.py --seconds 8              # --json, --no-cctv 선택
python3 tools/c_link_eval/pi_link_check.py --seconds 8 --include-observations   # B를 띄운 뒤
```

종료 코드 0은 모두 정상, 1은 누락·끊김·잘못된 값, 2는 실행할 수 없음입니다.

**4. B 인식 (다른 터미널, 필요할 때)**

```bash
ros2 launch robot_perception perception_all.launch.py profile:=real
```

`profile` 기본값은 `gazebo`이므로 `profile:=real`을 꼭 붙입니다.

**5. 관제**

```bash
ros2 launch robot_mission pi_monitor.launch.py        # http://127.0.0.1:8080/
```

| 인자 | 기본 | 뜻 |
|---|---|---|
| `http_port` | 8080 | D 화면 |
| `telemetry_port` | 18766 | C 중계 |
| `mission_port` | 8765 | 따로 띄운 C 임무 노드의 TCP 포트 |
| `cctv` | true | CCTV 영상·인식 결과 구독 |
| `devices` | false | 중계 준비 후 PC에서 C 장비 조회기 실행. Pi 응답기는 별도 |

주소는 모두 `127.0.0.1`이고 세 포트는 서로 달라야 합니다. D는 이 launch가 띄운 중계가 준비된 뒤에만 뜹니다. 포트가 이미 쓰이거나
중계 또는 D 화면이 먼저 끝나면 나머지도 끄고 종료 코드 1로 끝납니다.

끌 때는 launch 터미널에서 **Ctrl+C**를 씁니다. launch만 `kill`(SIGTERM)하면 중계와 화면이 남을 수 있습니다(12-23 PC 시험에서 확인).
남았으면 다음 실행이 포트 충돌로 실패하니 `ss -ltnp`로 찾아 끕니다.

**임무 연결.** 이 launch만으로는 임무 칸이 「수신 전 · 다시 접속 중」이며 정상입니다. 실물 설정(`mission.real.yaml`)은 값이 비어 있어
C 임무 노드가 시작을 거부하고, D용 TCP도 `d_tcp_enable: false`로 꺼져 있습니다. `tools/c_link_eval/real_preflight.py`를 통과하고 현장 확인이
끝나기 전에는 켜지 않습니다. 같은 PC에서 모의·Gazebo 임무 노드가 `mission_port`를 열고 있으면 **그 임무가 실물 화면에 붙으므로** 먼저 끄거나
포트를 바꿉니다.

**조작 주의.** 보기 전용 화면이 아닙니다.

- 비상 정지 **켬·해제는 C를 거치지 않고 A `/safety/estop`으로 바로 나갑니다.** 해제는 로봇 주변을 확인한 뒤에만 누릅니다.
- 화면의 비상 정지는 통신이 끊기면 전달되지 않습니다. 물리적인 정지 수단을 대신하지 않습니다.
- C 임무 노드가 연결되어 있으면 출동 승인·취소·모드 요청이 실제로 전달됩니다.
- CCTV는 화면 표시용입니다. **CCTV 인식 결과로 자동 출동하지 않습니다.** C 임무는 CCTV를 쓰지 않습니다.

## CCTV (선택, D-C3 #7)

기본은 꺼짐입니다. D 설정 `cctv_topic`을 주면 고정 CCTV **하나만** D가 직접 구독하고, 위 5개 입력은 그대로 C 텔레메트리로만
받습니다. 임시 구성이며 C 임의, D 합의 확정 전입니다.

```bash
  -p cctv_topic:=/cctv/image_raw -p cctv_transport:=raw          # 또는 /cctv/... 압축 토픽과 compressed
```

- 이름을 푼(remap 포함) 토픽이 `/cctv/` 아래가 아니면 웹을 띄우기 전에 시작을 거부합니다. 로봇 카메라(`/camera/...`)는 이 길로
  받을 수 없습니다.
- D의 CCTV 콜백과 `cctv_transport` 타입이 맞는 구독만 만듭니다. 그 밖의 A·B 직접 구독은 전과 같이 거부합니다.
- `/api/state`의 `telemetry.cctv_direct`에 직접 구독 중인 토픽이 나옵니다(꺼져 있으면 빈 값). C 텔레메트리가 끊겨도 CCTV는
  계속 보일 수 있으니, CCTV가 보인다고 다른 입력이 살아 있는 것은 아닙니다.
- raw CCTV는 압축 없이 D 노드로 들어옵니다. 같은 PC 시연용이며 원격 PC·Wi-Fi에서는 부하를 재지 않았습니다.
- 임무 이력(D-13)을 쓰려면 C의 `db_path`와 같은 절대 경로를 `-p mission_db_path:=`로 주세요. 어댑터는 이 값을 바꾸지 않고
  D가 그대로 씁니다. DB는 같은 PC의 파일이어야 합니다. `tools/demo_front/run.sh`는 실행마다 새 파일로 자동으로 넘깁니다.

## 비상 정지 경로 (D #137 로봇별 정지)

D #137(1980b2e, main d72d91b)이 비상 정지를 로봇별로 켜고 끌 수 있게 했습니다(`POST /api/estop`의 선택 값
`robot`, `set_estop(on, operator, t_recv, robot)`). C 어댑터 코드는 바꾸지 않았고, 어느 경로든 비상 정지는
C를 거치지 않고 D가 A에 직접 냅니다. 경로에 따라 달라지는 것은 아래와 같습니다.

| | C 어댑터 `telemetry_console` | D 직접 구독 `console_node` (`input_link: ros`) |
|---|---|---|
| 로봇 구성 | r1 하나, 접두어 없음만. 그 밖(2대, 다른 ID, 접두어)은 시작 거부 | 여러 대, 로봇별 접두어 (예: `/r1`, `/r2`) |
| A·B 입력 | C 텔레메트리 TCP (종류 1~5) | D가 ROS로 직접 구독 |
| A 확인에 쓰는 정지 사유 | 종류 5 (C가 TCP로 넘긴 `/safety/stop_reason`) | `{접두어}/safety/stop_reason` 직접 |
| 비상 정지가 나가는 곳 | `/safety/estop` 하나 | 로봇마다 `{접두어}/safety/estop` |
| `robot` 없음·`null` (전체) | `/safety/estop` | 모든 로봇 |
| `robot: "r1"` | 전체와 같은 `/safety/estop` | `/r1/safety/estop`만 |
| `robot: "r2"` | 400, 아무것도 내지 않음 | `/r2/safety/estop`만 |
| 그 밖의 `robot` 값 | 400, 아무것도 내지 않음 | 400, 아무것도 내지 않음 |
| C 임무 | `mission_link: tcp`로 연결 | 없음 (C 임무는 r1 하나만 다룹니다) |

- 어댑터에서는 로봇이 r1 하나라 「전체」와 「r1」이 같은 동작입니다. `/api/state.estop`의 `per_robot`에는 r1만,
  `robots`는 `['r1']`입니다. 화면도 1대 화면 그대로입니다(로봇별 줄은 2대 이상일 때만 나옵니다, D 몫).
- 로봇 2대의 로봇별 정지는 D 직접 구독 경로에만 있습니다. C 어댑터로는 2대를 띄울 수 없습니다
  (시작 거부, 웹 서버·비상 정지 발행자를 만들기 전에 끝남).
- D 자체의 `input_link: telemetry`(위 「실물 Pi 관제」)도 r1 하나만 받으므로 어댑터와 같은 쪽입니다.
  이 경로의 비상 정지는 이번에 따로 시험하지 않았습니다.

확인한 범위 (2026-12-28, `test_telemetry_console.py`, 이 PC 안 LOCALHOST 전용 ROS 도메인, 가짜 A):

- 어댑터: 대상 없음과 `r1`이 `/safety/estop` 하나로 나감(True 즉시, 1 s 반복, 해제는 False 한 번).
  `r2`·빈 값·문자열이 아닌 값은 노드 호출과 웹 API 모두 거부하고 어느 토픽에도 내지 않음.
  A 확인(`confirmed`·`other`·`none`)이 C 텔레메트리 종류 5로 판정됨. 2대·다른 ID·접두어 구성은 시작 거부.
- D 직접 구독, 로봇 2대(`/r1`, `/r2`): r2만 정지 → `/r2/safety/estop`에만 True와 반복, r1에는 없음.
  r2만 해제 → r2에 False 한 번. 전체 정지 → 둘 다 True와 반복. 전체 정지 중 r2만 해제 → r1은 계속 반복.
  전체 해제 → 둘 다 False 한 번씩이고 반복 멈춤. 모르는 로봇은 400이고 아무것도 내지 않음.
- 가짜 A는 받은 값대로 `stop_reason`(2 또는 0)을 내는 노드입니다. 실제 A `safety_monitor`·Gazebo·실물
  로봇으로는 확인하지 않았습니다. 화면(브라우저)의 로봇별 버튼도 보지 않았습니다(D 시험 몫).

## 호환 범위

- D 어댑터가 지원한다고 적어 둔 D `robot_console` 판은 bfcadb3·ea62ab8·5601a73(#75)입니다
  (`telemetry_console.py`의 지원 목록). 5601a73은 `test_telemetry_console.py`와 아래 Gazebo 측정으로
  확인했습니다. 그 뒤 D가 구독 구성이나 콜백 이름을 바꾸면 어댑터가 시작을 거부하므로 다시 맞춰야 합니다.
- D #137(1980b2e, main d72d91b)도 어댑터 코드를 바꾸지 않고 `test_telemetry_console.py`가 통과합니다
  (Gazebo로는 다시 재지 않았습니다). 코드의 지원 목록 문구는 그대로 두었습니다.
- 화면이 새 프레임을 기다려 받는 `GET /api/camera.jpg?robot=r1&after=N` (200 + `X-Frame-Seq`, 기한 안에
  없으면 204)은 D bfcadb3(원격 main)에만 있습니다. ea62ab8 D에는 `after`가 없어 마지막 영상만 받습니다.
  15 fps 영상 경로를 쓰려면 bfcadb3 이상의 D로 빌드하세요.
- `robot_console`(D)은 `robot_mission`의 필수 의존이 아닙니다. C만 설치한 환경에서도 `telemetry_server`와
  C 임무는 동작합니다. D 어댑터 `telemetry_console`을 쓸 때만 `robot_console`을 함께 빌드·설치하세요
  (없으면 어댑터 시작 때 import 오류).
- B 인식 노드는 원래 구독(BEST_EFFORT)을 그대로 씁니다. 카메라 RELIABLE depth 1은 C 텔레메트리 구독에만 적용됩니다.

## 시험

```bash
python3 -m pytest -q src/robot_mission/test/test_telemetry_server.py src/robot_mission/test/test_telemetry_console.py
```

`test_telemetry_console.py`는 설치된 `robot_console`(D)을 import합니다. D를 고친 뒤에는 `robot_console`을 다시
빌드하고 돌려야 합니다(옛 설치로는 로봇별 비상 정지 시험이 실패합니다). 이 시험은 비상 정지 값을 실제로
내므로 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`와 시험 전용 `ROS_DOMAIN_ID`(87·89·91·92 중 하나, C 임의)를
스스로 정합니다. 저장소 코드에 고정 번호로 적힌 도메인과 겹치지 않는 번호입니다(고정 번호: 시연 48·49·77,
다른 시험 83~86·88·90·93~100). 번호를 실행 때 고르는 시험·시연(예: `test/C/mission_smoke.py`는 20~101에서
무작위)과는 겹칠 수 있습니다.
**같은 PC에서 도메인 87·89·91·92를 쓰는 실행(시뮬·시연·다른 시험)과 동시에 돌리지 마세요.** 그쪽 `/safety/estop`에
시험 값이 섞이거나 이 시험이 그쪽 값을 받아 실패할 수 있습니다. 이 시험을 여러 개 동시에 돌려도 같은 번호를
잡을 수 있습니다.

## 15 fps의 뜻과 시뮬 속도(RTF)

- 15 fps는 **C 텔레메트리가 D로 보내는 영상의 상한**입니다(C만의 값, C 임의, 다른 파트 미합의). C가 카메라를
  15 Hz로 만들지는 않습니다. 들어오는 영상보다 많이 보내지 않고, 같은 영상을 두 번 보내지 않습니다.
- C의 15 fps 격자는 **벽시계(단조 시계)** 기준입니다. A sim 카메라는 `simulation/models/raspbot/model.sdf`의
  `<update_rate>15</update_rate>`, 즉 **시뮬 시각** 기준 15 Hz입니다. 시뮬 배속(RTF)이 1보다 작으면 벽시계로는
  카메라가 약 15 × RTF Hz로 나오고, C도 그만큼만 보냅니다. 예상값 = min(15, 15 × RTF) fps.
  (예: RTF 0.52면 약 7.8 fps. A 시험 기록 `test/A/시뮬_시험기록.md`에 화면 없이 RTF 0.521 실측이 있고,
  그때는 시뮬 시각 기준으로도 15 Hz에 못 미쳤다고 적혀 있습니다. 그러면 C 몫보다 더 낮아집니다.)
- 어디서 느려졌는지 가르는 법 (모두 읽기만):
  1. 카메라(시뮬 시각): `/camera/image_raw` header stamp 간격이 약 0.0667 s인가. 아니면 A·시뮬 쪽입니다.
  2. 시뮬 배속: 일정한 벽시계 시간 동안 `/clock`이 얼마나 갔는가 → RTF. 카메라 벽시계 Hz ≈ 15 × RTF인가.
  3. C: `telemetry_server` 5초 로그의 `rx`(받은 수)·`encoded`(보낸 수)·`fps`(벽시계)·`skipped`·`duplicates`·`resyncs`.
     `fps`가 min(15, 카메라 벽시계 Hz)에 가깝고 `rx` 대비 `encoded`가 거의 같으면 C는 줄이지 않은 것입니다.
     `skipped`가 많으면 카메라가 15보다 빠르거나 압축이 밀린 것, `resyncs`가 늘면 압축이 한 주기보다 오래 걸린 것입니다.
  4. D: D HTTP `GET /api/camera.jpg?robot=r1&after=N`로 새 프레임(200 + `X-Frame-Seq`)을 받아 간격을 잽니다.
     브라우저 화면의 표시 fps는 따로 재야 합니다.

## Gazebo 측정 결과

공통 조건:
- 앞쪽 공간 시연 구성(`tools/demo_front/run.sh auto swap`), 화면 없는 Gazebo(`-r -s --headless-rendering`)
- 격리된 `ROS_DOMAIN_ID`·`GZ_PARTITION`·포트
- C 임무 TCP와 C 텔레메트리 TCP를 거쳐 D 관제(어댑터, D 5601a73)로 받음. 영상·관측의 ROS 직접 구독은 없음
- 측정 지점: D HTTP 새 프레임(`/api/camera.jpg?after=N`, 200 응답 + `X-Frame-Seq`). 127.0.0.1
- B는 실제 인식입니다. 카메라 구독만 RELIABLE로 바꾼 저장소 밖 B 전용 어댑터를 `B_ENTRYPOINT`로 썼고,
  B 설정은 설치 원본 그대로입니다. 이 어댑터는 C 임의, B 미합의입니다.
- 각 1회 측정입니다. 반복성은 확인하지 않았습니다.

| 항목 | ① 기본 카메라 15 Hz (A 원본 월드) | ② 카메라 20 Hz (`C_DEMO_CAMERA_HZ=20`, C 실험, A 미합의) |
|---|---|---|
| 임무 결과 | 도착 전 중단 (`goal_aborted` → `operator_wait`, 12.4 s) | 복귀 완료 51.6 s (승인 → 도착 15.0 s → 착용 모델로 바꿈 → 수령 27.9 s → 완료) |
| D 새 프레임 수·구간 | 560장 / 45.68 s | 1168장 / 85.65 s |
| 전체 평균 | 12.24 fps | 13.63 fps |
| 끊김 없는 가장 긴 구간 | 22.73 s 동안 12.98 fps | 32.21 s 동안 14.96 fps (10초 창 15.00·14.88·15.00) |
| 프레임 간격 | p50 74 ms, p95 98 ms | p50 67 ms, p95 76 ms, p99 94 ms |
| 3초 넘는 공백 | 1회 3.67 s (그 동안 `/clock` 0.41 s 진행) | 2회 3.64·3.66 s (각 공백 동안 `/clock` 약 0.6 s 진행) |
| 전체 RTF (`/clock`/벽시계) | 0.775 | 0.783 (프레임이 온 동안 0.884) |
| 프레임 번호 | 단조 증가, 빠진 번호 없음 | 단조 증가, 빠진 번호 없음 |
| C 텔레메트리 | 끊김 0, 버림 0 | 끊김 0, 버림 0. C 입력 15.98/s, 보낸 영상 13.57/s |
| B 관측 | 4.42 Hz | 4.52 Hz |

- ①에서 A Nav2 `controller_server`가 TF `odom`→`map` 미래 외삽 오류를 남겼습니다(요청 시각이 마지막 TF보다 2 ms 늦음).
  이 오류와 임무 중단의 인과, 영상 공백과의 관계는 확인하지 않았습니다.
- ②의 20 Hz는 시연용 월드 사본에서 카메라 `update_rate`만 바꾼 것입니다. 물리·TF·B·안전 인자는 그대로입니다.
  A 원본 월드·모델(15 Hz)은 바꾸지 않았고, A와 합의하지 않은 C 실험입니다.
- 3초 넘는 공백 동안에는 `/clock`도 거의 멈췄습니다. 원인은 확인하지 않았습니다.

## 한계

- 영상 위 라벨·박스는 C가 그리지 않습니다. D 화면이 B 관측으로 표시하지 않으면 영상에는 아무 표시도 없습니다(D 몫).
- 15 fps는 상한입니다. 카메라가 그보다 느리거나 RTF가 1보다 작으면 그만큼만 보냅니다.
- 기본 카메라 15 Hz(A 원본)에서는 측정 1회 동안 평균 12.24 fps였고 임무가 도착 전에 중단되었습니다.
  15 fps에 가까운 값(안정 구간 14.96 fps)은 A 미합의 20 Hz 카메라 실험 1회에서만 얻었습니다.
- 두 측정 모두 3초 넘는 영상 공백이 있었습니다(그 동안 `/clock`도 거의 멈춤).
- 브라우저 화면의 표시 fps는 재지 않았습니다(D HTTP 새 프레임까지만 측정).
- 각 조건 1회 측정이며 반복성은 확인하지 않았습니다.
- CTM1은 CCTV를 텔레메트리로 보내지 않습니다(D 직접 구독, 위 「CCTV」). CTM2는 종류 7·8로 보냅니다. 실물(`env=real`) C 임무의
  온보드 판단은 중계와 별개로 CCTV 토픽을 직접 구독합니다.
