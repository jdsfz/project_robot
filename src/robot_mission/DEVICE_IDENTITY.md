# C 장비 식별과 상태 조회

Pi에서 사용자가 시작한 `device_agent`가 대기하고, C에서 사용자가 시작한 `device_monitor`가 조회할 때만 상태를 보고합니다. 설치만으로 실행되지 않습니다. SSH 로그인, 전원 켜기, 같은 Wi-Fi 접속만으로는 조회가 시작되지 않습니다. C는 원격 설치나 부팅 서비스 등록을 수행하지 않습니다.

## 연결 및 검증 현황

2026-12-29 사용자 확인 기준으로 세 장비 각각의 Tailscale 연결 시험을 마쳤습니다. 아래 표는 그때의 시험 결과입니다. 현재 접속 여부는 C 조회에서 받은 응답을 기준으로 표시합니다.

| 장비 ID | 소속과 역할 | Tailscale 연결 | C 장비 보고 실물 수신 |
|---|---|---|---|
| `robot-pi` | AMR `r1` · Pi 5 · 센서, 모터, 비상 정지 | 완료 | 미검증 |
| `sub-pi` | AMR `r1` · Pi 4 · 이동 연산 | 완료 | 미검증 |
| `cctv-pi` | 고정 CCTV · Pi 4 · 영상 발행 | 완료 | 미검증 |

AMR 내부 두 보드는 UTP로 통신합니다. B의 [분리 모의주행 기록](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md#L568)에는 이 경로의 양방향 토픽 시험이 있습니다. Tailscale 경유 ROS 2 탐색과 요청·응답, 실물 보드 ID 대조, [CTM2 관제 연동](TELEMETRY.md)은 각각 추가 검증이 필요합니다. 장비 식별 기능은 가상 장치 파일과 메모리 메시지로 시험했습니다.

## 사용자가 장비 상태를 조회할 때

Pi 3대와 C PC에 ROS 2 Jazzy, Python 3, psutil과 최신 C 패키지가 필요합니다. 같은 신뢰된 ROS 도메인에서 C가 각 응답기를 발견할 수 있어야 합니다. AMR 두 보드 사이의 UTP 연결만으로 PC와 sub-pi 사이의 ROS 통신이 보장되지는 않습니다. 각 장비에서 저장소 루트 기준으로 최초 설치 또는 업데이트 후 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_mission
source install/setup.bash
python3 src/robot_mission/tools/check_install.py
```

새 터미널에서는 위의 두 source 명령을 다시 실행합니다.

**1. 각 Pi에서 해당하는 명령 하나만 실행합니다.** [DEC-012](../../docs/decisions/decision_log.md#L104)에 따라 AMR 한 대에 두 보드가 있고 CCTV는 별도 장비입니다.

```bash
# AMR의 Pi 5 (센서·모터·비상 정지)
ros2 run robot_mission device_agent --ros-args -p device_id:=robot-pi

# 같은 AMR의 Pi 4 (이동 연산)
ros2 run robot_mission device_agent --ros-args -p device_id:=sub-pi

# 고정 CCTV의 Pi 4
ros2 run robot_mission device_agent --ros-args -p device_id:=cctv-pi
```

이전 2대 설정의 `robot_01`, `cctv_01`을 위 이름으로 교체하고 `sub-pi`를 추가했습니다. 기존에 복사해 둔 설정 파일과 시작 명령도 함께 갱신하세요. 두 AMR 보드는 같은 `r1`에 속합니다. Pi 4 두 대는 모델이 같아 처음에는 위와 같이 명시해야 합니다. 보드를 등록하기 전에는 두 Pi 4의 역할을 바꿔 입력해도 기종으로는 감지할 수 없습니다.

최초 등록 시에는 한 대씩 실행해 설치 위치를 대조합니다. C 터미널의 ‘보드 미등록’ 옆 32자리 값을 해당 장비의 `board_id`로 [장비 목록](config/devices.json)에 추가합니다. ‘ID 없음’은 등록하지 않습니다. 동일한 설정을 C와 각 Pi에 반영하면 `ros2 run robot_mission device_agent`만으로 등록 보드를 자동 선택합니다. 장비별 보드 ID가 중복된 설정은 거부합니다.

**2. C PC**에서 아래 명령으로 조회를 시작합니다. 장비 상태만 확인할 때는 이 명령만 필요합니다.

```bash
ros2 run robot_mission device_monitor
```

기존 관제까지 함께 시작할 때는 위 명령 대신 `ros2 launch robot_mission pi_monitor.launch.py devices:=true`를 사용합니다. 이때는 중계가 준비된 뒤 조회가 시작됩니다. 기존 관제 화면에는 비상 정지 등 제어 기능이 있으므로 단순 조회에는 단독 명령을 사용하세요. `devices` 기본값은 `false`입니다.

**3. 확인과 종료.** C 터미널에서 장비별 상태와 측정값을 확인합니다. 다른 ROS 터미널에서는 `ros2 topic echo /mission/devices/status --once`로 집계 결과를 볼 수 있습니다. C 조회기를 Ctrl+C로 종료하면 다음 요청이 멈춥니다. 다른 조회기가 없으면 Pi는 대기만 하며 Pi 쪽 프로그램도 Ctrl+C로 종료할 수 있습니다.

## C 터미널에서 모델별 수신 신호 읽기

첫 조회로 Pi의 관측 구독을 시작합니다. 이어지는 응답의 `rx`는 직전 조회 이후 각 Pi의 C 응답기가 실제로 받은 메시지 수입니다. 기본 조회 간격은 2초입니다. 첫 응답에는 `관측 시작`이 표시되며 이후 `0건`은 관측 구간에 받은 메시지가 없었다는 뜻입니다. 조회가 끊기면 마지막 요청 약 6~7초 뒤에 관측 구독을 정리합니다.

| 기본 등록 | 수신을 확인하는 신호 |
|---|---|
| 공통 | `/mission/devices/request`는 현재 요청에 대한 응답으로 확인 |
| Pi 5 · robot-pi | `/cmd_vel`, `/cmd_vel_teleop`, `/cmd_vel_safe`, `/safety/estop`, `/safety/stop_reason`, `/ultrasonic`, `/battery_state`, `/tf`, `/tf_static`, `/navigate_to_pose/_action/status` |
| Pi 4 · sub-pi | `/odom`, `/tf`, `/tf_static`, `/ultrasonic`, `/mission/heartbeat`, `/cmd_vel_nav` |
| Pi 4 · cctv-pi | `/cctv/image_raw/compressed`에서 응답기가 수신한 CCTV 영상 프레임 수 |

토픽은 [C의 분산 배치안](../../docs/parts/C_임무_운영_통합/실물_준비.md#L118)과 주행 코드를 참고한 관측 기본값입니다. `/tf`는 모든 변환 메시지를 합산합니다. `/tf_static`과 액션 상태에는 구독 직후 받은 기존 상태도 포함될 수 있습니다. 액션 상태 건수는 이동 목표 요청 건수와 다릅니다.

관측 목록은 C와 각 Pi에 같은 [devices.json](config/devices.json)의 `watch` 설정을 적용합니다. 빈 배열이면 장비 조회만 수행합니다. 관측기는 신호를 발행하거나 본문을 저장하지 않습니다. 구독으로 인해 영상 전송량이 증가할 수 있습니다. 카메라 영상은 Pi 내부에서 발생한 신호일 수 있습니다.

ROS 토픽은 여러 노드가 함께 구독할 수 있습니다. 이 수치는 Pi에서 실행한 **관측기의 수신 기록**입니다. 발신자가 C인지, 실제 제어 노드에 도달했는지, 명령이 실행되었는지는 수신 횟수로 판단할 수 없습니다. 예를 들어 비상 정지 0건은 평소에도 가능하며, 1건만으로 정지와 해제를 구별할 수 없습니다.

## 식별 방법과 상태 해석

- `device_id`는 설정상 장비 이름, `hardware_model`은 장치 트리에서 읽은 실제 모델명입니다. 역할과 로봇·카메라 ID는 C 등록 정보입니다.
- `board_id`는 읽을 수 있는 보드 일련번호를 프로젝트용으로 해시한 32자리 값입니다. 일련번호 원문은 전송하지 않습니다. 같은 모델을 교체해도 구분하려면 신뢰할 수 있는 최초 조회에서 확인한 값을 등록 항목의 `board_id`에 기록하세요. 기본 설정은 기종만 비교합니다. 별도 목록은 각 프로그램에 `--ros-args -p devices_file:=/absolute/path/devices.json`으로 지정할 수 있습니다.
- 자동 선택은 등록된 보드 일치가 우선이고 다음으로 모델이 하나만 맞는 경우를 사용합니다. 둘 다 불가능하면 자동 선택을 거부합니다. 명시한 ID도 등록되어 있어야 합니다.
- `instance`는 응답기 실행마다 바뀝니다. `boot_id`는 OS 부팅 세션입니다. `boot_changes`는 C가 실행된 동안 장비 ID별로 관측한 부팅 ID 변경 횟수입니다. 장비 교체도 값이 바뀔 수 있습니다.
- 호스트명, CPU·메모리 사용률(%), 온도(°C), 가동 시간(초)을 보고합니다. 읽지 못한 수치는 JSON에서 null입니다. CPU 사용률은 이전 측정부터의 평균입니다. `age_sec`는 C 단조 시계 기준 마지막 응답 이후 경과 시간입니다.
- 상태는 응답기의 통신과 등록 정보에 한정됩니다. 주행 준비, 센서 정상 동작, 영상 수신, 배터리, 정지 확인은 기존 전용 상태를 따로 확인하세요.

| 상태 | 의미 |
|---|---|
| WAITING | 시작 후 첫 응답 대기 |
| ONLINE | 최근 응답의 모델 및 설정한 보드 조건 일치 |
| OFFLINE | 시작 또는 마지막 응답 후 6초 이상 무응답 |
| DUPLICATE | 같은 장비 ID로 여러 응답기가 6초 안에 응답함. 빠른 재시작 시 잠시 표시될 수 있음 |
| BOARD_CONFLICT | 서로 다른 장비 ID에서 같은 보드가 동시에 보고함. 양쪽 집계 표시 보류 |
| WATCH_MISMATCH | 응답기가 보낸 관측 토픽 목록이 C 설정과 다름 |
| UNKNOWN_MODEL / MODEL_MISMATCH | 모델을 읽지 못함 / 등록 모델과 다름 |
| UNKNOWN_BOARD / BOARD_MISMATCH | 지정한 보드의 ID가 없거나 다름 |

## 통신 및 검증 범위

모두 ROS 2 `std_msgs/msg/String`을 사용합니다. CTM1·CTM2 형식은 그대로입니다. 기존 CTM 터널로 장비 정보가 전달되거나 D 웹 화면에 표시되지는 않습니다.

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/mission/devices/request` | C → 응답기 | 2초마다 새 조회 ID |
| `/mission/devices/report` | 응답기 → C | 같은 조회 ID와 장비별 측정값 JSON |
| `/mission/devices/status` | C → 조회자 | 장비별 상태와 최근 측정값 JSON |

C는 현재 요청 이후 2초 안에 온 등록 장비의 첫 응답을 응답기별로 사용합니다. 잘못된 형식, 미등록 ID, 만료된 요청은 무시합니다. 단절·중복 상태에서는 현재 측정값을 비웁니다. 조회와 집계는 메모리에서 처리하고 별도 이력 DB를 만들지 않습니다.

동일 ROS 도메인의 다른 참여자도 조회하거나 값을 보낼 수 있습니다. 조회 ID와 보드 ID는 인증 수단이 아닙니다. 장비 정보는 관찰용이며 임무 승인, 주행 및 정지 해제에 사용하지 않습니다.

오프라인 검증은 빌드 환경에서 `python3 -m pytest -q src/robot_mission/test/test_device_identity.py`로 실행합니다. 가짜 장치 파일과 메모리 메시지만 사용합니다. 실제 Pi와 ROS 네트워크는 검증하지 않았습니다.
