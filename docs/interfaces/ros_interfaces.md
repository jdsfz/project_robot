# ROS 모듈 간 인터페이스 초안

> **상태: OPEN-07 회의 검토 초안 — 미합의**
> 이 문서는 A(로봇·주행), B(영상 인식), C(임무·통합), D(관제·기록) 파트가 구현 전에 검토할 제안입니다. 토픽명, 사용자 정의 메시지, QoS, 안전 임계값은 회의에서 합의하기 전까지 확정 기준으로 취급하지 않습니다.

## 1. 목적과 기본 원칙

각 파트가 서로의 내부 구현에 의존하지 않도록 메시지의 필드와 의미, 상태 전이, 좌표·시각 규칙, 오류 처리 규칙을 정합니다.

- 연속으로 바뀌는 관측·상태는 **토픽**, 완료까지 시간이 걸리는 목표 수행은 **액션**, 짧고 즉시 끝나는 질의·설정은 **서비스**를 우선 검토합니다.
- 가능한 경우 `geometry_msgs`, `nav_msgs`, `diagnostic_msgs` 등 표준 ROS 메시지를 사용하고, 프로젝트 의미를 표현해야 하는 최소 부분만 별도 인터페이스 패키지에 정의합니다.
- 이동 명령에는 한 곳의 안전 제어 경계를 둡니다. 인식·임무·운영 노드가 모터 드라이버를 직접 우회해 제어하지 않습니다.
- 상태 문자열이나 화면 표시 문구를 프로그램 간 분기 조건으로 쓰지 않습니다. 상태와 오류는 고정된 ID 또는 enum으로 표현합니다.
- 모든 임계값(관측 유효시간, 정지 시간, 허용 위치 오차 등)은 측정 후 합의합니다. 이 문서에서는 임의의 수치를 확정하지 않습니다.

## 2. 모듈 간 연결 제안

| 흐름 | 제안 방식 및 이름 | 보낼 내용 | 받는 쪽의 책임 |
|---|---|---|---|
| B → C 대상 관측 | 토픽 `/perception/observations`; `project_robot_interfaces/msg/TargetObservationArray` (사용자 정의 후보) | 대상 임시 ID, PPE 판정, 신뢰도, 관측 시각, 위치와 유효성 | 판정 불가·오래된 관측·좌표 무효를 출동 대상으로 사용하지 않음 |
| C → A 이동 목표 | Nav2 액션 `/navigate_to_pose` (`NavigateToPose`), A 구현 완료 (12-18, 4장 "A → C·D 로봇 상태") | `map` 기준 목표 위치와 방향 | 목표를 수락·수행·취소하고 결과를 반환 |
| A → C 이동 결과 | 액션 피드백·결과 + 토픽 `/robot/status` (`project_robot_interfaces/msg/RobotStatus`), A 구현 완료 (12-18) | 이동 중/성공/취소/실패, 위치 유효성, 정지 사유 | 결과를 임무 상태에 반영하고 성공·실패를 구분 |
| 각 노드 → 운영·통합 | `/diagnostics`; `diagnostic_msgs/msg/DiagnosticArray` | 발생 노드, 심각도, 고정 오류 코드, 복구 가능 여부 | 오류를 표시하고 정지·복구 정책과 연결 |
| Nav2 → 안전 제어 → 베이스 | `/cmd_vel` (`geometry_msgs/msg/Twist` 현재 초안 유지 후보) | 선속도 m/s, 각속도 rad/s | 안전 제어가 제한·정지한 뒤 실물 또는 Gazebo 구동부로 전달 |

`NavigateToPose`를 채택하면 C는 임무 ID와 Nav2 액션 goal UUID의 대응을 기록합니다. Nav2 사용 여부가 결정되기 전에는 이를 제안으로만 둡니다. `/cmd_vel`은 유효시간 필드가 없는 메시지이므로, 명령 갱신 두절 시 정지하는 감시 기능을 안전 제어/베이스 쪽에 둡니다. 정지 시간 기준과 하드웨어 독립 정지 방법은 별도 안전 합의와 시험이 필요합니다.

### 2.1 C → A 이동 신호의 실제 구성 (12-18)

> **안내: 이 절의 "C가 쓰는 방법"과 판정·시한은 C가 시험을 위해 임의로 정한 잠정 동작입니다. A와 합의되지 않았습니다.** 이름(`/navigate_to_pose`, `/robot/status`, `/odom`)은 A 구현을 따른 것이고, 정식 합의(OPEN-07) 전입니다. 표시 "잠정(C 임의, … 미합의)"가 붙은 항목은 확정된 계약으로 쓰지 마세요. 목록: [C 임의 항목 표](../parts/C_임무_운영_통합/협업요청.md#c가-시험을-위해-임의로-정해-쓰고-있는-것-합의-전).

C는 Gazebo와 실물에 **같은 계약 하나**로 신호를 보냅니다. 환경 차이는 `robot_mission`의 설정 파일(`config/mission.<env>.yaml`)과 launch 인자(`env`, `use_sim_time`, `namespace`)에만 둡니다 (`src/robot_mission/launch/mission.launch.py`).

| 방향 | 이름 | 형식 | C가 쓰는 방법 |
|---|---|---|---|
| C → A | 액션 `/navigate_to_pose` 목표 | `nav2_msgs/action/NavigateToPose`, `pose.header.frame_id=map` | 인계점·대기점 목표. 이전 목표의 최종 결과 전에는 새 목표를 보내지 않음. `stamp=0`, 인계점·대기점 좌표는 **잠정(C 임의, A 미합의) — 협업요청 C-A1 #2, C-A2** |
| C → A | 같은 액션의 취소 | `action_msgs/srv/CancelGoal` | 임무 취소, 상태 두절, 운영자 정지, C 종료(첫 SIGINT·SIGTERM: 가진 handle 전부 취소, 최대 0.5 s 응답 대기 뒤 남은 목표 재취소. 정리 시작 3 s 뒤 신호나 3번째 추가 신호는 즉시 종료). 재취소는 매번 다시 보냄. 서버 전체 취소는 꺼 둠(켜도 취소 서비스가 준비되지 않아 보내지 못한 채 10 s가 지나면 버리고 오류 로그). 늦게 수락된 목표는 1 s 간격으로 취소 재전송, 취소 거부 응답은 오류 로그만 — **잠정(C 임의, A 미합의) — 협업요청 C-A1 #9·#11·#12** |
| A → C | 액션 결과 | 성공·취소·중단 상태 (`error_code`는 기록 예정, 미구현) | 목표 종료 판정. `GoalStatus` 4·5·6 외는 중단으로 읽음 — **잠정(C 임의, A 미합의) — 협업요청 C-A1 #5** |
| A → C | `/robot/status` | `project_robot_interfaces/msg/RobotStatus` (A v0.1, 5 Hz) | 준비·위치 유효성·정지 사유·배터리, A 재시작(`session`) 확인. 2.0 s 만료로 두절 판정, `stop_reason≠0`이면 미준비, 배터리 NaN이면 출동 불가. 메시지 `stamp` 대신 C가 받은 시각으로 신선도 판정, 구독 깊이 10 — **잠정(C 임의, A 미합의) — 협업요청 C-A1 #6·#8·#14, C-A4 #3·#6** |
| A → C | `/odom` | `nav_msgs/msg/Odometry` | 목표 종료 뒤 정지 확인. 선속도 0.02 m/s·회전 0.05 rad/s 이하 0.5 s 유지, 0.5 s 안에 받은 `/odom`만 유효, `sensor_data` QoS로 구독 — **잠정(C 임의, A 미합의, A의 정지 보고 아님) — 협업요청 C-A1 #14와 [C-A1](../parts/C_임무_운영_통합/협업요청.md#c-a1-이동-목표취소와-결과정지-확인-계약) #4**. 로그에 `provisional`로 표시 |

C가 하지 않는 것:
- `/cmd_vel` 계열 토픽을 발행하거나 리매핑하지 않습니다.
- Pi 모터나 제조사 라이브러리를 호출하지 않습니다.
- A 노드를 띄우지 않습니다.

`/navigate_to_pose` 뒤의 구동 계층(Nav2 → 안전 계층 → Gazebo 브리지 또는 실물 드라이버)은 A가 정하고 문서화합니다. [A 상세설계서](../parts/A_로봇기반_주행/상세설계서.md)를 참조합니다.

`env:=real` 조건 (C 쪽):
- `use_sim_time=false`로 실행합니다. 데모 시계·자동 승인·가짜 B는 launch가 거부합니다.
- 실물 인계점·대기점·지도 버전을 채우기 전에는 노드가 시작을 거부합니다.
- Gazebo 좌표를 옮겨 쓰지 않습니다.
- (아래 출동·복귀 조건은 **잠정(C 임의, A 미합의) — 협업요청 C-A1 #10**)
- 첫 출동 목표는 `/robot/status`가 만료 전이고 `pose_valid=true`일 때만 보냅니다.
- 복귀(대기점) 목표는 상태 신선도·액션 서버 준비·`session` 일치만 보고, `pose_valid`·정지 사유는 보지 않습니다.
  - 이유: 복귀를 막으면 로봇이 현장에 남습니다. 위치가 무효이면 Nav2가 중단(ABORTED)을 내고, C의 복귀 실패 잠금으로 이어집니다.
  - 위치 무효일 때 복귀를 보류할지는 C 내부 미결 항목입니다.
- 상태 두절·정지·취소 때 액션을 취소합니다. 재연결 뒤 자동으로 다시 보내지 않습니다.

A·B·D가 정해야 하는 항목은 [C 협업요청](../parts/C_임무_운영_통합/협업요청.md)에 있습니다. C가 연결이 끊겼을 때 로봇이 서는 방법(C-A3)도 그중 하나입니다.

## 3. 대상 관측 메시지의 필드 제안

`TargetObservationArray`는 한 번의 인식 결과에 포함된 대상 관측 목록으로 구성합니다. 상세 IDL은 파트 간 검토 후 작성합니다.

B가 C와의 검토용으로 메시지 정의 초안(v0.1)을 `src/project_robot_interfaces/msg/`에 만들었습니다(`PpeState`, `TargetObservation`, `TargetObservationArray`). C는 `robot_perception` 패키지의 가짜 관측 노드로 연동을 먼저 개발할 수 있습니다. 필드와 enum 값은 B·C 합의 후 확정하며, 바꿀 때는 이 문서와 메시지 파일을 같이 고칩니다.

    ros2 launch robot_perception fake_observations.launch.py scenario:=demo   # 또는 static
    ros2 topic echo /perception/observations

| 상태 | 값 (초안) |
|---|---|
| `PpeState.state` | `UNKNOWN=0`, `WORN=1`, `NOT_WORN=2` |
| `TargetObservation.track_state` | `TRACKED=1`, `TEMPORARILY_LOST=2`, `EXPIRED=3` |
| `TargetObservation.zone_event` | `NONE=0`, `ENTERED=1`, `INSIDE=2`, `EXITED=3` |
| `TargetObservationArray.source_status` | `UNKNOWN=0`, `CAMERA_OK=1`, `STALE=2`, `DISCONNECTED=3`, `INVALID=4` |

| 필드 후보 | 의미와 규칙 |
|---|---|
| `header.stamp` | 영상이 촬영된 시각(처리 완료 시각이 아님) |
| `header.frame_id` | 위치가 표현된 좌표 프레임. 카메라 원본 좌표면 카메라 광학 프레임 이름을 명시 |
| `session_id` | 입력 재연결·트래커 초기화·**B 노드 재시작**마다 바뀌는 식별자(C-1.6 #6, 12-18). B 구현 형식은 `<camera_id>-<꼬리표>-s<번호>`(꼬리표는 노드 시작마다 무작위 6자리, 예 `raspbot_cam_0-3fa91c-s1`). 값 전체를 불투명 문자열로 비교하고 형식을 해석하지 않는다. 가짜 노드도 같은 형식(12-20부터, 예 `fake_cctv_0-3fa91c-s0`). 시험에 고정값이 필요하면 `session_tag` 파라미터를 준다 |
| `observations[].track_id` | 세션 내 임시 추적 ID. 실제 사람 신원으로 간주하지 않음 |
| PPE 상태 | 품목별 `WORN`, `NOT_WORN`, `UNKNOWN` 중 하나. `UNKNOWN`은 미착용 판정과 다름 |
| `PpeState.confirmed_state` | 연속 관측으로 확정한 상태 (12-15 추가, C-1 #5 B 확정 가정). 같은 enum. 확정 전·끊긴 트랙은 `UNKNOWN`. 규칙은 B 상세설계서 6.3절 |
| 신뢰도 | 판정 신뢰도. 범위와 기준은 모델 평가 후 합의 |
| 위치 및 `position_valid` | 유효한 지도 위치를 제공할 때만 사용. 유효하지 않으면 좌표를 임무 목표로 사용하지 않음 |
| 관측 유효성 | 추적이 끊겼거나 허용 시간이 지난 관측인지 구별. 유효시간은 회의에서 결정 |

영상 위치를 지도 좌표로 변환할 수 있는지는 카메라 보정·TF 구성에 달려 있습니다. 변환이 검증되기 전에는 B가 픽셀/카메라 좌표를 `map` 좌표인 것처럼 보내지 않습니다. `map` 위치 변환이 B의 책임인지 C의 책임인지도 회의에서 정합니다.

## 4. 상태와 오류 표현 제안

### 로봇/이동 상태

초기 상태 ID 후보: `IDLE`, `MOVING`, `PAUSED`, `STOPPED`, `ERROR`. 임무 상태와 로봇 이동 상태는 서로 다른 개념이므로 한 enum에 섞지 않습니다. 상태 메시지에는 최소한 상태 ID, 상태가 바뀐 시각, 위치 유효 여부, 적용 중인 임무 ID(없으면 비움)를 둡니다.

### A → C·D 로봇 상태 (A 제안 v0.1, 2026-12-18)

- 이동 명령: Nav2 액션 `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`), `pose.header.frame_id = map`. 취소는 액션 취소.
- 상태: 토픽 `/robot/status` (`project_robot_interfaces/msg/RobotStatus`), 5 Hz, Reliable. 필드 설명은 메시지 파일 주석.
- `session`: A 상태 노드가 켜질 때마다 바뀌는 ID. 바뀌면 A가 다시 시작된 것이므로 진행 중 목표를 다시 확인한다.
- `goal_id`: 가장 최근에 받은 목표의 UUID(16진수 32자). C는 목표를 보낼 때 받은 UUID와 임무 ID를 짝지어 두고, 다른 `goal_id`의 상태는 이력에만 남긴다.
- `nav_state`: 0 대기, 1 이동 중, 2 성공, 3 실패, 4 취소.
- `stop_reason`: 0 없음, 1 명령 만료, 2 비상 정지, 3 전방 장애물, 4 센서 끊김 (`/safety/stop_reason`과 같은 값).
- `pose_valid=false`이면 위치를 표시·판단에 쓰지 않는다. 상태가 2초 넘게 안 오면 A 연결 끊김으로 본다.
- 위험구역 안은 경로가 없어 실패(3)가 된다. 출동 목표는 위험구역 밖 가장자리로 잡는다. 길이 완전히 막히면 실패까지 막힌 곳 앞에서 약 23 s, 멀리서 출발하면 이동 시간이 더해짐(시뮬 측정, 12-18 조정 뒤).
- 배터리: `battery_percent` 0~100(모르면 NaN), `charging`. 원본은 `/battery_state` (`sensor_msgs/BatteryState`, 1 Hz, percentage 0~1). **시뮬은 모의 배터리**이며 실물 잔량 측정은 미확보.
- 충전: "언제 충전하러 갈지"는 C가 정한다. 충전 위치는 map (−2.0, −3.455), 방향 −y(yaw −1.5708) (`raspbot_bringup/config/battery.yaml`). 이 위치 반경 0.20 m 안에 멈춰 있어야 `charging=true`.

### 임무 상태

초기 상태 ID 후보: `PENDING`, `PREPARING`, `NAVIGATING`, `WAITING_FOR_PICKUP`, `RETURNING`, `SUCCEEDED`, `CANCELED`, `FAILED`, `STOPPED_FOR_SAFETY`. 허용 전이와 각 상태에서 가능한 취소·재개 동작은 C 파트가 상태 전이표로 관리하고 A·B가 검토합니다.

### 오류

오류는 `diagnostic_msgs/DiagnosticStatus`를 전달 형식 후보로 사용합니다. `name`에는 발생 노드/기능을, `level`에는 심각도를, `message`에는 사람이 읽을 설명을 둡니다. `values` 또는 추후 사용자 정의 오류 메시지에는 안정적인 `error_code`, `mission_id`, `recoverable`, `stop_latched` 정보를 둡니다. 실제 오류 코드 목록과 복구 조건은 별도 표로 합의하며, 메시지 문구 변경이 프로그램 동작을 바꾸지 않게 합니다.

통신 복구, 센서 복구, 노드 재시작만으로 주행을 자동 재개하지 않습니다. 정지 해제 주체와 재개 승인 절차는 OPEN-05 안전 정지 결정과 함께 정합니다.

## 5. 좌표와 시각 규칙 제안

| 이름 | 제안 의미 |
|---|---|
| `map` | 저장된 지도 기준의 고정 프레임 |
| `odom` | 연속적이지만 장기 누적 오차가 있을 수 있는 주행 프레임 |
| `base_link` | 로봇 기준 프레임 |
| 카메라 프레임 | 실제 설치 방향과 광학 축에 맞는 별도 프레임. 정확한 이름은 URDF/TF에서 확정 |

- 위치는 m, 각도는 rad, 속도는 m/s 및 rad/s를 사용합니다. 좌표계는 오른손 좌표계를 따르고 프레임 이름은 TF와 메시지에서 일치시킵니다.
- 위치가 포함된 메시지는 `header.frame_id`로 좌표 기준을 밝힙니다. 프레임을 확인할 수 없는 좌표는 이동 목표로 쓰지 않습니다.
- `header.stamp`는 해당 데이터가 관측/측정된 ROS 시각으로 정의합니다. 영상 결과는 촬영 시각, 로봇 위치는 위치 추정 시각을 담습니다.
- Gazebo 사용 시 관련 노드가 동일한 ROS 시뮬레이션 시각(`/clock`, `use_sim_time`)을 사용하는지 실행 설정에서 확인합니다. 실물 운용에서는 ROS 시각 동기화 상태를 확인합니다.
- 데이터의 최대 허용 나이, 시계 오차, 위치 오차는 계측 후 수치로 합의합니다. 만료된 관측·명령·목표의 처리 방식은 정지 또는 폐기로 정의하며 만료된 이동 명령을 재실행하지 않습니다.

## 6. QoS·토픽 이름 초안

다음은 실험을 시작하기 위한 후보이며, 실제 센서·네트워크 조건으로 검증한 후 확정합니다.

| 데이터 | QoS 제안 | 확인할 점 |
|---|---|---|
| 카메라/센서 스트림 | Sensor Data 프로파일 후보, Best Effort | 지연과 일부 샘플 손실 허용 여부 |
| 대상 관측 | Reliable, 작은 Queue Depth 후보 | 오래된 관측을 쌓아 전달하지 않도록 유효시간 관리 |
| 상태/진단 | Reliable 후보 | 마지막 상태를 늦게 합류한 운영 노드에도 전달할지 결정 |
| 이동 명령 | Reliable, 작은 Queue Depth 후보 | 명령 갱신 두절 감시, 정지 우선, 중복·지연 명령 처리 |

토픽 이름은 모두 상대 이름보다 ROS 네임스페이스를 포함한 절대 이름을 기준으로 검토합니다. 로봇 ID를 namespace로 둘지 여부는 단일 로봇 1차 범위와 확장 계획에 따라 결정합니다.

## 7. 회의에서 확정할 항목

1. 1차 구현에 포함할 모듈 연결과 소유 파트
2. 대상 관측에서 B가 보낼 좌표 종류, `map` 변환 책임, 관측 만료 처리
3. Nav2 `NavigateToPose` 액션 채택 여부와 C의 임무 ID 연결 방법
4. 임무 상태와 로봇 상태의 구분, 상태 ID 및 허용 전이
5. 오류 코드 목록, 안전 정지 래치와 복구/재개 권한
6. 프레임 이름·단위·시각 의미와 시뮬레이션/실물 시계 규칙
7. QoS 후보 검증 방법 및 미정 임계값을 측정할 담당자·시험
8. 사용자 정의 인터페이스 패키지 이름과 메시지 변경/버전 관리 방식
9. C ↔ D 임무 상태, 요청 창구, 사유 코드, DB 읽기 방법 (8장)
10. A → D 로봇 상태·수동 입력 경로·제어권 상태의 이름과 형식 (현재 `cmd_vel_teleop` 입력만 있고 제어권 상태는 없음)

회의에서 미합의된 값은 비워두지 말고 `미정`으로 표시한 뒤 담당자와 확인 방법을 정합니다. 합의 후에는 이 문서, 인터페이스 패키지, launch/config, 관련 시험표를 함께 갱신합니다.

## 8. C ↔ D 임무 상태·요청·DB 읽기 제안 (12-17)

> **안내: 이 장의 서비스 이름(`/mission_demo/approve`·`cancel`·`recover`·`receive`·`return_unreceived`·`resume`·`close_on_site`), 상태 토픽 `/mission_demo/mission_state`의 이름·형식·필드·주기, 응답 문구, 운영자 자리표시 `console_no_identity`, 사유 코드, DB 형식은 C가 시험을 위해 임의로 정한 잠정 값입니다(C 임의, D 미합의 — 협업요청 C-D1).** D는 확정된 계약으로 구현하지 말고 C-D1에 의견을 주세요.
>
> **12-18 정정:** 이 장의 시험용 창구는 D가 이미 구현한 관제 화면(origin/main `src/robot_console`)을 보지 않고 C가 만든 것입니다. 대조해 보니 요청 종류 이름(`pickup`↔`receive`), 요청 ID·운영자 전달, A 확인 단계의 뜻, 상태 이름·필드, 승인 대기 목록, 시각 기준이 D 구현과 다릅니다(대조표 [C-D1](../parts/C_임무_운영_통합/협업요청.md#c-d1-운영자-승인취소-창구-이름) C-D1.4). 이 창구는 결정에 따라 바뀌거나 없어지며, **결정 전에는 C가 D 연결부를 구현하지 않습니다.** 결정할 항목은 C-D1.2, D-C1 답변 초안은 C-D1.5입니다.
>
> **결정됨(사용자, 2026-12-18): D↔C 통신은 TCP입니다.** 그래서 8.3의 `/mission/state` 토픽과 8.5의 `/mission/request` 서비스(ROS) 제안은 D↔C 구간에서 쓰지 않습니다. TCP 전문은 [C-D1](../parts/C_임무_운영_통합/협업요청.md#c-d1-운영자-승인취소-창구-이름) C-D1.6(C 제안, D 미합의)이며, 결정 뒤 C가 TCP 서버를 구현합니다. C↔A(로봇) 구간은 이 장과 무관하게 ROS 2(2.1절) 유지가 C 제안입니다(C-A4 #7). 아래 8.3·8.5의 필드·종류 표는 TCP 전문 필드의 참고로만 남깁니다.
>
> **12-19:** 사용자 지시로 C 쪽 TCP 서버를 구현했습니다(`src/robot_mission/robot_mission/d_link.py`, 설정 키 `d_tcp_enable`·`d_tcp_host`·`d_tcp_port`, 기본 mock·gazebo 켬 `127.0.0.1:8765`, real 끔, 인증 없음·로컬 전용). 전문은 여전히 C 제안·D 미합의(C-D1.6)입니다. D 쪽 클라이언트는 없고, C의 시험·참고용 클라이언트는 `test/C/d_tcp_client.py`입니다. 사용법은 [모의 리허설 안내](../../test/C/README.md) 4절. 제안과 구현의 차이는 협업요청 C-D1.6 13절, D 연결부가 알아야 할 점(`a_result`가 오지 않는 종류, 끊긴 사이의 결과, 재전송 기록, 5 s 안의 `ping`, 승인 대상)은 같은 문서 14절에 있습니다. 12-19 보완([C 제안] D 미합의): 오류 `overload`, 길이 상한(`request_id`·`mission_id`·`hold_id`·`operator`·`robot_id` 128자. `operator`를 뺀 4종은 출력 가능한 문자만 받고 `operator`는 그대로 받되 로그에서만 이스케이프하고, 공백뿐이면 이름 없음(`console_no_identity`)으로 기록(12-20, 독립 재확인 통과(모의), Gazebo 재시험 미실시. 협업요청 C-D1.6 13절 #27), `args.reason` 512자이고 여러 줄 가능, 넘으면 `missing_field`; `request_id`가 넘으면 오류에 `request_id`가 붙지 않음), 종료 중 거부 `shutting_down`(ROS 서비스도 `refused: shutting_down`), `a_result`의 `no_a_result`·`cause`, 상태 토픽의 `d_link` 필드 — 같은 문서 13절 #15~#20. 목록: [C 임의 항목 표](../parts/C_임무_운영_통합/협업요청.md#c가-시험을-위해-임의로-정해-쓰고-있는-것-합의-전).

> **상태: C 제안 — D와 미합의.** 근거는 [변경사항](../../변경사항.md) 2~4장, 12-17 C 코드, origin/main의 `docs/parts/D_대시보드/협업요청.md`(D-C1)입니다. 8.3·8.5의 토픽·서비스·필드 이름(`/mission/state`, `/mission/request` 등)은 모두 제안이며 아직 만들지 않았습니다. 12-18에 시험용 상태 토픽과 운영자 서비스(8.2)를 `/mission_demo/…` 이름으로 먼저 만들었습니다(C 임의, D 미합의 — C-D1).
>
> 8.2의 시험용 창구를 내는 임무 노드·가짜 A·launch(`src/robot_mission`의 `mission_node.py`, `mission_bridge.py`, `mock_a.py`, `launch/`)는 12-17까지 모의 전용이었고, 12-18부터 `env:=gazebo`·`real`에서 A의 Nav2에 연결합니다(`mission.launch.py`). D 연결 계약은 아닙니다. 실행 방법은 [모의 리허설 안내](../../test/C/README.md)에 있습니다. 임무 로직과 DB 코드는 `fixed_mission.py`, `dispatch.py`, `follow.py`에 있습니다.

구현 표시는 셋으로 나눕니다. **시험용 있음**: 임무 노드(12-18부터 gazebo·real 포함)에서 ROS로 호출할 수 있음. **로직만**: C 내부 함수와 모의 시험만 있고 ROS 창구가 없음. **미구현**: 로직도 없음.

### 8.1 경계

- D의 버튼은 요청입니다. 허용 여부는 C가 판단합니다. 이동 결과는 A의 액션 결과로 확인합니다. 정지는 A의 정지 신호가 정해지기 전까지 C가 `/odom`으로 추정합니다(C 임의, A 미합의 — 협업요청 C-A1 #4).
- D는 A에 자동 이동 목표나 취소를 직접 보내지 않습니다. 수동 조작 입력은 A가 수동 제어권 전환을 확인한 뒤 A가 제공하는 수동 입력 경로로만 보냅니다.
- 임무 DB에는 C만 씁니다. D는 읽기만 합니다.
- 화면의 취소는 비상 정지가 아닙니다.

### 8.2 시험용 창구와 한계 (시험용, 잠정)

| 이름 | 형식 | 실제 의미 |
|---|---|---|
| `/mission_demo/approve` | `std_srvs/srv/Trigger` | 최신 관측에서 조건을 만족하는 대상이 정확히 1명일 때 임무를 엽니다. 성공이면 `message`는 임무 ID, 실패면 사유 코드(여러 개면 쉼표로 연결). 이미 임무에 쓴 관측으로 다시 승인하면 `observation_already_used`(12-18). 다음 출동에는 B의 새 관측이 필요합니다 |
| `/mission_demo/cancel` | `std_srvs/srv/Trigger` | 현재 열린 임무를 취소합니다. `message`는 `requested`, `recorded`, `repeated` 등의 처리 결과 |
| `/mission_demo/recover` | `std_srvs/srv/Trigger` | 복구 잠금(A 상태 두절·A 재시작 뒤)에 걸린 임무를 운영자가 풉니다(12-18 추가, `env` 공통). 조건: 잠금 중, 현재 목표의 최종 결과가 기록됨, 정지 근거가 신선함, A 상태가 신선하고 명령 창구가 준비됨. 임무를 cancelled로 닫기만 하고 이동·재개는 하지 않습니다. 성공이면 `message`는 `recovered: mission <id> closed as cancelled`, 거부면 `refused: <사유>`. 운영자 ID·사유는 기록하지 않습니다 |
| `/mission_demo/receive` | `std_srvs/srv/Trigger` | 수령 대기(`receipt`)에서 수령을 기록하고 대기점 복귀 목표 1건을 냅니다(12-18). 조건: 정지 근거, A 준비, **수령 대기가 시작된 뒤 촬영된 같은 대상의 유효한 관측**(12-19). 착용 여부는 보지 않습니다. 성공 `received: mission <id>, return to base next`. 거부 `refused: <사유>`이고 사유는 `no_open_mission`, `not_receipt phase=<phase> recovering=<true/false>`, `stop_evidence`, `robot_not_ready`, `no_frame`, `clock_unset`, `storage_failure`, 그리고 12-19에 나눈 `old_observation`(정지 뒤 촬영된 관측이 아직 없음), `target_expired`, `position_invalid`, `target_changed`, `target_lost`, `input_lost`, `input_invalid`, `refused_by_controller` 중 하나 이상. 이전의 `target_not_confirmed`는 없어졌습니다. `not_receipt` 뒤에는 잠금이나 `operator_wait`의 사유가 붙을 수 있습니다([C 제안] 미합의) |
| `/mission_demo/return_unreceived` | `std_srvs/srv/Trigger` | 운영자 판단 대기(`operator_wait`)에서 미수령 복귀를 승인하고 대기점 복귀 목표를 냅니다(12-18). 성공 `returning: mission <id> goes back without receipt`, 거부 `refused: <사유>` |
| `/mission_demo/resume` | `std_srvs/srv/Trigger` | `operator_wait`에서 새 관측으로 인계를 재개합니다(12-18). 새 인계 목표는 출동 검사를 다시 거칩니다. 성공 `resumed: mission <id>, new handover goal next`, 거부 `refused: <사유>`(관측이 없으면 `no_frame`) |
| `/mission_demo/close_on_site` | `std_srvs/srv/SetBool` | 복구 잠금 임무를 운영자의 현장 정지 확인으로 cancelled로 닫습니다(12-18). 이동 명령은 보내지 않습니다. 결과가 없던 목표면 닫을 때 그 목표에 취소를 1회 더 보내고(이동 명령 0건), gazebo·real에서는 그 목표를 A 링크 감독에서 빼 이후 결과를 무시하므로 다음 임무의 정지 판정을 막지 않습니다. 늦게 수락된 목표는 결과가 올 때까지 다시 취소합니다(C-A1 #12). 살아 있는 목표는 응답 시한 전에는 `result_pending`으로 거부하고, 시한이 지나면 닫으며 `result_lost=response_timeout`을 기록합니다. `data=true`가 "운영자가 현장에서 정지를 확인함"이고, `false`면 `stop_evidence`로 거부합니다. A 결과가 없을 때는 A 두절·재시작 또는 마지막 취소 뒤 응답 시한 경과가 있어야 합니다. 성공은 결과가 없던 목표면 `closed on site: mission <id> closed as cancelled on the operator's stop confirmation, not A's; cancel sent again, no move sent`, 결과가 이미 있던 목표면 `closed on site: mission <id> closed as cancelled on the operator's stop confirmation, not A's; no move sent`, 거부 `refused: <사유>`(`not_locked`, `cancel_required`, `result_pending`, `stop_evidence`, `clock_reversed`, `robot_moving` 등). `robot_moving`(12-19)은 C의 `/odom`이 신선하고(0.5 s 이내) 이동 중이라는 뜻이며 `data=true`여도 거부합니다 |
| `/mission_demo/auto_on` | `std_srvs/srv/Trigger` | 자동 모드를 켭니다(12-19, [C 제안] 미합의). 켠 뒤에는 조건을 만족하는 대상이 정확히 1명이면 승인 없이 임무가 열립니다. 성공 `auto mode on`. 거부 `refused: <사유>`(`already_on`, `source_lost`, `robot_state_lost`, `recovery_lock`, `clock_reversed`, `clock_unset`, 기준 값을 모를 때 `source`·`map_version`·`config_version`·`robot_session` 등) |
| `/mission_demo/auto_off` | `std_srvs/srv/Trigger` | 자동 모드를 끕니다(12-19, [C 제안] 미합의). 노드 종료 중이나 저장 실패가 아니면 늘 받습니다. **진행 중인 임무는 취소하지 않습니다.** 응답 `auto mode off` 또는 `auto mode was already off` |
| `/mission_demo/mission_state` | `std_msgs/msg/String` (JSON), 깊이 10 | C 임무 상태(12-18). 바뀔 때와 1 s마다 발행합니다. 필드는 8.3 |
| `/mission_demo/command` · `/mission_demo/status` | `std_msgs/msg/String` (JSON) | C와 **가짜 A** 사이의 시험 통신입니다. `status`는 C의 임무 상태가 아닙니다 |

이 창구는 시험용이며 D 연결 계약으로 쓰지 않습니다. D 구현과 대조하지 않고 만들었고, D 화면의 요청 종류(`approve`·`cancel`·`auto_on`·`auto_off`·`pickup`)·요청 필드(`request_id`, `operator`, `mission_id`, `robot_id`)·응답(`c`·`a` 두 단계)과 맞지 않습니다(C-D1.4). `env`(mock·gazebo·real) 공통으로 같은 이름으로 열리지만, 이름·형식·필드·주기·응답 문구·운영자 자리표시는 **잠정(C 임의, D 미합의) — 협업요청 C-D1**입니다.

- `Trigger`·`SetBool`에는 요청 필드가 없어 요청 ID, 운영자, 임무 ID, 대상, 사유를 보낼 수 없습니다. 화면에서 보던 임무와 실제로 처리되는 임무가 같은지 확인할 수 없습니다. 운영자를 기록하는 동작(미수령 복귀·재개·현장 종료)은 운영자를 자리표시 `console_no_identity`로 남깁니다(C 임의, D 미합의 — C-D1). 현장 종료의 근거 문구도 C가 정한 고정 문장입니다. 이를 고치려면 전용 서비스 타입(`request_id`, `operator`, `mission_id`, `reason`)이 필요하며 아직 만들지 않았습니다.
- 재전송을 구분하지 못합니다. C가 요청마다 새 요청 ID를 만들기 때문입니다. 응답을 못 받아 승인을 다시 보냈을 때 앞 임무가 이미 끝났다면 새 관측으로 새 임무가 열릴 수 있습니다.
- 승인의 `success=true`는 임무가 열렸다는 뜻입니다. A의 수락이나 출발이 아닙니다.
- 취소의 `success=true`는 C가 처리했다는 뜻입니다. 정지 확인이 아닙니다. 수령 대기에서 취소하면 임무가 끝나지 않고 운영자 판단 대기(`operator_wait`)로 가며, 한 번 더 취소해야 끝납니다.
- C 임무 상태는 시험용 `/mission_demo/mission_state`로 냅니다(12-18). 제안 `/mission/state`(8.3)와 이름·형식이 다르고, 8.4 공개 상태 ID가 아니라 C의 `phase`를 그대로 냅니다. 일부 필드는 아직 없습니다(8.3).
- 수령 확인(`receive`)·미수령 복귀·재개·현장 종료 창구는 12-18에, 자동 모드 켜기·끄기는 12-19에 생겼습니다. 승인 대기 목록은 TCP `holds`로만 냅니다(8.3). 수동 인계, 도킹 재시도, 잠금 상태에서 복귀를 재개하는 창구는 없습니다(8.5).
- 자동 모드(12-19, [C 제안] 미합의): 시작할 때와 C 재시작 뒤에는 늘 꺼져 있습니다. B STALE·두절, A 상태 두절, 복구 잠금, 시계 역행, B 세션·A 세션·지도·설정 변경이 있으면 저절로 꺼지고 운영자가 다시 켜야 합니다. 임무가 끝난 뒤 30 s는 모든 대상, 300 s는 같은 대상 키의 자동 출동을 막습니다(`sim_auto_cooldown_ns`·`sim_redispatch_ns`, C 임의, OPEN-08 미합의, 측정 근거 없음). 운영자 승인에는 이 제한이 없습니다. 12-19 모의와 Gazebo(가짜 B)에서 확인했고 실제 B로는 확인하지 않았습니다.
- 노드 종료 정리 중에는 모든 `/mission_demo/*` 서비스가 `success=false`, `message="refused: shutting_down"`으로 거부합니다(12-19, C 임의, D 미합의). TCP 요청도 같은 때 `shutting_down`으로 거부됩니다. 12-19 수정으로 종료 **신호 순간부터** 거부합니다(그 전에는 신호 뒤 최대 0.1 s 동안 평소대로 실행됨; C 시험(모의) 독립 재확인 통과(12-19)). 신호 직전에 실행된 승인은 이동은 취소되지만 DB 임무가 열린 채 끝나 다음 시작 때 복구 잠금이 되므로 `recover` 또는 `close_on_site`가 필요합니다.
- C 재시작 예외 없음(12-18 확인): 수령을 기록한 뒤 복귀 목표를 내기 전에 C가 재시작하면 임무는 복구 잠금으로 열리고 복귀 목표는 나가지 않습니다. 이때 `receive`·`return_unreceived`·`resume`은 거부되며, 운영자 조작은 `recover`(cancelled로 닫음)나 `close_on_site`뿐입니다. 잠금 상태에서 복귀를 재개하는 창구는 없습니다(미구현). 로봇은 인계점에 남으므로 복귀는 새 임무나 현장 조치로 합니다. 출동 규칙: 복귀 목표만 A 준비(`robot_ready`)로 내보내고, 인계점 출동은 전체 출동 검사를 통과해야만 나갑니다(옛 DB의 미출동 임무가 재시작 뒤 출동하지 않음) (C 임의, D 미합의 — C-D1).
- 복구 잠금 해제는 두 가지입니다. A 결과와 정지 근거가 있으면 `recover`, A·Nav2 전체 재시작 등으로 결과가 끝내 오지 않거나 C를 같은 DB로 재시작해 `recover`가 `stop_evidence`로 거부하면 운영자 현장 확인으로 `close_on_site`(12-18 Gazebo에서 두 경우 모두 확인). 새 DB는 필요 없습니다. 둘 다 임무를 닫기만 하고 로봇을 움직이지 않습니다.
- `close_on_site`(`data=true`)는 gazebo·real에서 C의 `/odom`이 신선하고(0.5 s 이내) "이동 중"이면 `robot_moving`으로 거부합니다(12-19 구현). D 문서에 기록된 사용자 결정(C-D1 #11)에 따른 것이고, 사유 이름과 정지 판정 기준은 [C 제안] 미합의입니다. `/odom`이 없거나 오래됐거나 값이 비정상이면 C가 판단할 수 없으므로 운영자 확인으로 닫습니다. 그래서 운영자는 여전히 로봇이 멈춘 것을 눈으로 확인한 뒤에만 써야 합니다(12-18 Gazebo에서 닫은 뒤 4.9 s 더 움직인 사례). 12-19 Gazebo에서 이동 중 거부와 정지 뒤 허용을 확인했습니다. `/odom`이 끊긴 채 움직이는 로봇은 닫혔고, 닫은 뒤 4.6 s·0.74 m 더 갔습니다. **실물 한계(추정, 실행 안 함):** 실물 `/odom` 속도는 측정값이 아니라 명령 속도이므로, 로봇이 물리적으로 서 있어도 0이 아닌 명령이 계속 나오면 거부가 풀리지 않을 수 있습니다. 이때는 로봇 쪽에서 명령을 0으로 만들어야 하며 C 재시작으로는 풀리지 않습니다. Gazebo에서는 Nav2가 멈추면 속도가 0이 되어 문제없을 것으로 봅니다(추정). 12-28 실물 전 결정 필요(C-A1 #4, C-A4 #10).
- 잠금·대기 사유(12-19, [C 제안] 미합의): C 재시작으로 걸린 잠금의 사유는 `restart`입니다(이미 잠겨 있었으면 원래 사유 유지). 수령 대기 중 A가 새 세션으로 재시작하면 `operator_wait`로 가고 사유는 `robot_session_changed`입니다. 이 임무는 `cancel`로만 닫힙니다.
- mock에서는 적재·센서·배터리·전달점·지도 버전이 모두 모의 고정값(`SIM_ONLY_*`)입니다. gazebo·real에서는 배터리·센서를 A 상태에서 읽고(C 해석, C-A1 #8·C-A6), 전달점·지도 버전은 설정 파일 값(C 임의, C-A2)이며, 적재·배터리 하한은 여전히 모의 값(팀 결정 필요)입니다. 승인 성공이 실제 출동 조건 충족을 뜻하지 않습니다.

### 8.3 C → D 임무 상태 (제안)

> **12-18 정정:** 아래 표는 D 구현을 보기 전에 쓴 C 제안입니다. D 화면이 이미 기대하는 스냅샷 필드(`mission_id`, `state`, `auto_mode`, `target_key`, `ppe`, `delivery_mode`, `hold_reason`, `assigned_robot`, `candidates`, 지도용 `goal` 좌표)와 이름·형식이 다릅니다. 필드는 C-D1.2 #7에서 D와 결정하며, 대조는 C-D1.4에 있습니다(C 임의, D 미합의).

토픽 `/mission/state`(가칭)를 제안합니다. 상태가 바뀔 때와 일정 주기로 발행해 D가 단절을 판정할 수 있게 합니다. 메시지 형식, 주기, QoS는 D와 미합의입니다.

> **12-18 시험용 구현: `/mission_demo/mission_state`** — `std_msgs/msg/String`(JSON), 발행 깊이 10, 바뀔 때와 1 s마다. 이름·형식·필드·주기는 **잠정(C 임의, D 미합의) — 협업요청 C-D1**이며 제안 `/mission/state`를 대신하지 않습니다. 필드: `stamp_ns`, `env`, `mission_id`, `phase`(임무가 없으면 `idle`), `open`, `point`, `recovering`, `reason`, `goal`, `goal_seq`, `mode`, `delivery`, `target`, `observation_id`, `a_result`, `a_result_ns`, `stop_ns`, `stop_source`(`mock_a` 또는 `c_odom_judgement` — gazebo·real의 정지는 C의 `/odom` 추정, C-A1 #4), `cancel_sent`, `received`, `unreceived`, `closed_on_site`, `auto_on`, `auto_off_reasons`, `a_ready`, `a_session`, `storage_alarm`, 12-19 추가 `auto_hold_reasons`, `dock_arrival`, `dock_contact`, `dock_charging`, `d_link`, `ppe_recheck`, `ppe_recheck_ns`, `ppe_recheck_observation_id`, `a_session_changed`(뒤의 넷은 임무가 없으면 빠짐). 상태는 8.4 공개 ID가 아니라 C 내부 `phase`를 그대로 냅니다.

| 항목 | 내용 | 시험용 토픽 필드 | 구현 |
|---|---|---|---|
| `stamp` | C가 상태를 만든 ROS 시각 | `stamp_ns` | 시험용 있음 |
| `mission_id` | 임무 ID. 없으면 빈 값 | `mission_id`. **승인 또는 자동 출동이 받아들여질 때** 생김 | 시험용 있음 |
| `state` | 임무 상태 ID (8.4) | `phase`·`point`·`open` (C 내부 이름 그대로) | 시험용은 C `phase`. 공개 ID는 미구현 |
| `recovering` | 복구 잠금 여부. 상태와 따로 표시 | `recovering` (`phase=failed`도 잠금) | 시험용 있음 |
| `reason` | 교체·중단·잠금 사유 코드 | `reason` | 시험용 있음 |
| `target_key` | `(camera_id, session_id, track_id)` | `target` | 시험용 있음 |
| `ppe` | 장구 종류. 1차는 안전모 고정 | 없음 | 미구현 |
| `observation_id`, 촬영 시각 | 출동 근거 관측 | `observation_id`만. 촬영 시각은 저장하지 않음 | ID만 시험용 있음, 시각은 미구현 |
| `dispatch_mode` | 이 임무의 출동 방식 | `mode`: `operator`, `auto` | 시험용 있음 |
| `delivery_mode`, `goal_seq` | 고정·추종, 목표 교체 순번 | `delivery`, `goal_seq` | 시험용 있음 |
| `goal_id` | 현재 이동 목표 | `goal` | 시험용 있음 |
| `a_result`, `a_result_stamp` | A의 최종 결과와 시각 | `a_result`, `a_result_ns` | 시험용 있음 |
| `stop_stamp` | 정지 근거가 마지막으로 갱신된 시각(처음 멈춘 시각이 아님). 0이면 근거 없음 | `stop_ns`, 출처 `stop_source` | 시험용 있음 (gazebo·real은 C 추정) |
| `received` | 수령 기록 여부 | `received`, `unreceived`, `closed_on_site`, `cancel_sent` | 시험용 있음 |
| `auto_on`, `auto_off_reasons` | **현재** 자동 모드와 마지막으로 꺼진 사유 | `auto_on`, `auto_off_reasons`(켜져 있으면 빈 목록) | 시험용 있음. 켜기·끄기와 자동 출동은 12-19 구현 |
| `auto_hold_reasons` | 자동 모드가 켜져 있는데 출동하지 않는 사유 목록. B 프레임을 받을 때 갱신, 꺼져 있으면 빈 목록 | `auto_hold_reasons` | 시험용 있음 (12-19, [C 제안] D 미합의) |
| 수령 뒤 착용 재확인 | 수령 뒤 촬영된 같은 대상 관측의 안전모 판정. 수령 기록과 별개이며 임무를 바꾸지 않음 | `ppe_recheck`(수령 전 `""`, 이후 `unknown`·`worn`·`not_worn`), `ppe_recheck_ns`(판정이 바뀐 관측의 촬영 시각, 0이면 수령 뒤 관측 없음), `ppe_recheck_observation_id` | 시험용 있음 (12-19, [C 제안] B·D 미합의) |
| A 재시작 여부 | 열린 임무 도중 A 세션이 바뀜 | `a_session_changed` | 시험용 있음 (12-19, [C 제안] D 미합의) |
| A 연결·기록 상태 | C가 본 A 준비·세션, DB 경보 | `a_ready`, `a_session`, `storage_alarm` | 시험용 있음 (D-C1에 없던 C 추가) |
| D TCP 연결 상태 | C의 D용 TCP 서버 상태 | `d_link`: `alive`(서버 스레드 동작), `connected`(D 연결 있음), `errors`(서버 오류 누계). TCP가 꺼져 있으면 `null` | 시험용 있음 (12-19, [C 제안] D 미합의, 협업요청 C-D1.6 13절 #20) |
| `robot_id`, `candidates` | 배정 로봇과 후보 | 없음. C는 로봇 1대만 다루고 A 실행 세션 ID만 가짐 | 미구현 |
| `holds` | 승인 대기 목록. 자동 모드가 꺼져 있고 지금 승인하면 받아들여질 대상 최대 1건. 같은 대상이 2 s 안에 돌아오면 `hold_id` 유지(12-19 마지막 수정, 12-19 밤 모의 재확인 통과) | ROS에는 없음. TCP `holds`만: `implemented: true`, 항목 필드 10개 `hold_id`, `mission_id`(늘 `""`), `target_key`, `ppe`, `reason`(`auto_off`), `reason_text`, `candidates`(`null`), `robot_id`(`null`), `since`(벽시계 초), `source` | TCP만 있음 (12-19, [C 제안] D 미합의) |
| 충전 위치 도착 | C의 판정. `arrived` = A 위치가 충전 위치 반경 안이고 `/odom`으로 멈춰 있음. `not_arrived` = 반경 밖이거나 움직이는 중. `unset` = 위치·반경 설정 없음. `no_evidence` = A 상태가 없거나 오래됨, 위치를 모름, 반경 안인데 정지 여부를 모름 | `dock_arrival` | 시험용 있음 (12-19, [C 제안] A·D 미합의, C-A6) |
| 접점 연결 | A 상태에 접점 신호가 없어 늘 `not_provided_by_a` | `dock_contact` | 값 하나뿐 (A 제공 필요, C-A6 #5) |
| 충전 | `sim_charging` = gazebo에서 A 모의 배터리가 `charging=true`. `unconfirmed` = 그런 보고가 없음(**"충전 아님"이 아님**. 완충도 여기에 속함). `no_evidence` = A 상태가 없거나 오래됨. real에서는 `charging=true`여도 `unconfirmed` | `dock_charging` | 시험용 있음 (12-19, [C 제안] A·D 미합의, C-A6) |
| 수동 인계 상태, 도킹 요청·결과 | A의 제어권·도킹 결과를 반영 | 없음 | 미구현 (A 결정 전) |

### 8.4 상태 ID 대응 (제안)

C 코드의 상태, 4장의 후보 ID, D 모의 연결부의 값이 서로 다릅니다. D는 C 내부 이름에 직접 기대지 말고 아래 공개 ID를 쓰는 안입니다. **굵은 ID**는 4장 후보에 없어 추가가 필요합니다.

| C 코드 `phase` | 공개 상태 ID 제안 | 뜻 |
|---|---|---|
| (열린 임무 없음) | **`IDLE`** | 진행 중인 임무 없음. 로봇 상태의 `IDLE`과 다른 필드 |
| `pending` | `PREPARING` | 임무가 열렸고 이동 명령 전. 승인 대기가 아님 |
| `sent`, `moving` (전달) | `NAVIGATING` | A 수락 대기 또는 이동 중. A 수락 여부는 따로 표시 |
| `await_stop` (전달) | **`CONFIRMING_STOP`** | A 최종 결과를 받았고 정지 근거 대기 |
| `receipt` | `WAITING_FOR_PICKUP` | 도착·정지 확인, 수령 대기 |
| `pending`, `sent`, `moving`, `await_stop` (복귀, `point=base`) | `RETURNING` | 복귀 준비부터 정지 확인까지 |
| `replacing` | **`REPLACING_GOAL`** | 추종 목표 교체 중 |
| `halting` | **`HALTING`** | C가 이동을 중단시키고 A 결과·정지 대기 |
| `operator_wait` | **`OPERATOR_WAIT`** | 재개·미수령 복귀·취소 중 운영자 판단 대기 |
| `cancelling` | **`CANCELING`** | 취소 요청 뒤 A 결과·정지 대기. 취소 완료 아님 |
| `completed` | `SUCCEEDED` | 복귀와 정지까지 확인 |
| `unreceived` | **`UNRECEIVED`** | 미수령으로 복귀·종료. 성공으로 세지 않음 |
| `cancelled` | `CANCELED` | 취소 종료. 출발 전 취소와 현장 확인 종료도 포함하므로 정지 근거는 따로 확인 |
| `rejected` | `FAILED` | A가 첫 목표를 거부 |
| `failed` | `FAILED` + `recovering=true` | 복귀 실패. 잠금이 풀리기 전에는 종료된 임무가 아님 |

4장의 `PENDING`은 승인 대기용으로 남기고(미구현. 승인 대기는 상태가 아니라 TCP `holds`로만 냄), `STOPPED_FOR_SAFETY`에 해당하는 C 상태는 지금 없습니다. 12-18 시험용 상태 토픽은 이 공개 ID로 바꾸지 않고 왼쪽 열의 `phase`(임무가 없으면 `idle`)를 그대로 냅니다(C 임의, D 미합의 — C-D1).

### 8.5 D → C 요청 (제안)

> **12-18 정정:** 이 절은 D 구현을 보기 전에 쓴 C 제안이며 결정 전입니다. 형식·전달 경로·A 확인의 뜻·연결부 담당은 C-D1.2 #2·#3·#12·#13에서 정합니다.

요청 하나에 서비스 하나(`/mission/request`, 가칭)를 쓰는 안입니다. 시험용 `Trigger`·`SetBool`(8.2)을 대신합니다. 아래 표의 "시험용 있음"은 8.2의 `/mission_demo/…` 서비스를 뜻합니다(C 임의, D 미합의 — C-D1).

- 요청 필드: `request_id`, `kind`, `mission_id`, `operator`(역할 ID, 실명 금지), `reason`, `robot_id`(1차는 빈 값).
- 응답 필드: `request_id`, `accepted`, `reason_codes`(목록), `mission_id`, `stamp`.
- 같은 `request_id`가 다시 오면 다시 실행하지 않고 처음 결과를 돌려줍니다. 지금은 일부 함수만 `duplicate_request`로 거부하거나 이전 결과를 주므로 통일이 필요합니다(미구현).
- 요청에 적힌 임무가 현재 임무와 다르면 거부합니다.
- 3단계(A 확인)는 응답에 넣지 않습니다. D는 8.3의 상태에서 A 결과와 정지 근거를 보고 판단합니다. A 응답이 없으면 "확인 안 됨"입니다.

| `kind` | C가 받는 조건 | 3단계 확인 근거 | 구현 |
|---|---|---|---|
| `approve` | 열린 임무와 복구 잠금이 없고 출동 조건 충족 | A 수락(출발), 이후 A 최종 결과와 정지 | 시험용 있음. 요청 ID·대상 지정은 미구현 |
| `cancel` | 열린 임무가 있으면 항상 | 이동 중이었다면 A 최종 결과와 그 뒤의 정지 근거. 출발 전이면 A 확인 불필요 | 시험용 있음. 요청 ID·임무 지정은 로직만 |
| `auto_on` | 복구 잠금·입력 단절이 없고 입력원·지도·설정·A 세션이 확인됨 | A 확인 없음. C의 `auto_on`으로 확인 | 시험용 있음(`/mission_demo/auto_on`, TCP `auto_on`, 12-19). 응답은 `c_reply`로 끝남 |
| `auto_off` | 항상. 진행 중인 임무는 취소하지 않음 | 위와 같음 | 시험용 있음(`/mission_demo/auto_off`, TCP `auto_off`, 12-19). 응답은 `c_reply`로 끝남 |
| `pickup` | 수령 대기, 최신 정지 근거, 수령 대기 시작 뒤 촬영된 같은 대상의 유효한 관측(12-19) | A 확인 없음. `received`로 확인. 복귀는 따로 확인 | 시험용 있음(`/mission_demo/receive`). 요청 ID·운영자 기록 없음 |
| `unreceived` (미수령 복귀) | 지금 코드는 **`operator_wait`에서만**. 수령 대기에서는 먼저 취소하거나 수령 기한이 지나야 함 | 복귀 목표의 A 결과와 정지 | 시험용 있음(`/mission_demo/return_unreceived`, 운영자 `console_no_identity`). 수령 대기에서 바로 받을지 합의 필요 |
| `resume` | `operator_wait`, 새 유효 관측, 정지 근거 | 새 목표의 A 결과 | 시험용 있음(`/mission_demo/resume`, 운영자 `console_no_identity`) |
| `recover`, `close_on_site` | 복구 잠금 중. 정지 근거 또는 현장 확인 필요. `close_on_site`는 C의 `/odom`이 신선하고 이동 중이면 거부(`robot_moving`, 12-19) | 정지 근거 또는 현장 확인 기록 | 시험용 있음(`/mission_demo/recover`, `/mission_demo/close_on_site`). 현장 종료의 운영자는 `console_no_identity`, 근거는 고정 문장 |
| `manual_handover` | 열린 자동 임무가 있으면 먼저 취소 | A의 정지 근거와 수동 제어권 전환 확인 | **미구현**. A의 제어권 상태도 없음(A 합의 선행). C의 몫인 "자기 목표 취소 후 자동 재개 없음"은 `/mission_demo/cancel`로 가능 |
| `dock_retry` | 도킹 실패 뒤 | A의 도킹·충전 근거 | **미구현** |

이 표의 `kind`는 D 문서의 `approve`, `cancel`, `auto_on`, `auto_off`, `pickup`을 따른 제안이고 나머지는 C가 붙인 가칭입니다. 실제 C 창구는 아직 이 이름과 맞지 않습니다(예: 수령은 `/mission_demo/receive`, C-D1.2 #6).

#### 보관함 적재 확인 `confirm_load` (12-22, [C 제안] A·D 미합의, 시범)

`sim_locker_enabled`(기본 `false`, `env:=mock`·`gazebo`만)를 켰을 때만 있습니다. 끄면 아래 이름은 모두 나오지 않고 `confirm_load`는 `unknown_kind`로 거부됩니다. 형식에 대한 D 의견은 [C 협업요청 「D에게」](../parts/C_임무_운영_통합/협업요청.md#d에게-관제)의 표에 받습니다.

| 경로 | 형식 |
|---|---|
| D↔C TCP | 기존 `request`에 `kind=confirm_load`. `mission_id`·`operator` 필수. 답은 `c_reply`이고 `a_expected=true`면 인계점 목표의 `a_result`가 따라옴 |
| C 시험용 토픽 `/mission_demo/confirm_load` → `/mission_demo/confirm_load_reply` (`std_msgs/msg/String`, 깊이 10) | TCP와 같은 JSON 한 건. `confirm_load`와 아래 `reconfirm_target`만 받음. `a_result`는 오지 않음. D 화면이 TCP 연결을 쓰는 동안 쓰는 운영자 도구용이며 D가 구현할 대상이 아님 |

```json
{"v": 1, "type": "request", "sent_ms": 0, "request_id": "D-1-7", "kind": "confirm_load", "mission_id": "demo-…", "operator": "op1", "args": {}}
```

- **중복 방지:** 두 경로가 같은 표와 DB를 씁니다. 같은 `request_id`의 같은 요청은 첫 답을 다시 받고, 다른 내용이면 `request_id_reused`입니다. 거부된 뒤 다시 시도할 때는 새 `request_id`를 씁니다.
- **상태:** `point=locker`가 추가됩니다. 이동은 `NAVIGATING`, 정지 확인은 `CONFIRMING_STOP`, 적재 대기(`phase=loading`)는 `WAITING_FOR_LOAD`입니다. 목표 ID는 `<임무 ID>/locker[/n]`입니다.
- **TCP `state` 추가 필드:** `locker_enabled`, `loaded`, `load_started_ms`(0이면 아직 없음), `load_timeout_ms`. ROS `mission_state`에서는 `locker_enabled`, `loaded`, `load_started_ns`, `load_timeout_ns`입니다.
- **D 화면:** 적재 확인 버튼과 적재 대기 표시는 **미구현**입니다. 이 규격은 D와 합의하지 않았습니다.
- **기록:** DB `d_requests`의 `note`로 D TCP 요청과 C 시험용 토픽 요청을 구분합니다.
- **제한 시간:** `sim_load_timeout_ns` 120 s(ROS 시각, 정확히 120 s부터 초과). 넘으면 `reason=load_timeout`, `unreceived=true`로 대기점에 돌아가고 자동 모드가 꺼집니다.
- **거부 사유:** `mission_mismatch`, `not_loading`, `load_timeout`, `operator_required`, `stop_evidence`, `estop_active`, `clock_reversed`, `clock_unset`, `storage_failure`와 8.7의 로봇·B 입력 사유(`input_lost` 등).

**대상 재확인 `reconfirm_target` (C 시험용 토픽에서만, 12-22, C 임의·B·D 미합의).** 보관함에 다녀오는 동안 B가 작업자에게 새 추적 ID를 줬을 때, 운영자가 새 ID를 직접 지정합니다. TCP에서는 `unknown_kind`라 D 규격은 바뀌지 않습니다.

- 요청: `mission_id`·`operator`·`args.track_id`(0 이상 정수) 필수. C는 ID를 저절로 바꾸거나 추천하지 않습니다.
- 받는 조건: 적재 확인 뒤 인계점에 도착해 정지가 확인된 상태. `phase=receipt`이거나, 도착 뒤 대상을 놓쳐(`target_changed`, `target_lost`, `target_expired`, `position_invalid`) `operator_wait`일 때입니다. 같은 카메라·세션의 새 관측에서 확정 미착용자가 정확히 1명이고 그 ID가 요청과 같아야 합니다.
- 성공하면 `target`만 바뀌고 `phase=receipt`입니다. **수령이 아닙니다.** 그 뒤 새 관측이 온 다음 `receive`를 따로 부릅니다.
- 거부 사유: `not_at_handover`, `confirmed_state`(확정 미착용자 없음), `ambiguous_target`, `track_mismatch`, `previous_target_visible`, `old_observation`, `conflicting_frame`, `source`, `operator_required`, `stop_evidence`, `estop_active`와 로봇 상태 사유.
- 기록: 이전·새 ID, 운영자, 요청 ID, 관측 ID를 임무 DB에 남깁니다.

### 8.6 D-C1 항목별 C 의견 (제안)

D 협업요청 원문의 의견 칸은 D 문서라 채우지 않았습니다.

> **12-18 정정:** 이 표는 D 구현을 보기 전의 의견입니다. D 코드와 C 코드 사실에 맞춘 답변 초안은 [C-D1](../parts/C_임무_운영_통합/협업요청.md#c-d1-운영자-승인취소-창구-이름) C-D1.5이며, 그쪽이 최신입니다. 특히 #6 전달 경로는 C가 정할 일이 아니며 C-D1.2 #3에서 사용자·D와 결정합니다.

| D-C1 | D 제안 | C 의견 | 지금 상태 |
|---|---|---|---|
| 1 승인 대기 필드 | 임무 ID, 대상 키, 장구, 보류 시작 시각, 사유, 촬영 시각 | 필드에는 동의. 단, 승인 전에는 임무 ID가 없으므로 별도 `hold_id`를 쓰고 `mission_id`는 빈 값 허용을 제안. D는 승인 요청에 `hold_id`를 넣는 방향 | TCP `holds`로 구현(12-19, [C 제안] D 미합의). 촬영 시각은 없음 |
| 2 사유 코드 | 코드 목록 고정, 문구도 제공 | 코드 목록 고정에 동의. 사유는 한 번에 여러 개이므로 **목록**으로 전달. 문구는 C가 코드표(8.7)로 설명하고 화면 문구는 D가 관리 | 코드는 있음. 고정 계약 아님 |
| 3 배정·후보 | 1대일 때도 같은 형태 | 형태에는 동의. 1차는 로봇 1대 고정 | **미구현** |
| 4 로봇 지정(U9) | 1차는 지정 안 함 | 동의 | 코드와 일치 |
| 5 자동 모드 범위(U8) | 1차는 전체 | 동의. C의 자동 모드는 전체에 하나 | 구현(12-19, 모의·Gazebo 확인, 관측은 가짜 B) |
| 6 전달 경로(U1) | 함께 결정 | C 제안: C의 임무 상태와 요청만 C가 ROS로 제공하고, A·B 값은 D가 직접 구독(D는 이미 직접 구독 중). 결정은 사용자·D(C-D1.2 #3) | **미정** |

### 8.7 사유 코드 (12-17 코드 기준, 고정 계약 아님)

> 사유 코드 이름은 **잠정(C 임의, D 미합의) — 협업요청 C-D1**입니다.

| 분류 | 코드 |
|---|---|
| 대상·관측 | `target`, `confirmed_state`, `no_frame`, `no_valid_candidate`, `ambiguous_target`, `old_frame`, `old_observation`, `conflicting_frame`, `duplicate_observation`, `confirmation` |
| B 입력 | `source`, `source_lost`, `source_changed` |
| 로봇·A 상태 | `no_heartbeat`, `robot_ready`, `robot_session`, `robot_state_stale`, `robot_state_lost`, `robot_session_changed`, `stop_evidence`, `robot_not_ready`, `robot_moving`(현장 종료 거부, 12-19 [C 제안]) |
| 적재·센서·배터리 | `load`, `sensors`, `battery_unknown`, `battery_low`, `battery_floor_unset` |
| 전달점·지도·설정 | `handover_point`, `handover_point_changed`, `map_version`, `map_version_changed`, `map_changed`, `config_version`, `config_changed`, `delivery_mode`, `response_timeout_unset`, `stop_timeout_unset`, `frame_timeout_unset` |
| 추종·위험구역 | `follow_unset`, `robot_position`, `no_direction`, `in_hazard_zone`, `outside_drivable`, `invalid_area` |
| 자동 모드·재출동 | `auto_off`, `default_off`, `operator_off`, `restart`, `redispatch_limit_unset`, `redispatch_time_unknown`, `redispatch_wait`, `redispatch_old_observation`, 12-19 추가 `cooldown_wait`(모든 대상 공통 대기), `cooldown_unset`, `already_on`, 자동 모드가 저절로 꺼진 사유 `source_lost`·`robot_state_lost`·`recovery_lock` 등, 12-22 추가 `d_disconnected`(D 단절로 꺼짐. 막힌 동안 `auto_on` 거부 사유로도 씀. 끄는 정책은 D 동의, 코드 이름은 C 임의) |
| 승인 대기 (TCP만, 12-19 [C 제안]) | `hold_mismatch`(`approve`의 `hold_id`가 지금 대기 항목과 다름) |
| 이동 중단 | `target_changed`, `target_lost`, `target_expired`, `input_lost`, `input_invalid`, `position_invalid`, `goal_rejected`, `goal_aborted`, `goal_canceled`, `return_failed`, `receipt_timeout`, `operator_cancel` |
| 잠금·기록·시각 | `active_mission`, `recovery_lock`, `restart`(C 재시작 잠금의 사유로도 씀, 12-19 [C 제안]), `clock_reversed`, `clock_unset`, `storage_failure` |
| 수령 거부 (12-19 [C 제안]) | `no_open_mission`, `not_receipt`, `stop_evidence`, `robot_not_ready`, `no_frame`, `old_observation`, `target_expired`, `position_invalid`, `target_changed`, `target_lost`, `input_lost`, `input_invalid`, `refused_by_controller` |

주요 코드를 모은 표이며 `no_heartbeat`, `no_frame`, `no_valid_candidate`, `ambiguous_target`은 임무 노드(12-18부터 gazebo·real 포함)의 승인 응답에서만 나옵니다. 이 표의 전체 목록은 계약을 고정할 때 코드와 다시 대조합니다. D-C1의 "위험구역"은 추종 목표 계산에서만 나옵니다. 고정 전달점의 구역 검사는 C에 없습니다. "지도 불일치"는 지금 지도 버전이 없거나 출동 뒤 바뀐 경우만 구분하며, B·A의 지도 버전과 대조하지 않습니다.

### 8.8 임무 DB 읽기

> 표·열 구성과 기록 방식, 임무 ID 형식(`demo-<uuid32>`)과 목표 ID 형식(`<임무 ID>/handover[/n]`, `<임무 ID>/base`)은 **잠정(C 임의, D 미합의) — 협업요청 C-D1 (C-D1.3 #5)**입니다.

> **12-22 추가(D-C2, D 동의):** `wall_ms`, `run_id`, 실행 표 `runs`, `PRAGMA user_version`. D 동의는 [D 협업요청](../parts/D_대시보드/협업요청.md) 「C 협업요청 『D에게』 표에 대한 D 답」에 있습니다. 실행 표와 그 열의 이름, 버전 번호는 **C 임의, 다른 파트 미합의**입니다. 이 절이 DB의 유일한 설명서입니다.

SQLite 파일 하나입니다. `approvals`, `events`, `dispatch_log`, `runs`, `d_replies`, `hold_inputs`는 C가 시작할 때 만듭니다. `d_requests`, `ppe_rechecks`, `dock_evidence`는 **첫 기록 때 만들어지므로** 파일에 없을 수 있습니다. C 상세설계서 7절의 `missions`·`goals` 표는 설계안이고 만들지 않았습니다.

| 표 | 열 | 내용과 D의 용도 |
|---|---|---|
| `approvals` | `mid`, `obs` | 임무 ID와 근거 관측 키 `[camera_id, session_id, observation_id]`(JSON). 자동 출동 임무도 들어감 |
| `events` | `seq`, `event`, `snapshot`, `wall_ms`, `run_id` | 상태가 바뀔 때마다 임무 전체를 JSON으로 저장. `seq`가 가장 큰 행이 현재 상태. 임무별 이력은 `snapshot.mid`로 모음 |
| `dispatch_log` | `seq`, `kind`, `now`, `request`, `data`, `wall_ms`, `run_id` | 자동 모드 `on`(운영자, 입력원·지도·설정 버전·A 세션, 그때의 입력과 설정)/`off`(꺼진 사유. D 단절로 꺼지면 `d_disconnected`), 자동 출동 보류 `hold`(새 사유는 바로, 같은 임무 ID·같은 사유는 대상이 바뀌어도 10 s에 한 번. 12-19 마지막 수정, C 임의, 12-19 밤 모의 재확인 통과. TCP의 승인 대기 `holds`와 다르며 `holds`는 DB에 남지 않음), 거부 `refused`, 취소 `cancel`, 재개 `resume`, 늦은 A 응답 `late_result`, 저장 실패 `storage_failure` 등. `data`는 JSON |
| `runs` | `id`, `env`, `wall_ms`, `config_version` | C를 시작할 때마다 한 행(12-22). `env`는 C 시작 인자 그대로(`mock`·`gazebo`·`real`), `wall_ms`는 시작 시각, `config_version`은 그때의 설정 버전. 끝난 시각은 남기지 않음 |
| `d_requests` | `seq`, `now`, `request`, `data`, `wall_ms`, `run_id` | D의 TCP 요청과 C 답의 감사 기록(협업요청 C-D1.6 13절 #13). 결정에는 쓰지 않음 |
| `d_replies` | `request`, `now`, `key`, `c_reply`, `a_result`, `watch` | D 요청 ID마다 한 행. C 재시작 뒤 같은 요청이 다시 와도 두 번 실행하지 않으려고 남김(C 임의, D 미합의). `now`는 ROS ns. `key`는 같은 ID에 다른 내용이 왔는지 가리는 C 내부 값, `c_reply`·`a_result`는 D에 보낸 답(JSON), `watch`는 `a_result`를 기다리는 C 내부 값. 실행 직전에 `c_reply` 없이 만들고 답이 정해지면 **제자리에서 채움**. `c_reply`가 NULL이면 실행 중이었거나 C가 도중에 끝난 것, `a_result`가 NULL이거나 JSON `null`이면 A 결과가 아직 없거나 없는 요청. D는 `request`, `c_reply`, `a_result`만 읽음 |
| `hold_inputs` | `seq`, `now`, `kind`, `request`, `log_seq`, `reasons`, `causes`, `captured_ns`, `data` | 출동을 보류·거부하거나 자동 모드가 대상을 못 찾았을 때의 입력(C 임의, B·D 미합의). 결정에는 쓰지 않음. `kind`는 `hold`·`refused`·`auto_wait`, `log_seq`는 설명하는 `dispatch_log.seq`(`auto_wait`는 NULL), `reasons`·`causes`는 JSON 목록(판정 사유·입력 쪽 원인), `captured_ns`는 근거 프레임 촬영 시각(ROS ns, 프레임이 없으면 NULL), `data`는 JSON(`input`, `robot_session`, `robot_stamp_ns`). `auto_wait`는 바뀔 때만 남고 같은 사유는 10 s에 한 번이라 횟수를 통계로 쓰지 않음 |
| `ppe_rechecks` | `seq`, `now`, `mission`, `observation`, `captured_ns`, `result` | 수령 뒤 착용 재확인(12-19, [C 제안] B·D 미합의). 판정이 바뀔 때만 한 행. `result`는 `worn`·`not_worn`·`unknown`. 행이 없으면 수령 뒤 관측이 없었다는 뜻 |
| `dock_evidence` | `seq`, `now`, `arrival`, `contact`, `charging`, `data` | 충전 위치 도착·접점·충전 판정(12-19, [C 제안] A·D 미합의). 세 값 중 하나라도 바뀔 때만 한 행이고 행 사이는 최소 1 s입니다(12-19 마지막 수정, C 임의, 12-19 밤 모의 재확인 통과). 1 s 안의 변화는 그 뒤에도 남아 있으면 늦게 기록되고, 그 전에 되돌아가면 DB에 남지 않으므로 지금 값은 상태 필드로 봅니다. `data`는 근거 JSON: `fresh`, `charging`, `robot_xy`, `moving`, `dock`, `battery`, `mission_id`, `goal`, `goal_succeeded`(C 목표의 성공 여부. 도착 판정에는 쓰지 않음). mock에서는 만들어지지 않음 |

**시각과 실행 (12-22)**

- `wall_ms`는 그 행을 쓸 때 C PC의 벽시계(UTC, Unix ms)입니다. 날짜 검색과 표시에만 쓰고, C는 판정에 쓰지 않습니다. PC 시각이 바뀌면 되돌아갈 수 있으므로 **순서는 `seq`로** 봅니다. `now`와 `snapshot` 안의 `*_ns`는 전과 같은 ROS ns입니다.
- `run_id`는 `runs.id`와 같습니다. C를 다시 시작하면 새 값이고, 한 임무가 여러 실행에 걸치면 행마다 다를 수 있습니다.
- 12-22 이전 행은 두 열이 **NULL**이고 채워 넣지 않습니다. 그 행의 환경은 알 수 없으므로 통계에서 「환경 미상」으로 둡니다.
- 제자리에서 바뀌는 `events`의 마지막 `stopped` 행은 `wall_ms`·`run_id`도 마지막 갱신 값으로 바뀝니다.

**스키마 버전 (12-22)** — `PRAGMA user_version`

| 값 | 뜻 |
|---|---|
| 0 | 12-22 이전. `wall_ms`, `run_id`, `runs` 없음 |
| 1 | 지금 |

- C가 옛 파일을 열면 자동으로 1로 올립니다. 기존 행과 열은 그대로 두고 한 트랜잭션으로 처리하므로, 도중에 실패하거나 종료되면 옛 상태로 되돌아갑니다. 별도 백업 파일은 만들지 않습니다.
- C가 모르는 더 높은 버전이면 파일을 바꾸지 않고 시작하지 않습니다. D도 모르는 버전이면 그렇다고 표시합니다.
- 옛 C로 버전 1 파일을 열어도 동작하며, 그때 쓴 행은 두 열이 NULL입니다.
- D는 읽기 전용이라 파일을 올리지 않습니다. 옛 이력 파일(버전 0)을 직접 열 때는 새 열이 없을 수 있습니다.

```sql
-- 환경별 임무 수. 임무가 처음 기록된 실행의 환경으로 센다. 옛 행은 NULL.
SELECT r.env, count(*) FROM (
    SELECT min(seq) AS seq FROM events GROUP BY json_extract(snapshot,'$.mid')) f
JOIN events e ON e.seq = f.seq LEFT JOIN runs r ON r.id = e.run_id
GROUP BY r.env;
```

`snapshot`에서 D가 쓸 항목은 `mid`, `target`, `phase`, `point`, `mode`, `delivery`, `goal_seq`, `result`, `result_ns`, `stop_ns`, `received`, `unreceived`, `recovering`, `reason`, `last_ns`, `basis`입니다. 수령 근거는 `basis.receipt`에 있습니다(12-19, [C 제안] D 미합의): `observation_id`, `captured_ns`(촬영 시각), `position`(`[x, y, z]`), `frame_id`, `stop_ns`, `stop_goal`, `waiting_since_ns`(수령 대기 시작), `received_ns`. 시각은 ROS ns입니다. 12-19 이전 DB에는 없습니다. 종료 상태는 `completed`, `unreceived`, `cancelled`, `rejected`이고 `failed`는 잠긴 상태입니다.

```sql
-- 임무별 마지막 상태
SELECT json_extract(snapshot,'$.mid') AS mid,
       json_extract(snapshot,'$.phase') AS phase,
       json_extract(snapshot,'$.received') AS received,
       max(seq) AS seq
FROM events GROUP BY mid;
```

**읽기 규칙 (제안)**

1. `file:<경로>?mode=ro` URI로 엽니다.
2. 짧은 조회만 하고 결과를 바로 끝까지 읽어 닫습니다. **읽기 트랜잭션을 열어 두지 않습니다.** 12-17 확인에서 D 쪽 읽기 트랜잭션이 열려 있자 이동 중이던 C의 쓰기가 5초 뒤 `database is locked`로 실패했고, 다음 쓰기에서 임무가 `storage_failure` 복구 잠금으로 들어갔습니다(모의, 일회성 확인, 증거 미보관).
3. 화면의 실시간 상태는 DB 반복 조회가 아니라 8.3의 상태로 받습니다. DB는 이력과 통계에 씁니다. 시연 중 큰 통계 조회는 피합니다.

**지금의 한계**

- launch(`mission_demo.launch.py`, `mission.launch.py`)의 기본값은 `db_path:=:memory:`라서 다른 프로세스가 읽을 수 없습니다. 이력을 보려면 파일 경로를 주어야 합니다. 시연은 실행마다 새 파일을 씁니다(사용자 결정 12-22, D 답).
- `wall_ms`를 뺀 시각은 모두 C 노드의 ROS 시각(ns)이며 벽시계가 아닙니다. `demo_clock:=true`면 100초에서 시작하는 시험 시계입니다. 실행이 다르면 ROS 시각을 서로 비교할 수 없습니다.
- `robot_id` 열이 없습니다. `ppe_rechecks`, `dock_evidence`, `d_replies`, `hold_inputs`에는 `wall_ms`와 `run_id`가 없습니다.
- 운영자는 자동 모드, 재개, 미수령 복귀, 현장 종료 기록에만 남습니다. 승인·취소·수령에는 남지 않습니다. 12-18 시험용 서비스로 들어온 재개·미수령 복귀·현장 종료는 운영자가 자리표시 `console_no_identity`로 기록됩니다(실제 운영자 아님, C 임의 — C-D1).
- 잠금(`recovering`) 중 정지 근거 갱신은 `events`의 마지막 `stopped` 행을 제자리에서 갱신하며 `seq`가 늘지 않습니다(12-18). `seq` 증가로만 새 기록을 읽으면 이 갱신을 놓치므로, 잠금 중 상태는 마지막 행의 `snapshot`을 다시 읽어야 합니다([C-D1](../parts/C_임무_운영_통합/협업요청.md#c-d1-운영자-승인취소-창구-이름) C-D1.3 #5).
- 승인 시도 이전의 단순 거부(`no_heartbeat`, `no_frame`, `ambiguous_target`, `active_mission` 등)는 DB에 남지 않고 서비스 응답과 로그에만 있습니다. `hold`의 `mid`는 열리지 않은 임무의 번호일 수 있으므로 임무 수로 세지 않습니다.
- `snapshot`은 C 내부 구조라 바뀔 수 있습니다. WAL 전환과 읽기용 뷰는 C 코드 변경이 필요한 제안이며 미구현입니다.

### 8.9 D와 정할 것

> 12-18부터 D와 정할 항목의 기준은 [C-D1](../parts/C_임무_운영_통합/협업요청.md#c-d1-운영자-승인취소-창구-이름) C-D1.2(17개 항목, 선택지·C 제안 포함)와 C-D1.6(TCP 전문 제안의 남은 결정)입니다. 전달 경로는 TCP로 결정됐습니다(C-D1.2 #3). 아래 표는 그 이전 요약이며, #1의 "`project_robot_interfaces`에 정의"는 TCP 결정으로 D↔C 구간에 해당하지 않습니다.

| # | 항목 | C 제안 |
|---|---|---|
| 1 | 상태 토픽·요청 서비스의 이름과 메시지 패키지 | 8.3·8.5, `project_robot_interfaces`에 정의. 그때까지는 시험용 `/mission_demo/mission_state`·`/mission_demo/…` 서비스(8.2, C 임의) |
| 2 | 승인 대기 항목의 ID와 승인 요청에 넣을 값 | `hold_id` |
| 3 | 공개 상태 ID 추가와 사유 코드 고정 | 8.4·8.7 |
| 4 | 수령 대기에서 미수령을 바로 받을지 | 미정 |
| 5 | 지금 가능한 조작 목록을 C가 줄지 (D의 U2) | 미정. 주더라도 요청 때 C가 다시 검사 |
| 6 | DB 파일 위치와 부족한 열 | 미정 |

## 메카넘 구동 검토

보유 장비 Raspbot V2는 제조사 자료상 메카넘 휠과 독립 구동 모터를 사용합니다. `examples/manual/manual_jiy.py`는 수동모드 시험용으로 Flask 요청을 Raspbot_Lib 모터 명령으로 바꾸며, ROS/Gazebo 연동은 하지 않습니다. 전진·후진·제자리 좌우회전·정지만 제공합니다. 현재 ROS 초안도 `linear.x`와 `angular.z`만 정의해 이 버튼 동작을 대응시킬 수 있지만 횡이동 명령은 정의하지 않았습니다.

Gazebo에서 기존 버튼 동작만 재현하는 첫 단계는 `linear.x`와 `angular.z`로 구성할 수 있습니다. 메카넘의 횡이동까지 지원할지는 별도 범위 결정이 필요합니다. 기존 Flask 명령을 Gazebo 출력으로 바꾸는 경로와 ROS 노드 경계도 함께 정해야 합니다. 공통 제어 인터페이스는 다음 중 선택해야 합니다.

- `geometry_msgs/msg/Twist`를 사용할 경우 `linear.y`를 횡이동으로 정의하고, 실물 드라이버와 Gazebo 플러그인의 축·부호·단위를 맞춥니다.
- 또는 실물 모터 드라이버에 맞춘 하위 인터페이스를 두고 공통 주행 명령으로 변환합니다.

[Yahboom 제품 안내](https://www.yahboom.store/collections/raspberry-pi-5-series/products/raspbot-v2)는 ROS 2 Humble 기준을 제시합니다. 팀 표준 Jazzy 환경에서 제조사 드라이버를 그대로 사용할 수 있는지는 확인되지 않았습니다. Pi에서 동작 중인 수동조작 방식과 패키지·ROS 의존성을 먼저 확인합니다. 이 내용은 검토 사항이며 인터페이스 확정이나 구현 완료를 뜻하지 않습니다.
