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
| `session_id` | 입력 재연결·트래커 초기화·**B 노드 재시작**마다 바뀌는 식별자(C-1.6 #6, 12-18). B 구현 형식은 `<camera_id>-<꼬리표>-s<번호>`(꼬리표는 노드 시작마다 무작위 6자리, 예 `raspbot_cam_0-3fa91c-s1`). 값 전체를 불투명 문자열로 비교하고 형식을 해석하지 않는다. 가짜 노드는 시험용 고정값(`fake_cctv_0-s0`) |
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

> **상태: C 제안 — D와 미합의.** 근거는 [변경사항](../../변경사항.md) 2~4장, 12-17 C 코드, origin/main의 `docs/parts/D_대시보드/협업요청.md`(D-C1)입니다. 이 절의 토픽·서비스·필드 이름은 모두 제안이며 아직 만들지 않았습니다.
>
> 8.2의 시험용 창구를 내는 임무 노드·가짜 A·launch(`src/robot_mission`의 `mission_node.py`, `mission_bridge.py`, `mock_a.py`, `launch/`)는 **모의 전용 구현**입니다. 실제 A, Gazebo, 실물에는 연결하지 않으며 D 연결 계약도 아닙니다. 실행 방법은 [모의 리허설 안내](../../test/C/README.md)에 있습니다. 임무 로직과 DB 코드는 `fixed_mission.py`, `dispatch.py`, `follow.py`에 있습니다.

구현 표시는 셋으로 나눕니다. **시험용 있음**: 모의 전용 임무 노드에서 ROS로 호출할 수 있음. **로직만**: C 내부 함수와 모의 시험만 있고 ROS 창구가 없음. **미구현**: 로직도 없음.

### 8.1 경계

- D의 버튼은 요청입니다. 허용 여부는 C가 판단하고, 이동과 정지는 A의 보고로만 확인합니다.
- D는 A에 자동 이동 목표나 취소를 직접 보내지 않습니다. 수동 조작 입력은 A가 수동 제어권 전환을 확인한 뒤 A가 제공하는 수동 입력 경로로만 보냅니다.
- 임무 DB에는 C만 씁니다. D는 읽기만 합니다.
- 화면의 취소는 비상 정지가 아닙니다.

### 8.2 시험용 창구와 한계 (모의 전용)

| 이름 | 형식 | 실제 의미 |
|---|---|---|
| `/mission_demo/approve` | `std_srvs/srv/Trigger` | 최신 관측에서 조건을 만족하는 대상이 정확히 1명일 때 임무를 엽니다. 성공이면 `message`는 임무 ID, 실패면 사유 코드(여러 개면 쉼표로 연결) |
| `/mission_demo/cancel` | `std_srvs/srv/Trigger` | 현재 열린 임무를 취소합니다. `message`는 `requested`, `recorded`, `repeated` 등의 처리 결과 |
| `/mission_demo/command` · `/mission_demo/status` | `std_msgs/msg/String` (JSON) | C와 **가짜 A** 사이의 시험 통신입니다. `status`는 C의 임무 상태가 아닙니다 |

이 창구는 모의 리허설용이며 D 연결 계약으로 쓰지 않습니다.

- `Trigger`에는 요청 필드가 없어 요청 ID, 운영자, 임무 ID, 대상을 보낼 수 없습니다. 화면에서 보던 임무와 실제로 취소되는 임무가 같은지 확인할 수 없습니다.
- 재전송을 구분하지 못합니다. 응답을 못 받아 승인을 다시 보냈을 때 앞 임무가 이미 끝났다면 새 관측으로 새 임무가 열릴 수 있습니다.
- 승인의 `success=true`는 임무가 열렸다는 뜻입니다. A의 수락이나 출발이 아닙니다.
- 취소의 `success=true`는 C가 처리했다는 뜻입니다. 정지 확인이 아닙니다. 수령 대기에서 취소하면 임무가 끝나지 않고 운영자 판단 대기(`operator_wait`)로 가며, 한 번 더 취소해야 끝납니다.
- C 임무 상태를 내는 토픽이 없습니다. 지금은 노드 로그(`trace ...`)와 DB에만 남습니다.
- 수령 확인 창구가 없어 리허설 흐름은 수령 대기(`receipt`)에서 멈춥니다.
- 적재·센서·배터리·전달점·지도 버전은 모의 고정값(`SIM_ONLY_*`)입니다. 승인 성공이 실제 출동 조건 충족을 뜻하지 않습니다.

### 8.3 C → D 임무 상태 (제안)

토픽 `/mission/state`(가칭)를 제안합니다. 상태가 바뀔 때와 일정 주기로 발행해 D가 단절을 판정할 수 있게 합니다. 메시지 형식, 주기, QoS는 미정입니다.

| 항목 | 내용 | 현재 C 코드의 근거 | 구현 |
|---|---|---|---|
| `stamp` | C가 상태를 만든 ROS 시각 | 없음 | 미구현 |
| `mission_id` | 임무 ID. 없으면 빈 값 | `mid`. **승인 또는 자동 출동이 받아들여질 때** 생김 | 로직만 |
| `state` | 임무 상태 ID (8.4) | `phase`와 `point` | 로직만 |
| `recovering` | 복구 잠금 여부. 상태와 따로 표시 | `recovering` 또는 `phase=failed` | 로직만 |
| `reason` | 교체·중단·잠금 사유 코드 | `reason` | 로직만 |
| `target_key` | `(camera_id, session_id, track_id)` | `target` | 로직만 |
| `ppe` | 장구 종류. 1차는 안전모 고정 | 별도 필드 없음 | 미구현 |
| `observation_id`, 촬영 시각 | 출동 근거 관측 | `basis.observation_id`만 저장. 촬영 시각은 저장하지 않음 | ID만 로직, 시각은 미구현 |
| `dispatch_mode` | 이 임무의 출동 방식 | `mode`: `operator`, `auto` | 로직만 |
| `delivery_mode`, `goal_seq` | 고정·추종, 목표 교체 순번 | `delivery`, `goal_seq` | 로직만 |
| `goal_id` | 현재 이동 목표 | `goal`(임무 ID와 구간으로 계산) | 로직만 |
| `a_result`, `a_result_stamp` | A의 최종 결과와 시각 | `result`, `result_ns` | 로직만 |
| `stop_stamp` | A 정지 근거의 시각. 0이면 근거 없음 | `stop_ns` | 로직만 |
| `received` | 수령 기록 여부 | `received`, `unreceived` | 로직만 |
| `auto_on`, `auto_off_reasons` | **현재** 자동 모드와 마지막으로 꺼진 사유 | `Controller.auto` | 로직만 |
| `robot_id`, `candidates` | 배정 로봇과 후보 | 없음. C는 로봇 1대만 다루고 A 실행 세션 ID만 가짐 | 미구현 |
| `holds` | 승인 대기·보류 목록 (8.6) | 없음 | 미구현 |
| 수동 인계·도킹·충전 상태 | A의 제어권·도킹·충전 근거를 반영 | 없음 | 미구현 |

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

4장의 `PENDING`은 승인 대기용으로 남기고(미구현), `STOPPED_FOR_SAFETY`에 해당하는 C 상태는 지금 없습니다.

### 8.5 D → C 요청 (제안)

요청 하나에 서비스 하나(`/mission/request`, 가칭)를 쓰는 안입니다. 시험용 `Trigger`를 대신합니다.

- 요청 필드: `request_id`, `kind`, `mission_id`, `operator`(역할 ID, 실명 금지), `reason`, `robot_id`(1차는 빈 값).
- 응답 필드: `request_id`, `accepted`, `reason_codes`(목록), `mission_id`, `stamp`.
- 같은 `request_id`가 다시 오면 다시 실행하지 않고 처음 결과를 돌려줍니다. 지금은 일부 함수만 `duplicate_request`로 거부하거나 이전 결과를 주므로 통일이 필요합니다(미구현).
- 요청에 적힌 임무가 현재 임무와 다르면 거부합니다.
- 3단계(A 확인)는 응답에 넣지 않습니다. D는 8.3의 상태에서 A 결과와 정지 근거를 보고 판단합니다. A 응답이 없으면 "확인 안 됨"입니다.

| `kind` | C가 받는 조건 | 3단계 확인 근거 | 구현 |
|---|---|---|---|
| `approve` | 열린 임무와 복구 잠금이 없고 출동 조건 충족 | A 수락(출발), 이후 A 최종 결과와 정지 | 시험용 있음. 요청 ID·대상 지정은 미구현 |
| `cancel` | 열린 임무가 있으면 항상 | 이동 중이었다면 A 최종 결과와 그 뒤의 정지 근거. 출발 전이면 A 확인 불필요 | 시험용 있음. 요청 ID·임무 지정은 로직만 |
| `auto_on` | 복구 잠금·입력 단절이 없고 입력원·지도·설정·A 세션이 확인됨 | A 확인 없음. C의 `auto_on`으로 확인 | 로직만 |
| `auto_off` | 항상. 진행 중인 임무는 취소하지 않음 | 위와 같음 | 로직만. 요청 ID 없음 |
| `pickup` | 수령 대기, 최신 정지 근거, 대상 관측 유효 | A 확인 없음. `received`로 확인. 복귀는 따로 확인 | 로직만. 요청 ID·운영자 기록 없음 |
| `unreceived` (미수령 복귀) | 지금 코드는 **`operator_wait`에서만**. 수령 대기에서는 먼저 취소하거나 수령 기한이 지나야 함 | 복귀 목표의 A 결과와 정지 | 로직만. 수령 대기에서 바로 받을지 합의 필요 |
| `resume` | `operator_wait`, 새 유효 관측, 정지 근거 | 새 목표의 A 결과 | 로직만 |
| `recover`, `close_on_site` | 복구 잠금 중. 정지 근거 또는 현장 확인 필요 | 정지 근거 또는 현장 확인 기록 | 로직만 |
| `manual_handover` | 열린 자동 임무가 있으면 먼저 취소 | A의 정지 근거와 수동 제어권 전환 확인 | **미구현**. A의 제어권 상태도 없음 |
| `dock_retry` | 도킹 실패 뒤 | A의 도킹·충전 근거 | **미구현** |

D 문서의 `kind` 중 `approve`, `cancel`, `auto_on`, `auto_off`, `pickup`은 그대로 맞췄고 나머지는 C가 붙인 가칭입니다.

### 8.6 D-C1 항목별 C 의견 (제안)

D 협업요청 원문의 의견 칸은 D 문서라 채우지 않았습니다.

| D-C1 | D 제안 | C 의견 | 지금 상태 |
|---|---|---|---|
| 1 승인 대기 필드 | 임무 ID, 대상 키, 장구, 보류 시작 시각, 사유, 촬영 시각 | 필드에는 동의. 단, 승인 전에는 임무 ID가 없으므로 별도 `hold_id`를 쓰고 `mission_id`는 빈 값 허용을 제안. D는 승인 요청에 `hold_id`를 넣는 방향 | **미구현.** 승인 대기 목록 자체가 없음 |
| 2 사유 코드 | 코드 목록 고정, 문구도 제공 | 코드 목록 고정에 동의. 사유는 한 번에 여러 개이므로 **목록**으로 전달. 문구는 C가 코드표(8.7)로 설명하고 화면 문구는 D가 관리 | 코드는 있음. 고정 계약 아님 |
| 3 배정·후보 | 1대일 때도 같은 형태 | 형태에는 동의. 1차는 로봇 1대 고정 | **미구현** |
| 4 로봇 지정(U9) | 1차는 지정 안 함 | 동의 | 코드와 일치 |
| 5 자동 모드 범위(U8) | 1차는 전체 | 동의. C의 자동 모드는 전체에 하나 | 로직만 |
| 6 전달 경로(U1) | 함께 결정 | C의 임무 상태와 요청만 C가 ROS로 제공하고, A·B 값은 D가 직접 구독하는 안. 변경사항 4장의 제공 주체와 같음 | **미정** |

### 8.7 사유 코드 (12-17 코드 기준, 고정 계약 아님)

| 분류 | 코드 |
|---|---|
| 대상·관측 | `target`, `confirmed_state`, `no_frame`, `no_valid_candidate`, `ambiguous_target`, `old_frame`, `old_observation`, `conflicting_frame`, `duplicate_observation`, `confirmation` |
| B 입력 | `source`, `source_lost`, `source_changed` |
| 로봇·A 상태 | `no_heartbeat`, `robot_ready`, `robot_session`, `robot_state_stale`, `robot_state_lost`, `robot_session_changed`, `stop_evidence` |
| 적재·센서·배터리 | `load`, `sensors`, `battery_unknown`, `battery_low`, `battery_floor_unset` |
| 전달점·지도·설정 | `handover_point`, `handover_point_changed`, `map_version`, `map_version_changed`, `map_changed`, `config_version`, `config_changed`, `delivery_mode`, `response_timeout_unset`, `stop_timeout_unset`, `frame_timeout_unset` |
| 추종·위험구역 | `follow_unset`, `robot_position`, `no_direction`, `in_hazard_zone`, `outside_drivable`, `invalid_area` |
| 자동 모드·재출동 | `auto_off`, `default_off`, `operator_off`, `restart`, `redispatch_limit_unset`, `redispatch_time_unknown`, `redispatch_wait`, `redispatch_old_observation` |
| 이동 중단 | `target_changed`, `target_lost`, `target_expired`, `input_lost`, `input_invalid`, `position_invalid`, `goal_rejected`, `goal_aborted`, `goal_canceled`, `return_failed`, `receipt_timeout`, `operator_cancel` |
| 잠금·기록·시각 | `active_mission`, `recovery_lock`, `clock_reversed`, `clock_unset`, `storage_failure` |

주요 코드를 모은 표이며 `no_heartbeat`, `no_frame`, `no_valid_candidate`, `ambiguous_target`은 모의 전용 임무 노드에서만 나옵니다. 이 표의 전체 목록은 계약을 고정할 때 코드와 다시 대조합니다. D-C1의 "위험구역"은 추종 목표 계산에서만 나옵니다. 고정 전달점의 구역 검사는 C에 없습니다. "지도 불일치"는 지금 지도 버전이 없거나 출동 뒤 바뀐 경우만 구분하며, B·A의 지도 버전과 대조하지 않습니다.

### 8.8 임무 DB 읽기

SQLite 파일 하나이며 표는 세 개입니다. C 상세설계서 7절의 `missions`·`goals` 표는 설계안이고 만들지 않았습니다.

| 표 | 열 | 내용과 D의 용도 |
|---|---|---|
| `approvals` | `mid`, `obs` | 임무 ID와 근거 관측 키 `[camera_id, session_id, observation_id]`(JSON). 자동 출동 임무도 들어감 |
| `events` | `seq`, `event`, `snapshot` | 상태가 바뀔 때마다 임무 전체를 JSON으로 저장. `seq`가 가장 큰 행이 현재 상태. 임무별 이력은 `snapshot.mid`로 모음 |
| `dispatch_log` | `seq`, `kind`, `now`, `request`, `data` | 자동 모드 `on`/`off`, 보류 `hold`, 거부 `refused`, 취소 `cancel`, 재개 `resume`, 늦은 A 응답 `late_result`, 저장 실패 `storage_failure` 등. `data`는 JSON |

`snapshot`에서 D가 쓸 항목은 `mid`, `target`, `phase`, `point`, `mode`, `delivery`, `goal_seq`, `result`, `result_ns`, `stop_ns`, `received`, `unreceived`, `recovering`, `reason`, `last_ns`, `basis`입니다. 종료 상태는 `completed`, `unreceived`, `cancelled`, `rejected`이고 `failed`는 잠긴 상태입니다.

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

- 모의 전용 launch의 기본값은 `db_path:=:memory:`라서 다른 프로세스가 읽을 수 없습니다. 이력을 보려면 파일 경로를 주어야 합니다. 공용 경로는 미정입니다.
- 시각은 모두 C 노드의 ROS 시각(ns)이며 벽시계가 아닙니다. `demo_clock:=true`면 100초에서 시작하는 시험 시계입니다. 실행이 다르면 시각을 서로 비교할 수 없습니다.
- `robot_id`, 환경 구분(모의·Gazebo·실물), 실행 회차, 스키마 버전 열이 없습니다. 이것이 없으면 D의 회차별·환경별 통계를 DB만으로 만들 수 없습니다.
- 운영자는 자동 모드, 재개, 미수령 복귀, 현장 종료 기록에만 남습니다. 승인·취소·수령에는 남지 않습니다.
- 승인 시도 이전의 단순 거부(`no_heartbeat`, `no_frame`, `ambiguous_target`, `active_mission` 등)는 DB에 남지 않고 서비스 응답과 로그에만 있습니다. `hold`의 `mid`는 열리지 않은 임무의 번호일 수 있으므로 임무 수로 세지 않습니다.
- `snapshot`은 C 내부 구조라 바뀔 수 있습니다. WAL 전환, 읽기용 뷰, 위 열 추가는 C 코드 변경이 필요한 제안이며 미구현입니다.

### 8.9 D와 정할 것

| # | 항목 | C 제안 |
|---|---|---|
| 1 | 상태 토픽·요청 서비스의 이름과 메시지 패키지 | 8.3·8.5, `project_robot_interfaces`에 정의 |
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
