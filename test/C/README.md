# C 임무 노드 모의 ROS 리허설

가짜 A(`mock_a`)와 C 임무 노드(`mission_node`)를 한 PC 안에서 돌리는 방법이다. 환경 구분은 **모의**다. 로봇, Nav2, Gazebo는 쓰지 않는다.

## 안전

- 로봇 전원과 연결이 필요 없다. A의 주행 노드, Gazebo 브리지, 실물 드라이버와 같은 터미널 환경에서 띄우지 않는다.
- 모든 터미널에서 같은 격리 설정(아래 2번)을 쓴다.
- 이 리허설의 출력은 `/mission_demo/*` JSON 문자열뿐이다. `/cmd_vel`을 발행하지 않는다.

## 1. 빌드

저장소 루트에서, 다른 작업 환경을 source하지 않은 새 터미널로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select project_robot_interfaces robot_perception robot_mission
source install/setup.bash
ros2 interface show project_robot_interfaces/msg/PpeState | grep confirmed_state
```

마지막 명령에 `uint8 confirmed_state`가 나오지 않으면 진행하지 않는다. **발행자와 구독자는 모두 같은 msg로 빌드해야 한다.** 이전 `PpeState`로 빌드한 노드가 섞이면 관측이 깨지고, 오류 없이 잘못 해석될 수도 있다.

## 2. 격리 설정 (모든 터미널)

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77          # 다른 사람·다른 실행과 겹치지 않는 값
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
ros2 node list                   # 비어 있어야 한다
```

## 3. 실행

### 데모 시계 (`demo_clock`)

이 PC(WSL)의 벽시계는 약 34초마다 1.6초가량 앞으로 뛰는 것이 확인됐다. 벽시계로 시각을 비교하는 임무 노드가 이를 실제 상태 두절로 판정해 cancel을 내거나 `input_lost`로 멈춘다. 그래서 모의 리허설은 `demo_clock:=true`를 **권장**한다.

- `demo_clock:=true`이면 launch가 단조 시계에서 만든 `rosgraph_msgs/Clock`을 `/mission_demo/clock`에 내고, mock A·임무 노드·가짜 B가 `use_sim_time`과 `/clock → /mission_demo/clock` 리매핑으로 이를 쓴다. 전역 `/clock`은 발행하지 않는다.
- 기본값은 `false`다(외부 B와의 호환). `mission_smoke.py`는 합성 관측만 쓰므로 항상 `demo_clock:=true`로 띄운다.
- **실제 B나 Gazebo와 함께 쓰지 않는다.** 그쪽의 시각은 자기 시계(`/clock` 또는 벽시계)이므로 시계가 어긋나 관측이 모두 만료·미래 시각으로 거부된다.
- 외부 발행자를 직접 만들면 이 시계(`/mission_demo/clock`, QoS clock)의 최신 값으로 `header.stamp`를 찍는다.

### 가짜 B, 1회 자동 승인

```bash
ros2 launch robot_mission mission_demo.launch.py \
  use_fake_b:=true demo_approve_once:=true travel_sec:=1.0 db_path:=:memory: demo_clock:=true
```

기대 동작: 인계점(`handover`) 목표 1건 → `accepted` → `success` → `stopped`. 두 번째 목표는 나가지 않는다.

### 외부 B, 운영자 승인

```bash
ros2 launch robot_mission mission_demo.launch.py \
  use_fake_b:=false demo_approve_once:=false travel_sec:=8.0 db_path:=:memory: demo_clock:=true
```

`/perception/observations`는 B 노드 또는 시험 발행자가 따로 낸다. `use_fake_b:=false`이면 `demo_approve_once:=true`를 주어도 자동 승인하지 않는다.

## 4. 운영자 명령

launch를 띄운 터미널과 **다른 두 번째 터미널**에서 실행한다. 새 터미널은 환경이 비어 있으므로 아래를 먼저 실행한다. 도메인이 launch 터미널과 다르면 서비스가 보이지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77          # launch 터미널과 같은 값
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
ros2 service list | grep mission_demo    # approve, cancel이 보여야 한다
```

```bash
# 명령과 상태 관찰 (각각 별도 터미널)
ros2 topic echo /mission_demo/command std_msgs/msg/String
ros2 topic echo /mission_demo/status std_msgs/msg/String

# 승인: success와 message를 확인한다. 조건이 안 맞으면 거부되고 목표는 나가지 않는다.
ros2 service call /mission_demo/approve std_srvs/srv/Trigger

# 취소: 응답은 요청 처리 결과다. 종료는 status의 canceled와 그 뒤의 stopped로 확인한다.
ros2 service call /mission_demo/cancel std_srvs/srv/Trigger
```

취소 뒤 최종 결과를 받기 전에 A와 끊기면(heartbeat 만료 또는 명령 구독자 없음) 임무 노드는 취소가 전달되지 않았을 수 있다고 본다. 같은 session의 A가 돌아오면 cancel을 한 번 다시 낸다. 이때 cancel이 2건 보이는 것은 정상이다. 새 session에는 다시 내지 않는다. 단절이 있었을 때만 해당한다. 아래 스모크에는 단절 주입이 없으므로 `external`의 기대값은 그대로 cancel 1건이다.

종료는 launch 터미널에서 `Ctrl+C`.

## 5. 자동 스모크 시험

1번 빌드와 `source` 후, 저장소 루트에서 실행한다. 스크립트가 격리 도메인을 고르고 launch를 직접 띄우고 내린다. 미리 launch를 띄우지 않는다.

```bash
python3 test/C/mission_smoke.py                         # 세 시나리오 전부
python3 test/C/mission_smoke.py external                # 하나만
python3 test/C/mission_smoke.py --evidence-dir test/C/2026-12-17_mission_smoke
```

| 시나리오 | 입력 | 확인하는 것 |
|---|---|---|
| `static` | 가짜 B static, 1회 자동 승인 | move 정확히 1건, `accepted` → `success` → `stopped`. launch 로그: cancel 0건, `recovering=true` 0줄, trace가 `phase=receipt recovering=false`에 도달 |
| `external` | 시험 발행자: `no_tf` → 미확정 → 유효 | 앞의 두 입력은 승인해도 move 0건. 같은 실행에서 유효 관측은 move 1건. 이후 취소 → `canceled` → `stopped`, 늦은 `success` 0건. 토픽·로그 모두 cancel 정확히 1건, trace가 `phase=cancelled recovering=false`에 도달 |
| `no-self` | 시험 발행자: 유효, `demo_approve_once:=true` | 승인 전 move 0건, 승인 후 move 1건. 이후 `static`과 같은 로그 검사 |

같은 목표의 **마지막** trace가 기대한 phase여야 한다. `receipt`에 한 번 도달한 뒤 `operator_wait`(예: `input_lost`)로 벗어난 실행은 실패다.

A의 상태 토픽(`success`, `stopped`)만 맞는 것은 통과 조건이 아니다. 임무 노드가 내부에서 복구 잠금(`recovering=true`, 예: `robot_state_lost`)에 들어가 cancel을 냈다면 수령 단계(`receipt`)에 도달하지 못하므로 **실패**로 판정한다. 실제 문제로 보이는 실패는 재시도하지 않고 그대로 보고한다. 로그와 `summary.json`을 증거로 남긴다.

종료 코드: `0` 전부 통과, `1` 실패, `2` 판정 불가. launch는 목표를 냈는데 관찰 노드의 DDS 발견이 늦어 첫 move를 놓친 경우이며, 이때만 최대 3회까지 자동으로 다시 띄운다. 로그 검사 실패를 포함한 모든 실패는 재시도하지 않는다.

## 6. 증거

`--evidence-dir`에 시나리오별 `*.launch.log`와 `summary.json`이 남는다. 폴더 이름은 `test/C/날짜_내용`으로 하고, 보고할 때 함께 적는다.

- 커밋 SHA와 작업 트리 변경 여부 (`git rev-parse HEAD`, `git status --short`)
- 빌드 명령과 결과, 스모크 명령과 종료 코드
- 환경: `모의`
- 돌리지 않은 시나리오는 `미실시`, 막힌 것은 `차단`

## 7. 한계

- `mock_a`는 시간이 지나면 성공을 보고하는 대역이다. 경로, 장애물, 실제 정지, A의 독립 정지를 증명하지 않는다.
- `/mission_demo/*` JSON은 리허설 전용 형식이다. A·C 계약(OPEN-07)이 아니다.
- 가짜 B는 `state`를 `confirmed_state`에 그대로 복사한다. 2초·6개·70% 시간 창 확정을 검증하지 않는다.
- 배터리, 적재, 센서, 시간 제한 같은 값은 모의 설정이다. 실물 값으로 쓰지 않는다.
- 시험 노드는 합성 관측을 `/mission_demo/clock`으로 찍는다. 이 시계가 없는 구성(`demo_clock:=false`)에서는 `mission_smoke.py`가 동작하지 않는다.
- 다루지 않는 것: 수령·복귀, 자동 출동, 추종, 도킹·충전, 운영 화면, 재시작 복구, 단절 주입. 이 시험의 통과를 해당 기능이나 T-C 인수 판정으로 적지 않는다.
