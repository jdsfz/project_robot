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

### 환경별 실행 (`mission.launch.py`, 12-18 추가)

> **안내:** Gazebo 설정(`config/mission.gazebo.yaml`)의 인계점·대기점 좌표와 yaw, `/odom` 정지 판정 기준, 상태 두절·응답 시한, 배터리 하한, 지도 버전 문자열, 운영자 서비스 이름 등은 **C가 시험을 위해 임의로 정한 잠정 값**입니다. A·B·D와 합의된 것이 아니니 다른 파트는 확정된 값으로 쓰지 마세요. 설정 파일에는 `[C 임의]` 주석이 붙어 있고, 전체 목록과 확정 요청은 [C 협업요청의 임의 항목 표](../../docs/parts/C_임무_운영_통합/협업요청.md#c가-시험을-위해-임의로-정해-쓰고-있는-것-합의-전)에 있습니다. `env:=gazebo`·`real`로 시작하면 임무 노드가 이 잠정 항목을 요약한 경고 로그 한 줄(`C provisional, not agreed with A: …`)을 남깁니다.

`mission.launch.py`는 같은 임무 노드를 `env` 인자 하나로 모의·Gazebo·실물에 띄웁니다. `mission_demo.launch.py`는 스모크 시험용으로 그대로 둡니다. 설정은 `src/robot_mission/config/mission.<env>.yaml`이고, `params_file:=`로 바꿀 수 있습니다. 이 launch는 `ROS_DOMAIN_ID`를 정하지 않습니다(위 2번처럼 터미널에서 정함). A 노드를 띄우거나 `/cmd_vel` 계열을 리매핑하지 않습니다.

| env | 띄우는 노드 | use_sim_time 기본 | 리매핑 | 설정 파일 |
|---|---|---|---|---|
| `mock` | 가짜 B(`use_fake_b`, 기본 켬), `mock_a`, `mission_node` | `demo_clock` 값 | `/clock → /mission_demo/clock` | `mission.mock.yaml` |
| `gazebo` | `mission_node`만 | `true` (Gazebo `/clock`) | 없음 | `mission.gazebo.yaml` |
| `real` | `mission_node`만 | `false` (`true`는 거부) | 없음 | `mission.real.yaml` |

```bash
# 모의: mission_demo.launch.py 와 같은 구성 (가짜 B, 1회 자동 승인)
ros2 launch robot_mission mission.launch.py env:=mock demo_clock:=true

# Gazebo: A 구성(시뮬·Nav2, 실행 방법은 A 문서)이 같은 ROS_DOMAIN_ID 에서 떠 있어야 한다. C 는 A 노드를 띄우지 않는다
ros2 launch robot_mission mission.launch.py env:=gazebo db_path:=/tmp/mission_gz.db

# 실물: mission.real.yaml 에 실측 좌표·지도 버전을 채우기 전에는 노드가 시작을 거부한다
ros2 launch robot_mission mission.launch.py env:=real
```

- `gazebo`·`real`에서 `use_fake_b:=true`, `demo_clock:=true`, `demo_approve_once:=true`를 주면 launch가 거부합니다. 셋 다 mock 전용입니다. `real`에서는 `use_sim_time:=true`도 거부합니다. 임무 노드 자체도 시작을 거부합니다(아래 항목).
- Gazebo와 실물은 로봇이 신호를 받는 방식이 다릅니다. Gazebo는 브리지로 속도 명령(`/cmd_vel_safe` → Gazebo `/cmd_vel`)을 받습니다. 실물 RaspbotV2는 A의 Pi 드라이버(`raspbot_driver.py`)가 속도 명령을 바퀴별 모터 파워(`Raspbot_Lib` `Ctrl_Muto`)로 바꿉니다. C는 두 환경에 같은 Nav2 목표·취소만 보냅니다(A 코드 origin/main 기준, 협업요청 C-A4).
- 실물 `/odom`은 엔코더 없이 명령 속도를 적분한 값이고, 속도 칸은 명령 속도 그대로입니다. 그래서 C의 `/odom` 정지 판정은 실물에서 "명령이 0이 됨"일 뿐 실제 정지가 아닐 수 있습니다. 또 `Raspbot_Lib`가 없으면 드라이버가 모의 모드로 계속 돌 수 있습니다. 실물에서는 정지와 모터 연결을 현장에서 눈으로 확인합니다(C-A4 #9·#10, A 회신 전).
- `namespace:=r1`을 주면 노드가 `/r1` 아래에 뜹니다.
  - 접두어 `/r1`은 A 쪽 세 이름(`nav_action`·`robot_status_topic`·`odom_topic`)에만 붙습니다.
  - `/perception/observations`와 `/mission_demo/*`(운영자 서비스·시험 토픽)는 절대 이름이라 접두어 없이 그대로입니다.
  - 로봇 namespace 규칙이 정해지기 전(C-A5·D-A2 합의 전)의 한계입니다.
- `env:=real`에서 노드가 시작을 거부하면 `ros2 launch`는 **종료 코드 1**로 끝납니다. 임무 노드는 코드 2로 끝나고, launch가 `mission_node exited with code 2`를 기록합니다.
  - 임무 노드가 다른 이유로 비정상 종료해도 같습니다.
  - Ctrl+C 정상 종료는 0입니다.
- 임무 노드도 시작을 거부합니다. env≠mock에서 `demo_approve_once`가 켜져 있거나, env=real에서 `use_sim_time`이 켜져 있으면 시작하지 않습니다. 그래서 launch를 거치지 않고 직접 실행해도 막힙니다.
- C를 Ctrl+C(SIGINT)나 SIGTERM으로 끝내면, 자기가 보낸 목표 전부에 취소를 보내고 최대 0.5 s 응답을 기다린 뒤 남은 목표를 다시 취소하고 DB를 닫은 다음 끝납니다.
  - 터미널 Ctrl+C는 launch를 거쳐 SIGINT가 두 번 갈 수 있습니다. 정리 중 추가로 받은 SIGINT·SIGTERM은 info 로그 1줄로 기록만 하고 정리를 끝까지 합니다.
  - 단, 정리 시작 3 s 뒤에 받은 신호나 3번째 추가 신호는 즉시 종료합니다(정리가 멈췄을 때 빠져나오는 길).
  - kill -9나 오류로 끝나면 취소를 보내지 못합니다.
- Gazebo 시뮬레이션을 리셋해 시계가 1 s 넘게 뒤로 가면 C는 오류 로그(시계 역행)를 남깁니다. 그 뒤로는 C 노드를 재시작해야 합니다.
- Gazebo에서 C를 재시작하면, 이전 실행이 보낸 목표를 새 C가 취소할 수 없습니다(handle 없음, `cancel_all_on_unknown_goal: false`).
  - 재시작 전에 로봇이 멈췄는지 현장(Gazebo 화면, `/odom`)에서 확인합니다.
  - 같은 `db_path`를 다시 쓰면 이전 임무가 복구 잠금으로 남을 수 있습니다. 결과가 이미 기록된 임무는 recover로 풀리지 않습니다(아래 한계 2). 로봇 정지를 눈으로 확인한 뒤 `close_on_site`로 닫으면 같은 `db_path`를 계속 쓸 수 있습니다.
- 복구 잠금 해제 (12-18 추가):
  - 이동 중 A 상태가 끊기거나 A가 재시작되면 C는 취소를 보내고 임무를 복구 잠금에 둡니다. 이 동안 새 승인은 `active_mission`으로 거부됩니다.
  - 로봇이 멈췄는지 현장(Gazebo 화면, `/odom`)에서 확인한 뒤, 두 번째 터미널에서 `ros2 service call /mission_demo/recover std_srvs/srv/Trigger`를 호출합니다.
  - 응답 해석:
    - `recovered: mission <id> closed as cancelled`: 임무를 취소로 닫았습니다. 로봇을 움직이거나 임무를 재개하지 않습니다.
    - `refused: not_locked phase=<phase>`: 잠금 상태가 아닙니다. 보통의 취소(`/mission_demo/cancel`)를 씁니다.
    - `refused: result_pending`: 현재 목표의 최종 결과가 아직 없습니다. A 결과를 기다린 뒤 다시 호출합니다.
    - `refused: stop_evidence`: 정지 근거가 오래됐습니다. `/odom`이 들어오는지 확인합니다.
    - `refused: robot_not_ready`: A 상태가 오래됐거나 명령 창구가 준비되지 않았습니다. A가 다시 닿을 때까지 기다립니다.
    - `refused: clock_unset`: C의 시계가 아직 없습니다. Gazebo 없이 `env:=gazebo`로 띄우면 `/clock`이 없어 이 응답이 나옵니다. Gazebo(`/clock`)를 먼저 띄웁니다.
    - `refused: no_open_mission`: 열린 임무가 없습니다(시계가 있을 때).
    - `refused: refused_by_controller`, `storage_failure`: 내부 판정 거부, DB 쓰기 실패입니다. 로그를 확인합니다.
  - 다음 출동은 새 승인으로만 합니다. 같은 관측(`observation_id`)으로 다시 승인하면 `observation_already_used`로 거부되므로, B의 새 관측이 들어온 뒤 승인합니다.
  - recover로 풀 수 없는 경우:
    - 한계 1 (12-18 해소): 모의 A나 A 전체(A·Nav2)가 재시작돼 옛 목표의 결과가 끝내 오지 않으면 recover는 `refused: result_pending`을 계속 돌려줍니다. 이때는 현장(Gazebo 화면, `/odom`)에서 로봇 정지를 확인한 뒤 `ros2 service call /mission_demo/close_on_site std_srvs/srv/SetBool "{data: true}"`로 임무를 cancelled로 닫습니다. 이동 명령은 보내지 않고(결과가 없던 목표에는 취소를 1회 더 보냄) 새 DB도 필요 없습니다. 조건과 응답은 4절 "현장 종료"를 봅니다.
    - 한계 2: C를 같은 `db_path`로 재시작했는데 임무에 결과가 이미 기록돼 있으면, 임무는 복구 잠금에 들어가고 recover는 `refused: stop_evidence`로 거부됩니다. 재시작 뒤에는 결과의 원래 시각을 알 수 없어 정지 근거를 받아들이지 않는 의도된 안전 쪽 동작입니다. 이때도 현장에서 로봇 정지를 확인한 뒤 `close_on_site`를 `data: true`로 호출하면 닫힙니다(`…no move sent`). 새 `db_path`가 필요 없습니다(12-18 Gazebo 최종 확인, `await_stop`·`receipt` 두 경우).
  - **주의: `close_on_site`는 로봇이 실제로 멈췄는지 눈으로(Gazebo 화면, `/odom`) 확인한 뒤에만 `data: true`로 호출합니다.** C는 자기 `/odom` 판정이 "이동 중"이어도 운영자 확인을 받아들입니다. 12-18 Gazebo 최종 확인에서 Nav2 일부가 멈춘 상태로 닫은 뒤 로봇이 4.9 s 더 움직였습니다. 잘못 확인했을 때 C가 하는 것은 취소 재전송뿐입니다.
  - `Trigger`·`SetBool`이라 누가 왜 풀었는지는 기록되지 않습니다. 현장 종료는 운영자를 자리표시 `console_no_identity`로 남깁니다(C 임의, D 미합의 — C-D1).
  - 12-21 리허설 절차: A·Nav2를 통째로 재시작하면 목표 결과가 끝내 오지 않아 recover가 `refused: result_pending`으로 거부됩니다. 이때는 현장(Gazebo 화면, `/odom`)에서 로봇 정지를 확인한 뒤 `/mission_demo/close_on_site`를 `data: true`로 호출해 임무를 닫고, 새 관측에 대한 새 승인으로 다음 출동을 합니다. C를 같은 `db_path`로 재시작해 recover가 `refused: stop_evidence`인 경우(한계 2)도 같은 방법으로 닫습니다. 새 `db_path`는 필요 없습니다.
- 정적 시험: `PYTHONPATH=src/robot_mission python3 -m pytest src/robot_mission/test/test_mission_launch.py -q -p no:cacheprovider`
  - 이 명령은 ROS의 PYTHONPATH를 덮어쓰므로 launch 객체를 만드는 시험 2건(ROS launch 필요)은 건너뜁니다.
  - 그 2건까지 돌리려면 `PYTHONPATH=src/robot_mission:$PYTHONPATH`로 실행합니다.
- 확인 상태 (12-18):
  - A 없이 `env:=gazebo`로 C 노드만 띄워 발행·구독 목록을 확인했습니다(`/cmd_vel` 계열 발행 없음). 이 확인의 환경 구분은 **모의(A 없음)**입니다.
  - 첫 Gazebo 연결 시험 결과(테스터)입니다. A의 `sim.launch.py`·`nav.launch.py`를 화면 없이 띄웠고, 코드는 리뷰 수정 전 13:07 빌드입니다.
    - 통과: 승인→목표→이동→성공→정지(결과→정지 확인 1.33 s), 이동 중 취소(취소 후 0.04 m, 0.5 s 안에 정지), C가 `/cmd_vel` 계열·`/safety/estop`을 발행하지 않음
    - **실패:** 이동 중 `/robot/status` 5 s 두절. 로봇은 정지하지만 임무가 복구 잠금에서 풀리지 않습니다. A 재시작(session 변경) 때도 같습니다. 그 뒤 승인은 `active_mission`으로 거부되고, C를 새 DB로 재시작해야 했습니다.
    - 이후 C가 잠금 해제 창구(`/mission_demo/recover`)를 추가했습니다.
  - Gazebo 재시험 결과(테스터, 최신 작업 트리 빌드, A sim + Nav2 화면 없이): 모두 통과
    - 승인→도착→정지(결과→정지 확인 1.4 s), 이동 중 취소(0.5 s 안에 정지)
    - `/robot/status` 5 s 두절: 1.97 s 뒤 취소·정지. 두절 중 recover는 `refused: robot_not_ready`, A 복귀 뒤 `recovered`, 새 승인으로 새 목표
    - A session 변경: 0.86 s 뒤 취소, recover 성공, 새 승인으로 새 목표
    - 이동 중 C 종료: SIGINT·SIGTERM 모두 Nav2 취소 뒤 1 s 안에 정지
    - recover 뒤 자동 재출발 없음, 잠금 60 s 동안 DB·경고 증가 없음, `/cmd_vel` 계열·`/safety/estop` 발행 없음
    - 도달 불가능한 목표: 21.3 s 뒤 ABORTED → 운영자 판단 대기(`goal_aborted`)
    - 미실시: Nav2 목표 거부, 결과 뒤 `/odom`이 계속 움직이는 경우, 취소 거부, 종료된 DB로 재시작
    - 자세한 수치와 C 내부 결함 목록은 [작업계획 12/18 기록](../../docs/parts/C_임무_운영_통합/작업계획_및_진행기록.md)에 있습니다.
  - 단위 시험 (`robot_mission`): 테스터 최종 확인(최종 작업 트리)에서 832건 통과·실패 0·건너뜀 0(3회 동일), 불안정했던 `test_mission_node.py` 10회 연속 실패 0, 모의 스모크 3/3입니다. `env:=gazebo`(A 없음)에서 SIGINT 1회·2회·SIGTERM 모두 종료 코드 0이었습니다. 리뷰어 최종 확인도 통과입니다.
  - Gazebo 최종 확인(tester2, 최종 고정 코드, 시험 전후 코드 해시 동일): 전 항목 통과, 결함 없음
    - 이동 중 Ctrl+C 22/22 종료 코드 0·traceback 0(Nav2 취소 +0.01~0.03 s, 정지 +0.25~0.78 s), 목표 없을 때 10/10
    - 정상 수령 왕복: 인계 57.1 s → 1.2 s 뒤 수령 대기 → `receive` → 복귀 56.4 s → 1.4 s 뒤 completed (`stop_source=c_odom_judgement`)
    - 미수령 복귀(`return_unreceived`), 가림 뒤 `resume` 통과
    - Nav2 `bt_navigator` 정지로 결과가 오지 않는 잠금 → `close_on_site` 닫힘(취소 +1, 이동 0) → 다음 임무 정상
    - 한계 2(같은 DB 재시작) → `close_on_site`로 닫힘, 새 DB 불필요
    - C 발행은 `/mission_demo/mission_state`·`/parameter_events`·`/rosout`뿐, 서비스 7개, `/cmd_vel` 계열·`/safety/estop` 0
    - 관찰: 닫은 뒤 로봇이 4.9 s 더 움직인 사례(위 주의)
  - 모의 최종 재시험(tester, 최종 고정 코드): 빌드 성공, 단위 858 통과(2회), 린트 통과, 스모크 24회 모두 종료 코드 0(판정 불가 재시도 2회 뒤 통과, 남의 노드가 있는 도메인 1회 건너뜀), 상태 전이·명령 건수·상태 토픽 주기(1.0~1.1 s) 변경 전후 동일, SIGINT·SIGTERM 정상 종료(관측 1000 Hz 중 SIGINT 각 20회 종료 코드 0·traceback 0), `env:=real` 거부, 금지 토픽 0. 미실시: 정리가 멈춘 상황의 실제 재현(단위 시험으로 갈음)
  - 실물 실행은 미실시입니다.

## 4. 운영자 명령

launch를 띄운 터미널과 **다른 두 번째 터미널**에서 실행한다. 새 터미널은 환경이 비어 있으므로 아래를 먼저 실행한다. 도메인이 launch 터미널과 다르면 서비스가 보이지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77          # launch 터미널과 같은 값
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
ros2 service list | grep mission_demo    # approve, cancel, recover, receive, return_unreceived, resume, close_on_site가 보여야 한다
```

```bash
# 명령과 상태 관찰 (각각 별도 터미널)
ros2 topic echo /mission_demo/command std_msgs/msg/String
ros2 topic echo /mission_demo/status std_msgs/msg/String

# 승인: success와 message를 확인한다. 조건이 안 맞으면 거부되고 목표는 나가지 않는다.
ros2 service call /mission_demo/approve std_srvs/srv/Trigger

# 취소: 응답은 요청 처리 결과다. 종료는 status의 canceled와 그 뒤의 stopped로 확인한다.
ros2 service call /mission_demo/cancel std_srvs/srv/Trigger

# 복구 잠금 해제: 로봇 정지를 확인한 뒤에만. 임무를 취소로 닫고 움직이지 않는다 (3절 "환경별 실행"의 "복구 잠금 해제" 참고)
ros2 service call /mission_demo/recover std_srvs/srv/Trigger
```

12-18 추가 창구 (`env` 공통). 이름·타입·응답 문구·상태 필드는 **C 임의, D 미합의 — 협업요청 C-D1**이다. 이 창구는 D가 이미 구현한 관제 화면(origin/main `src/robot_console`)을 보지 않고 C가 시험용으로 만든 것이라 D 화면의 요청 종류·요청 ID·상태 필드와 맞지 않는다(C-D1.4). D 화면은 아직 C에 연결되지 않으며(D 쪽 연결부는 모의), D↔C는 TCP로 하기로 결정됐다(사용자, 2026-12-18). TCP 전문은 C 제안(협업요청 C-D1.6, 미합의)이고, 결정된 뒤에 C가 TCP 서버를 구현한다. 이 ROS 창구를 TCP 구현 뒤에도 시험용으로 남길지는 결정 전이다. C-D1 결정 전까지는 아래처럼 터미널에서 서비스를 직접 호출한다.

```bash
# C 임무 상태 보기: JSON 문자열, 바뀔 때와 1 s마다. phase(임무가 없으면 idle), recovering, a_result, stop_ns, stop_source 등
ros2 topic echo /mission_demo/mission_state std_msgs/msg/String

# 수령: 수령 대기(phase=receipt)에서만. 수령을 기록하고 대기점 복귀 목표 1건을 낸다
ros2 service call /mission_demo/receive std_srvs/srv/Trigger
#   성공: received: mission <id>, return to base next
#   거부: refused: no_open_mission | not_receipt phase=<phase> recovering=<true/false>
#         | stop_evidence | robot_not_ready | no_frame | target_not_confirmed | clock_unset

# 미수령 복귀: 운영자 판단 대기(phase=operator_wait)에서만. 대기점 복귀 목표를 낸다
ros2 service call /mission_demo/return_unreceived std_srvs/srv/Trigger
#   성공: returning: mission <id> goes back without receipt   거부: refused: <사유>

# 재개: operator_wait에서 B의 새 관측으로 인계를 다시 한다. 새 목표는 출동 검사를 다시 거친다
ros2 service call /mission_demo/resume std_srvs/srv/Trigger
#   성공: resumed: mission <id>, new handover goal next   거부: refused: <사유> (관측이 없으면 no_frame)

# 현장 종료: 복구 잠금 임무를, 운영자가 현장에서 로봇 정지를 확인한 뒤에만 닫는다. 이동 명령은 보내지 않는다
#   (결과가 없던 목표에는 취소를 1회 더 보낸다)
ros2 service call /mission_demo/close_on_site std_srvs/srv/SetBool "{data: true}"
#   성공(결과가 없던 목표): closed on site: mission <id> closed as cancelled on the operator's stop confirmation, not A's; cancel sent again, no move sent
#   성공(결과가 이미 있던 목표): closed on site: mission <id> closed as cancelled on the operator's stop confirmation, not A's; no move sent
#   거부: refused: not_locked | cancel_required | result_pending | stop_evidence(data=false) | clock_reversed 등
```

- 수령 대기에서 취소하면 임무가 끝나지 않고 `operator_wait`로 간다. 여기서 미수령 복귀, 재개, 또는 한 번 더 취소를 고른다.
- 현장 종료 조건: 복구 잠금 중, 취소를 이미 보냄(아니면 `cancel_required`), A 결과가 없으면 A 두절·재시작 또는 마지막 취소 뒤 응답 시한 경과(아니면 `result_pending`). `data: false`는 정지 확인이 없다는 뜻이라 `stop_evidence`로 거부된다. 살아 있는 목표는 응답 시한 전에는 `result_pending`, 시한이 지나면 닫히고 `result_lost=response_timeout`이 기록된다.
- 닫은 뒤: gazebo·real에서는 그 목표를 A 링크 감독에서 빼므로 늦게 온 결과는 무시되고 다음 임무의 정지 판정을 막지 않는다. 늦게 수락된 목표는 결과가 올 때까지 다시 취소한다(C-A1 #12).
- 재시작 뒤 수령 임무: 수령을 기록한 뒤 복귀 목표를 내기 전에 C가 재시작하면 임무는 복구 잠금으로 열리고 복귀 목표는 나가지 않는다. 이때 `receive`·`return_unreceived`·`resume`은 거부되고, `recover`(cancelled로 닫음)나 `close_on_site`만 쓸 수 있다. 잠금 상태에서 복귀를 재개하는 창구는 없다(미구현). 로봇은 인계점에 남으므로 복귀는 새 임무나 현장 조치로 한다.
- 미수령 복귀·재개·현장 종료는 운영자를 자리표시 `console_no_identity`로 기록한다. 요청 ID가 없어 재전송을 구분하지 못하므로, 응답을 못 받았으면 다시 누르기 전에 상태 토픽을 먼저 본다.
- 없는 창구: 자동 모드 켜기·끄기, 수동 인계, 도킹 재시도, 승인 대기 목록, 잠금 상태에서 복귀 재개.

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

종료 코드: `0` 전부 통과, `1` 실패, `2` 판정 불가.

판정 (관찰 실패와 제품 실패의 구분, 12-18 보완):
- 판정 불가로 다시 띄우는 경우(시나리오마다 최대 3회): launch는 목표를 냈는데 관찰 노드의 DDS 발견이 늦어 첫 move를 놓친 경우, 관찰자가 상태 이벤트(`accepted` 등)를 못 봤지만 launch 로그에 mock_a가 그 이벤트를 냈다고 남은 경우(`[mock_a]: goal=<goal> phase=<event>`).
- 로그에도 그 이벤트가 없으면 기존대로 **실패**다. 로그 검사 실패를 포함한 모든 실패는 재시도하지 않는다.
- 고른 `ROS_DOMAIN_ID`에 이미 다른 노드(남의 ros2 daemon 등)가 있으면 그 도메인은 시험하지 않고 버린 뒤 다른 도메인을 고른다(시도마다 12회까지). 모두 막히면 판정 불가. 건너뛴 도메인은 `summary.json`의 `skipped_busy_domains`에 남는다.
- 시나리오 전에 관찰자가 임무 노드의 `/mission_demo/command` 발행자와 (외부 B일 때) `/perception/observations` 구독을 발견할 때까지 기다린다. 이 준비가 `READY_TIMEOUT`(30 s) 안에 안 되면 실패다.

## 6. 증거

`--evidence-dir`에 시나리오별 `*.launch.log`와 `summary.json`이 남는다. 폴더 이름은 `test/C/날짜_내용`으로 하고, 보고할 때 함께 적는다.

- 커밋 SHA와 작업 트리 변경 여부 (`git rev-parse HEAD`, `git status --short`)
- 빌드 명령과 결과, 스모크 명령과 종료 코드
- 환경: `모의`
- 돌리지 않은 시나리오는 `미실시`, 막힌 것은 `차단`

## 7. 한계

- 시스템 시계(`demo_clock:=false`)로 띄우면, 이 WSL 벽시계가 약 30초마다 2.4~2.6초 앞으로 뛸 때 C가 A 상태를 오래된 것으로 보고 이동 중이면 취소 뒤 복구 잠금(모의 4회 중 1회), 수령 대기면 `operator_wait`로 넘어갈 수 있다. 리허설 중 이유 없이 잠기면 이 가능성을 먼저 본다. 대응: 로봇 정지를 눈으로 확인한 뒤 `close_on_site`(`data: true`) 또는 `recover`. 안전한 쪽(정지)으로 틀리는 C 내부 문제이며, 단조 시계 사용을 검토 중이다(작업계획 C 남은 일).
- `mock_a`는 시간이 지나면 성공을 보고하는 대역이다. 경로, 장애물, 실제 정지, A의 독립 정지를 증명하지 않는다.
- `/mission_demo/*` JSON은 리허설 전용 형식이다. A·C 계약(OPEN-07)이 아니다.
- 가짜 B는 `state`를 `confirmed_state`에 그대로 복사한다. 2초·6개·70% 시간 창 확정을 검증하지 않는다.
- 배터리, 적재, 센서, 시간 제한 같은 값은 모의 설정이다. 실물 값으로 쓰지 않는다.
- 시험 노드는 합성 관측을 `/mission_demo/clock`으로 찍는다. 이 시계가 없는 구성(`demo_clock:=false`)에서는 `mission_smoke.py`가 동작하지 않는다.
- 간헐 실패(12-18): builder 4회 중 1회, 테스터 15회 중 3회 실패했다. 원인은 제품이 아니라 스크립트·환경이었다. ① 고른 `ROS_DOMAIN_ID`에 남의 ros2 daemon이 있어 시작 검사에서 실패 ② 관찰자가 mock_a의 상태 발행자를 발견하기 전에 `accepted`가 나가 놓침. 12-18에 스크립트를 보완했다(5절 "판정"). 통과 조건은 그대로다.
- 다루지 않는 것: 수령·복귀, 자동 출동, 추종, 도킹·충전, 운영 화면, 재시작 복구, 단절 주입. 이 시험의 통과를 해당 기능이나 T-C 인수 판정으로 적지 않는다.
