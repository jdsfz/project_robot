# C 임무 노드 모의 ROS 리허설

가짜 A(`mock_a`)와 C 임무 노드(`mission_node`)를 한 PC 안에서 돌리는 방법이다. 환경 구분은 **모의**다. 로봇, Nav2, Gazebo는 쓰지 않는다(Gazebo 시연 순서와 기록 방법은 8절에 따로 둔다).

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
  - **주의: `close_on_site`는 로봇이 실제로 멈췄는지 눈으로(Gazebo 화면, `/odom`) 확인한 뒤에만 `data: true`로 호출합니다.** 12-19부터 C의 `/odom`이 신선하고 이동 중이면 `robot_moving`으로 거부하지만(12-19 Gazebo 확인), `/odom`이 끊기거나 비정상이면 운영자 확인을 그대로 받아들입니다. 12-18 Gazebo 최종 확인에서 Nav2 일부가 멈춘 상태로 닫은 뒤 로봇이 4.9 s 더 움직였습니다. 잘못 확인했을 때 C가 하는 것은 취소 재전송뿐입니다.
  - `Trigger`·`SetBool`이라 누가 왜 풀었는지는 기록되지 않습니다. 현장 종료는 운영자를 자리표시 `console_no_identity`로 남깁니다(C 임의, D 미합의 — C-D1).
  - 12-21 시연 때 절차: A·Nav2를 통째로 재시작하면 목표 결과가 끝내 오지 않아 recover가 `refused: result_pending`으로 거부됩니다. 이때는 현장(Gazebo 화면, `/odom`)에서 로봇 정지를 확인한 뒤 `/mission_demo/close_on_site`를 `data: true`로 호출해 임무를 닫고, 새 관측에 대한 새 승인으로 다음 출동을 합니다. C를 같은 `db_path`로 재시작해 recover가 `refused: stop_evidence`인 경우(한계 2)도 같은 방법으로 닫습니다. 새 `db_path`는 필요 없습니다.
- 정적 시험: `PYTHONPATH=src/robot_mission python3 -m pytest src/robot_mission/test/test_mission_launch.py -q -p no:cacheprovider`
  - 이 명령은 ROS의 PYTHONPATH를 덮어쓰므로 launch 객체를 만드는 시험 2건(ROS launch 필요)은 건너뜁니다.
  - 그 2건까지 돌리려면 `PYTHONPATH=src/robot_mission:$PYTHONPATH`로 실행합니다.
- 확인 상태 (12-18):
  - A 없이 `env:=gazebo`로 C 노드만 띄워 발행·구독 목록을 확인했습니다(`/cmd_vel` 계열 발행 없음). 이 확인의 환경 구분은 **모의(A 없음)**입니다.
  - 첫 Gazebo 연결 시험 결과(C 시험)입니다. A의 `sim.launch.py`·`nav.launch.py`를 화면 없이 띄웠고, 코드는 C 검토 수정 전 13:07 빌드입니다.
    - 통과: 승인→목표→이동→성공→정지(결과→정지 확인 1.33 s), 이동 중 취소(취소 후 0.04 m, 0.5 s 안에 정지), C가 `/cmd_vel` 계열·`/safety/estop`을 발행하지 않음
    - **실패:** 이동 중 `/robot/status` 5 s 두절. 로봇은 정지하지만 임무가 복구 잠금에서 풀리지 않습니다. A 재시작(session 변경) 때도 같습니다. 그 뒤 승인은 `active_mission`으로 거부되고, C를 새 DB로 재시작해야 했습니다.
    - 이후 C가 잠금 해제 창구(`/mission_demo/recover`)를 추가했습니다.
  - Gazebo 재시험 결과(C 시험, 최신 작업 트리 빌드, A sim + Nav2 화면 없이): 모두 통과
    - 승인→도착→정지(결과→정지 확인 1.4 s), 이동 중 취소(0.5 s 안에 정지)
    - `/robot/status` 5 s 두절: 1.97 s 뒤 취소·정지. 두절 중 recover는 `refused: robot_not_ready`, A 복귀 뒤 `recovered`, 새 승인으로 새 목표
    - A session 변경: 0.86 s 뒤 취소, recover 성공, 새 승인으로 새 목표
    - 이동 중 C 종료: SIGINT·SIGTERM 모두 Nav2 취소 뒤 1 s 안에 정지
    - recover 뒤 자동 재출발 없음, 잠금 60 s 동안 DB·경고 증가 없음, `/cmd_vel` 계열·`/safety/estop` 발행 없음
    - 도달 불가능한 목표: 21.3 s 뒤 ABORTED → 운영자 판단 대기(`goal_aborted`)
    - 미실시: Nav2 목표 거부, 결과 뒤 `/odom`이 계속 움직이는 경우, 취소 거부, 종료된 DB로 재시작
    - 자세한 수치와 C 내부 결함 목록은 [작업계획 12/18 기록](../../docs/parts/C_임무_운영_통합/작업계획_및_진행기록.md)에 있습니다.
  - 단위 시험 (`robot_mission`): C 시험(모의) 최종 확인(최종 작업 트리)에서 832건 통과·실패 0·건너뜀 0(3회 동일), 불안정했던 `test_mission_node.py` 10회 연속 실패 0, 모의 스모크 3/3입니다. `env:=gazebo`(A 없음)에서 SIGINT 1회·2회·SIGTERM 모두 종료 코드 0이었습니다. C 검토 최종 확인도 통과입니다.
  - Gazebo 최종 확인(C 시험, 최종 고정 코드, 시험 전후 코드 해시 동일): 전 항목 통과, 결함 없음
    - 이동 중 Ctrl+C 22/22 종료 코드 0·traceback 0(Nav2 취소 +0.01~0.03 s, 정지 +0.25~0.78 s), 목표 없을 때 10/10
    - 정상 수령 왕복: 인계 57.1 s → 1.2 s 뒤 수령 대기 → `receive` → 복귀 56.4 s → 1.4 s 뒤 completed (`stop_source=c_odom_judgement`)
    - 미수령 복귀(`return_unreceived`), 가림 뒤 `resume` 통과
    - Nav2 `bt_navigator` 정지로 결과가 오지 않는 잠금 → `close_on_site` 닫힘(취소 +1, 이동 0) → 다음 임무 정상
    - 한계 2(같은 DB 재시작) → `close_on_site`로 닫힘, 새 DB 불필요
    - C 발행은 `/mission_demo/mission_state`·`/parameter_events`·`/rosout`뿐, 서비스 7개, `/cmd_vel` 계열·`/safety/estop` 0
    - 관찰: 닫은 뒤 로봇이 4.9 s 더 움직인 사례(위 주의)
  - 모의 최종 재시험(C 시험, 최종 고정 코드): 빌드 성공, 단위 858 통과(2회), 린트 통과, 스모크 24회 모두 종료 코드 0(판정 불가 재시도 2회 뒤 통과, 남의 노드가 있는 도메인 1회 건너뜀), 상태 전이·명령 건수·상태 토픽 주기(1.0~1.1 s) 변경 전후 동일, SIGINT·SIGTERM 정상 종료(관측 1000 Hz 중 SIGINT 각 20회 종료 코드 0·traceback 0), `env:=real` 거부, 금지 토픽 0. 미실시: 정리가 멈춘 상황의 실제 재현(단위 시험으로 갈음)
  - 12-19 TCP 서버 (모의): 보완 뒤 재확인(C 시험(모의)): 단위 950 통과 2회, TCP 통합 시험 20회 연속 통과(직전 20회 중 4회 실패 해소), 폭주 101건~5만 건 모두 `overload`로 0.06 s 안에 끊김(RSS 증가 0.2 MB 미만, 직후 새 연결 `hello` 0.12 s, 이동 중 폭주에도 임무 정상 진행), 길이 상한 경계 통과, `no_a_result`(`mission_closed`) 확인과 재전송 때 같은 답, 회귀(끝에서 끝까지·`state` 주기 1.0~1.15 s·종료·real 거부·스모크 6/6) 통과.
  - 12-19 종료 신호 직후 결함 수정: C 시험(모의)에서 종료 신호 직후 최대 0.1 s 동안 ROS 운영자 요청이 평소대로 실행되는 결함을 찾음(mock 4회 중 3회 승인). 수정: 신호 순간부터 ROS 서비스 7종과 TCP 요청을 `shutting_down`으로 거부, mock 종료 정리에서 살아 있는 목표에 취소 1건, 수신함에 남은 TCP 요청에는 `shutting_down`으로 답하고 닫음. C 자체 시험: 20회 반복에서 신호 뒤 승인 0회, 신호 전에 들어온 승인 9회는 모두 취소 명령으로 정리, 종료 코드 0, 단위 956 통과. C 시험(모의) 독립 재확인 통과(12-19): SIGINT 뒤 0~0.1 s에 보낸 요청은 ROS 20회·TCP 20회 모두 승인 0(40회 중 거부 응답을 받은 것은 2회, 나머지 38회는 응답 없음). SIGINT 직전 요청에서 승인된 10회(ROS 9, TCP 1)는 모두 취소가 나가 A가 canceled로 끝냄.
  - 12-19 실제 B 노드 통합 시험(C 시험(Gazebo)): 이 PC에 B 인식 환경(`rfdetr` 가상환경·안전모 가중치)이 없어 **인식은 실행 불가(실패)**. 인식 없이(`recognition:=false`) 카메라 → B 발행 → C 연결은 확인(QoS·형식 일치, 실제 B 프레임을 `no_target`·`stale`로 분류, `approve`는 `no_valid_candidate`로 거부). 인식 품질·실제 관측으로 임무 한 바퀴·가림 반응은 미실시. 종료 신호 수정이 든 코드로 이동 중 SIGINT 5/5 통과. 확인 요청은 협업요청 C-B2·C-A7(작성, 미전달)
  - 12-19 단절 주입 시험(T-C-09·15·22, C 시험(모의·Gazebo), 가짜 B): 복구 뒤 자동 재개 0건(모의 35개 시나리오 × 3회, Gazebo 주입한 모든 경우). **T-C-15는 미충족: 이동 중 C가 죽으면 로봇이 멈추지 않고 인계점까지 감**(4/4회, 협업요청 C-A8 작성·미전달). 자동 모드·도킹 중 주입은 차단. 단위 965 통과, 패키지 전체 린트는 이번에 바뀌지 않은 5개 파일의 기존 지적으로 rc=1. 자세한 결과는 작업계획 12/19.
  - 12-19 수령 순서·착용 재확인·이동 중 현장 종료 거부·잠금 사유(1차 구현): C 시험(모의·Gazebo, 가짜 B) 독립 확인 통과(12-19). 모의는 ROS·TCP 각 2회, Gazebo는 왕복 2/2회. 이동 중 현장 종료는 거부되고 정지 뒤 허용됨. 단, `/odom`이 끊기면 이동 중에도 닫힘(닫은 뒤 4.6 s·0.74 m 더 감). 잠금 사유는 모의로만 확인. 실제 B 미확인.
  - 12-19 자동 모드(2차 구현): C 시험(모의·Gazebo, 가짜 B) 독립 확인 통과(12-19). 조건이 하나라도 빠지면 이동 0건, 모두 충족하면 1건(모의). Gazebo(시뮬 시계): 공통 대기 30.1 s, 같은 대상 300.1 s 뒤 1건. 이동 중 STALE 0.16 s, B 발행 정지 1.1 s(벽시계)에 꺼지고 저절로 켜지지 않음. 의도치 않게 꺼진 횟수 0회(켜진 시간 459 s, 1회 관찰). `holds`·`hold_id`는 모의로만 확인. 실제 B 미확인.
  - 12-19 위 1~3차 구현의 단위 시험(C 시험(모의)): 단위 1회차 1060 통과·1 실패, 2회차 1061 통과. 실패 1건은 불안정한 시험(`test_d_link.py` 이동 중 현장 종료)으로 C가 수정함. 자동 모드 보류 중 확정 대상의 `track_id`가 프레임마다 바뀌면 `dispatch_log`가 프레임마다 늘어나는 결함(경미, 이동에는 영향 없음)도 수정함.
  - 12-19 마지막 수정(위 2건과 C 검토의 낮은 등급 코드 지적 4건): C 자체 시험(단위 1065 통과 3회, 모의 스모크 3종) 뒤 12-19 밤 모의 독립 재확인 통과. Gazebo는 왕복 회귀 1회 통과. 바뀐 동작: 같은 사유의 자동 출동 보류 기록은 10 s에 한 번, 같은 대상이 2 s 안에 돌아오면 `hold_id` 유지, `dock_evidence` 기록은 최소 1 s 간격, TCP 요청은 종류·`request_id`·운영자를 노드 로그에 남김.
  - 12-19 충전 근거 표시(3차 구현): C 시험(Gazebo) 확인 통과(12-19): 충전 위치에 멈추면 `arrived`·`not_provided_by_a`·`sim_charging`, A `charging` 없이 나온 `sim_charging` 0건. C 시험(모의)에서는 57회 실행 모두 `no_evidence`·`not_provided_by_a`·`no_evidence`, 기록 0행. 만충·접점·도킹 주행은 미확인.
  - 12-19 밤 병합 뒤 재시험(`37557a3` 기준, 가짜 관측): 모의 단위 1065 통과 2회·스모크 통과(`static` 1회는 판정 불가 뒤 재시험 통과). Gazebo 왕복, 취소, 자동 출동, 충전 위치 표시(반경 0.20 m), 길 막힘 통과. **비상 정지 해제는 실패: 이동 중 비상 정지를 풀자 운영자 조작 없이 4.3~19.9 s 뒤 다시 출발(3/3회).** 비상 정지를 풀기 전에 반드시 취소한다(C 제안, A 미합의, 협업요청 C-A9). 이 시험에서 찾은 TCP ID 값의 제어 문자 문제는 고쳤다(규칙은 4절). 본 수정과 `operator` 후속 수정 모두 독립 재확인 통과(모의, 12-20). 제어 문자 요청을 Gazebo에서 보내 보지는 않았다. 자세한 결과는 작업계획의 "12-19 밤 병합 뒤 재시험".
  - 12-20 최종 코드(`22655f3` + 요청 기록 DB·`hold_inputs` 등, 가짜 관측): C 시험(모의) 회귀 1164 통과(`robot_mission`과 `test/C`, 1회). C 시험(Gazebo, 화면 켬) 왕복 2회(ROS·TCP), 이동 중 취소, 미수령 복귀, D 접속, 종료를 이어서 1회 통과. **T-C-15는 여전히 미충족(C가 죽어도 로봇이 멈추지 않음).** 결과와 증거는 8절, T-C별 판정은 [작업계획 12/20](../../docs/parts/C_임무_운영_통합/작업계획_및_진행기록.md#리허설-계획과-결과).
  - 12-20 리뷰 뒤 수정(`d_link.py`, 바로 위 최종 코드에서 DB에서 되찾은 기록과 요청 ID가 겹칠 때의 처리만 바뀜): 모의 회귀 1165 통과(1회), Gazebo 6~9단계 재시험 통과(1회). 바뀐 분기는 단위 시험으로만 확인했다(8절 "리뷰 뒤 재확인").
  - **12-20 인계점 방향 변경(주행 재시험 전):** Gazebo 인계점은 (0, 2.8) 그대로이고 yaw만 1.5708에서 **−0.70**으로 바꿨다(C 임의, A·B 미합의). 작업자 `worker4_no_helmet`을 카메라에 담기 위한 계산 값이며 앞 랙에 일부 가릴 수 있다. 가짜 B `static`의 대상 (2.5, −2.5)은 이 작업자와 다른 좌표다. **위와 8절의 Gazebo 결과는 모두 이전 yaw로 잰 것**이라 새 yaw는 다시 시험해야 한다.
  - A가 C의 죽음을 알 생존 신호는 미합의·미구현이며, 이를 켜는 시험용(trial) 설정도 없다(협업요청 C-A3).
  - 실물 실행은 미실시입니다.

## 4. 운영자 명령

launch를 띄운 터미널과 **다른 두 번째 터미널**에서 실행한다. 새 터미널은 환경이 비어 있으므로 아래를 먼저 실행한다. 도메인이 launch 터미널과 다르면 서비스가 보이지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77          # launch 터미널과 같은 값
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
ros2 service list | grep mission_demo    # approve, cancel, recover, receive, return_unreceived, resume, auto_on, auto_off, close_on_site가 보여야 한다
```

```bash
# 명령과 상태 관찰 (각각 별도 터미널)
ros2 topic echo --full-length /mission_demo/command std_msgs/msg/String
ros2 topic echo --full-length /mission_demo/status std_msgs/msg/String

# 승인: success와 message를 확인한다. 조건이 안 맞으면 거부되고 목표는 나가지 않는다.
ros2 service call /mission_demo/approve std_srvs/srv/Trigger

# 취소: 응답은 요청 처리 결과다. 종료는 status의 canceled와 그 뒤의 stopped로 확인한다.
ros2 service call /mission_demo/cancel std_srvs/srv/Trigger

# 복구 잠금 해제: 로봇 정지를 확인한 뒤에만. 임무를 취소로 닫고 움직이지 않는다 (3절 "환경별 실행"의 "복구 잠금 해제" 참고)
ros2 service call /mission_demo/recover std_srvs/srv/Trigger
```

12-18 추가 창구 (`env` 공통). 이름·타입·응답 문구·상태 필드는 **C 임의, D 미합의 — 협업요청 C-D1**이다. 이 창구는 D가 이미 구현한 관제 화면(origin/main `src/robot_console`)을 보지 않고 C가 시험용으로 만든 것이라 D 화면의 요청 종류·요청 ID·상태 필드와 맞지 않는다(C-D1.4). 그래서 D 화면은 이 ROS 창구가 아니라 TCP로 C에 붙는다(TCP 사용은 사용자 결정, 2026-12-18). C 서버(12-19)와 D 연결부(12-20, PR #48·#49)가 모두 구현돼 있고, D 기본 설정은 모의(`mission_link: mock`)라 `tcp`로 바꿔 띄워야 실제로 붙는다(8절). TCP 전문은 C 제안이며 합의 확정 전이다(협업요청 C-D1.6). 이 ROS 창구를 시험용으로 계속 남길지는 결정 전이다. D 화면 없이 조작하거나 시험할 때는 아래처럼 터미널에서 서비스를 직접 호출한다.

```bash
# C 임무 상태 보기: JSON 문자열, 바뀔 때와 1 s마다. phase(임무가 없으면 idle), recovering, a_result, stop_ns, stop_source 등
#   --full-length가 없으면 긴 JSON이 잘려 보인다
ros2 topic echo --full-length /mission_demo/mission_state std_msgs/msg/String

# 수령: 수령 대기(phase=receipt)에서만. 수령을 기록하고 대기점 복귀 목표 1건을 낸다
#   수령 대기가 시작된 뒤 촬영된 같은 대상의 관측이 있어야 한다(12-19)
ros2 service call /mission_demo/receive std_srvs/srv/Trigger
#   성공: received: mission <id>, return to base next
#   거부: refused: no_open_mission | not_receipt phase=<phase> recovering=<true/false>
#         | stop_evidence | robot_not_ready | no_frame | clock_unset
#         | old_observation(정지 확인 뒤 촬영된 관측이 아직 없음: 잠시 뒤 다시 호출)
#         | target_expired | position_invalid | target_changed | target_lost | input_lost | input_invalid
#         | refused_by_controller          (이 목록의 이름은 [C 제안], D·B 미합의)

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
#   거부: refused: not_locked | cancel_required | result_pending | stop_evidence(data=false) | clock_reversed
#         | robot_moving(C의 /odom이 신선하고 이동 중: data=true여도 거부) 등
```

- 수령 대기에서 취소하면 임무가 끝나지 않고 `operator_wait`로 간다. 여기서 미수령 복귀, 재개, 또는 한 번 더 취소를 고른다.
- **수령 근거(12-19, [C 제안] 미합의):** 수령은 정지 확인으로 수령 대기가 시작된 시각보다 **뒤에 촬영된** 같은 대상(카메라·세션·`track_id`)의 유효한 관측이 있어야 접수된다. 정지 직후 새 프레임이 오기 전에 누르면 `old_observation`으로 거부되므로 다시 누른다(5 Hz면 최대 약 0.2 s. 0.05 s 간격으로 연속 호출하면 2~3회 거부됨). 이전의 `target_not_confirmed`는 없어지고 위 사유로 나뉘었다. 대상을 놓치면 대개 수령 전에 이미 `operator_wait`로 넘어가 있어 응답은 `not_receipt phase=operator_wait …,<사유>`가 된다.
- **수령 뒤 착용 재확인(12-19, [C 제안] 미합의):** 수령 뒤에 촬영된 같은 대상의 관측으로 안전모 착용을 따로 기록한다. 상태 토픽의 `ppe_recheck`는 수령 전 `""`, 그 뒤 `unknown`·`worn`·`not_worn`이고, `ppe_recheck_ns`가 0이면 아직 수령 뒤 관측이 없다는 뜻이다. 기한은 임무가 닫힐 때까지(C 임의). 이 값은 수령 기록을 대신하거나 임무를 바꾸지 않는다.
- 현장 종료와 이동(12-19): gazebo·real에서 C의 `/odom`이 신선하고(0.5 s 이내) 로봇이 이동 중이면 `robot_moving`으로 거부한다. 속도가 기준 아래로 0.5 s(`stop_hold_sec`) 유지돼야 멈춘 것으로 본다. `/odom`이 없거나 오래됐거나 값이 비정상이면 C가 판단할 수 없으므로 종전대로 운영자 확인으로 닫는다. mock에는 이 검사가 없다. D 문서에 기록된 사용자 결정(C-D1 #11)에 따른 것이고 사유 이름은 [C 제안] 미합의다.
- **실물에서 `robot_moving`이 풀리지 않을 수 있음(12-19 C 검토 지적, 코드로 추정, 실행 안 함):** 실물 `/odom` 속도는 측정값이 아니라 안전 계층을 거친 명령 속도다(C-A4 #10). 모터 전원이 끊겼거나 바퀴가 걸려 로봇이 서 있어도, 0이 아닌 명령이 계속 나오면 C는 이동 중으로 보고 계속 거부한다.
  - 소프트웨어 비상 정지·센서 두절·명령 만료는 명령을 0으로 만들므로 해당하지 않는다. 전방 장애물 정지는 전진만 막아 회전·옆 이동 명령이 남으면 해당할 수 있다.
  - 조치: 로봇 쪽에서 명령을 0으로 만든다(A의 비상 정지 또는 Nav2 정지). 비상 정지를 썼으면 풀기 전에 임무를 취소하고 `cancelled`를 확인한다. 취소하지 않고 풀면 로봇이 다시 출발할 수 있다(12-19 밤 Gazebo 3/3회, 협업요청 C-A9). 취소 뒤 해제는 모두 4회 확인했고(12-19 1회, 12-20 3회, 33~35 s 관찰) 재출발이 없음을 보장하지 않는다. 풀 때는 비상 정지를 바로 다시 켤 수 있게 준비한다. `/odom`이 계속 들어오는 한 C 재시작으로는 풀리지 않는다.
  - `/odom`이 끊기면 이 거부는 없어지지만 C의 확인도 함께 없어진다. 해제 수단으로 쓰지 않는다.
  - Gazebo에서는 Nav2가 멈추면 `/odom` 속도가 0이 되므로 문제없을 것으로 본다(추정). 12-28 실물 시험 전에 A와 결정이 필요하다(C-A1 #4, C-A4 #10).
- C 재시작과 A 재시작 표시(12-19, [C 제안] 미합의): C가 다시 시작해 걸린 잠금의 사유는 `restart`다(그 전에 이미 잠겨 있었으면 원래 사유 유지). 수령 대기 중 A가 새 세션으로 재시작하면 `operator_wait`로 가고 사유는 `robot_session_changed`, 상태의 `a_session_changed`가 `true`다. 이때는 `cancel`로만 닫힌다.
- 현장 종료 조건: 복구 잠금 중, 취소를 이미 보냄(아니면 `cancel_required`), A 결과가 없으면 A 두절·재시작 또는 마지막 취소 뒤 응답 시한 경과(아니면 `result_pending`). `data: false`는 정지 확인이 없다는 뜻이라 `stop_evidence`로 거부된다. 살아 있는 목표는 응답 시한 전에는 `result_pending`, 시한이 지나면 닫히고 `result_lost=response_timeout`이 기록된다.
- 닫은 뒤: gazebo·real에서는 그 목표를 A 링크 감독에서 빼므로 늦게 온 결과는 무시되고 다음 임무의 정지 판정을 막지 않는다. 늦게 수락된 목표는 결과가 올 때까지 다시 취소한다(C-A1 #12).
- 재시작 뒤 수령 임무: 수령을 기록한 뒤 복귀 목표를 내기 전에 C가 재시작하면 임무는 복구 잠금으로 열리고 복귀 목표는 나가지 않는다. 이때 `receive`·`return_unreceived`·`resume`은 거부되고, `recover`(cancelled로 닫음)나 `close_on_site`만 쓸 수 있다. 잠금 상태에서 복귀를 재개하는 창구는 없다(미구현). 로봇은 인계점에 남으므로 복귀는 새 임무나 현장 조치로 한다.
- 미수령 복귀·재개·현장 종료는 운영자를 자리표시 `console_no_identity`로 기록한다. 요청 ID가 없어 재전송을 구분하지 못하므로, 응답을 못 받았으면 다시 누르기 전에 상태 토픽을 먼저 본다.
- **충전 근거 표시(12-19, [C 제안] 미합의, C-A6):** `ros2 topic echo --once --full-length /mission_demo/mission_state`에서 `dock_arrival`·`dock_contact`·`dock_charging`을 따로 본다(값의 뜻은 `ros_interfaces.md` 8장). 표시와 기록만 하며 로봇을 충전 위치로 보내지 않는다. mock에서는 `no_evidence`·`not_provided_by_a`·`no_evidence`로 고정이다. `unconfirmed`는 "충전 아님"이 아니다.
- 없는 창구: 수동 인계, 도킹 재시도, 잠금 상태에서 복귀 재개. 승인 대기 목록은 TCP `holds`에만 있다.

**자동 모드 (12-19, 이름·값 모두 [C 제안] 미합의)**

```bash
# 켜기: 켠 뒤에는 조건을 만족하는 대상이 정확히 1명이면 승인 없이 로봇이 출발한다
ros2 service call /mission_demo/auto_on std_srvs/srv/Trigger
#   성공: auto mode on
#   거부: refused: already_on | source_lost | robot_state_lost | recovery_lock | clock_reversed | clock_unset
#         | source | map_version | config_version | robot_session(기준 값을 모름) 등
# 끄기: 늘 받아들인다(노드 종료 중 제외). 진행 중인 임무는 계속된다
ros2 service call /mission_demo/auto_off std_srvs/srv/Trigger
#   성공: auto mode off | auto mode was already off
```

- **끄기는 정지가 아니다.** 자동 모드를 꺼도 진행 중인 임무는 끝까지 간다. 세우려면 `cancel`을 따로 부른다.
- 시작할 때는 늘 꺼져 있고, C를 다시 시작해도 꺼진다. 설정이나 launch 인자로 켤 수 없다.
- 켜져 있는데 출발하지 않는 이유는 상태 토픽의 `auto_hold_reasons`, 마지막으로 꺼진 이유는 `auto_off_reasons`에 있다. 앞의 값은 B 프레임을 받을 때 갱신된다.
- B 프레임이 한 번이라도 STALE이거나 1 s 넘게 끊기면(`source_lost`), A 상태가 끊기면(`robot_state_lost`), 잠금·시계 역행, B 세션·A 세션·지도·설정 변경이 있으면 **저절로 꺼지고 다시 켜지지 않는다.** 운영자가 다시 켜야 한다.
- 임무가 어떻게 끝났든 30 s 동안 누구에게도(`cooldown_wait`), 300 s 동안 같은 대상 키에(`redispatch_wait`) 자동 출동하지 않는다. 설정 키는 `sim_auto_cooldown_ns`·`sim_redispatch_ns`이고 측정 근거가 없는 C 임의 값이다(OPEN-08). 운영자 승인에는 적용되지 않는다.
- 같은 사람이라도 새 `track_id`를 받으면 다른 대상이라 30 s 뒤 다시 출동할 수 있다.
- **Gazebo를 다시 띄우면 새 `db_path`를 쓴다.** 시뮬 시계가 0부터 다시 시작하므로, 같은 DB면 자동 출동이 `redispatch_time_unknown`으로 오래 보류된다.

취소 뒤 최종 결과를 받기 전에 A와 끊기면(heartbeat 만료 또는 명령 구독자 없음) 임무 노드는 취소가 전달되지 않았을 수 있다고 본다. 같은 session의 A가 돌아오면 cancel을 한 번 다시 낸다. 이때 cancel이 2건 보이는 것은 정상이다. 새 session에는 다시 내지 않는다. 단절이 있었을 때만 해당한다. 아래 스모크에는 단절 주입이 없으므로 `external`의 기대값은 그대로 cancel 1건이다.

종료는 launch 터미널에서 `Ctrl+C`.

### D용 TCP 서버 (12-19)

D 대시보드 ↔ C는 TCP로 하기로 결정됐습니다(사용자, 2026-12-18). C 임무 노드가 TCP 서버를 엽니다(`d_link.py`). **전문 형식·키 이름·기본값은 C 제안이며 D와 합의되지 않았습니다(협업요청 C-D1.6).** D 화면(`src/robot_console`)에는 12-20에 TCP 연결부가 들어왔습니다(PR #48·#49). 기본은 여전히 모의(`mission_link: mock`)라 설정을 `tcp`로 바꿔 띄워야 붙습니다(8절).

- **주의:** 인증·암호화가 없습니다. 기본은 로컬 전용(`127.0.0.1`)입니다. 다른 PC에서 붙어야 할 때만 설정 파일의 `d_tcp_host`를 시험망 주소로 바꾸고, 공용망에는 열지 않습니다.
- 설정(`config/mission.<env>.yaml`): `d_tcp_enable`, `d_tcp_host`, `d_tcp_port`. 기본값은 mock·gazebo가 켬·`127.0.0.1`·`8765`, real은 끔(실물 망 구성 미정).
- launch 인자로 바꿀 수 있는 것은 `d_tcp_enable`(auto·true·false)과 `d_tcp_port`(비우면 설정 파일 값)입니다. 같은 PC에서 여러 실행을 띄우면 포트가 겹치므로 `d_tcp_port`를 다르게 줍니다.

```bash
# 서버 켜기 (mock 기본값으로 켜짐)
ros2 launch robot_mission mission.launch.py env:=mock demo_clock:=true d_tcp_port:=8765

# 다른 터미널: 사람이 직접 보기 (한 줄에 JSON 하나, 5 s 안에 다음 줄을 안 보내면 C가 닫음)
nc 127.0.0.1 8765
{"v":1,"type":"request","request_id":"T-1","kind":"approve","mission_id":"","operator":"C-tool","robot_id":null,"args":{}}

# C 시험 도구: 상태 변화 보기(watch) 또는 요청 보내기(send) — 요청 연결은 1개라 둘을 동시에 띄우지 않음
python3 test/C/d_tcp_client.py watch
python3 test/C/d_tcp_client.py send approve
python3 test/C/d_tcp_client.py send cancel --mission-id <임무 ID>
python3 test/C/d_tcp_client.py send pickup --mission-id <임무 ID>
python3 test/C/d_tcp_client.py send close_on_site --mission-id <임무 ID> --on-site   # 정지를 눈으로 확인한 뒤에만
python3 test/C/d_tcp_client.py send approve --request-id T-1                        # 같은 ID 재전송: 다시 실행하지 않고 처음 답이 다시 옴
```

- 같은 DB 파일을 계속 쓰면 위 `T-1`의 답은 C를 다시 띄운 뒤에도 남습니다. **새로 요청하려면 새 `request_id`를 씁니다.** `--request-id`를 빼면 도구가 매번 새로 만듭니다.

- `--host`·`--port`는 하위 명령 **앞에** 둡니다: `python3 test/C/d_tcp_client.py --port 18765 watch`. 뒤에 두면 `unrecognized arguments`로 끝납니다.
- `send`는 `c_reply`의 `a_expected`가 `false`이면(`pickup`·`auto_off` 등) `a_result`를 기다리지 않고, 새 `state`를 최대 1.5 s 기다려 출력한 뒤 끝납니다(12-20 수정). `true`이거나 필드가 없으면(이 필드가 없는 C) 전처럼 `--wait`(기본 15 s)까지 기다립니다. `a_expected`는 [C 제안] D 미합의입니다.
- `d_tcp_client.py`는 C가 만든 시험·참고용입니다. D의 `mission_link`와 같은 메서드(`submit`·`poll`·`snapshot`·`holds`)를 가진 `TcpMissionLink` 클래스가 들어 있지만 D 패키지에 넣지 않으며 D와 합의되지 않았습니다. 시험은 `python3 -m pytest test/C/test_d_tcp_client.py`(가짜 서버, ROS 불필요).
- `approve` 밖의 요청은 `mission_id`가 지금 열린 임무와 같아야 합니다. 비었거나 다르면 `c_reply`가 `accepted=false`, `reasons=["mission_mismatch"]`입니다(화면에서 본 임무와 처리되는 임무가 같은지 확인).
- 미구현 `kind`: `manual_handover`·`dock_retry`는 `accepted=false`, `reasons=["not_implemented"]`로 거부됩니다.
- 자동 모드(12-19): `send auto_on`, `send auto_off`. `mission_id`가 필요 없고 `c_reply`로 끝납니다(`a_result` 없음).
- 승인 대기 목록(12-19, [C 제안] D 미합의): 자동 모드가 꺼져 있고 지금 승인하면 받아들여질 대상이 있을 때 `holds`의 `items`에 1건이 옵니다(`implemented: true`). 그 `hold_id`를 `send approve --hold-id <ID>`로 보내면 그 대기 항목이 아직 그대로일 때만 승인하고, 아니면 `hold_mismatch`로 거부합니다. `hold_id` 없이 보내면 전처럼 그 순간의 대상 1명을 승인합니다. 배정 로봇·후보는 `null`입니다.
- `a_result`는 `approve`·`resume`·`return_unreceived`(A가 새 목표를 수락하면 `goal_accepted`)와 `cancel`(이동 중 목표가 있어 A에 취소를 보냈을 때만, A가 그 목표를 취소로 끝내면 `cancel_accepted`)에만 옵니다. `pickup`·`recover`·`close_on_site`·`auto_on`·`auto_off`와 거부된 요청은 `c_reply`로 끝납니다. 연결이 끊긴 사이의 `a_result`는 같은 `request_id`로 다시 보내야 받습니다.
- **요청 기록과 재전송(12-20 구현, `22655f3`까지의 C에는 없음. 표·사유 이름·보관 기간은 [C 제안] D 미합의, 협업요청 C-D1.6 13절 #28):**
  - TCP 요청의 답(`c_reply`·`a_result`)을 임무 DB의 표 `d_replies`에 남깁니다. 메모리에는 최근 256건만 두지만 DB 기록은 지우지 않습니다. 같은 `request_id`가 다시 오면 256건을 넘긴 뒤나 C를 다시 띄운 뒤에도 다시 실행하지 않고 처음 답을 줍니다. 아직 오지 않은 `a_result`도 이어서 기다립니다.
  - **C를 다시 띄운 뒤에도 이어지려면 같은 DB 파일(`db_path`)로 띄워야 합니다.** 기본값 `:memory:`는 C가 끝나면 기록이 사라지고, 새 `db_path`에는 옛 기록이 없습니다. 이때 옛 `approve`를 다시 보내면 새 요청으로 판정되어 **새 임무가 승인되고 로봇이 출발할 수 있습니다.**
  - 처리 도중 C가 죽어 답이 남지 않은 요청은 `outcome_unknown`으로 거부합니다. 실행됐는지는 모르므로 임무 상태와 로봇을 먼저 보고, 필요하면 새 `request_id`로 요청합니다.
  - 기록을 읽거나 쓰지 못하면 `storage_failure`로 거부하고 실행하지 않습니다. 이동을 없애는 `cancel`·`auto_off`는 그래도 실행합니다. 거부된 `cancel`은 DB에 남기지 않아 C 재시작 뒤 다시 보내면 다시 판정합니다.
  - 받아들인 `cancel`을 C 재시작 뒤 같은 ID로 다시 보내면, 그 임무의 목표가 아직 살아 있을 때 취소를 한 번 더 보냅니다. 모의에서만 확인했고 12-19 Gazebo에서는 다시 띄운 C가 이전 목표를 취소하지 못했으므로 **정지 수단으로 쓰지 않습니다**(C-A8 #2).
  - ROS 서비스에는 요청 ID가 없어 이 기록이 적용되지 않습니다.
- 상태의 `close_stop_checked`(12-20, [C 제안] D 미합의): 현장 종료로 닫힌 임무에서 C의 `/odom` 판정으로 정지를 봤으면 `true`, 운영자 확인만으로 닫았으면 `false`, 현장 종료가 아니면 `null`입니다. `true`도 A의 정지 보고가 아닙니다. Gazebo에서는 확인하지 않았습니다.
- `args`는 종류별로 정해져 있습니다. `close_on_site`는 `on_site_confirmed`(참·거짓 필수)와 `reason`, 그 밖은 `reason`만 받으며 모르는 인자는 `error`(`missing_field`)로 거부됩니다. 시험 도구는 `--on-site`가 없으면 `on_site_confirmed: false`를 보냅니다.
- 요청 연결은 1개뿐입니다. `watch`를 띄워 둔 채 다른 터미널에서 `send`하면 `send` 쪽이 `busy`로 거부됩니다. D 화면이 붙어 있을 때도 같고, 이때 `send`는 요청을 보내지 않고 `busy: …`를 출력하며 종료 코드 2로 끝납니다(12-20 수정. 전에는 `no C TCP server`로 잘못 나옴). 하나씩 쓰거나, `send` 출력의 끝 상태로 확인합니다. 연결을 유지하려면 5 s 안에 한 줄(`ping`)을 보내야 하므로 `nc`로 붙으면 5 s 뒤 닫힙니다.
- 상태의 `hold_reason`·`hold_reasons`는 늘 빈 값이고, 임무의 교체·중단·잠금 사유는 `reason` 필드에 있습니다.
- **12-19 보완([C 제안] D 미합의, 협업요청 C-D1.6 13절 #15~#20):**
  - 처리 대기 줄이 100을 넘으면 `error`(`overload`)를 받고 연결이 끊깁니다. 남은 요청은 실행되지 않으므로 다시 접속해 같은 `request_id`로 보내 확인합니다. C는 0.1 s마다 최대 5건씩 처리합니다.
  - `request_id`·`mission_id`·`hold_id`·`operator`·`robot_id`는 128자, `args.reason`은 512자까지입니다. 넘으면 `missing_field`입니다. `request_id`가 넘을 때는 오류에 `request_id`가 붙지 않아 어느 요청의 오류인지 맞출 수 없습니다.
  - `request_id`·`mission_id`·`hold_id`·`robot_id`는 출력 가능한 문자만 받습니다(12-20, [C 제안] D 미합의, 독립 재확인 통과(모의)). 한글과 일반 공백은 되고, 줄바꿈·탭·줄바꿈 없는 공백(U+00A0)·전각 공백(U+3000)은 `missing_field`로 거부됩니다. 복사해 붙인 값의 보이지 않는 문자(U+200B, U+200D, U+FEFF, U+00AD 등)도 거부됩니다. `detail`에 필드 이름이 나오며, `request_id`가 어긋나면 오류에 `request_id`가 붙지 않습니다.
  - `operator`는 이런 문자가 있어도 거부하지 않고 그대로 받으며 로그에서만 이스케이프합니다(취소가 이름 때문에 막히지 않게). 공백뿐이면 이름이 없는 것으로 보고 임무 기록에 `console_no_identity`로 남깁니다(`d_requests`에는 원문). 이 두 가지는 [C 제안] D 미합의이고, 독립 재확인을 통과했습니다(모의, 12-20. Gazebo 재시험은 미실시). 단, UTF-8이 아닌 바이트가 있으면 줄 전체가 `bad_frame`으로 거부되며 `cancel`도 같습니다(연결은 유지).
  - C 로그에서는 역슬래시 한 개가 두 개로 보입니다. 보조 도구 `observation_reader`의 로그도 B가 보낸 문자열을 같은 방식으로 이스케이프합니다.
  - `args.reason`은 여러 줄도 됩니다.
  - 노드가 끝나는 중이면 요청은 `reasons=["shutting_down"]`으로, ROS 서비스는 `refused: shutting_down`으로 거부됩니다. 종료 **신호 순간부터** 거부합니다(12-19 수정, C 시험(모의) 독립 재확인 통과. 실제로는 거부 응답 없이 끝나는 경우가 많으므로 응답이 없으면 상태를 확인). 남은 틈: 신호 직전에 실행된 승인은 이동은 취소되지만 DB의 임무가 열린 채 끝나, 같은 DB로 다시 시작하면 복구 잠금으로 열림 → `recover` 또는 `close_on_site`로 닫아야 함. 또 신호 뒤 소켓에 도착했지만 아직 읽지 않은 TCP 줄은 `c_reply` 없이 연결이 닫힘(D에서는 C 응답 기한 초과로 보임).
  - A에 목표나 취소를 보낸 요청에 A 결과가 오지 않으면 `a_result`가 `ok=false`, `detail="no_a_result"`, `cause`(`mission_closed`: A 결과 없이 임무가 닫힘, `timeout`: 60 s)로 옵니다.
  - `stop_ms`는 정지 근거가 마지막으로 갱신된 벽시계 ms입니다(처음 멈춘 시각이 아님, 0이면 근거 없음).
  - ROS 상태 토픽 `/mission_demo/mission_state`에 `d_link`(`alive`: 서버 스레드 동작, `connected`: D 연결 있음, `errors`: 서버 오류 누계)가 붙습니다. TCP가 꺼져 있으면 `null`입니다. 서버 스레드가 멈추면 노드가 다시 띄웁니다.
  - `args`를 빼면 빈 인자로 봅니다(`close_on_site`만 `on_site_confirmed`가 없어 거부).
- **시험 호스트 주의:** 이 PC는 약 35 s마다 3~4 s 멈춰 `state` 간격이 최대 4.0 s까지 벌어졌습니다(12-19. 12-20 Gazebo 60 s 측정은 최대 2.87 s). `watch` 출력의 간격이 가끔 길어도 C 고장이 아닐 수 있습니다. 시연 PC에서 다시 확인합니다.
- **`approve` 재전송 주의:** 응답을 이미 받은 `approve`를 같은 `request_id`로 나중에 다시 보내지 않습니다. 같은 DB 파일이면 처음 답만 오지만, DB를 새로 만들었거나 `:memory:`로 다시 띄운 C에서는 새 임무가 승인될 수 있습니다(위 "요청 기록과 재전송").
- **보낸 직후 끊기·A 수락 전 취소:** 요청을 보내고 곧바로 끊으면 그 요청은 실행되지 않고 버려질 수 있습니다(다시 접속해 같은 `request_id`로 확인). A가 수락하기 전의 목표를 취소하면 `a_result`가 `ok=false`, `goal_ended_rejected`로 올 수 있습니다(협업요청 C-D1.6 14절 9·10).
- 기존 ROS 창구(`/mission_demo/*` 서비스와 상태 토픽)는 그대로 있습니다. TCP 구현 뒤에도 남길지는 결정 전입니다(C-D1.6 10절).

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
- 간헐 실패(12-18): C 자체 시험 4회 중 1회, C 시험(모의) 15회 중 3회 실패했다. 원인은 제품이 아니라 스크립트·환경이었다. ① 고른 `ROS_DOMAIN_ID`에 남의 ros2 daemon이 있어 시작 검사에서 실패 ② 관찰자가 mock_a의 상태 발행자를 발견하기 전에 `accepted`가 나가 놓침. 12-18에 스크립트를 보완했다(5절 "판정"). 통과 조건은 그대로다.
- 다루지 않는 것: 수령·복귀, 자동 출동, 추종, 도킹·충전, 운영 화면, 재시작 복구, 단절 주입. 이 시험의 통과를 해당 기능이나 T-C 인수 판정으로 적지 않는다.

## 8. Gazebo 시연 실행과 기록 (12-20 리허설 반영)

[작업계획의 "12/21 C 기준 실행 순서"](../../docs/parts/C_임무_운영_통합/작업계획_및_진행기록.md#1221-c-기준-실행-순서-12-20-정리-c-제안-다른-파트-미합의)를 돌릴 때 쓰는 명령과 기록 방법이다. 단계별 확인 사항, 주행 보류 기준, 문제가 생겼을 때의 조치는 작업계획이 기준이다. 환경 구분은 **Gazebo**이고 관측은 가짜 B(**모의**)다. 순서는 12-20에 **C 기준으로만 확정**했다. 도메인, 포트, 경로, 순서는 C가 정한 값이며 **A·B·D와 합의된 것이 아니다.**

### 시작 전

1번의 세 패키지에 `raspbot_bringup`, `robot_console`을 더해 같은 커밋으로 다시 빌드한다. 예전 `install/`을 그대로 source하지 않는다. C 코드가 [최신 재확인 코드의 해시](../../log/c20/review-gz/meta/c_hash.txt)와 다르면 6~9단계를 Gazebo에서 다시 돌려 본다.

**해시가 같아도 이번에는 다시 빌드하고 6~9단계를 재시험해야 한다.** 이 해시 파일에는 Python 파일만 있고 `mission.gazebo.yaml`은 없어서, 12-20에 바꾼 인계점 yaw(1.5708 → −0.70)가 드러나지 않는다. 새 yaw의 주행은 아직 `미실시`다. 아래 마지막 줄로 설치된 값을 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select project_robot_interfaces robot_perception robot_mission raspbot_bringup robot_console
grep 'point_handover:' install/robot_mission/share/robot_mission/config/mission.gazebo.yaml   # [0.0, 2.8, -0.70] 이어야 한다
```

모든 터미널에서 2번의 격리 설정에 `export GZ_PARTITION=c_rehearsal`을 더하고, 기록 폴더를 하나 정한다.

```bash
export OUT=/tmp/c_demo_1221 && mkdir -p $OUT
ss -ltn | grep -E ':(8765|8080) '   # 비어 있어야 한다
```

### 실행: 1~4단계 (터미널마다 하나, 위에서부터)

```bash
ros2 launch raspbot_bringup sim.launch.py                    # 화면 없이: gz_flags:='-r -s'
ros2 launch raspbot_bringup nav.launch.py
ros2 launch robot_perception perception.launch.py source:=fake scenario:=static
ros2 launch robot_mission mission.launch.py env:=gazebo db_path:=$OUT/mission.db
```

- 시연 중 **C만** 다시 띄울 때는 같은 `db_path`를 쓴다(옛 승인이 다시 실행되지 않게). 임무가 복구 잠금으로 열릴 수 있다.
- **Gazebo를 다시 띄우면** 새 `db_path`를 쓰고 D도 다시 띄운다.

### 조작: 5~11단계

기록(아래)을 켠 뒤 첫 승인을 낸다. **로봇이 멈췄는지 확신할 수 없으면 다음 승인을 내지 않는다.**

| 단계 | 조작 | 확인 |
|---|---|---|
| 5 상태 보기 | `ros2 topic echo --full-length /mission_demo/mission_state std_msgs/msg/String` | `phase`가 `idle`, `a_ready`가 `true` |
| 6 정상 왕복 | ROS `approve` → 도착·정지 확인 → `receive` | `receipt` → `completed`. `old_observation`이면 잠시 뒤 다시 |
| 7 이동 중 취소 | ROS `approve` → 약 10 s 뒤 `cancel` | 약 1 s 안에 `cancelled`, 정지를 눈으로 확인 |
| 8 C 시험 도구(TCP) | `d_tcp_client.py send approve` → 도착 뒤 `send pickup --mission-id <지금 임무 ID>` | `c_reply` 수락 → `goal_accepted`. `pickup`은 `a_result` 없음 |
| D 접속 | 아래 "D 화면을 C에 TCP로 연결" | `d_link.connected`가 `true` |
| 9 미수령 복귀 | ROS `approve` → 수령 대기에서 `cancel` → `return_unreceived` | `operator_wait` → `unreceived`. D에도 같은 상태 |
| 10 설명 | `차단`·`모의` 항목을 말로 설명 | 관측이 가짜임을 밝힘 |
| 11 종료 | 로봇 정지 확인 → C → 관측 → 주행·D → 시뮬 → rosbag 순으로 `Ctrl+C` | C 종료 코드 0. 시뮬은 6 s쯤 걸림 |

- 비상 정지를 썼으면 **풀기 전에 취소하고 `cancelled`를 확인한다**(C 제안, A 미합의, 협업요청 C-A9).
- C가 죽으면 로봇은 멈추지 않는다. 비상 정지를 켜고 풀지 않는다.
- 자동 모드는 이 순서에 넣지 않았다. D 연결이 끊겨도 자동 모드는 꺼지지 않는다(모의 1회 관찰).

### 기록

주행을 시작하기 전에 켠다. 끝낼 때는 `Ctrl+C`로 끝내고 `ros2 bag info $OUT/bag`으로 확인한다.

```bash
ros2 bag record -s mcap --include-hidden-topics -o $OUT/bag \
  /clock /perception/observations /mission_demo/mission_state /robot/status /safety/stop_reason \
  /odom /cmd_vel /cmd_vel_safe /tf /tf_static /navigate_to_pose/_action/status /rosout

# Gazebo 창 녹화. mkv는 중간에 끊겨도 남는다. 녹화 중 창 크기를 바꾸거나 최소화하지 않는다
W=$(xwininfo -root -tree | grep '"Gazebo Sim"' | grep -oE '0x[0-9a-f]+' | head -1)
ffmpeg -f x11grab -framerate 10 -window_id $W -i :0 -vf "crop=trunc(iw/2)*2:trunc(ih/2)*2" -pix_fmt yuv420p $OUT/gazebo.mkv
```

- `--include-hidden-topics`가 있어야 Nav2 목표 상태(`/navigate_to_pose/_action/status`)가 남는다. 목표를 내기 전에는 0건이 정상이다.
- WSLg에서는 전체 화면(`-i :0`만) 녹화가 검게 나온다. 위처럼 창 하나를 지정한다.
- D 화면은 Windows 브라우저에 뜨므로 위 방법으로 녹화할 수 없다. Windows 쪽 녹화 도구를 쓴다(이 문서에서 확인하지 않음).

### D 화면을 C에 TCP로 연결

`console.launch.py`에는 연결 방식을 바꾸는 인자가 없고, 기본값으로 띄우면 모의 C에 붙으며 `demo` 가짜 B를 하나 더 띄운다. 시연에서는 노드를 직접 띄운다. D 파일은 고치지 않고 사본만 바꾼다.

```bash
sed 's/^\( *mission_link:\) *mock/\1 tcp/' src/robot_console/config/console.yaml > $OUT/console.tcp.yaml
grep 'mission_link:' $OUT/console.tcp.yaml     # tcp 여야 한다
ros2 run robot_console console_node --ros-args --params-file $OUT/console.tcp.yaml -p use_sim_time:=true
```

- 확인: D 로그에 `C 임무 연결 연결됨 (127.0.0.1:8765) — env=gazebo`, C 상태 토픽에 `"d_link": {"alive": true, "connected": true, …}`. 화면은 `http://127.0.0.1:8080/`.
- **C의 요청 연결은 1개다.** 순서표 8단계(C 시험 도구)를 먼저 끝낸 뒤 D를 띄운다. D가 붙어 있는 동안 `d_tcp_client.py`는 `busy`다. 이때도 ROS 서비스 조작은 별개의 창구다.
- D로 승인·취소하는 것은 기본 순서에 넣지 않았다. 시연에서 D는 **상태 표시용**이다. Gazebo에서 확인한 범위는 다음과 같다.
  - 옛 코드(`22655f3`, 12-20, 화면 없음): D 노드의 HTTP `/api/request`로 승인 4회, 취소 4회가 통과했다. 모두 비상 정지 시험 실행 한 번 안에서 한 것이다(취소 3회는 비상 정지 중, 1회는 다시 출발한 뒤 정리용).
  - 리허설 run1(요청 기록 DB가 들어간 보완 전 코드): D로 보낸 요청은 `auto_off`뿐이다.
  - ~~**미확인:** 브라우저 버튼으로 하는 승인·취소, 최종 C 코드에서 D로 하는 승인·취소. 브라우저의 승인·수령 버튼은 모의에서만 확인했다.~~
  - **12-20 17:58~18:00 확인:** Gazebo(가짜 B, 이전 yaw 1.5708, 리뷰 수정 뒤 C 코드, 포트 18080·18765)에서 headless Chromium의 D 화면 버튼으로 승인→이동 중 취소 1회, 승인→수령→복귀 1회 통과([보고](../../log/c20cam/ui/REPORT.md)). 새 yaw(−0.70)로는 `미실시`다.
- D의 취소 버튼은 비상 정지가 아니다.

### 최종 결과 (12-20, Gazebo 화면 켬, 가짜 B `static`)

리뷰 전 최종 코드(`22655f3` + 미커밋 C 변경)로 6~9단계, D 접속, 11단계를 이어서 1회 통과했다. 잠금은 0회였다. 시간은 시뮬 시각이다.

| 단계 | 결과 |
|---|---|
| 6 왕복(ROS) | 인계 48.3 s, 복귀 50.8 s |
| 7 이동 중 취소(ROS) | 0.7 s 뒤 `cancelled`. 취소 전달 뒤 0.15 s·4.8 cm 움직임, 이후 62 s 동안 이동 0 |
| 8 TCP 승인·수령 | 인계 36.0 s(취소한 자리에서 출발), 복귀 50.8 s. `pickup` 도구는 0.4 s에 끝남 |
| D 접속, 9 미수령 복귀(ROS) | D API에 같은 상태가 보임. 인계 48.1 s, 복귀 51.2 s → `unreceived` |
| 11 종료(D 포함) | C 0.81 s, D 0.28 s, 모두 코드 0. 시뮬 6.79 s(SIGTERM) |
| 최대 간격 | `/robot/status` 0.512 s(C 두절 기준 2.0 s, C 임의), 상태 토픽 1.148 s |

- 보완 전 코드로도 화면을 켜고 1~9단계를 1회(run1), TCP 왕복·취소와 종료를 1회(run2) 통과했다. 승인 없이 한 기동 점검에서는 `/robot/status`가 최대 1.53 s까지 벌어진 적이 있다(1회). `robot_state_lost`로 잠기면 이 간격을 먼저 본다.
- **미실시:** 10단계(말로 설명), ~~Gazebo에서 브라우저로 승인·취소, 최종 C 코드에서 D로 승인·취소~~(옛 코드 `22655f3`에서는 D HTTP API로 각 4회 통과. 이 기록 뒤 17:58~18:00에 이전 yaw로 브라우저 확인, 위 D 접속 절), 새 yaw(−0.70)로 하는 모든 주행, 최종 코드의 Gazebo 재시작·재전송, 시연 포트(8765·8080)로 전체 순서, A·B·D와의 합동 시험, 실제 B, 실물.
- 증거: [최종 보고](../../log/c20/final-gz/REPORT.md), [최종 실행 기록](../../log/c20/final-gz/run), [앞선 리허설 보고](../../log/c20/REPORT.md)(run1·run2), [최종 코드 모의 시험](../../log/c20/final-mock). `log/`는 git에 올리지 않으므로 시험한 PC에서만 열린다.

### 리뷰 뒤 재확인 (12-20, 가장 최신 코드)

위 결과 뒤 `d_link.py`의 요청 ID 충돌 처리만 바뀌었다(시험 1개 추가). 위 기록은 그대로 두고, 시연할 코드는 [이 해시](../../log/c20/review-gz/meta/c_hash.txt)와 비교한다. 단, 이 해시에는 설정 YAML이 없다. **해시가 같아도 새 인계점 yaw(−0.70)를 넣어 다시 빌드하고 6~9단계를 재시험해야 한다**(`미실시`). 아래 결과는 이전 yaw 1.5708로 잰 것이다.

- 모의 회귀: 1165 통과, 실패 0(`robot_mission`과 `test/C`, 격리 1회).
- Gazebo(화면 켬, 가짜 B `static`): 6~9단계와 D 접속 1회 통과, 잠금 0회. 왕복 인계 48.5 s·복귀 50.4 s, 이동 중 취소 0.8 s, TCP 왕복 36.1 s·50.8 s, 미수령 복귀 48.0 s·50.8 s(주행은 시뮬 시각). C·D 종료 코드 0. `/robot/status` 최대 간격 0.317 s.
- 이미 쓴 `request_id`로 다른 요청을 보내면 `request_id_reused`로 거부되고 실행되지 않는다(Gazebo 1회, 메모리 기록 기준).
- **한계:** 새로 바뀐 분기(C 재시작이나 256건 초과 뒤 DB에서 되찾은 기록과의 ID 충돌)는 **단위 시험으로만** 확인했다. Gazebo에서는 실행되지 않았다. 위 "미실시" 항목도 그대로 남아 있다.
- 증거: [Gazebo 보고](../../log/c20/review-gz/REPORT.md), [모의 결과](../../log/c20/review-mock/RESULT.md).

## 9. 격리 시뮬 확인: 실제 B 왕복, T-C-15, 느린 시뮬 (12-22)

Gazebo 전용이며 실물에는 쓰지 않는다. `iso_sim.sh`가 저장소를 `~/ppe_runs/iso_sim/ws`에 복사해 빌드하고 그 사본에서만 실행한다. 저장소의 `build/`·`install/`은 건드리지 않는다. **`test/C`나 소스를 바꾼 뒤에는 `build`부터 다시 한다.** 하지 않으면 옛 판정이 돈다. 한 번에 하나만 돈다.

```bash
bash test/C/iso_sim.sh build                       # 작업 트리 그대로. ISO_REF=HEAD 를 앞에 주면 커밋된 소스
bash test/C/iso_sim.sh real-b                      # 실제 B 인식 + C 왕복
bash test/C/iso_sim.sh tc15                        # 이동 중 C 강제 종료 60 s + 재시작 60 s
bash test/C/iso_sim.sh tc15 --no-watchdog --hold 30 --restart-hold 0   # 대조: 감시 끔
bash test/C/iso_sim.sh slow                        # 느린 시뮬, 수신 한도 2 s 와 1 s 를 차례로
```

`tc15`·`slow`의 종료 코드: `0` 기대대로, `1` 기대와 다름, `2` 시험이 성립하지 않음(준비 실패, 증거 부족, 잘못된 인자). `2`는 통과도 제품 실패도 아니다. 결과 폴더(`OUT`, 없으면 `~/ppe_runs/iso_sim/<모드>-<시각>`)에 `result.json`, `samples.json`, 로그, `source.txt`가 남는다.

아래 시한·문턱·부하는 모두 **C 임의, 다른 파트 미합의**다(정지 2.0 s는 C-A3.3 제안, A 미합의).

**승인 전 Nav2 확인(`tc15`·`slow`)**: `tools/demo_front/nav_ready.py --nav-only`로 Nav2 노드가 모두 active이고 `/navigate_to_pose` 서버가 보일 때까지 기다린 뒤 승인한다. 시한은 Nav2를 띄운 때부터 60 s다. 넘기면 승인하지 않고 `2`로 끝나며 이유는 `result.json`의 `error`와 `nav_ready.json`·`nav_ready.log`에 남는다. `a_ready`만 보면 Nav2가 아직 inactive라 목표가 거부될 수 있다(12-22 `slow demo`에서 0.29 s 차이로 발생). `--nav-only`는 C 수신 한도를 보지 않는다. `strict`는 그 한도 줄을 일부러 뺐고, 실제 한도는 `slow` 판정이 C 로그로 따로 확인한다. `ISO_REF`로 만든 사본에 이 도구가 없으면 작업 트리 것을 복사하고 `source.txt`에 적는다.

시험이 끝난 뒤 같은 도메인·파티션에 프로세스가 남아 있으면 판정과 관계없이 `2`다.

**T-C-15 판정**
- 통과: 끊은 뒤 2.0 s 안에 `/odom`과 `/cmd_vel_safe`가 0, 목표가 취소·실패로 끝남, 인계점 0.3 m 밖에서 멈춘 채 유지, 새 목표 0건, A 로그에 **이번 끊김 뒤 2.0 s 안의** 감지와 목표 1개 취소 응답. 재시작한 C는 같은 임무를 복구 잠금·자동 꺼짐으로 알리고 끝까지 살아 있어야 한다.
- 판정 불가(`2`): 정지 구간이나 유지 구간에 표본이 1.0 s 넘게 빔, 멈춘 때가 시한 앞인지 뒤인지 표본으로 가를 수 없음, NaN·무한대, 끊기 직전에 이미 멈춤, C가 실제로 끊기지 않음, 시뮬·Nav2가 먼저 꺼짐, 재시작한 C의 상태가 없거나 3 s 넘게 오래됨.
- 비교는 반올림 전 값으로 한다(2.004 s는 실패). `odom_stop_sec`은 마지막으로 움직인 표본, `_upper`는 그 다음 선 표본의 시각이다.
- 대조(`--no-watchdog`)는 시한을 넘겨 달려 **목표 성공으로 도착**해야 `0`이다. 새 목표나 재시작 뒤 움직임 같은 다른 실패가 섞이면 `1`, 감시 노드가 떠 있으면 `2`다.
- `--hold`는 10 s 이상(대조는 20 s 이상), `--restart-hold`는 0 또는 10 s 이상만 받는다. `full_c_a3_4_hold`가 `false`면 C-A3.4의 60 s 관찰을 채우지 않은 짧은 확인이다.

**느린 시뮬 비교(`slow`)**
- 가짜 B로 이동 중 이 시험의 Gazebo 배속만 10 s 동안 0.15로 낮춘다. `demo`(시연 설정, 2 s)는 1~2 s 수신 간격을 겪고도 `receipt`까지 가야 하고, `strict`(결과 폴더의 설정 복사본에서 한도 한 줄만 뺀 1 s)는 `input_lost`로 멈춰야 한다. 하나만 돌리려면 뒤에 `demo` 또는 `strict`를 붙인다.
- `input_lost`는 B의 STALE에서도 나므로 C 진단 로그가 수신 간격 때문이라고 남긴 것만 센다. 부하가 약했거나 간격이 2 s를 넘으면 `2`다. 한 설정에 최대 240 s로 제한한다.
- 시계만 움직이는 단위 시험은 `src/robot_mission/test/test_frame_timeout.py`에 이미 있다.

**한계:** `slow`의 가짜 B는 늘 OK를 내는 `static`이므로 실제 B가 느려진 경우를 보여 주지 않는다. 실물의 링크 두절, 정지 거리, 배터리·도킹도 다루지 않는다. 이 도구의 `0` 한 번을 T-C-15 전체 충족으로 적지 않는다.
