# B↔C 연동 시험 스크립트 (12-18)

Gazebo에서 실제 B 인식 노드와 C `mission_node`·모의 A(`mock_a`)를 함께 띄워 예외 시나리오를 확인한 스크립트입니다. 결과는 [B 진행기록 4장 12-18](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md)과 B 협업요청 C-2.2에 있습니다.

```bash
colcon build            # 먼저 빌드
bash tools/c_link_eval/run.sh <모드>
```

| 모드 | 내용 |
|---|---|
| `kill` | 이동 중 B 노드 종료 |
| `empty` | 사람 없는 장면에서 승인 |
| `cam` | 이동 중 영상만 끊기 (`relay.py` 종료) |
| `restart` | 이동 중 B 재시작, `session_id` 변경 확인 |
| `lat` | 촬영→B 출력 지연 60초 측정 |

- 필요: ROS 2 Jazzy, 인식 모델 가상환경 `~/venvs/ppe-train`, 가중치(`perception.yaml` 참고).
- 로그는 git 밖 `~/ppe_runs/c_link_eval/`(환경 변수 `OUT`으로 변경)에 남습니다. 12-18 원본 로그는 `~/ppe_runs/gazebo_c_1218/`.
- 시험 중 `pkill -f perception_node`·`relay.py`를 실행하므로, 같은 PC에서 따로 띄운 같은 이름의 프로세스도 종료됩니다.
- **12-18 시점 C 코드 기준입니다.** 저장소에 올리며 경로만 바꿨고, 이후 바뀐 C 임무 노드로는 다시 실행해 보지 않았습니다.

## Pi 실시간 입력 점검 (`pi_link_check.py`)

구독만 하는 읽기 전용 점검입니다(명령·서비스·액션·저장 없음, 영상은 JPEG 표식만 보고 버림). ROS 와 저장소 `install` 을 source 한 터미널에서 실행합니다.

```bash
python3 tools/c_link_eval/pi_link_check.py --seconds 8 --no-cctv                          # 통신만
python3 tools/c_link_eval/pi_link_check.py --seconds 8 --no-cctv --check-mission-inputs   # 통신 + 임무 입력
```

- 기본 실행은 토픽이 끊기지 않고 들어오는지만 봅니다. `pose_valid=false` 나 배터리 NaN 은 주의(`!`)로만 나오고 결과는 OK 입니다.
- `--check-mission-inputs` 는 로봇 한 대의 `/robot/status`·`/safety/stop_reason` 값이 C 가 출동 입력으로 받는 값인지도 대조합니다. 통신이 되어도 아래 중 하나라도 점검 시간 중 한 번 나오면 `FAIL`(종료 코드 1)이고, 첫 줄에 `통신 OK, 임무 입력 미충족` 으로 구분해 적습니다.

| 사유 | 뜻 |
|---|---|
| `robot_status_missing`, `robot_status_link` | RobotStatus 가 없거나 그 토픽의 통신 점검이 실패 |
| `session_invalid`, `session_changed` | session 이 비었거나, 점검 중 여럿(A 재시작 또는 로봇이 한 대가 아님) |
| `pose_invalid`, `robot_position` | `pose_valid=false`, 또는 x·y 가 유한하지 않음 |
| `battery_unknown` | `battery_percent` 가 NaN 이거나 0~100 밖 |
| `estop`, `stop_reason`, `direct_stop_reason` | 정지 사유가 0 이 아님 (2 는 비상정지) |

- `--json` 으로 실행하면 표준 출력에는 JSON 만 나옵니다. Fast DDS 같은 라이브러리가 표준 출력에 쓰는 로그는 표준 오류로 옮겨지므로, 파일로 받을 때 `2>&1` 로 합치지 않습니다.
- 요약(마지막 배터리와 점검 중 범위, 충전, pose x·y, 정지 사유, session 개수, `/odom` 속도와 정지 여부)을 텍스트와 `--json` 의 `mission_inputs` 로 냅니다. session 문자열·영상·메시지는 싣지도 저장하지도 않습니다.
- 기준은 `robot_mission/a_link.py` 의 해석을 옮긴 것으로 **C 임의, 다른 파트 미합의**입니다(C-A1 #4·#8, C-A4 #2·#3, C-A6, C-A9 #4).
- **통과해도 실물 구동 허가가 아니고, 값을 낸 쪽이 실물 로봇이라는 보증도 아닙니다**(모의 A·Gazebo 도 같은 토픽과 모의 배터리를 냅니다). 배터리 하한(팀 미정), `/nav/stalled`, 액션 서버 준비, B 관측·대상은 보지 않습니다.
- 시험: `python3 -m pytest tools/c_link_eval/test_pi_link_check.py` (ROS 시험은 이 PC 안 LOCALHOST 도메인에서만 돌고, source 하지 않았으면 건너뜁니다).

## Pi SD 카드·설치 상태 점검 (`pi_host_check.py`)

로봇 Pi 에서 일반 계정으로 도는 읽기 전용 점검입니다(sudo·설치·장치 열기·ROS 실행 없음, 표준 라이브러리만 씀). 새 이미지에는 저장소가 없으므로 이 파일 하나만 복사해 씁니다. 전체 순서와 기록할 값은 [실물_준비.md](../../docs/parts/C_임무_운영_통합/실물_준비.md)에 있습니다.

```bash
scp tools/c_link_eval/pi_host_check.py <계정>@<Pi 주소>:~/      # [PC] 파일 하나 복사
python3 ~/pi_host_check.py                                      # [Pi] 설치 전
python3 ~/pi_host_check.py --post-install                       # [Pi] 설치·재로그인 뒤 (--ws 저장소경로, --json 선택)
```

- 종료 코드: 0 모두 OK, 1 FAIL 있음, 2 FAIL 은 없지만 미확인 있음(인자 오류도 2).
- `--post-install` 의 `Raspbot_Lib` 항목은 **설치된 두 파일의 sha256 이 고정한 커밋과 같은지만** 봅니다. import 는 해 보지 않으므로, 실제로 import 되는지는 설치 스크립트(`tools/pi_setup.sh` 또는 `tools/pi_setup/pi_setup.sh`) 마지막 점검의 `Raspbot_Lib import` 결과를 따로 확인합니다.
- 모터 보드 `0x2b` 응답, 실제 영상, 모터·비상정지 동작도 보지 않습니다. **C 임의, 다른 파트 미합의이고 통과해도 실물 구동 허가가 아닙니다.**

## 선택 진단: 장치를 나눠 쓸 때

읽기 전용이며 **C 임의, 다른 파트 미합의**입니다. 역할 구분은 DEC-012(세부 논의 필요)를 점검용으로 옮긴 잠정 값이고, 실물에서 실행해 보지 않았습니다. 확인표는 [실물_준비.md 0.7](../../docs/parts/C_임무_운영_통합/실물_준비.md#07-분산-구성sub-pirobot-picctv-pipc-확인표)에 있습니다.

```bash
python3 ~/pi_host_check.py --role robot-pi                 # [각 Pi] robot-pi | sub-pi | cctv-pi, 설치 뒤에는 --post-install 추가
python3 tools/c_link_eval/pi_link_check.py --diagnose-distributed --no-cctv --check-mission-inputs   # [PC]
```

- `--role` 은 그 역할에 필요한 것만 요구하고 기종·저전압 기록·시계 동기 표시·네트워크 링크를 더 봅니다. 없으면 Pi 5 한 대 구성입니다.
- 한계: 저전압은 남아 있는 모든 부팅의 커널 로그를 보므로, 코드상 전원을 고친 뒤에도 이전 기록으로 `FAIL` 이 날 수 있습니다. 고친 뒤 상태는 재부팅하고 부하를 준 다음 `sudo journalctl -k -b 0` 과 `vcgencmd get_throttled` 로 따로 대조합니다(로그를 못 읽었으면 빈 결과여도 미확인)(확인 시점까지의 값일 뿐이고 도구 판정은 바뀌지 않습니다). cctv-pi 의 `--post-install` 카메라(CSI) 항목은 `/dev/video0` 유무와 관계없이 **항상 미확인**이라 다른 `FAIL` 이 없어도 종료 코드 2입니다. `rpicam-hello --list-cameras` 등으로 직접 확인합니다.
- `--diagnose-distributed` 는 발행 노드 중복, 끊긴 구간, 환경 변수, 메시지 시각 차이를 단서로 덧붙입니다. 판정과 종료 코드는 바꾸지 않습니다.
- 그 환경 줄의 `FASTDDS_BUILTIN_TRANSPORTS` 는 **이 도구를 실행한 프로세스의 값**입니다(표준 이름만 그대로, 없으면 `미설정`, 그 밖의 값은 숨김). 다른 노드의 값은 알 수 없습니다. A 의 두 로봇 Gazebo launch(`two_robots_gazebo.launch.py`, PR #136)는 `UDPv4` 를 **그 launch 가 띄운 프로세스에만** 설정합니다. 다른 터미널, `real.launch.py`, Pi 에는 적용되지 않으며, `UDPv4` 로 보여도 실제 PC↔Pi 통신이 된다는 보장이 아닙니다. 통신은 위 토픽 수신 결과로 확인합니다.

## P1 배터리 정책과 대기열

`battery_policy.py`와 `mission_queue.py`는 기존 오프라인 호출을 유지한다. 실제 정책은 ROS 의존성 없이 `robot_mission.p1_battery_policy`와 `robot_mission.p1_battery_queue`에 둔다. `P1_BATTERY=1`과 P0 Gazebo 구성을 함께 지정할 때만 임무 노드에 연결된다. 실물 기본 설정은 유지한다.

- 출동 요구량은 임무 25%, 복귀 12%, 대기 1%, 예비량 5%를 합한 43%다. 17% 이상 43% 미만이면 복귀만 허용한다. 계측 전의 시뮬레이션 가정이다.
- 대기 알림은 카메라·세션·트랙별로 최대 32건을 메모리에 보관한다. 3초 동안 갱신되지 않으면 만료된다. 대기열에서 취소한 대상이 계속 보이면 다시 넣지 않는다. 실행 중 임무는 DB의 열린 임무 1건을 기준으로 한다. 여러 후보가 동시에 보이면 기존 승인 제한을 유지한다.

## 온보드 판단 PC 데모 (가짜 모델)

**C 임의, 다른 파트 미합의.** 실제 `onboard_inference.py` 와 `decision_feed.py` 를 이 PC 안(127.0.0.1)에서 이어 돌립니다. ROS·API 키·인터넷이 필요 없고, 데모 프로세스는 외부 연결을 막습니다.

```bash
python3 tools/c_link_eval/onboard_demo.py                       # 약 1분. 통과 0 / 실패 1 / 화면 포트를 못 열면 2
python3 tools/c_link_eval/onboard_demo.py --loop --port 18770   # http://127.0.0.1:18770/ 을 보며 반복, Ctrl+C 로 끝냄
```

- 순서: 기지 대기 → 대상 후보 → 임무 이동 중 → CCTV 단절·복구 → 인터넷 단절·복구 → 로컬의 모순된 답 버리기 → API 만 오류. 단계마다 판단이 기록 화면 서버까지 도착했는지 봅니다.
- 모델과 인터넷 상태는 가짜입니다. **판단 품질·응답 시간·실제 통신·로봇 동작은 확인하지 못합니다.** `action` 은 항상 `record_only` 이고 복귀 정책은 부르지 않습니다.
- 이 데모는 두 모의 서버에 병렬로 요청합니다. 운영 모드에서는 [예외 발생 시에만 EXAONE을 실행](../../docs/parts/C_임무_운영_통합/p0_gazebo/local/demand/README.md)합니다. 기록 화면 설정은 [DECISION_FEED.md](../../src/robot_mission/DECISION_FEED.md)를 봅니다.

### 실물 노드(`env=real`)와 다른 점

이 데모는 `mission_node` 를 띄우지 않으므로 통과해도 `env=real` 이 준비됐다는 뜻이 아닙니다. `mission.real.yaml` 은 대기점·인계점, 지도 버전, 배터리 하한, 시간 한도 같은 실물 값이 비어 있어 노드가 시작을 거부합니다. 현장에서 확인한 값만 채우고(Gazebo 값을 확인 없이 옮기지 않음) `python3 tools/c_link_eval/real_preflight.py` 로 먼저 점검합니다. 값을 채운 `env=real` 노드는 **PC 에서도 실제 인터넷 점검(1.1.1.1·8.8.8.8 의 443 연결)을 하고, `ANTHROPIC_API_KEY` 가 있으면 실제 API 를 불러 요금이 나올 수 있습니다.** PC 모의 시험은 노드를 만들기 전에 `mission_node.onboard_parts` 를 가짜 판단기·기록기로 바꿉니다(예: `src/robot_mission/test/test_onboard_control.py` 의 `test_real_node_decides_onboard_and_runs_changes_only_locally`). 이때도 비어 있는 `ROS_DOMAIN_ID` 와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 를 씁니다. 실물 설정은 D 화면용 TCP(`d_tcp_enable`)가 기본으로 꺼져 있습니다. 여러 기기로 나눈 ROS 구성(탐색 범위가 `LOCALHOST` 가 아니거나 `ROS_STATIC_PEERS`·DDS 설정 환경 변수가 있음)에서는 승인·재개·자동 모드 켜기·수령·미수령 복귀·복구·현장 종료 확인 서비스가 `refused: remote_blocked` 로 거부되고 취소와 자동 모드 끄기만 됩니다. D TCP 를 `127.0.0.1` 같은 로컬 주소 밖으로 열어도 마찬가지입니다. **모두 C 임의, 다른 파트 미합의이고 실물에서는 확인하지 않았습니다.**

## VS Code에서 C파트 로그 확인하기

저장소 루트에서 P0 실행 환경을 준비한 뒤 출력 위치를 생략하면 `log/C/<종류>/YYYY-MM-DD/HHMMSS-실행ID/`가 생성된다. 콘솔의 `C logs`에서 절대 경로를 확인한다. `log/`는 Git에서 제외된다. VS Code 검색에서 결과가 안 보이면 탐색기에서 해당 파일을 직접 연다.

| 실행 | 기본 위치 및 동작 |
|---|---|
| `bash tools/c_link_eval/p0_repeat.sh normal-1 internet-moving` | gazebo 아래 live, ros, suite. 실제 Haiku 사용 |
| `bash tools/c_link_eval/p0_local.sh normal-1` | gazebo 아래 llama.log, ros 및 test/suite. 로컬 모델 비교 시험 |
| `bash tools/c_link_eval/p0_suite.sh normal-1` | 기존 격리 스택에서만 사용. gazebo 실행 폴더 바로 아래에 시나리오 생성 |
| `python3 tools/c_link_eval/p0_benchmark.py` | llm 아래 모델별 JSON과 서버 로그 |
| `PYTHONPATH=src/robot_mission python3 -m robot_mission.decision_feed` | real 아래 events.jsonl. 서버에 수신된 새 판단만 저장 |

P0는 기존처럼 첫 인자에 새 출력 폴더를 명시할 수도 있다. 시나리오와 같은 이름을 경로로 쓸 때는 `./normal-1`처럼 입력한다. 시나리오를 생략하면 스크립트별 기존 기본 묶음이 실행된다. 모델 비교 시험은 서버가 미리 실행되는 별도 구성이다.

### 시험 파일

- 시나리오마다 실행 중 `mission.log`, `events.jsonl`, `mission.db`, `performance.csv`와 주요 시점의 PNG가 생성된다. CSV는 시험 PC 전체의 CPU 사용률과 사용 RAM(MiB)을 1초마다 기록한다. 온도 센서가 없으면 빈칸이다. 과거 실행의 성능 수치는 복원하지 않는다.
- 종료 후 `llm.log`는 모델 의견 변화, `network.log`는 인터넷·카메라·차체 링크 변화, `errors.log`는 임무 로그의 경고와 오류를 담는다. 시험기와 성능 수집기의 별도 오류 출력은 `trial.stderr`, `metrics.stderr`에서 확인한다. `python3 tools/c_link_eval/p0_log_views.py <시나리오_폴더>`로 원본을 유지하며 다시 생성할 수 있다.
- 묶음 결과는 `report.json`에서 확인한다. 강제 종료 시 일부 결과가 없을 수 있다. 실물 판단 서버 로그는 수신한 사건만 담으며 기기에서 보내지 않은 기록은 포함하지 않는다.
- 원본 로그와 화면에는 위치, 임무 ID, 카메라 장면이 포함될 수 있다. 공유 전 내용을 확인한다. API 키나 토큰을 명령행과 로그에 넣지 않는다.

### 보존 및 정리

저장소 루트에서 `python3 src/robot_mission/robot_mission/project_logs.py expired`로 종료 표시 후 30일이 지난 폴더 목록을 확인한다. 같은 명령에 `--delete`를 붙인 경우에만 해당 실행 폴더 전체를 삭제한다. 수동 지정 경로, 진행 중이거나 종료 표시가 없는 실행, 다른 파트의 로그는 대상에서 제외한다. 보존해야 하는 기록은 관리 폴더 밖에 복사한다.

## P0 장애 시험 재현

Gazebo 교실 월드와 ROS 2 Jazzy, A·B·C 패키지, 인식 모델, Haiku 인증 및 [EXAONE 파일](../../docs/parts/C_임무_운영_통합/p0_gazebo/local/demand/README.md)을 먼저 준비한다. 아래 명령은 외부 Haiku 호출을 포함한다. 저장소 루트에서 실행한다. 제어 토픽은 실제 장비가 없는 전용 ROS 도메인과 Gazebo 파티션에서만 사용한다. 다른 데모 또는 임무 노드와 같은 그래프에 연결하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/c-p0/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=193
export GZ_IP=127.0.0.1 GZ_PARTITION=c_p0_single_exercise
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI P0_LOCAL_LLM
export PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval:$PYTHONPATH"
export ONBOARD_MODEL_FILE="$PWD/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf"
export LLAMA_SERVER="$PWD/build/onboard-llm/llama-b13800/llama-server"

P0_ROUNDS=5 bash tools/c_link_eval/p0_repeat.sh internet-moving camera_up-moving internet-receipt camera_up-receipt
python3 tools/c_link_eval/p0_resilience.py clock-pause clock-speed both-moving both-receipt audit-moving demand-receipt
bash tools/c_link_eval/p0_fault_suite.sh
```

- 위 설치 위치는 시험 PC 기준이다. 시험 묶음은 한 번에 하나씩 실행해 렌더링 경합을 줄인다. `P0_ROUNDS`는 스택을 유지하고 회차별로 임무 노드와 DB를 새로 시작한다. 기본값 1은 기존 suite 경로를 유지한다.
- `python3 tools/c_link_eval/p0_matrix.py <5회_실행폴더>`로 매 회차의 DB와 이벤트를 다시 대조한다. 별도로 재시험했으면 `--retry <재시험_실행폴더>/round-1`처럼 회차 폴더별로 추가한다. 과거 실패가 하나라도 있으면 명령은 1을 반환한다. 집계의 successes는 조합별 성공 수다.
- `p0_resilience.py` 안의 각 사례는 독립된 임무 노드와 DB를 사용한다. 첫 실패에서 해당 월드를 정리한다. `p0_fault_suite.sh`는 새 월드에서 다음 묶음을 시작한다. 특정 사례만 실행하려면 예를 들어 `python3 tools/c_link_eval/p0_resilience.py estop-return`을 사용한다. `idle-away`는 대기점 밖에서 멈춘 직전 사례가 필요하다. `rearm-only`는 시험자가 명시적으로 재무장하는 별도 사례다.
- `audit-moving`은 같은 PC의 별도 판단 기록 서버만 내린다. `demand-receipt`는 수령 지점에서 새 목표 준비 신호를 막아 실제 EXAONE 응답을 확인한다. `nav-moving`은 시험기가 시작한 Nav2 실행 그룹을 종료한다. `restart-moving`은 같은 임무 DB로 임무 노드를 재시작한다. `clock-reset`은 월드 초기화로 시작 위치가 달라지므로 해당 월드에서 마지막으로 실행한다.
- 실제 비상정지 회로나 물리 케이블, 전원 장애를 검증하지 않는다. `p0_estop_checks.py`와 `p0_recovery_checks.py`는 ROS와 별개로 C 제어 로직을 검증한다.

## P1 격리 Gazebo 시험

[시험 결과와 한계](../../docs/parts/C_임무_운영_통합/p1_gazebo/README.md)를 함께 확인한다. 기존 P0의 Jazzy 패키지, 교실 월드, 인식 모델, PyQt5, 인증된 ant CLI와 현재 C 설치본이 필요하다. 배송 시험은 실제 Haiku API를 호출한다. 빈 ROS 도메인을 선택하고 한 월드에 한 임무 노드만 실행한다. 아래는 저장소 루트에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=198
export GZ_IP=127.0.0.1 GZ_PARTITION="c_p1_$$"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI P0_LOCAL_LLM
export PYTHONPATH="$PWD/tools/c_link_eval:$PYTHONPATH"
root="$PWD/log/C/p1/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$root/ros"
export ROS_LOG_DIR="$root/ros"
python3 tools/c_link_eval/p0_stack.py "$root/stack" >"$root/stack.log" 2>&1 &
stack=$!
trap 'touch "$root/stack/stop"; wait "$stack"' EXIT
# stack/nav.log의 Managed nodes are active와 두 인식 노드의 정상 입력을 확인한 뒤 진행
python3 tools/c_link_eval/p1_decision.py >"$root/decision.json"
python3 tools/c_link_eval/p1_telemetry.py --gazebo >"$root/ctm.json"
python3 tools/c_link_eval/p1_estop.py --gazebo >"$root/estop.json"
python3 tools/c_link_eval/p1_audit.py "$root/audit" >"$root/audit.json"
python3 tools/c_link_eval/p1_report.py "$root/audit/delivery" >"$root/delivery.json"
bash tools/c_link_eval/p1_trial.sh "$root/low" p1_low &
pid=$!
python3 tools/c_link_eval/p1_device_live.py --gazebo --seconds 45 >"$root/live.json"
wait "$pid"
python3 tools/c_link_eval/p1_report.py "$root/low" >"$root/low.json"
# 마지막 시험은 대기점 밖에서 멈추므로 다음 주행은 새 월드에서 한다.
bash tools/c_link_eval/p1_trial.sh "$root/critical" p1_critical
touch "$root/stack/stop"
wait "$stack"
trap - EXIT
```

- 각 실행의 종료 코드와 `trial.stderr`, `events.jsonl`, `mission.db`, 카메라 화면을 함께 본다. 배송이 중단되면 사유를 확인하고 다음 시험은 대기점 정지 확인 후에만 진행한다. 전체 대화형 셸을 닫기 전에도 종료 명령을 실행한다.
- `p1_trial.sh`는 P0 Gazebo 전용 노드에서만 `sim_receipt_stale_grace_ns=1000000000`과 `P1_BATTERY=1`을 켠다. 시험기의 `/p1/fixed`만 임무 노드로 연결해 모의 지연을 주입한다. B의 원본 토픽은 변경하지 않는다.
- `/p1/battery_inject`는 JSON 문자열로 잔량과 충전 여부를 받는다. 빈 객체로 원상 복구한다. `/p1/alert_cancel`은 카메라 ID, 세션 ID, 트랙 번호의 JSON 배열을 받아 대기 알림만 취소한다. `/p1/battery_state`에서 적용값·대기열·도크 판단을 확인한다.
- `p1_devices.py`는 오프라인 재생 전용이다. 실제 ROS 응답과 처리 증거를 확인하려면 `p1_device_live.py`를 쓴다. `p1_estop.py`는 전용 토픽에 재매핑한 뒤 경로만 검사한다.

## C 개발자용 통신·임무 진단

운영자 화면은 D 대시보드로 유지한다. C의 `p1_diagnostic.py`는 이미 종료한 단일 AMR 시험을 파일로 분석한다. ROS 노드, 웹 서버, 모델을 실행하지 않는다. 프로그램의 판단 의견과 실제 정책·목표·정지 증거를 구분한다. 원본 카메라 캡처는 시험 폴더에서 별도로 확인한다.

```bash
run=log/C/p1/20261229-233600/repeat/delivery
python3 tools/c_link_eval/p1_diagnostic.py "$run" --event stale_blocked --png "$run/receipt_review.png"
```

- JSON은 표준 출력에 기록한다. `--png`에는 새 파일 경로를 지정한다. `--event`는 해당 실행에 한 번만 있는 이벤트를 고른다. 생략하면 마지막 시점을 사용한다. PyQt5와 한글 글꼴은 PNG를 만들 때 필요하다.
- `events.jsonl`에서 인터넷·Pi 간 링크·CCTV·배터리·판단·속도 명령과 오도메트리를 읽는다. 같은 실행의 `mission.db`, `mission.log`에 있는 임무·세션·목표·Nav2 UUID와 대조한다. 관측 수 미수신은 0건으로 처리하지 않는다. 근거가 부족한 실행은 미확인으로 남긴다.
- `p1_trial.sh`는 임무 노드 종료 뒤 `result`에 시험기 종료 코드를 보존하고 `diagnostic.json`, `diagnostic.png`를 생성한다. 생성 오류는 `diagnostic.stderr`에 남기며 주행 결과를 덮어쓰지 않는다. 이전 기록에서 누락된 종료 코드는 추정하지 않는다.
- 읽기 전용 웹 화면과 저장 장애 처리 방법은 [판단 기록 전송 문서](../../src/robot_mission/DECISION_FEED.md)를 따른다. 개발자용 JSON은 필드 선택과 마스킹을 거쳐도 임무 ID와 위치가 들어 있으므로 외부 공유 전 확인한다.

### D 대시보드 수신 검사

위 격리 환경에서 `robot_console` 설치본과 사용하지 않는 로컬 포트 3개를 준비한다. 일반 시험은 D TCP를 열지 않는다. D 연동 시 위의 배송 시험 한 줄을 아래 Bash 서브셸로 대체한다. D의 조회 API만 읽고 출동 승인은 기존 Gazebo 시험기가 수행한다.

```bash
(
set -eu
export P1_MISSION_PORT=19465 C_TELEMETRY_PORT=19466 C_TELEMETRY_VERSION=1 C_TELEMETRY_ROBOTS=r1
out="$root/console"
mkdir "$out"
python3 -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true >"$out/relay.log" 2>&1 &
relay=$!
python3 -c 'from robot_console.console_node import main; main()' --ros-args \
  --params-file src/robot_console/config/console.yaml -p use_sim_time:=true \
  -p http_host:=127.0.0.1 -p http_port:=19467 -p input_link:=telemetry \
  -p telemetry_host:=127.0.0.1 -p telemetry_port:="$C_TELEMETRY_PORT" -p telemetry_version:=1 \
  -p mission_link:=tcp -p mission_tcp_host:=127.0.0.1 -p mission_tcp_port:="$P1_MISSION_PORT" \
  -p cctv_topic:=/cctv/image_raw -p cctv_transport:=raw \
  -p cctv_observations_topic:=/perception/cctv/observations -p camera_transport:=compressed \
  >"$out/d.log" 2>&1 &
console=$!
trap 'touch "$out/done"; kill -INT "$relay" "$console" || true; wait "$relay" "$console" || true' EXIT
python3 tools/c_link_eval/p1_console_check.py "$out" 19467 >"$out/check.log" &
monitor=$!
python3 tools/c_link_eval/p1_audit.py "$root/audit" >"$root/audit.json"
touch "$out/done"
wait "$monitor"
)
```

`console.json`에 실제 TCP 연결에서 받은 차단 사유, 주행 임무 ID와 판단, 지도와 영상 크기를 기록한다. `verified_result`는 원래 주행 오류를 유지하며 주행 성공 뒤 진단 불일치나 생성 실패는 3, 임무 노드 종료 시간 초과는 4로 남긴다. PNG 생성 오류가 나도 먼저 출력한 진단 JSON을 확인할 수 있다.

## P2 단일 AMR 재현

[실행 결과 및 한계](../../docs/parts/C_임무_운영_통합/p2_gazebo/README.md)와 P1의 Gazebo 요구사항을 먼저 확인한다. 임무 노드 변경 후에는 ROS 설치본도 다시 빌드한다. P2는 ROS 2 Jazzy와 Gazebo 전용이며 실제 Haiku 호출과 로컬 CPU 부하 시험을 포함한다. 외부 장비 탐색과 실물 제어는 사용하지 않는다. 현재 스크립트는 교실 월드를 찾기 위해 저장소 바로 아래의 install 경로를 가정한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_mission robot_console robot_perception raspbot_bringup
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=206
export GZ_IP=127.0.0.1 GZ_PARTITION="p2_single_$$"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI ROS_DISCOVERY_SERVER
export PYTHONPATH="$PWD/tools/c_link_eval:$PYTHONPATH"
export ONBOARD_MODEL_FILE="$PWD/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf"
export LLAMA_SERVER="$PWD/build/onboard-llm/llama-b13800/llama-server"
python3 tools/c_link_eval/p2_suite.py baseline obstacle soak recovery
```

- 실행 중이지 않은 로컬 ROS 도메인을 사용한다. `baseline`은 정상·저속 배송과 복합 장애, `obstacle`은 차단 벽 복귀, `soak`은 380초 시점 이상까지 최대 8회 배송 후 배터리 급락을 시험한다. `stress`로 복합 장애만 재실행할 수 있다. 시나리오 묶음별로 이전 월드를 종료한 뒤 새 월드를 실행한다.
- `P2_GAZEBO=1`은 위 실행기가 자식에게만 준다. P0 로컬 Gazebo 조건을 통과한 경우에만 C의 임시 45초 복귀 제한이 작동한다. 실물 배포 기준은 아직 미정이다.
- 시험용 벽은 인계 지점에 도착한 후 월드에 생성하며 원본 SDF 파일은 바꾸지 않는다. 영상 지연은 시험기가 띄운 고정 카메라 인식 프로세스 그룹을 1.3초 일시 정지한 뒤 재개해 주입한다. EXAONE 부하는 별도 llama-bench가 생성하며 로봇 제어에 참여하지 않는다.
- `log/C/p2/날짜/실행ID`의 `plan.json`, `before.json`, `manifest.json`, `report.json`에서 시작과 종료 시점의 입력 파일, 설치본, 역할별 로그, 실패, DB 이력을 대조한다. `python3 tools/c_link_eval/p2_report.py <실행폴더>`로 원본을 다시 집계한다. 무효·실패 증거를 삭제하지 않는다. P3 전환은 별도 검토다.
- `python3 tools/c_link_eval/p2_suite.py recovery`는 복귀 중 `/p0/internet`을 거짓으로 바꾼 뒤 약 0.8초 후 복원한다. 실제 인터넷 인터페이스는 유지한다. 동일한 임무·세션·Nav2 목표를 유지하고 도착 후 7초간 정지하는지 검사한다.
- 실행 계획, 시작 기록, 종료 시 입력 일치 근거 또는 계획한 시험이 빠지면 전체 성공으로 집계하지 않는다. 프로세스 이름별 RSS 합계는 각 시험의 `metrics.jsonl`에 기록한다. 공유 메모리는 중복될 수 있다.

### P2 로컬 모의 판단 재시험

P0과 같은 격리 환경에서 최신 A·B·C 설치본을 source한다. 저장소 루트에서 실행한다. 각 묶음은 빈 ROS 도메인과 별도 Gazebo 파티션을 사용한다. 두 묶음 모두 외부 판단 API를 끄고 C의 모의 규칙을 사용한다.

```bash
export PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval:$PYTHONPATH"
unset P0_LOCAL_LLM P2_FIXED_ODOM P2_GAZEBO
P2_SIM_DECISION=1 P0_ROUNDS=2 bash tools/c_link_eval/p0_repeat.sh camera_up-moving internet-receipt camera_up-receipt
# 첫 줄 C logs 경로를 root에 지정해 다시 판독
python3 tools/c_link_eval/p0_matrix.py "$root" --rounds 2 --simulated-retest

# 새 월드, 고정 map→odom
bash tools/c_link_eval/p2_fixed.sh
# 이번 실행의 C logs 경로를 fixed에 지정
python3 tools/c_link_eval/p2_fixed_report.py "$fixed"
```

`--simulated-retest`는 세 조합만 판정하고 실제 Haiku 기록은 받지 않는다. 기본 P0 판정기는 모의 기록을 받지 않는다. 고정 위치 시험은 정상 두 번, 복귀 후 정지 이벤트 차단, 복귀 요청 거절 순이다. 각 회차에 별도 임무 DB를 쓰며 거절 후에는 인계점에 남으므로 마지막에 실행한다. Gazebo 위치는 계측기만 읽는다. 원본 로그의 과거 주행 재구성은 `python3 tools/c_link_eval/p2_drift.py --help`를 참고한다.

## 교실 SLAM과 Pi 바퀴 연동 시험

[HIL 시험 절차와 시나리오](../../docs/parts/C_임무_운영_통합/HIL_시나리오.md)를 참고한다.
저장소 루트에서 `bash tools/c_link_eval/hil_stack.sh`를 실행하면 PC의 격리된 Gazebo만 움직인다.
실행마다 새로 만든 `build/hil-*` 경로를 첫 줄에 출력한다. 결과 판정은 종료 코드와
`summary.json`을 함께 본다. 도중에 실패해도 남은 `trace.jsonl`로 구간을 분석할 수 있다.
