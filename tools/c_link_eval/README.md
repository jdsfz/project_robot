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

## 오프라인 설계안: 배터리 정책·대기열 (5단계)

**C 임의, 다른 파트 미합의.** 임무 노드·ROS·DB·실물에 연결돼 있지 않고 저장(영속)도 없습니다. 팀 결정 전이라 C 임무의 동작은 그대로입니다.

- `battery_policy.py`: 잔량 0~1 비율에서 요구량 `job + reserve + idle_per_sec * wait_sec` 를 비교합니다. 정책 기본값은 없고 25 %·12 % 는 **시험에만 있는 값**입니다. `job`은 복귀를 뺀 이번 일 소모량, `reserve`는 복귀 소모량(12%는 시험값). 도착 뒤 남길 양은 미정이며 식에 넣지 않음. `ready` 는 배터리 조건만 뜻하며 출동 허가가 아닙니다.
- `mission_queue.py`: AMR 한 대용 FIFO. 중복, 만료, 세션 교체, 취소를 다루고 승인 직전에 다시 검증합니다. 취소는 대기 중인 대상만이고, 진행 중 취소와 실제 승인은 호출하는 쪽 일입니다. 다시 시작하면 빈 대기열입니다.
- 시험: `python3 -m pytest tools/c_link_eval/test_battery_policy.py tools/c_link_eval/test_mission_queue.py`

## 온보드 판단 PC 데모 (가짜 모델)

**C 임의, 다른 파트 미합의.** 실제 `onboard_inference.py` 와 `decision_feed.py` 를 이 PC 안(127.0.0.1)에서 이어 돌립니다. ROS·API 키·인터넷이 필요 없고, 데모 프로세스는 외부 연결을 막습니다.

```bash
python3 tools/c_link_eval/onboard_demo.py                       # 약 1분. 통과 0 / 실패 1 / 화면 포트를 못 열면 2
python3 tools/c_link_eval/onboard_demo.py --loop --port 18770   # http://127.0.0.1:18770/ 을 보며 반복, Ctrl+C 로 끝냄
```

- 순서: 기지 대기 → 대상 후보 → 임무 이동 중 → CCTV 단절·복구 → 인터넷 단절·복구 → 로컬의 모순된 답 버리기 → API 만 오류. 단계마다 판단이 기록 화면 서버까지 도착했는지 봅니다.
- 모델과 인터넷 상태는 가짜입니다. **판단 품질·응답 시간·실제 통신·로봇 동작은 확인하지 못합니다.** `action` 은 항상 `record_only` 이고 복귀 정책은 부르지 않습니다.
- 실제 로컬 모델 시작은 `start_local_model.sh`, 기록 화면 설정은 [DECISION_FEED.md](../../src/robot_mission/DECISION_FEED.md) 를 봅니다.

### 실물 노드(`env=real`)와 다른 점

이 데모는 `mission_node` 를 띄우지 않으므로 통과해도 `env=real` 이 준비됐다는 뜻이 아닙니다. `mission.real.yaml` 은 대기점·인계점, 지도 버전, 배터리 하한, 시간 한도 같은 실물 값이 비어 있어 노드가 시작을 거부합니다. 현장에서 확인한 값만 채우고(Gazebo 값을 확인 없이 옮기지 않음) `python3 tools/c_link_eval/real_preflight.py` 로 먼저 점검합니다. 값을 채운 `env=real` 노드는 **PC 에서도 실제 인터넷 점검(1.1.1.1·8.8.8.8 의 443 연결)을 하고, `ANTHROPIC_API_KEY` 가 있으면 실제 API 를 불러 요금이 나올 수 있습니다.** PC 모의 시험은 노드를 만들기 전에 `mission_node.onboard_parts` 를 가짜 판단기·기록기로 바꿉니다(예: `src/robot_mission/test/test_onboard_control.py` 의 `test_real_node_decides_onboard_and_runs_changes_only_locally`). 이때도 비어 있는 `ROS_DOMAIN_ID` 와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 를 씁니다. 실물 설정은 D 화면용 TCP(`d_tcp_enable`)가 기본으로 꺼져 있습니다. 여러 기기로 나눈 ROS 구성(탐색 범위가 `LOCALHOST` 가 아니거나 `ROS_STATIC_PEERS`·DDS 설정 환경 변수가 있음)에서는 승인·재개·자동 모드 켜기·수령·미수령 복귀·복구·현장 종료 확인 서비스가 `refused: remote_blocked` 로 거부되고 취소와 자동 모드 끄기만 됩니다. D TCP 를 `127.0.0.1` 같은 로컬 주소 밖으로 열어도 마찬가지입니다. **모두 C 임의, 다른 파트 미합의이고 실물에서는 확인하지 않았습니다.**
