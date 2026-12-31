# 교실 Gazebo와 탑재 임무의 왕복 연결

PC의 Gazebo 한 대와 Pi의 시뮬레이션용 ROS 그래프 한 개를 연결한다. 기존 서비스를 교체하거나 실물 모터를 구동하는 도구가 아니다. 실물 AMR 안에서 Pi 4와 Pi 5로 주행을 나누는 구성은 별도 A 협의가 필요하다.

| 구간 | 실제 처리 |
|---|---|
| PC → Pi | A의 `bridge.yaml` 중 시계, odom, 동적 TF, scan, 초음파, 두 영상과 두 보정 정보를 받아 SSH 표준 입출력으로 전송한다. 시각과 프레임 ID를 유지하고 영상은 JPEG로 압축한다. |
| Pi → B와 CTM2 | B는 복원한 일반 영상과 보정 정보를 받는다. CTM2는 두 압축 토픽을 받는다. CCTV VLM은 포함하지 않는다. |
| Pi 내부 | B가 카메라별 관측을 발행하고 C의 `gazebo_pi` 모드가 출동·보류·복귀를 판단한다. 승인과 임무 요청은 기존 C 절차를 따른다. Nav2와 A 안전 노드가 주행 출력을 만든다. |
| Pi → Gazebo | A의 `/cmd_vel_safe`와 `/safety/stop_reason`을 같은 순번으로 반환한다. PC는 Gazebo Transport의 `/cmd_vel`에만 전달한다. 정지 사유가 있으면 가상 차체에 0을 보낸다. |
| 화면 | C 판단 기록은 기존 Pi 로컬 18770 전달 경로, API 중계는 18771을 사용한다. D 임무 TCP는 선택한 C YAML 설정을 따른다. CTM2는 명시한 경우에만 같은 시험 그래프에서 연다. 기존 D 원본의 연결 대상과 데이터 출처를 별도로 대조한다. |

## 실행 전 확인

- 양쪽에서 같은 소스와 ROS 2 Jazzy 설치 환경을 준비한다. PC에는 Gazebo Harmonic의 Python 바인딩과 ros_gz_bridge, 양쪽에 cv_bridge와 ROS 메시지 패키지가 필요하다. Pi에는 A·B·C와 Nav2, 모델 파일 및 승인된 API·판단 기록 경로가 필요하다. PC에서 C 임무 노드를 실행하지 않는다.
- PC와 Pi 각 셸의 `ROS_DOMAIN_ID`는 사용자가 고른 시험 전용 값으로 확인한다. 서로 같을 필요는 없다. 기존 실물 40과 기본 0에서는 실행을 거부한다. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`와 DDS 외부 피어 설정이 없는 환경이 필요하다. 도구가 운영 환경을 수정하지 않는다.
- PC에는 `GZ_IP=127.0.0.1`과 시험용 `GZ_PARTITION`이 설정되어 있어야 한다. Gazebo 원본 월드만 연다. 별도 PC Nav2, `sim.launch.py`, 기존 HIL 송신기는 동시에 띄우지 않는다.
- Pi의 시험 그래프는 비어 있어야 한다. 실물 드라이버, 다른 명령 소비자, 기존 관제 서버의 포트, 다른 시험의 판단 기록 송신자와 충돌하면 진행을 보류한다. 기존 SSH·관제 연결을 끊지 않는다. 이 도구는 IP 허용 목록·온도 보호·포트 포워딩을 변경하지 않는다.
- 지도는 Pi Nav2가 A의 기존 교실 지도를 읽는다. Gazebo 정답 위치 보정 대신 선택한 임무 파일의 `point_base`를 map → odom의 시작 변환으로 쓴다. 시작 위치가 다르면 진행하지 않는다. 기본 교실은 `mission.gazebo.yaml`, 전면 배치를 실제로 적용한 회차만 `mission.gazebo_demo.yaml`을 사용한다.
- Pi 탑재 검증은 승인된 시간에 온도와 전원 상태를 별도 감시하며 진행한다. 이 도구는 기존 운영 게이트를 통해 열려 있는 다른 서비스의 보호 기능을 상속하지 않는다.

## 출동 전 진단

350ms 응답 기한과 두 모델 합의 정책은 Gazebo–Pi 시험에 적용하는 잠정 기준이다(C 임의, 다른 파트 미합의).

- 시험 폴더에 `gazebo_launch.py`, 저장소의 `src/raspbot_bringup/raspbot_bringup/battery_sim.py`와 `src/raspbot_bringup/config/battery.yaml`을 함께 준비한다. 설치된 A의 다른 노드는 그대로 사용한다. B 실행 환경에서 기존 YOLO 패키지와 NCNN 모델을 찾을 수 있어야 한다.
- C의 시험 실행기는 두 B 노드의 영상 구독과 A 안전 출력을 확인한 후에만 PC에 준비를 알린다. 시작 기한은 20초다. CCTV 포함 시험의 PC 응답 기한은 350ms이며 직전 유효 출력 검사 이후 센서 대기와 응답 검증까지 포함한다. 영상 구독은 추론 성공이나 출동 허가를 보증하지 않는다.
- 시험 전용 Python 프로세스의 Jazzy 실행기에서만 종료 신호를 SIGINT로 한정한다. Jazzy의 내부 종료 타이머 구현이 호환되지 않으면 시작하지 않는다. 종료가 지연되면 남은 PID를 확인하고 같은 도메인에 중복 실행하지 않는다. 기존 운영 노드의 종료 정책은 변경하지 않는다.
- B의 `frame_timing`과 C의 `gazebo_cctv_health`는 세션과 촬영 시각으로 대응시킨다. `python3 tools/c_link_eval/gazebo_timing.py 시험로그`로 분석한다. `gazebo_dispatch_diag`에는 시뮬레이션 1초 간격으로 배터리·위치·적재·후보·판단을 기록한다. `manual_checks`는 대상 선택과 출동 전제 조건 일부만 표시한다. 승인 요청이나 수락 결과와 구별한다.
- 자동 출동을 시도할 때도 `gazebo_dispatch_diag`를 남긴다. `sample=before_auto_dispatch`는 해당 프레임에서 제어기에 전달할 입력을 사용한다. CCTV 복구 후 10초 대기가 정기 표본 사이에 끝날 수 있다. 이때 직전 정기 표본에는 `cctv_lost`가 남아 있을 수 있다. `auto_checks`는 자동 모드 전제 조건 검사 결과이며 재출동 제한 등 제어기의 최종 판정은 별도다. 실제 출동 여부는 `attempt_id`와 이후 `auto dispatch mission_id`를 대조하고, 여러 시도에서 같은 ID를 쓰므로 `command kind=move`의 `observation_id`도 함께 확인한다.

## CCTV 기반 자동 출동

- Gazebo–Pi 시험에서 운영자가 자동 모드를 켜고 유효한 미착용 대상 한 명이 확인되면 같은 카메라·세션·트랙에 대한 두 모델의 의견을 검사한다. 정지와 위치, CCTV 및 인터넷 상태가 확인돼야 새 출동 의견을 받을 수 있다. 대상이 바뀌면 이전 응답을 폐기한다.
- Haiku API와 로컬 모델이 모두 `proceed`를 내야 자동 출동 후보가 된다. 한쪽의 보류·오류·미응답은 다른 쪽으로 대체하지 않는다. 배터리·적재·위치·안전 정지 등 기존 조건을 통과해야 임무가 열린다. 수동 승인, 진행 중인 임무와 실물 운영 정책은 그대로다.
- Pi의 API 중계와 별도로 `ONBOARD_MODEL_FILE`에 GGUF 경로, `LLAMA_SERVER`에 llama-server 실행 파일 경로를 지정한다. 로컬 추론은 필요할 때 별도 스레드에서 서버를 시작하며 기본 포트는 18081이다. 350ms는 제어 응답 기한이며 모델 추론은 새 관측이 들어오는 여러 주기에 걸쳐 진행된다.
- PC에서 `TEST_DISPATCH_MODELS=1 python3 -m pytest -s tools/c_link_eval/test_gazebo_dispatch.py -k live_consensus`로 합성 관측과 실제 모델을 조합해 확인한다. 위 두 환경 변수, ROS 환경, 설치된 C 패키지와 로그인된 ant CLI가 필요하다. 외부 API 비용이 발생할 수 있다. PC에서 인터넷 상태와 정지 상태를 모의하고 API를 직접 호출한다. 검증 범위는 A 인계점 요청 생성까지이며 Pi 중계, Nav2 수락과 이동은 별도 시험이다.

## 실행 형태

아래는 배포·시험 승인을 받은 뒤 사용할 형식이다. `PI_HOST`는 기존 SSH 대상, `SECONDS_TO_RUN`은 승인한 시험 시간이다. `PI_COMMAND`에는 Pi 측 작업 디렉터리 이동과 기존 셸 환경 로드 후 다음 명령을 실행하는 문자열을 지정한다. SSH가 연 원격 셸에서 변수가 해석되도록 한다. 표준 출력에 다른 문자열을 넣지 않는다.

```bash
# Pi 측 명령 형태. PC가 아래 SSH로 한 번 실행한다.
exec python3 tools/c_link_eval/gazebo_loop.py peer --sim-domain "$ROS_DOMAIN_ID" --sim-battery \
  --stack src/robot_mission/config/mission.gazebo.yaml src/robot_perception/config/perception_pi.yaml
```

- 이번 Gazebo 회차의 `--sim-battery`는 A의 battery_sim에 [MiR250 기반 가상 소모율](../../docs/parts/C_임무_운영_통합/field_1230/gazebo_pi_01/배터리_보완_및_출동분석.md)을 전달한다. 실행 로그의 `[simulated battery]`와 상태 수신을 함께 확인한다. 실물 배터리 검증에는 이 옵션을 빼고 별도로 확인한다. 배터리 입력이 없으면 출동을 통과 처리하지 않는다.
- 운영 관제와 판단 기록을 유지해야 할 때는 Pi 시험 명령에 `--no-d`를 지정하고 시험 프로세스 환경에 `C_DECISION_URL=off`를 준다. 이 조합은 시험용 임무 TCP와 CTM2, 연구자 판단 송신을 모두 끈다. 해당 옵션을 지원하는 C 버전인지 먼저 확인한다.
- D와 합의한 CTM2 시험 포트가 있으면 Pi 측에 `--ctm2-port "$CTM2_PORT"`를 추가한다. 이 옵션은 로컬 중계를 실행한다. 외부 개방이나 운영 IP 변경은 수행하지 않는다.
- `--stack`을 생략하면 이미 시험 그래프에 있는 A 안전 노드로 전송 계층만 확인한다. 이때 B·C·Nav2 시작과 종료를 관리하지 않으므로 실제 임무 시험으로 집계하지 않는다.

```bash
# PC 첫 번째 터미널
gz sim -r "$PWD/simulation/examples/classroom/classroom.sdf"

# PC 두 번째 터미널. 같은 Gazebo 파티션에서 실행한다.
python3 tools/c_link_eval/gazebo_loop.py pc --sim-domain "$ROS_DOMAIN_ID" \
  --seconds "$SECONDS_TO_RUN" --peer ssh -T -oBatchMode=yes -oStrictHostKeyChecking=yes \
  "$PI_HOST" "$PI_COMMAND"
```

## 판정

1. 시작 시 정지 확인 후 `/clock`, 두 영상·보정 정보, `/odom`, `/tf`, `/scan`, `/ultrasonic`이 전진하는지 확인한다. 모델 출력은 B 두 관측 토픽에서 확인한다.
2. 연구자 화면과 원본 D 화면에서 같은 회차의 임무 ID·단계·판단·정지 사유를 대조한다. API 중계 연결만으로 모델 응답을 인정하지 않는다. 기존 관찰 도구의 참고 의견과 구분한다.
3. 승인 후 목표 수락, A 안전 출력, PC 로그의 순번·속도·정지 사유, 실제 Gazebo odom 이동과 정지를 함께 확인한다. PC의 속도 송신 기록만으로 이동을 판정하지 않는다.
4. 시계·odom 갱신과 Pi 안전 출력 대기는 250ms, 영상 등은 800ms다. Gazebo 출력 감시기는 250ms 동안 새 명령이 없으면 속도 0을 발행한다. 350ms 기한 전에 검증을 마친 새 응답만 다시 적용할 수 있다. 시간 역행, 기한 초과, 연결 종료 시 가상 출력 0을 보내고 회차를 끝낸다. 자동 재접속은 없다. PC 프로세스 강제 종료나 Gazebo 자체 장애에서는 마지막 0의 전달을 보장할 수 없다.
5. 새 회차는 이전 목표가 없고 가상 차체가 멈춘 상태에서 시작한다. 실물 바퀴 시험과 복합 부하 시험은 포함하지 않는다.

## 2026-12-30 PC 모의 시험 기록

실제 Pi 통합 시험의 차수에는 포함하지 않는다. PC의 전용 가상 월드에서 전송 양쪽과 A 안전 노드를 실행했다. B 모델과 C 임무 판단, 실물 모터, 원본 D 화면은 이 회차에 참여하지 않았다.

| 확인 항목 | 측정 결과 |
|---|---|
| 마지막 이동 회차 | 응답 101건, 전진 0.06 m/s, 이동 0.06888 m, 비상정지 후 0 m/s, 정지 사유 2 |
| 수신 표본 | 차체·CCTV 일반 영상 각 52장, 압축 영상 각각 52장·49장 |
| 별도 종료·만료 시험 | 두 경우 모두 0.06 m/s에서 0 m/s로 정지. 새 odom 각각 21건·28건 확인 |
| 확인 범위 | 관련 시험 282건 통과(신규 38건 포함). Nav2 목표 취소 서비스 미실행으로 취소 미검증 |

로컬 근거는 `build/scene30-DWxPQJ/` 아래의 `move.log`, `drive.log`, `safe_move.log`, `sinktest.log`에 있다. 최초 CCTV 갱신 지연과 출력 프로세스의 최초 Gazebo 탐색 지연으로 중단된 뒤 영상 수신 신뢰성과 초기화 순서를 수정하고 재시험했다.

## GUI 없는 단계별 시험과 오도메트리

C가 정한 잠정 시험 조건이다. 원본 월드와 인식 설정은 그대로 두고 각 단계마다 새 폴더에 사본을 만든다.

```bash
python3 tools/c_link_eval/headless_profile.py --stage 1 --out build/trial1
```

격리한 Gazebo 파티션에서 다음 명령으로 실행한다. 먼저 위의 실행 전 확인 절에 따라 `GZ_IP=127.0.0.1`과 시험 전용 `GZ_PARTITION`을 설정한다. 같은 시험의 센서 수신 측도 이 파티션을 사용한다.

```bash
bash tools/c_link_eval/headless_server.sh build/trial1/classroom.sdf
```

종료 시 제어 루프의 마지막 정지와 센서 전달 종료를 확인한 뒤, 이 시험이 실행한 Gazebo 서버에만 SIGINT를 한 번 보낸다. 위 스크립트는 `exec`로 서버를 실행하므로 직접 실행한 프로세스의 PID를 쓸 수 있다. PC 3차 시험에서 `/server_control`의 stop 요청 후 정지 이벤트 전달 중 SIGSEGV가 발생했다. 서비스 호출을 생략한 단독 주행과 4차 통합 시험은 모두 정상 종료됐다. SIGINT도 내부 정지 코드를 거치므로 이 절차는 회피책이며 이후에도 회차별 종료 코드를 기록한다. 종료 대기 한도 15초와 종료 코드 0 확인은 유지한다.

WSL에서 Gazebo Sim 8.15의 서버 단독 실행을 종료할 때 D3D12 라이브러리가 해제된 주소에서 SIGSEGV가 재현됐다. 이 스크립트는 Gazebo 프로세스에만 `LIBGL_ALWAYS_SOFTWARE=1`과 `GALLIUM_DRIVER=llvmpipe`를 설정한다. 인식 모델의 실행 환경은 그대로 둔다. `~/.gz/rendering/ogre2.log`의 최신 `GL_RENDERER`가 llvmpipe인지 확인한다. 이 로그는 여러 실행이 공유하므로 서버 기동 시각과 대조하고 해당 줄을 회차별 `renderer.txt`에 시각과 함께 보관한다. CPU 부하와 초기 메모리 사용량이 커질 수 있으므로 실제 RTF와 실행 중 RSS 변화를 함께 기록한다. 시험 종료 시 서버의 종료 코드도 따로 확인하고 0이 아니면 정상 종료로 집계하지 않는다.

미착용자는 worker2 한 명이다. 상대편 실행기의 `--stack` 두 번째 인자에 생성한 `recognition.yaml`을 사용한다. 이 파일은 B의 ROS 파라미터로 직접 넘기지 않는다. Pi용 YOLO 모델은 기존 사람·안전모 모델과 별도로 차체용 `~/ppe_runs/pi/helmet_416x320_ncnn_model`이 필요하다. CCTV 안전모 모델은 640을 유지한다.

| 단계 | 목표 RTF | CCTV / 차체 발행 목표(Hz) | 회당 시간 |
|---|---|---|---|
| 1 | 0.6 | 5 / 2 | 120초 |
| 2 | 0.8 | 5 / 5 | 120초 |
| 3 | 1.0 | 5 / 5 | 180초 |

각 단계에서 세 차례 독립 실행 후 통과하면 다음 단계로 진행한다. `--sim-battery --no-d`를 사용한다. PC 단독 대체 시험은 별도 로컬 도메인에 상대편 그래프를 두고 PC용 RF-DETR을 사용할 수 있다. 이 경우 Pi 성능과 무선 통신은 평가 대상에서 제외한다.

한 회차의 /odom 자세를 `time_s,x_m,y_m,yaw_rad` 열 순서로 기록하고 `python3 tools/c_link_eval/odom_turns.py poses.csv`로 계산한다. 시각은 시뮬레이션 초, 각도는 라디안이다. 위치 초기화나 긴 누락 구간이 있으면 분리한다. 직진은 거리 ÷ (2π × 0.03024m)로 검산한다. 횡이동·회전은 차체 좌표 변화와 방향 변화를 함께 사용한다. signed_turns는 방향을 고려한 순회전수, absolute_turns는 방향에 관계없이 합산한 회전수다. slip과 실제 유효 반지름은 엔코더 등으로 따로 검증해야 한다.

이 구성은 CCTV 확정·출동·이동·부하 평가용이다. 기본 인계점의 방향은 worker4를 보도록 정해져 있어 worker2는 정차 시 차체 카메라 화각 밖에 있다. 수령·복귀 성공 판정에는 사용할 수 없다. 1단계의 차체 2Hz는 목표 RTF에서 시뮬레이션 2초당 약 6.7회이므로 6회 확정에 여유가 작다. 인식 기준은 유지한다.

PC 대체용 설정은 다음처럼 별도 파일로 만든다. `--stack` 두 번째 인자로 이 파일을 지정하면 각 카메라의 기본 설정 위에 RF-DETR 모델과 해당 단계의 발행 목표가 적용된다.

```bash
python3 - <<'PY'
from pathlib import Path
import yaml
folder = Path("build/trial1")
stage = yaml.safe_load((folder / "recognition.yaml").read_text())["headless_stage"]
source = yaml.safe_load(Path("src/robot_perception/config/perception.yaml").read_text())
models = source["perception_node"]["ros__parameters"]["recognition"]
recognition = {k: models[k] for k in ("person_detector", "ppe_detector")}
profile = {"headless_stage": stage, "perception_node": {"ros__parameters": {"recognition": recognition}}}
with (folder / "local.yaml").open("x") as output:
    yaml.safe_dump(profile, output)
PY
```

ROS 영상 변환기는 시스템 OpenCV·NumPy를 사용하고 RF-DETR 환경은 인식 실행 쪽에만 추가한다.

## PC 시험 메모리 보호

2027-01-01 C파트 P4. PC 단독 시험에는 전용 systemd 사용자 서비스를 사용한다. 아래 명령의 마지막에는 서버와 기록기, 제어 루프를 직접 실행하고 종료하는 PC 전용 실행기를 넣는다. 별도로 이미 실행한 프로세스, SSH 원격 장비와 Windows 프로세스에는 제한이 적용되지 않는다. 실물 드라이버에는 사용하지 않는다.

**셸 스크립트의 마지막 실행기는 반드시 exec로 실행한다.** 예를 들어 6차의 pcenv.sh는 마지막에 `exec python3 -u build/headless31/run.py "$@"`를 사용한다. 보호기가 직접 시작한 PID에만 SIGINT를 보내므로 중간 셸이 남으면 실행기가 신호를 받지 못할 수 있다. 실행기는 자체적으로 자식들을 정리해야 한다. 서비스 자체의 중단·시간 초과 시에는 KillMode=control-group으로 그룹 전체에 신호를 보내므로 정상 순서가 보장되지 않는다.

```bash
# 저장소 루트, PC_TRIAL은 준비한 로컬 실행 스크립트 경로다.
mkdir -p build
systemd-run --user --pipe --wait --collect \
  --property=MemoryMax=12G --property=MemorySwapMax=0 \
  --property=RuntimeMaxSec=250s --property=TimeoutStopSec=25s \
  --property=KillMode=control-group --setenv=PATH --working-directory="$PWD" \
  python3 tools/c_link_eval/pc_memory_guard.py "build/guard-$(date +%s).jsonl" \
  -- bash "${PC_TRIAL:?set PC_TRIAL first}" 1 round6 local
```

위 인자는 1단계 120초짜리 로컬 실행기 예시다. 6차에서는 이 PC의 Git 제외 경로인 `build/headless31/pcenv.sh`를 사용했다. 같은 이름의 시험 폴더나 보호 로그가 있으면 새 이름을 사용한다. 저장소만 새로 복제한 환경에는 이 로컬 실행기가 없다. 보호 동작만 확인할 때는 마지막 줄을 `-- /usr/bin/true`로 바꿀 수 있다.

- cgroup v2와 메모리 컨트롤러가 필요하다. 상한이나 통계를 읽지 못하면 진행하지 않는다. 직접 실행한 headless_server.sh 또는 gazebo_loop.py 자체에는 이 보호 기능이 없다.
- PC 시험용 임시 기준이다. WSL 가용 메모리 16GiB 미만, 시스템 스왑 사용 256MiB 이상, 기존 sync_resources 기준 위반, 시험 그룹 최고 사용량 10GiB 이상, 상한 도달·OOM 기록이 있으면 실패한다. 그룹 사용량에는 커널이 계산한 파일 캐시도 포함된다. 6차 이후 보호 로그에는 표본 시점의 memory.stat에서 anon(익명 메모리), file(공유 메모리 포함 파일 캐시)도 바이트로 기록한다. 이 둘의 합은 커널 메모리 등을 포함한 전체와 다를 수 있다.
- 약 0.5초마다 감시한다. 중단 시 실행기에 SIGINT를 보내고 최대 20초 정리를 기다린다. 메모리가 갑자기 늘면 커널 한도가 먼저 작동할 수 있다. 종료 코드와 실제 자식 정리까지 확인한다. 호스트의 스왑 장치·설정과 다른 서비스는 변경하지 않는다.
- 보호 로그에는 시스템 여유와 그룹 메모리 바이트, 상한 도달 및 OOM 횟수가 있다. 별도의 실행기 RSS 기록은 `python3 tools/c_link_eval/resource_summary.py build/headless31/round6/resources.jsonl --start 35 --end 135`로 분석한다. RSS 합계는 공유 페이지를 중복 계산하며 cgroup 사용량과 다르다. 짧은 구간의 기울기만으로 누수를 판정하지 않는다.
