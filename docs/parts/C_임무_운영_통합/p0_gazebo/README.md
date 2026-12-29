# C파트 AMR 1대 Gazebo 시험 기록

2026-12-29 · 기준 48e5716 + C 작업 트리 · ROS 2 Jazzy · Gazebo Sim 8 · 교실 앞쪽 시연

[P0 잔여 검증 결과](closure/README.md)에 장애 반복 시험과 재시험 판정을 정리했다. 아래 최초 시험 당시의 미검증 항목은 당시 기록으로 보존했다.

## 로컬 모델 후속 시험

[실제 로컬 LLM 비교와 EXAONE Gazebo 시험](local/README.md)에서 기존 규칙 대체 모델을 실제 추론으로 교체한 선택형 프로필을 검증했다. 아래 초기 기록과는 실행 조건이 다르다.

## 후속 재시험

[준비 상태 확인 보완 후 정상 배송 5회 연속 통과](retry/README.md). 아래 최초 시험의 실패 내역은 그대로 보존했다.

## 최초 시험 결과

[임무별 요약 및 시점별 계측값](trials.json)에서 `suite`, `case`, `mission_id`로 각 회차를 구분한다. 아래 시간은 승인 직전 캡처에서 대기점 정지 확인까지의 단조 시계 경과 시간이다. 대기점 오차는 /robot/status의 지도상 위치로 계산했다. 같은 임무의 DB 이벤트, Nav2 성공, 오도메트리와 최종 속도 명령을 대조했다.

| 시나리오 | 결과 | 경과 | 대기점 오차 | 증거 |
|---|---|---:|---:|---|
| 정상 배송 | 수령 후 복귀 완료 | 34.60초 | 9.34cm | [정지](normal_home.png) |
| 접근 중 인터넷 상실 | 목표 취소 → 정지 → 미수령 복귀 | 20.51초 | 9.23cm | [상실](internet-moving_interrupted.png) · [복귀](internet-moving_home.png) |
| 접근 중 CCTV 관측 중단 | 목표 취소 → 정지 → 미수령 복귀 | 21.81초 | 9.31cm | [중단](camera_up-moving_interrupted.png) · [복귀](camera_up-moving_home.png) |
| 수령 대기 중 인터넷 상실 | 수령 기록 없이 복귀 | 34.90초 | 9.24cm | [상실](internet-receipt_interrupted.png) · [복귀](internet-receipt_home.png) |
| 수령 대기 중 CCTV 관측 중단 | 수령 기록 없이 복귀 | 35.10초 | 9.45cm | [중단](camera_up-receipt_interrupted.png) · [복귀](camera_up-receipt_home.png) |

주행 중 [모의 UTP 차단](link_up-moving_interrupted.png) 직전 속도는 0.18 m/s였다. 주입 후 0.184초에 시험기가 0.0145 m/s를 관측했고, [재연결 7초 후](link_up-moving_locked.png)에는 속도 0, 임무 취소 완료, 링크 재무장 대기였다. DB에는 접근 목표 1건만 있었다. 이 값은 토픽 관측 시점의 차이이며 실물 제동 시간으로 쓸 수 없다.

**정상 배송의 반복 신뢰성은 미달이다.** 수정 후 정상 배송을 목표로 한 4회 중 1회만 완료했다. 3회는 CCTV 지연이 각각 0.57초, 0.63초, 0.51초로 B의 0.5초 한도를 넘었다. 수령 대기 중 인터넷 단절을 시험하려던 별도 1회도 도착 전에 0.58초 지연이 발생했다. 네 경우 모두 승인 후 접근을 중단하고 수령 없이 정지·복귀했다. 이 중 2회는 시험기가 예상한 단계까지 기다리다 시간 초과했다. DB의 귀환 성공과 시나리오 실패를 구별했다. 지연 원인이 카메라 렌더링, 전송, 추론 중 어디인지 추가 계측이 필요하다. 안전 한도는 유지했다.

정상 완료 회차의 CCTV 트랙은 1, 수령 후 탑재 카메라 트랙은 6이었다. 탑재 카메라는 미착용을 관측한 뒤 작업자가 시야에서 벗어나자 판정을 미확인으로 바꿨다. 안전모 착용 완료는 확인되지 않았다.

## 회귀 시험

C 임무·통신·인증·관측·복귀·시험 판정 관련 선택 회귀 시험은 1,410개 통과, 119.53초였다. 실제 API 응답과 주행은 위 Gazebo 결과에서 별도로 판정했다. 아래 명령은 같은 로컬 전용 ROS 환경에서 사용한다.

```bash
export ROS_DOMAIN_ID=194
export PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval:$PYTHONPATH"
python3 -m pytest -q -p no:cacheprovider --import-mode=importlib --tb=short \
  src/robot_mission/test/test_p0*.py tools/c_link_eval/test_p0*.py \
  src/robot_mission/test/test_{mission_node,auto_node,locker_bridge,onboard_inference,mission_launch,onboard_control,device_identity,dock_evidence,mission_safety,auto_dispatch,receipt_grace,frame_timeout,locker_controller,goal_aborted,estop_return,estop_return_race,mission_db,follow}.py \
  tools/c_link_eval/test_{battery_policy,mission_queue}.py
```

## 최초 시험의 검증 범위와 협업 요청

| 항목 | 이번 확인 | 남은 검증 |
|---|---|---|
| P0-1 환경 | 분리 빌드, 기존 시연, 실제 두 영상과 Nav2 | 기존 기본 취소 시연 별도 재현 |
| P0-2 역할 | 가상 장비 응답, 속도 명령 발행자 검사 | 실제 두 보드 부하·전원·시계 |
| P0-3 관측 | 소스·세션·트랙 구분과 만료 검사 | B와 지연 구간별 계측, 실물 보정 |
| P0-4 인계 | 고정점 주행, 정지 후 운영자 확인, 탑재 카메라 재확인 | A·B와 구역 경계 확정, 보관함 및 다인 인계 |
| P0-5 판단 | 실제 Haiku, 모의 로컬 의견, 장애별 상태 | [필요 시 로컬 실행](local/demand/README.md)의 실물 부하, C서버 독립 중단 |
| P0-6 복귀 | 접근·수령 대기 중 상실, 링크 재연결 잠금, 단위 시험의 임무 없는 복귀 | 물리 단선, 단계별 비상정지, Nav2 종료, 단방향 손실 |
| P0-7 검증 | DB·두 시계·상태·속도 교차 확인, 화면 저장 | 정상 3회 연속 및 각 장애 조합 5회, 재시작·배속·동시 장애 |

B에는 촬영·수신·추론 완료·발행 시각 분리 기록을, A에는 지도상 접근 가능 구역과 정지 증거 검증을, D에는 수령 확인과 착용 판정의 별도 표시를 요청한다. 이번 작업은 C 범위만 변경했다.

## 시험 구성

한 PC에서 Gazebo 물리 시뮬레이션과 Nav2를 구동했다. Gazebo가 렌더링한 CCTV와 탑재 카메라 영상을 B의 RF-DETR 인식 노드 두 개가 따로 처리했다. C가 승인에 사용하는 대상은 CCTV의 단일 미착용 확정 관측이다. 추정 좌표를 주행 목표로 보내지 않는다. 인계점은 지도상 (0.2, 2.9), 대기점은 (−1.6, 2.9) m다.

- Pi5 역할에는 C의 임무 상태 관리, 판단, A의 센서·모터 안전 처리를 배치했다. Pi4 역할은 Nav2, 별도 CCTV Pi는 고정 카메라로 구분했다. 장비 ID는 가상이다. 모든 ROS 통신은 로컬 범위에서 실행했다. 실제 Pi·Tailscale·모터에는 접속하지 않았다.
- 외부 판단에는 등록된 Anthropic CLI 인증과 Messages API의 `claude-haiku-5-5`를 사용했다. 요청은 인터넷·CCTV 정상 여부, 대기점 여부, 열린 임무 유무, 후보 유무, 임무 단계로 제한했다. 카메라 영상과 장비 ID를 API에 보내지 않았다. 인증 정보는 기록하지 않았다.
- 시험기는 API의 유효한 `proceed`와 후보, 정지, 링크, 속도 발행자를 확인한 뒤 운영자 승인 서비스를 호출한다. 실제 제어는 C의 규칙과 Nav2가 맡는다. 주행 중 문맥이 바뀌면 새 응답이 올 때까지 API가 `unavailable`로 표시될 수 있다. 정상 진행 중인 목표는 모델 응답을 기다리느라 중단하지 않는다.
- C는 도착 후 정지와 최신 관측을 확인한다. 보완한 버전은 정지 이후 탑재 카메라에서 미착용 확정자 한 명을 다시 봐야 수령을 허용한다. 운영자가 수령을 확인한 뒤에는 그 카메라의 같은 세션·트랙으로만 착용을 재확인한다. 사람의 신원을 카메라 간에 자동으로 매칭하지 않는다. 시험기의 수령 서비스 호출은 실제 물품 전달이나 안전모 착용을 증명하지 않는다.
- 장애는 시험 토픽으로 주입했다. 인터넷 플래그와 API 가용성은 별개다. 로컬 모델 자리는 동일한 입력을 받는 규칙 함수가 대신했다. 로컬 LLM의 속도·메모리·정답률은 미측정이다. UTP는 속도·오도메트리·초음파 전달을 차단하는 중계기로 모사했다. 물리 케이블·전원·모든 DDS 경로의 단절은 시험하지 않았다.
- 준비 및 기존 시연 화면은 로그를 표시한 Qt 창이다. 주행 화면은 두 실제 Gazebo 영상 토픽과 상태를 표시한 Qt 시험 창의 캡처다. 화면의 두 영상은 각 토픽의 최신 프레임으로 촬영 시각이 정확히 일치하지 않을 수 있다.

## 시간순 증거

[작업 환경](01_environment.png) · [기존 시연 로그](02_baseline.png) · [최초 API 시험 기록](initial.json)

기존 시연은 Nav2 준비 5.7초, 왕복 47.5초로 완료했다. 최초 API 시험은 정지 직후 수령 요청이 `old_observation`으로 거절됐다. 같은 임무에서 새 관측을 기다려 다시 확인한 뒤 완료했다. 이때 수령 후 착용 재확인이 CCTV를 보던 점을 발견해 탑재 카메라로 변경했다. 초기 시험과 수정 후 반복 시험은 별도로 집계했다.

[승인 직전](normal_ready.png) · [접근](normal_outbound.png) · [수령 대기](normal_receipt.png) · [복귀](normal_return.png) · [대기점 도착](normal_home.png)

![수령 대기 시점의 CCTV와 탑재 카메라](normal_receipt.png)

[API만 차단](normal_api_up_loss.png) · [인터넷 상실](normal_internet_loss.png) · [CCTV 관측 차단](normal_camera_up_loss.png) · [복구](normal_recovered.png) · [주입 없이 발생한 미수령 복귀](normal_unexpected_return.png)

최초 시험의 대기점 장애 확인은 단기 차단이다. API 단독 차단을 15초 이상 지속하는 로컬 대체 경로는 이 화면으로 검증할 수 없다. 복구 뒤 자동 재출동은 없었다. 자동 모드를 꺼 두고 운영자 서비스를 사용했다.

## 재현

저장소 루트에서 ROS 2 Jazzy 및 현재 소스와 일치하는 설치본을 사용한다. B 모델과 로컬 가중치, PyQt5, 로그인된 ant CLI가 필요하다. 시험 당시 기존 설치본과 소스의 차이가 있어 별도 디렉터리에 다섯 패키지를 빌드했다. 아래 명령의 경로는 새 시험마다 비어 있는 디렉터리를 사용한다. 도메인과 파티션도 다른 프로세스와 겹치지 않아야 한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=193
export GZ_PARTITION=c_p0_48e5716_single GZ_IP=127.0.0.1
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
run=$(mktemp -d)
export ROS_LOG_DIR="$run/logros"
mkdir -p "$ROS_LOG_DIR"
for item in simulation src tools; do ln -s "$PWD/$item" "$run/$item"; done
colcon --log-base "$run/log" build --base-paths src --build-base "$run/build" \
  --install-base "$run/install" --symlink-install --packages-up-to \
  robot_mission robot_console raspbot_bringup robot_perception
source "$run/install/setup.bash"
python3 tools/c_link_eval/p0_stack.py "$run/live" &
stack=$!
```

두 인식 로그에서 CAMERA_OK와 미착용 확정, Nav2 활성화를 확인한다. 다음 시험은 실제 API 요청을 발생시킨다. 각 시나리오는 새 DB와 임무 프로세스를 사용한다. 실제 운영 중 중복 방지 상태를 지우는 방법으로 사용하지 않는다.

```bash
bash tools/c_link_eval/p0_suite.sh "$run/suite"
touch "$run/live/stop"
wait "$stack"
python3 tools/c_link_eval/p0_report.py "$run/suite" > "$run/report.json"
```

기본 실행은 P0를 켜지 않는다. `env:=gazebo p0:=true`에서 API 옵션을 생략하면 모의 응답만 사용한다. `p0_haiku:=true`는 실제 인증을 사용한다. 실물의 기본 카메라 경로는 유지했다. 향후 실물의 객체 전용 모드는 `cctv_dispatch`로 별도 선택하며 Gazebo 플래그를 허용하지 않는다. 실물 배포 전에 지도·인계 구역·배터리·시계 동기화·인증 수단과 운영자 통신 경로를 실측해야 한다.
