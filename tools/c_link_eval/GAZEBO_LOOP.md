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

- 시험 폴더에 `gazebo_launch.py`, 저장소의 `src/raspbot_bringup/raspbot_bringup/battery_sim.py`와 `src/raspbot_bringup/config/battery.yaml`을 함께 준비한다. 설치된 A의 다른 노드는 그대로 사용한다. B 실행 환경에서 기존 YOLO 패키지와 NCNN 모델을 찾을 수 있어야 한다.
- C의 시험 실행기는 두 B 노드의 영상 구독과 A 안전 출력을 확인한 후에만 PC에 준비를 알린다. 기존 시작 기한 20초와 왕복 기한 250ms를 유지한다. 영상 구독은 추론 성공이나 출동 허가를 보증하지 않는다.
- 시험 전용 Python 프로세스의 Jazzy 실행기에서만 종료 신호를 SIGINT로 한정한다. Jazzy의 내부 종료 타이머 구현이 호환되지 않으면 시작하지 않는다. 종료가 지연되면 남은 PID를 확인하고 같은 도메인에 중복 실행하지 않는다. 기존 운영 노드의 종료 정책은 변경하지 않는다.
- B의 `frame_timing`과 C의 `gazebo_cctv_health`는 세션과 촬영 시각으로 대응시킨다. `python3 tools/c_link_eval/gazebo_timing.py 시험로그`로 분석한다. `gazebo_dispatch_diag`에는 시뮬레이션 1초 간격으로 배터리·위치·적재·후보·판단을 기록한다. `manual_checks`는 대상 선택과 출동 전제 조건 일부만 표시한다. 승인 요청이나 수락 결과와 구별한다.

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
4. 기존 HIL 감시 기준을 따라 시계·odom·응답은 0.25초, 영상 등은 0.8초를 사용한다. 시간 역행, 기한 초과, 연결 종료 시 가상 출력 0을 보내고 회차를 끝낸다. 자동 재접속은 없다. PC 프로세스 강제 종료나 Gazebo 자체 장애에서는 마지막 0의 전달을 보장할 수 없다.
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
