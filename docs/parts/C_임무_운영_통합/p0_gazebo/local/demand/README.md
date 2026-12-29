# AMR 1대의 EXAONE 필요 시 실행 시험

2026-12-29 · C파트 · PC x86_64, ROS 2 Jazzy, Gazebo. Pi 접속과 배포는 하지 않았다.

## 실행 기준

| 상황 | C파트 처리 | EXAONE |
|---|---|---|
| 온라인 또는 API만 장애 | 정상 시 Haiku 의견과 출동 조건을 확인한다. API 의견이 없으면 자동 출동을 보류한다. | 꺼짐 |
| 인터넷 또는 CCTV 단절 | 신규 출동을 차단한다. 안전 조건을 확인하고 정지·복귀하거나 대기한다. | 꺼짐 |
| 인터넷 단절 중 복귀가 진행되지 않아 운영자 확인이 지속됨 | 아래 조건을 모두 충족할 때 화면에 점검 의견을 표시한다. | 임무당 최대 1회 |
| 복구, 입력 변경, 종료 | 진행 중인 요청을 취소하고 이전 의견을 폐기한다. | 프로세스 회수 |

운영 모드의 호출 조건은 인터넷 단절이 확정되고 열린 임무가 대기점 밖에서 `operator_wait` 상태로 3초간 유지되는 것이다. 위치가 확인되고 비상정지가 해제되어야 한다. 복구 잠금, 비상정지 사유, 대기점 목표, 대기점 도착은 제외한다. 3초는 이번에 선택한 초기값이다. 짧은 상태 전환에서 모델이 기동하는 것을 막는다.

CCTV 입력 상태까지 고려해 인터넷만 점검할지, CCTV 입력도 함께 점검할지 분류한다. 규칙과 일치하는 경우에만 고정 문구와 `hold`를 기록한다. 모델에 주행, 복귀 승인, 잠금 해제 권한은 없다. 로딩과 추론을 합쳐 15초로 제한한다. 오류·취소·만료 후 같은 임무에서 재시도하지 않는다. CCTV 입력이 순간적으로 바뀌어도 해당 임무의 의견이 사라질 수 있다. 판단 기록은 60초 후 만료된다. 프로세스 재시작 시 메모리의 요청 이력은 초기화된다.

## 확인 결과

| Gazebo 상황 | Haiku | 로컬 요청 | 결과 | 대기점 오차 |
|---|---|---:|---|---:|
| 정상 1회 | proceed | 0 | 배송 완료 후 복귀 | 9.04 cm |
| 이동 중 인터넷 단절 1회 | 출발 전 proceed | 0 | 취소·정지 확인 후 미수령 복귀 | 9.34 cm |

Haiku 호출과 Gazebo 주행은 실제 실행했다. 인터넷 장애는 시뮬레이션 입력으로 주입했다. [시험 보고서](report.json)와 [정상 복귀](normal_home.png), [단절 시점](internet_interrupted.png), [단절 후 복귀](internet_home.png) 화면을 남겼다.

지속적인 운영자 대기는 별도 Python 시험에서 상태를 주입했다. 실제 EXAONE 4.0 1.2B Q4_K_M과 llama.cpp b13800을 CPU 2스레드로 실행했다. 초기 질문에서 오답을 거절했고 추가 후보 4개 중 두 경우를 모두 맞힌 A/B 점검 질문을 채택했다. 최종 반복에서 CCTV 정상 2회, 입력 이상 2회 모두 일치했다. 3초 대기부터 프로세스 회수까지 4.48~4.54초였다. 다섯 번째 기동 중 연결 복구를 주입하자 요청이 취소되고 프로세스도 회수됐다. [실행 기록](lifecycle.log)과 [기록 화면](lifecycle.png)을 참고한다. 두 입력의 반복 시험이므로 일반적인 추론 정확도나 Pi 성능을 나타내지 않는다.

## PC 재현

저장소 루트에서 ROS 및 프로젝트 작업공간을 준비하고 다음을 실행한다. 모델과 실행 파일은 별도로 필요하다. 아래 예는 시험 PC의 파일 경로다.

```bash
export ONBOARD_MODEL_FILE="$PWD/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf"
export LLAMA_SERVER="$PWD/build/onboard-llm/llama-b13800/llama-server"
export PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval:$PYTHONPATH"
unset P0_LOCAL_LLM
bash tools/c_link_eval/start_local_model.sh --check
TEST_REAL_EXAONE=1 python3 -m pytest -q -s src/robot_mission/test/test_on_demand.py
```

Gazebo는 [P0 구성](../../README.md)의 격리 환경과 Haiku 인증을 준비한다. 같은 환경에서 `bash tools/c_link_eval/p0_repeat.sh /tmp/c-demand-run normal-1 internet-moving`을 실행한다. 새 결과 폴더가 필요하며 외부 API를 사용한다. `/p0/decision`의 `local_backend=on-demand`, `local_requests`, `local_reason`을 확인한다.

모델 경로가 없으면 로컬 의견 없이 규칙을 유지한다. `start_local_model.sh -- 명령`은 명령만 실행한다. 인자 없는 서버 단독 실행과 `p0_local.sh`는 미리 서버를 띄우는 비교 시험 전용이다. 모델 미사용 시에도 연결 감시와 요청 대기용 스레드는 유지된다.
