# P2 배터리·시한 근거와 검증 공백

- 작성: 2026-12-30, C 파트. 기준 커밋 `385bb75` + **미커밋 작업 트리**. 작업 트리가 바뀌면 행 번호는 달라질 수 있다.
- 범위: 저장소 코드·설정·문서, 이 PC의 로그와 시험 자료를 읽었다. 실물 장비에는 접속하지 않았다.
- 이 문서는 값을 새로 정하지 않는다. 코드·설정·다른 문서도 바꾸지 않았다.

## 1. 결론

| 질문 | 판정 |
|---|---|
| 실물 배터리 임계값을 정할 수 있는가 | **아니다.** 확인한 범위에 팩 전압·잔량·방전·충전 실측이 없고, 실물 `/battery_state`를 내는 코드도 없다. |
| 실물 임무 시한을 정할 수 있는가 | **아니다.** 실물 주행·복귀 시간, 취소→결과, 결과→물리 정지, 정지 거리 측정이 없다. |
| Gazebo 값은 방어 가능한가 | 적힌 시뮬 조건에서 동작을 확인했다는 뜻까지만 가능하다. 실물 상한이나 여유의 근거는 아니다. |
| 지금 실물 설정으로 임무가 켜지는가 | 아니다. 하한·프레임·응답·정지 시한이 비어 있어 시작을 거부한다(`config/mission.real.yaml:13-15,31-35`). 비워 두는 것이 맞다. |
| 지금 방어할 수 있는 임계값은 무엇인가 | 상대 파트가 동의·확인한 값: 상태 두절 2.0 s(A), watchdog 1.0 s(A), D 무수신 5 s·끊김 10 s(D). Gazebo에 한해 동의: `stop_hold_sec` 0.5 s, 충전 반경 0.20 m(A). **모두 파트 회신이 근거이며 실물 측정 근거는 아니다.** 배터리 하한에는 이런 값이 없다. |

근거 등급: **실측**(실물) / **Gz**(Gazebo·PC 모의 관측) / **합의**(상대 파트 회신 동의) / **C 임의**(C가 시험을 위해 임의로 정한 잠정 값, 다른 파트 미합의) / **없음**(근거 기록 없음).

경로 약칭: `config/`=`src/robot_mission/config/`, `RM/`=`src/robot_mission/robot_mission/`, `RB/`=`src/raspbot_bringup/`, `parts/`=`docs/parts/`.

## 2. 배터리

### 2.1 현재 값

| 항목 | 현재 값 | 위치 | 환경 | 등급 | 판정 |
|---|---|---|---|---|---|
| 출동 하한 `sim_min_battery` | 0.2 (비율) | `config/mission.gazebo.yaml:65`, `mission.gazebo_demo.yaml:85` | Gazebo | C 임의, 미합의(OPEN-08) | 시험용으로만 |
| 출동 하한 | 1.0 잔량 / 0.2 하한 | `RM/mission_bridge.py:33-34` | mock | C 임의, 미합의 | 시험용으로만 |
| 출동 하한 | 비어 있음 | `config/mission.real.yaml:31` | 실물 | 없음 | **결정 불가** |
| P1 `BUDGET` job / reserve | 0.25 / 0.12 | `RM/p1_battery_gazebo.py:17` | Gazebo, `P1_BATTERY=1` | C 임의, 미합의 (출처는 아래) | 시험용으로만 |
| P1 idle / wait / margin | 0.0001 /s / 100 s / 0.05 | 같은 행 | 같음 | C 임의, 미합의 | 시험용으로만 |
| P1 알림 대기열 TTL / 용량 | 3 s / 32 | `RM/p1_battery_gazebo.py:18,27` | 같음 | C 임의, 미합의 | 시험용으로만 |
| A 모의 대기 / 이동 / 충전 | 0.5 / 3.0 / 20 %/분 | `RB/config/battery.yaml:5-7` | mock·Gazebo | 없음 | 모의 입력 |
| 충전 반경 | 0.20 m | `RB/config/battery.yaml:10` | 시뮬 | Gz(도착 오차 9.5 cm), A 동의(`parts/A_로봇기반_주행/협업회신.md:152`) | 시뮬 한정 |
| A 배터리 끊김 → NaN | 3.0 s | `RB/raspbot_bringup/robot_status.py:45-48,70` | 전체 | A 설정 | 실물 주기 확인 필요 |

- P1 계산(`RM/p1_battery_policy.py:40,49-63`): 출동 43 %, 복귀만 17 %.
- 25 % + 12 %의 표기는 문서마다 다르다. "사용자 결정 12-24"(`tools/battery_demo/battery_demo.py:29`), "사용자 제안"·여유값(`parts/A_로봇기반_주행/협업회신.md:382-390`), "제안"·실측 아님(`parts/C_임무_운영_통합/팀결정_목록.md:15`). **팀 합의값으로 취급하지 않는다.**
- 출동 기준이 셋이다: Gazebo 노드 20 %, P1 43 %, 배터리 시연 도구의 25+12 % + 대기분(`battery_demo.py:35`). 하나로 정하는 것은 팀 결정 사항이다.
- P1 idle 0.0001 /s(0.6 %/분)는 A 모의값 0.5 %/분과 다르다.
- 시험에 주입한 22 %·4 %(`tools/c_link_eval/p0_trial.py:295,300`)는 판단 로직 확인용이며 임계값 근거가 아니다.

### 2.2 값이 없을 때

- A: 미수신 또는 3 s 초과면 `battery_percent=NaN`, `charging=false`.
- C: NaN·범위 밖·stale이면 `None`(`RM/a_link.py:584-590`, C 임의 해석) → `battery_unknown`으로 출동 거부(`RM/dispatch.py:167`). 자동 출동은 하한이 없으면 `battery_floor_unset`(`dispatch.py:174-179`). 운영자 승인에는 이 검사가 없고, 실물은 설정 누락에 따른 시작 거부가 막는다.
- `charging`은 bool이라 "모름"과 "충전 아님"을 구분하지 못한다.
- 실물: `battery_sim`은 `mock`일 때만 뜬다(`RB/launch/real.launch.py:73,79`). 따라서 현재 실물은 NaN이고 C는 출동을 거부한다.

### 2.3 전원 실측은 배터리 근거가 아니다

Pi 5의 5 V 입력(EXT5V) 최저 4.75 V, 4.805 V, 4.93 V 등과 보조 Pi 4 저전압 기록(`parts/B_영상인식_대상관리/작업계획_및_진행기록.md:594,603,617-642`)은 실측이지만 **팩 전압·잔량이 아니다**. 배터리만 쓴 시험도 잔량·전압 기록이 없다. `parts/A_로봇기반_주행/실물준비_12-23_12-24.md:24,50-56`의 전압 칸은 비어 있다.

## 3. 시한

### 3.1 임무 설정 (`config/mission.*.yaml`)

| 키 | mock | gazebo / demo | 실물 | 시계 | 만료 시 | 등급·판정 |
|---|---|---|---|---|---|---|
| `status_timeout_sec` | 안 씀(heartbeat 0.5 s, `mission_bridge.py:35`) | 2.0 / 2.0 s | 2.0 s | 단조 + ROS | 출동 보류, 진행 중이면 잠금·취소 | A 동의(`parts/A_로봇기반_주행/협업회신.md:76`). 설정 주석은 아직 "C 임의". 실물 확인 필요 |
| `sim_response_timeout_ns` | 2 s(코드) | 4 / 4 s | 없음 | 수락은 단조와 ROS 둘 다, 취소 결과는 ROS | 수락: rejected 처리(단조) 또는 `response_timeout` 잠금(ROS) / 결과: `response_timeout` 잠금 | C 임의, 미합의. 실물 **결정 불가** |
| `sim_stop_timeout_ns` | 2 s(코드) | 4 / 4 s | 없음 | ROS | `stop_timeout` 잠금(P2 격리 조건에서는 수령 뒤 복귀 발행 전 정지 근거가 없을 때도) | C 임의, 미합의. 실물 **결정 불가** |
| `sim_frame_timeout_ns` | 1 s(코드) | 1 / 1 s | 없음 | ROS·단조 | `input_lost` | C 임의, 미합의(B 확인 필요). 실물 **결정 불가** |
| `sim_frame_receipt_timeout_ns` | 없음 | 없음 / 2 s | 없음 | 단조 | 입력 두절 | C 임의, 미합의. 느린 시뮬 대책, gazebo 전용 |
| `stop_hold_sec`(유지 시간) | - | 0.5 / 0.5 s | 0.5 s | 단조 | 유지돼야 정지 인정 | Gazebo는 A 동의(odom 문턱 안, `협업회신.md:74`; 설정 주석은 아직 C 임의). 실물은 미합의: `/odom`이 명령 적분값이라 실제 정지를 뜻하지 않음 |
| `sim_receipt_grace_ns` | 1 s | 1 / 1 s | 없음(0 = 바로 운영자 대기) | ROS | 운영자 대기 | 방식은 B 동의·사용자 승인. **1 s 수치는 측정 근거 없음** |
| `sim_redispatch_ns` / `sim_auto_cooldown_ns` | 300 / 30 s | 300 / 30 s | 300 / 30 s | ROS | 자동 재출동 제한 | C 임의, 미합의(OPEN-08), 측정 근거 없음 |

mock의 2 s·1 s는 `mission_bridge.py:33-41`의 코드 값이며 C 임의, 다른 파트 미합의다.

### 3.2 코드 상수 (주요)

| 값 | 위치 | 등급 | 비고 |
|---|---|---|---|
| 수령 대기 시한 없음(None) | `RM/dispatch.py:43` | 없음 | **무기한 대기** |
| 적재 대기 120 s | `RM/mission_bridge.py:50` | C 임의, 미합의 | mock·gazebo 보관함 옵션 |
| P2 복귀 상한 45 s (미커밋) | `RM/p0_runtime.py:14-24` | C 임의, 미합의 | 격리 P2 조건에서만. 그 밖에는 C 상한 없음 |
| odom 끊김 0.5 s | `RM/a_link.py:241` | C 임의, 미합의 | 정지 근거 없음 처리 |
| D 무수신 5 s / D 끊김 10 s 뒤 자동 끔 | `RM/d_link.py:44`, `RM/d_outage.py:30` | D 확인(12-22, `parts/D_대시보드/협업요청.md:495,520`) | 5 s는 C가 제안한 값. 조용한 단절은 합쳐 약 15 s |
| 온보드 CCTV 2 s, 회복 10 s, API 15 s | `RM/onboard_control.py:37-41` | C 임의, 미합의 | 실물 미측정 |
| A watchdog 1.0 s | `RB/config/mission_watchdog.yaml:4-6` | A 동의(`협업회신.md:108`) | 설정 주석은 "임시값". 실물 간격 측정 뒤 확정 |
| 안전 명령 0.5 s / 센서 1.0 s | `RB/config/safety.yaml:4-5` | 없음(파일이 "임시값, OPEN-05") | |
| Nav2 진행 확인 15 s / 10 cm | `RB/config/nav2.yaml:26` | 없음 | |

- **인계점으로 가는 이동에는 C의 전체 시간 상한이 없다.** `moving`에서는 두절 사유를 본다(`RM/fixed_mission.py:653-663`). 45 s 상한(`return_timeout`)은 격리 P2의 대기점 복귀에만 붙는다(`fixed_mission.py:641-644`). 수령 대기와 복구 잠금은 무기한이다. 이것이 맞는지는 별도 결정이 필요하다.
- 수령 뒤 복귀를 내기 전의 대기는 P2 격리 조건에서만 정지 시한으로 잠근다(`fixed_mission.py:646-651`). 그 밖의 환경에는 이 상한이 없다.
- ROS 시계 시한은 `/clock`이 멈추면 진행하지 않는다(코드에서 추론, 시험 안 함).

## 4. 관측 시간 (Gazebo, 실물 상한 아님)

`p2_gazebo/`의 JSON에서 다시 계산했다(실행별 최댓값의 범위).

| 키 (`cases.*.timing`) | 조건 | 실행 수 | 값 |
|---|---|---|---|
| `gap_ms.observations.max` | 통신·부하 장애 없음 | 10 | 225.2~620.6 ms |
| `gap_ms.heartbeat.max` | 같음 | 10 | 200.5~588.3 ms |
| `age_sim_ms.observations.max` | 같음 | 10 | 91~347 ms(sim) |
| `gap_ms.observations.max` | `stress/combined`(부하 + CCTV 인식 중단·재시작 + C 재시작) | 1 | 17,105.7 ms |
| `cancel_to_quiet_ms` | 취소 시험(1건은 무효 사례) | 4 | 286.87~296.07 ms |

- 10회는 `baseline` delivery, `soak` 8회, `final` obstacle이다. 인터넷 단절을 주입한 `recovery*` 3회와 무효인 `baseline` obstacle은 뺐다(넣어도 범위는 같다).
- 통신·부하 장애가 없는 조건(저전력 주입·벽 시험 포함, 감속 `baseline/slow`는 제외)의 관측 간격은 1 s 안이었다. 위 복합 장애에서는 17 s까지 벌어져 1 s·2 s 시한이 만료될 수 있는 크기였다.
- 기존 세 실행(`baseline`·`soak`·`final`)은 전체 재판독이 무효다(개별 판정은 별개). `baseline`의 벽·복합 사례는 JSON에 `passed`여도 개별 판정도 무효다(`p2_gazebo/README.md:85`).
- 주행 시간(Git 제외 원본 `log/C/p2/2026-12-30/`의 `events.jsonl`, 약 1 s 간격 표본에서 `moving` 첫 관측~도착 첫 관측, 단조 시계, 분해능 약 ±1 s): 인계점 11.34~12.06 s(n=13, 감속 1건은 18.27 s), 대기점 복귀 19.38~19.73 s(n=12), 벽 차단 복귀는 45 s 제한 취소 44.54 s·기존 Nav2 중단 88.07 s(각 1건, 88.07 s는 무효 실행 `004243`의 참고값). 45 s는 이 교실 경로의 시험값일 뿐이다.

## 5. 실물에서 있는 시간 측정 (일부)

"실물 시간 측정이 전혀 없다"는 말은 틀린다. 다만 아래는 임무 시한을 정하기에 부족하다.

| 항목 | 값 | 위치 (`parts/B_영상인식_대상관리/`) | 한계 |
|---|---|---|---|
| 명령 끊김→`/cmd_vel_safe` 0 | 0.49~0.53 s | `작업계획_및_진행기록.md:575,577,618` | 바퀴 띄움, 소프트웨어 신호 |
| 비상 정지→`/cmd_vel_safe` 0 | 0.21 / 0.48 / 0.42 s | 같은 파일 `:577,619,635` | B가 측정 방법 신뢰 문제를 적음 |
| 카메라+인식 지연 | p95 193~391 ms, 최대 950 ms(`STALE` 2건, 원인 미확인) | 같은 파일 `:568-569,596` | 모터 없음, 종단 지연 아님. 950 ms는 시뮬 프레임 시한 1 s에 가깝다 |
| 프레임 도착 간격(12-22) | 최대 Pi 5 265~465 ms, CCTV Pi 4 265~722 ms, 1000 ms 초과 0 | `실물_이전_문제목록.md:34,44` | 짧은 회차(60초 등), C 관측 수신 간격 아님. 프레임 시한을 정할 근거로는 부족 |
| Wi-Fi 왕복 | p95 282.5 ms, 최대 911.0 ms | `실물_이전_문제목록.md:44` | C 수신 간격 아님 |

원자료는 Pi에 있어 문서에 옮겨 적은 값만 확인했다.

## 6. 검증 공백과 필요한 측정

아래 담당은 제안이며 합의되지 않았다.

| 우선 | 필요한 측정 | 정해지는 값 | 담당 제안 |
|---|---|---|---|
| 1 | 팩 전압을 읽는 경로·단위, 멀티미터 대조 | 실물 `/battery_state` | A |
| 1 | 전압→잔량 방전 곡선(무부하, 모터·서보·추론 부하) | 잔량 해석 | A(추론 부하는 B 협조) |
| 1 | 대기·주행 소모율, 임무 1회·복귀 소모, 저전압·정지 지점 | 출동 하한, `BUDGET` | A·C |
| 1 | 바닥 주행에서 취소→결과, 결과→물리 정지, 정지 거리 | 응답·정지 시한, `stop_hold_sec` | A·C |
| 2 | C가 받는 B 관측 간격·놓침 지속(실물망, 동시 부하) | 프레임 시한, 수령 유예 | B·C |
| 2 | A 상태·heartbeat 수신 간격 | 상태 시한, watchdog | A·C |
| 2 | 실물 경로의 인계·복귀 시간 분포, 막힘 시 Nav2 실패 시간 | 이동·복귀 상한 | A·C |
| 3 | 충전 시간·완충 판정·충전 신호 | `charging`, 충전 종료 | A |

문서 불일치(수정하지 않고 기록만 함): 상태 시한 2.0 s는 A가 동의했지만 설정 주석·협업요청에는 "C 임의"로 남아 있다. 반복 취소도 A는 문제없다고 답했으나 C 쪽은 "합의 전"이다.

## 7. 시험

```bash
source /opt/ros/jazzy/setup.bash; source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/robot_mission:src/raspbot_bringup:tools/c_link_eval:$PYTHONPATH \
python3 -B -m pytest -p no:cacheprovider -q \
  src/raspbot_bringup/test/test_battery.py src/robot_mission/test/test_p1_battery.py \
  tools/c_link_eval/test_battery_policy.py src/robot_mission/test/test_frame_timeout.py \
  src/robot_mission/test/test_auto_dispatch.py src/robot_mission/test/test_watchdog_link.py \
  src/robot_mission/test/test_fixed_mission.py tools/c_link_eval/test_p2_*.py \
  src/robot_mission/test/test_p2_return_faults.py
```

결과: **563 passed** (2026-12-30 01:47 작업 트리, 실패·skip 표시 없음. 작업 중 시험이 늘어 앞선 실행은 535·550건이었다). 판단 로직과 분석 코드의 확인이며 **물리값의 근거는 아니다.** 이 작업에서 Gazebo 시험은 실행하지 않았다. 작성 중에 추가된 `fixed.json`(결과 뒤 4 s 대기로 `stop_timeout` 잠금, 주입 시험 1건)과 `retest.json`의 설명은 `p2_gazebo/README.md`의 "12월 30일 추가 검증"에 있다. 시뮬 주입 결과라 위 판정은 바뀌지 않는다.

## 8. 한계

- P0 장애 반복은 재시험 포함 26건 중 20건 성공이고(`p0_gazebo/closure/README.md:16`), P3 실물 전환은 보류다(`p2_gazebo/README.md:7`).
- `~/.ros/log`는 이 PC의 것만 봤고 실물 측정으로 셀 자료를 찾지 못했다. Pi의 로그는 보지 않았다. `log/build_*`는 colcon 빌드 로그라 세지 않았다.
- "측정이 없다"는 위 검색 범위에서 찾지 못했다는 뜻이다.
