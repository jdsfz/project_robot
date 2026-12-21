# C 임무 노드 D TCP 링크 지연 측정 (12-21)

C 소유 시험 기록입니다. 전문(프로토콜)은 바꾸지 않았고, C가 요청을 언제 얼마나 자주 처리하는지만 바꿨습니다.

## 바꾼 것

| 구간 | 전 | 후 |
|---|---|---|
| TCP 줄 수신 → 실행기 | 0.1 s 타이머가 돌 때까지 대기(0~100 ms) | 서버 스레드가 ROS GuardCondition을 깨움(한 묶음에 한 번, `Server.woken()`로 확인) |
| 답 큐 → 소켓 송신 | 서버 스레드 `select`의 `POLL_SEC` 0.05 s 대기(최대 50 ms) | socketpair로 서버 `select`를 깨워 바로 송신(한 묶음에 한 바이트) |
| 틱당 처리 한도 | 0.1 s 틱마다 요청 5줄 | 같음. 타이머와 깨우기가 한 틱에 5줄 한도를 함께 씀(`_d_budget`) |
| 상태 읽기 | 한 틱에 ROS용·D용으로 `mission_state` + `change_key`를 따로 두 번 | 한 틱에 한 번 읽어 둘이 같이 씀 |

## 측정 방법

`test/C/bench_tcp.py`: 실제 MissionNode(env=mock, 메모리 DB, 127.0.0.1 임의 포트)를 main()처럼 spin_once로 돌립니다. 클라이언트가 `auto_off` 요청을 순서대로 보내고, 줄을 보낸 순간부터 c_reply 줄을 받을 때까지 잽니다(루프백 왕복). 요청 간격은 타이머 위상에 맞물리지 않도록 0~100 ms 무작위로 둡니다. 전 코드는 작업 전 복사본을 `--pkg`로 지정했습니다.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 test/C/bench_tcp.py -n 150 --seed 1 [--pkg <전 코드 복사본>]

## 결과 (WSL2, ROS 2 Jazzy, 150회씩, seed 1·2)

| | 중앙 | p90 | 최대 | 최소 |
|---|---|---|---|---|
| 전 (seed 1) | 50.8 ms | 101.0 ms | 151.1 ms | 50.3 ms |
| 후 (seed 1) | 1.7 ms | 2.1 ms | 2.7 ms | 1.2 ms |
| 전 (seed 2) | 51.0 ms | 100.9 ms | 102.0 ms | 50.3 ms |
| 후 (seed 2) | 1.8 ms | 2.1 ms | 3.2 ms | 1.3 ms |

틱 한 번(`on_timer`, 콘솔 연결, 임무 없음, 1000회): 전 중앙 0.037 ms → 후 0.029 ms.

## 운영 중 확인

`mission/performance`(std_msgs/String JSON, 1 s, 구독자가 있을 때만 발행): `tick_ms`, `tick_gap_ms`, `tcp_queue_ms`(줄 수신 → 실행 시작), `tcp_process_ms`(실행 → 답 큐 투입, 네트워크 왕복 아님). 각 1초 구간의 최대값(ms)이고, 해당 표본이 없으면 null입니다. 이름과 의미는 C 내부 진단용이며, 다른 파트는 이 토픽을 쓰지 않습니다.

    ros2 topic echo /mission/performance
