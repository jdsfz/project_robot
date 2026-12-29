# 판단 기록 전송과 읽기 전용 화면 (`decision_feed`)

**C 임의, 다른 파트 미합의** (필드, 포트 18770, 주기, 상한 모두). 2026-12-28 작성. PC 모의로만 확인했고 Pi, 실물, 실제 Tailscale, 외부 API는 시험하지 않았다.

## 하는 일과 하지 않는 일

```
로봇(임무 노드) ── POST ──▶ 기록 서버 ◀── 읽기 ── 브라우저
```

- 로봇이 자기 판단과 실제 적용 조치를 **한 방향으로** 보낸다. 로봇은 응답의 상태 코드만 전송 확인에 쓰고 **본문은 읽지 않는다.** 리다이렉트와 프록시를 따르지 않는다.
- 서버는 받아서 보여 주기만 한다. 로봇에 보내는 명령·설정 경로가 없고, 서버나 외부 PC에는 결정권이 없다.
- 서버가 없거나 느려도 `submit()`·`close()`는 기다리지 않는다.

## 빠른 사용 (한 PC)

```bash
# 저장소 루트. 새 모듈이므로 설치본을 쓰려면 다시 빌드한다.
colcon build --packages-select robot_mission && source install/setup.bash
python3 -m robot_mission.decision_feed          # http://127.0.0.1:18770/
```

빌드 전에는 `PYTHONPATH=src/robot_mission python3 -m robot_mission.decision_feed` (ROS 없이도 돈다).

로봇 쪽 코드:

```python
from robot_mission.decision_feed import DecisionFeed
feed = DecisionFeed()      # 설정이 틀려도 예외 없이 전송만 끔
feed.submit(event)         # 바로 앞과 내용이 같으면 넣지 않음
feed.close()               # 신호만 주고 바로 반환
```

| 로봇 환경 변수 | 뜻 |
|---|---|
| `C_DECISION_URL` | 기본 `http://127.0.0.1:18770`. `off`면 보내지 않음 |
| `C_DECISION_TOKEN` | 서버의 쓰기 토큰 |

`event` 필드: `mission_id`, `phase`, `candidate_id`, `action`, `reason`, `api_reason`, `local_reason`(문자열), `at_base`, `cctv_ok`, `internet_ok`(참·거짓), `api`, `local`(`proceed`·`hold`·`return_base`·`unavailable`). 그 밖의 필드는 보내지 않는다. 시각과 ID(session + seq)는 feed가 붙인다.

`mission_node` 시험에서는 `C_DECISION_URL=off`를 두거나 가짜 객체를 쓴다. 그러지 않으면 떠 있는 로컬 서버에 시험 이벤트가 섞인다.

## 다른 PC에서 볼 때 (Tailscale 전용)

서버는 `127.0.0.1`과 Tailscale 주소(`100.64.0.0/10`, `fd7a:115c:a1e0::/48`)에만 열린다. `0.0.0.0`과 일반 LAN 주소는 시작을 거부한다. Tailscale로 열 때는 서로 다른 16자 이상 토큰 두 개가 필요하다.

```bash
# [서버 PC]
read -rs C_DECISION_TOKEN && export C_DECISION_TOKEN             # 쓰기(로봇)
read -rs C_DECISION_VIEW_TOKEN && export C_DECISION_VIEW_TOKEN   # 보기(브라우저)
python3 -m robot_mission.decision_feed --host <이 PC의 Tailscale IP> --allow-host <MagicDNS 이름>
# [로봇] C_DECISION_URL=http://<그 IP 또는 *.ts.net 이름>:18770, C_DECISION_TOKEN=<쓰기 토큰>
```

- 브라우저는 인증 창에서 **비밀번호에 보기 토큰**을 넣는다(사용자 이름은 아무거나). 토큰을 URL·명령 인자에 쓰지 않는다.
- 로봇은 이 PC, `100.64.0.0/10`의 IP, `*.ts.net` 이름(풀린 주소가 Tailscale일 때만)으로만 보낸다. 로봇 쪽 `ts.net`·IPv6 동작은 시험하지 않았다.
- HTTP이며 암호화는 Tailscale에 맡긴다. Tailscale ACL은 따로 설정해야 한다.

## D 운영 화면과 C 진단 화면

운영자가 승인·취소·비상정지를 수행하는 곳은 D 대시보드다. C 화면은 판단 이력만 보여 준다. `--d-url http://127.0.0.1:8080`을 선택하면 D 화면을 새 탭에서 여는 링크만 제공한다. 주소는 브라우저가 실행되는 PC 기준이다. D 화면을 C 화면 안에 삽입하지 않는다.

## 화면과 전송 규칙

| 표시 | 기준 |
|---|---|
| 연결됨 | 6초 안에 판단이나 생존 신호를 받음 |
| 연결 끊김 | 6초 넘게 아무것도 없음. 아래 값은 마지막 값 |
| 판단 갱신 없음 | 생존 신호는 오지만 임무 노드의 `submit()`이 5초 넘게 없음. **임무 노드는 내용이 같아도 주기적으로 `submit()`해야 한다** |

- API(Haiku) 판단, 로컬 판단, 실제 적용 조치를 따로 보여 준다. 로봇 시각과 수신 시각을 함께 적는다.
- 기본 설정에서 로봇은 연결이 끊긴 동안 판단을 메모리에 200건까지 쌓고 순서대로 다시 보낸다. 넘으면 오래된 것부터 버리고 그 수를 화면에 적는다.
- 같은 것이 다시 와도 session + seq로 한 번만 남긴다.
- 400·413·415로 거절된 한 건은 버리고 센다. 401·403은 보관하고 30초 뒤 다시 보낸다. 그 밖의 실패는 0.5초에서 30초까지 늘려 재시도한다.
- 생존 신호(2초)에 마지막으로 전달된 판단을 실어, 서버를 다시 시작해도 현재 상태가 돌아온다.
- 설명 문구에서 키·토큰처럼 보이는 조각은 `[가림]`으로 바꾼다. 패턴 검사라 모든 비밀을 잡지는 못하므로 **호출하는 쪽이 원문·내부 사고·비밀을 넣지 않아야 한다.**

## 선택형 미전송 기록 보존

`C_DECISION_SPOOL`에 송신기 한 개가 사용할 전용 파일 경로를 지정한다. 예를 들어 저장소 루트에서 `export C_DECISION_SPOOL="$PWD/log/C/pending/amr1.sqlite"`를 설정하면 같은 파일로 재시작할 때 미전송분을 먼저 보낸다. 로봇·수신처가 바뀌면 파일도 분리한다. 환경 변수가 없으면 기본 메모리 큐를 쓴다. 별도 DB 서버를 설치할 필요가 없다.

- 파일 큐는 최대 10,000건을 유지한다. 전송 성공 또는 영구 거절 시 삭제하고 한도 초과 시 오래된 순으로 버린다. SQLite 파일을 쓸 수 없으면 메모리로 전환하며 기존 파일의 잔여 행은 다음 시작 때 재시도한다.
- 서버 CLI는 최근 20개 실행의 기록에서 최대 16개 송신 세션의 마지막 순번을 복원한다. 이 범위 안에서 순서대로 재전송하는 경우에만 중복을 제거할 수 있다. 로그 저장 실패, 기록 삭제, 전원 손실 상황의 무손실 처리는 보장하지 않는다.
- [P1 Gazebo 시험](../../docs/parts/C_임무_운영_통합/p1_gazebo/README.md)은 시험별 임시 파일과 로컬 HTTP 서버를 사용했다.

## 한계

- 저장소 안에서 서버 CLI를 실행하면 수신하고 중복을 제거한 판단을 `log/C/real/날짜/실행ID/events.jsonl`에 남긴다. `--no-project-log`는 파일 기록을 끈다. 기본 모드에서 저장소를 열 수 없으면 서버 시작을 거부한다. 실행 중 파일 기록에 실패하면 HTTP 503을 반환해 송신기가 재시도하도록 한다. 메모리 전용 실행은 명시적으로 선택한다. 화면은 재시작 시 빈 상태로 시작한다. 기본 메모리 큐는 로봇 프로세스가 종료되면 사라진다.
- 로봇 한 대 기준이다. 두 로봇이 한 서버에 보내면 마지막으로 받은 것이 현재 상태로 보인다.
- 토큰 실패 횟수 제한이 없다. 긴 임의 토큰을 쓴다.

## 시험

```bash
PYTHONPATH=src/robot_mission:$PYTHONPATH python3 -m pytest src/robot_mission/test/test_decision_feed.py src/robot_mission/test/test_p1_feed.py
```

가짜 전송 시험과 함께 `127.0.0.1` 임시 포트에서 실제 HTTP 전송·재시도도 검사한다.
