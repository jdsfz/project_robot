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

## D 관제와 함께 보기

D 파일은 고치지 않았다. `--d-url http://127.0.0.1:8080`을 주면 같은 페이지 아래에 D 화면을 틀(iframe)로 보여 준다(기본은 끔).

- **틀 안은 D 화면 그대로라 비상 정지·승인 버튼이 실제로 동작한다.** "읽기 전용"은 위쪽 C 기록 부분만이다. 보여 주기만 해야 하는 자리에서는 `--d-url`을 주지 않는다.
- **D를 조작할 때는 틀 안이 아니라 별도 탭에서 D를 연다.** D는 비상 정지 전송 실패 등을 `alert()`로 알리는데, 다른 출처의 틀 안에서는 브라우저가 이 알림을 막을 수 있다(브라우저로 확인하지 않음).
- 주소는 **브라우저가 있는 PC** 기준이다. 다른 PC에서 볼 때 `127.0.0.1`은 그 PC 자신이다.
- D의 접속 설정은 바꾸지 않는다. D를 다른 PC에 여는 것은 D의 설정·보안 조건을 따른다.
- 틀 안에서 D가 정상 동작하는지(버튼 포함) 브라우저로 확인하지 않았다.

## 화면과 전송 규칙

| 표시 | 기준 |
|---|---|
| 연결됨 | 6초 안에 판단이나 생존 신호를 받음 |
| 연결 끊김 | 6초 넘게 아무것도 없음. 아래 값은 마지막 값 |
| 판단 갱신 없음 | 생존 신호는 오지만 임무 노드의 `submit()`이 5초 넘게 없음. **임무 노드는 내용이 같아도 주기적으로 `submit()`해야 한다** |

- API(Haiku) 판단, 로컬 판단, 실제 적용 조치를 따로 보여 준다. 로봇 시각과 수신 시각을 함께 적는다.
- 끊긴 동안 로봇은 판단을 메모리에 200건까지 쌓고 순서대로 다시 보낸다. 넘으면 오래된 것부터 버리고 그 수를 화면에 적는다.
- 같은 것이 다시 와도 session + seq로 한 번만 남긴다.
- 400·413·415로 거절된 한 건은 버리고 센다. 401·403은 보관하고 30초 뒤 다시 보낸다. 그 밖의 실패는 0.5초에서 30초까지 늘려 재시도한다.
- 생존 신호(2초)에 마지막으로 전달된 판단을 실어, 서버를 다시 시작해도 현재 상태가 돌아온다.
- 설명 문구에서 키·토큰처럼 보이는 조각은 `[가림]`으로 바꾼다. 패턴 검사라 모든 비밀을 잡지는 못하므로 **호출하는 쪽이 원문·내부 사고·비밀을 넣지 않아야 한다.**

## 한계

- 저장소 안에서 서버 CLI를 실행하면 수신하고 중복을 제거한 판단을 `log/C/real/날짜/실행ID/events.jsonl`에 남긴다. `--no-project-log`는 파일 기록을 끈다. 프로젝트가 없거나 저장할 수 없으면 경고를 남기고 메모리로 동작한다. 화면은 재시작 시 빈 상태로 시작한다. 로봇 프로세스가 끝나면 미전송 판단은 사라질 수 있다.
- 로봇 한 대 기준이다. 두 로봇이 한 서버에 보내면 마지막으로 받은 것이 현재 상태로 보인다.
- 토큰 실패 횟수 제한이 없다. 긴 임의 토큰을 쓴다.

## 시험

```bash
PYTHONPATH=src/robot_mission:$PYTHONPATH python3 -m pytest src/robot_mission/test/test_decision_feed.py
```

전송은 가짜 객체로 시험하고, HTTP 처리 시험만 `127.0.0.1` 임시 포트를 쓴다.
