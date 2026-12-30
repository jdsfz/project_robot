# 앞쪽 공간 시연 구성 (B 제안, C·A 합의 전)

기본 대기점 (0, -3.2)에서는 로봇 카메라가 랙에 가려 작업자 위치를 낼 수 없었습니다(12-19 Gazebo). 이 구성은 로봇을 앞쪽 공간에서 시작시킵니다.

| 대상 | 값 (x, y, yaw) |
|---|---|
| 로봇 시작·대기점 | (-1.6, 2.9, 0.0) |
| 인계점 | (0.2, 2.9, 0.0) |
| 미착용 작업자 `worker4_no_helmet` | (2.4, 2.9) |
| 나머지 작업자 | 뒤쪽 빈 공간 (시야 밖) |

```bash
colcon build
bash tools/demo_front/run.sh          # 화면과 함께 띄우고 서비스는 손으로 호출 (D 관제 http://127.0.0.1:8080/)
GZ_FLAGS="-r -s --headless-rendering" bash tools/demo_front/run.sh auto   # 화면 없이 승인→수령→복귀 자동 점검
DRY_RUN=1 bash tools/demo_front/run.sh auto   # 아무것도 띄우지 않고 점검·실제 인자 기록만
python3 -m pytest -p no:cacheprovider tools/demo_front/test_demo_front.py tools/demo_front/test_nav_ready.py tools/demo_front/test_demo_inputs.py -q   # 시험 (Gazebo·Nav2 없음)
```

## 12-21 변경

설정 파일은 사본·sed 없이 그대로 씁니다. 실제로 쓴 명령·YAML sha256·B 모드는 `$OUT/run_args.txt`, 쓴 YAML 사본은 `$OUT/used_*.yaml`에 남습니다.

| 파트 | 실행 (run.sh가 실제로 넘기는 인자) |
|---|---|
| A | `sim.launch.py gz_flags:=$GZ_FLAGS` → `place.py` → `nav.launch.py start_x:=-1.6 start_y:=2.9 start_yaw:=0.0 mission_watchdog:=true` |
| B | `perception.launch.py source:=real recognition:=true use_sim_time:=true params_file:=<install>/robot_perception/config/perception.yaml` (B 원본 그대로, `min_rate_hz` 낮춤 없음). `B_ENTRYPOINT=<.py>`가 있으면 `python3 -u -B <.py> --ros-args --params-file <같은 YAML> -p use_sim_time:=true -p input_type:=image -p image_topic:=/camera/image_raw -p recognition.enabled:=true` |
| C | `mission.launch.py env:=gazebo params_file:=src/robot_mission/config/mission.gazebo_demo.yaml use_fake_b:=false db_path:=$OUT/mission.db d_tcp_enable:=true d_tcp_port:=$D_TCP_PORT` |
| C 텔레메트리 | `C_TELEMETRY_PORT=$C_TELEMETRY_PORT python3 -u -B -m robot_mission.telemetry_server --ros-args -p use_sim_time:=true` (D_CONSOLE=1일 때만, 로그 `telemetry.log`) |
| D | `C_TELEMETRY_PORT=$C_TELEMETRY_PORT python3 -u -B -m robot_mission.telemetry_console --ros-args --params-file <install>/robot_console/config/console.yaml -p http_host:=127.0.0.1 -p http_port:=$D_HTTP_PORT -p mission_link:=tcp -p mission_tcp_host:=127.0.0.1 -p mission_tcp_port:=$D_TCP_PORT -p use_sim_time:=true -p camera_transport:=compressed -p mission_db_path:=$OUT/mission.db` (모의 아님, 영상에 라벨·박스 덧그림 없음, 로그 `console.log`) |

환경 변수: `ROS_DOMAIN_ID`(49) `GZ_PARTITION`(demo_front) `FASTDDS_BUILTIN_TRANSPORTS`(DEFAULT) `GZ_FLAGS`(-r) `D_HTTP_PORT`(8080) `D_TCP_PORT`(8765) `C_TELEMETRY_PORT`(18766) `C_DEMO_CAMERA_HZ`(비움, 20만 허용) `D_CONSOLE`(1) `PPE_VENV`(인식 모델 가상환경, B 프로세스 PYTHONPATH에만) `B_ENTRYPOINT` `MISSION_CMD` `AUTO_TIMEOUT`(420) `NAV_WAIT`(60, 1~60) `D_CCTV`(0) `ZONES_FILE`(비움) `LOCKER`(0) `D_LINK_WAIT`(90) `OUT`.

- **세션 보호:** 시작 전 `guard.py`가 run.sh 자신과 그 조상(셸·`memory_guard.py` 등 감싸는 프로세스)을 빼고, 같은 사용자의 다른 프로세스 환경에서 같은 `ROS_DOMAIN_ID`·`GZ_PARTITION`을 찾거나(ros2 데몬 제외) 127.0.0.1의 D 포트가 쓰이면 시작하지 않습니다. 같은 도메인으로 run.sh 두 개는 `flock`으로 막습니다. 남의 프로세스는 끄지 않고, 겹친 프로세스의 pid·이유·실행 파일 이름만 출력합니다(명령 인자는 출력하지 않음). 끝낼 때는 이 스크립트가 띄운 프로세스 그룹만 정리합니다.
- **격리 변수는 run.sh 환경에:** `ROS_DOMAIN_ID`·`GZ_PARTITION`·포트는 run.sh를 실행하는 프로세스(감싸는 `memory_guard.py ... --` 아래 자식 포함)의 환경 변수로 줍니다. 겹침 판정과 띄우는 노드가 모두 이 값을 씁니다.
- **OUT 보호:** `OUT`이 이미 있고 비어 있지 않으면(숨김 파일·하위 폴더 포함), 폴더가 아니거나 쓸 수 없으면 아무것도 쓰기 전에 거부합니다. `run_args.txt`·`used_*.yaml`·`auto_exit` 기록이 실패해도 실패로 끝냅니다.
- **Nav2 준비 확인 (12-22):** Nav2가 켜지다 멈추는 경우(A 기록, `test/A/시뮬_시험기록.md`)에 출동하지 않도록, `nav_ready.py`가 Nav2 노드 6개의 `get_state`를 직접 물어 모두 `active`이고 `/navigate_to_pose` 서버가 보일 때만 진행합니다. 시한은 Nav2를 띄운 때부터 단조 시계로 `NAV_WAIT`(기본·최대 60 s)이고 늘어나지 않습니다. `nav.log`에 위 6개 노드의 `/change_state` 응답 전송 실패(`failed to send response … (timeout)`)가 보이면 lifecycle manager가 그 응답을 끝없이 기다리므로 시한을 기다리지 않고 실패합니다(`get_state` 등 다른 서비스의 같은 경고는 보지 않음). 확인을 먼저 하고, `STACK_WAIT`는 Nav2를 띄운 때부터 세어 남은 만큼만 더 기다립니다. 실패하면 멈춘 노드·상태와 `nav.log` 단서를 보이고(`$OUT/nav_ready.json`), **Nav2만 끝내고 남은 프로세스가 없는지 확인한 뒤 1회 다시 띄웁니다**(12-30 사용자 승인). 시한은 새로 셉니다. 재시작 사실과 이유는 `run_args.txt`의 `nav_restart=1` 줄에, 두 번째 시도는 `nav_retry.log`·`nav_ready_retry.json`에 남고 첫 로그는 그대로입니다. 두 번째도 실패하면 정리하고 끝내므로 `run.sh`를 처음부터 다시 실행합니다. 임무 DB에 승인이 있거나 DB를 읽지 못할 때, C 수신 한도 문제일 때는 재시작하지 않습니다. C·D·B·bag은 그대로 두지만, 다시 띄우는 동안 `map→odom` TF, `/map`, `mission_watchdog`이 잠시 끊깁니다. **막는 범위:** 이 스크립트의 `auto` 승인과 '준비됨' 안내만 막습니다. 확인하는 동안 C·D는 이미 떠 있으므로 D 화면이나 서비스로 직접 승인하는 것은 막지 못합니다. '준비됨'이 나온 뒤에 조작하세요. 다른 C 설정을 쓰는 시험 도구는 맨 끝에 `--nav-only`를 붙여 Nav2만 확인할 수 있습니다(`python3 tools/demo_front/nav_ready.py <yaml> <nav.log> <nav_ready.json> <단조 시작 시각> 60 --nav-only`). `run.sh`는 쓰지 않습니다. `STACK_WAIT`는 0 이상의 초(예: 25, 2.5)가 아니면 띄우기 전에 거부합니다.
- **C 수신 한도 확인 (12-22, 2 s는 C 임의·B 미합의):** 같은 단계에서 실행 중인 `/mission_node`의 `sim_frame_timeout_ns`(1 s)·`sim_frame_receipt_timeout_ns`(2 s)가 시연 YAML과 같은지 봅니다. 다르면 출동하지 않습니다. 설치된 C가 소스와 다르면 시작할 때 경고하고 `run_args.txt`에 `c_install_vs_src=differs`를 남깁니다(막지는 않음).
- **관측 지연 요약 (12-22):** 끝날 때 `mission.log`에서 `slow_receipt`(1 s를 넘겼지만 한도 안이라 계속함)·`no_receipt`·`input_lost`와 그때의 상태·경과를 모아 출력하고 `$OUT/obs_summary.json`에 남깁니다. 틱 사건 횟수는 최소값입니다(C가 로그 간격을 제한). 판정에는 쓰지 않습니다.
- **D 연결 증거:** 스택을 띄운 뒤 `d_link_check.py`가 D `/api/state`에서 `mock.mission_link`가 정확히 `false`이고 `mission_link`가 `kind=tcp, status=connected, env=gazebo, port=$D_TCP_PORT`인지 봅니다. `shared.mission`(상태, C가 보낸 `value.estop` 등, D 5601a73 #75 형식)은 판정에 쓰지 않고 함께 `$OUT/d_link.json`에 남깁니다. 연결이 확인되지 않으면 `auto`든 손 시연이든 '준비됨'을 출력하지 않고 띄운 것을 정리한 뒤 실패로 끝냅니다.
- **D 입력 = C 텔레메트리 경로 (C 임의, 다른 파트 미합의, `src/robot_mission/TELEMETRY.md`):** D_CONSOLE=1이면 C `telemetry_server`가 A·B 입력 5개(카메라·B 관측·odom·robot_status·stop_reason)를 구독해 127.0.0.1:`$C_TELEMETRY_PORT`로 보내고, D는 어댑터 `telemetry_console`(D `ConsoleNode` 상속, `camera_transport:=compressed`)로 그것만 받습니다. 영상은 그리기 없는 JPEG(최대 15 fps)입니다. D가 A·B를 직접 구독하는 대안 경로(`ros2 run robot_console console_node`)로 되돌아가지 않습니다. 비상 정지는 D가 A에 직접 냅니다(바꾸지 않음). D #75의 `/map` 지도는 텔레메트리 5개에 들지 않고 D가 직접 구독합니다(그대로 둠). `C_TELEMETRY_PORT`는 숫자·1~65535·D 두 포트와 다름을 확인하고, `guard.py`에 `--port`로 함께 넘겨 이미 쓰이면 시작하지 않습니다(guard 자체는 고치지 않음). `run_args.txt`에 `d_route=c_telemetry c_telemetry=127.0.0.1:<포트> camera_transport=compressed ros_fallback=none telemetry_modules=<ok|missing>`와 `t:`·`d:` 명령이 남습니다. 설치본에 `telemetry_server`·`telemetry_console`·`telemetry_image` 중 하나라도 없으면(`telemetry_modules=missing`, 라벨을 그리던 오래된 설치본 방지) 실제 실행은 `colcon build`를 요구하며 거부합니다(DRY_RUN은 기록만). D 임무 연결 확인 뒤 D `/api/state`의 `telemetry`가 `source=c_tcp, connected=true`인지 `D_LINK_WAIT`초까지 보고 `$OUT/telemetry.json`에 남기며, 아니면 '준비됨' 없이 정리하고 실패로 끝냅니다. D_CONSOLE=0이면 텔레메트리 서버·어댑터를 띄우지 않고 그 포트도 보지 않습니다.
- **임무 DB 공유 (12-22, D #90 요청):** 실행마다 새 `$OUT/mission.db`를 쓰고, 같은 절대 경로를 C `db_path`와 D `mission_db_path`에 넘깁니다. `OUT`을 상대 경로로 줘도 절대 경로로 바꿉니다. 경로에 ROS 인자가 다르게 읽는 글자(`: `, ` #`, 줄바꿈 등)가 있거나 DB가 이미 있으면 시작하지 않습니다. '준비됨'·`auto` 전에 `d_inputs_check.py`가 D `/api/history/missions`로 D가 바로 그 DB를 읽는지 확인하고(`$OUT/d_inputs.json`), 아니면(예: 오래된 D 설치본) 정리하고 끝냅니다. `auto`가 끝나면 그 임무가 D 이력에 `completed`로 있는지 다시 봅니다(`$OUT/d_history.json`). 임무는 끝났는데 이력에 없으면 종료 코드 4입니다.
- **고정 CCTV 표시 (선택, `D_CCTV=1`, D-C3 #7, C 임의·D 합의 확정 전):** D가 `/cctv/image_raw`(raw)를 직접 구독해 화면에 보입니다. 로봇 카메라 등 5개 입력은 그대로 C 텔레메트리로만 받습니다. 설정이 적용되지 않으면 '준비됨' 전에 끝내고, 영상만 안 오면 `D_INPUT cctv WARN`으로 알리고 계속합니다. C 임무는 CCTV를 쓰지 않으며 CCTV로 출동하지 않습니다.
- **위험구역 진단 (선택, `ZONES_FILE=<yaml>`, B 협업요청 C-7 #4):** B에 `zones_file`(B_ENTRYPOINT면 `zones.file`)로 넘기고, 별도 프로세스 `zone_watch.py`가 B 관측의 `zone_event`·`zone_id`를 기록만 합니다(`zone_events.jsonl` 진입·이탈, `zone_summary.json` 개수, `zone_watch.log`). **C의 출동·취소·안전 판단에는 쓰이지 않습니다.** 비우면 B 인자는 전과 같습니다. 파일은 설치된 B의 검사로 미리 읽어 보고 틀리면 시작하지 않습니다. 예: `ZONES_FILE=src/robot_perception/config/zones_classroom.yaml`(B 임시 좌표, A 확인 전). 기본 시연의 작업자 자리 (2.4, 2.9)는 이 구역들 밖이라 이벤트가 0건일 수 있습니다.
- **C 시연 카메라 입력 프로필 (C 실험, A 미합의, 선택):** 기본은 A 원본 월드 그대로입니다(`world` 인자를 넘기지 않음, `run_args.txt`에 `camera_profile=original`). `C_DEMO_CAMERA_HZ=20`을 명시할 때만 `python3 tools/demo_front/camera_world.py <저장소>/simulation/examples/classroom/classroom.sdf $OUT/camera.sdf`로 새 월드를 `OUT` 안에 만들고, 그 절대 경로를 A `sim.launch.py`의 기존 `world:=` 인자로 넘깁니다. 바뀌는 것은 `/camera/image_raw` 카메라 update_rate 15→20 한 곳과 메시 상대 경로의 절대 경로화뿐이며(camera_world.py가 확인), A 원본 파일·물리·TF·B·안전 설정과 run.sh의 다른 실행 인자는 그대로입니다. 그 밖의 값(15, `20.0` 등)은 시작 전에 거부하고, 생성이 실패하면 원본으로 되돌아가지 않고 실패로 끝냅니다(`$OUT/camera_world.log`). `run_args.txt`에 `camera_profile=c_demo_camera_20hz`, 원본·생성 월드 경로와 sha256이 남습니다. 리뷰에서 지적된 영상 입력 부족(TF 중단 증거)을 시연에서 따로 시험하기 위한 프로필입니다. D #75의 `/map`은 이 프로필과 관계없이 D가 직접 구독하는 예외입니다.
- **B RELIABLE 어댑터 (선택):** Gazebo raw 영상을 B 기본(BEST_EFFORT) 구독으로 받으면 STALE이 났던 적이 있어, `B_ENTRYPOINT`로 저장소 밖의 B 전용 어댑터(raw 구독만 RELIABLE로 바꾸고 B 노드·기본값은 그대로)를 줄 수 있습니다. 저장소에는 넣지 않았고 B 파트 합의 전입니다(C 임의, 다른 파트 미합의). 비우면 B `perception.launch.py`를 그대로 씁니다.
- **MISSION_CMD:** 셸 문자(`; | & $ \` ( ) { } < > ' " * ? [`)가 있거나 실행 파일이 없으면 시작하지 않습니다. 셸 해석 없이 배열로 실행하고 C와 같은 YAML·인자를 넘깁니다.
- **auto 판정 (`demo_flow.py`, C mission_state 필드 이름은 C 잠정·D 미합의):** approve 전에 이전 mission_id를 고정하고 승인 응답의 ID 하나만 인정합니다. 도착 = 같은 ID, `phase=receipt, point=handover, a_result=success, stop_ns>0`. `swap`은 이 조건을 다시 확인한 뒤에만 합니다. 수령 응답은 `received: mission <ID>,`로 시작해야 합니다. 완료 = 같은 ID, `phase=completed, point=base, received=true, unreceived=false, closed_on_site=false`, recovering 없음, `a_result=success, stop_ns>0`. 다른 ID를 보면 바로 실패합니다. 승인 응답이 없으면 다시 승인하지 않고 종료 코드 2로 끝냅니다.
- **종료 코드:** `auto.py` 0 완료 / 1 실패 / 2 승인 응답 없음. run.sh는 `timeout --foreground --signal=INT --kill-after=15 $AUTO_TIMEOUT`의 종료 코드를 `PIPESTATUS`로 그대로 냅니다(124 = 시간 초과, `RESULT 시간 초과` 기록). `tee`가 실패하면 3, 임무는 끝났지만 D 이력에서 확인되지 않으면 4를 냅니다. 결과는 `run_args.txt`의 `auto_exit=`에도 남습니다.

## 보관함 들르기 (선택, `LOCKER=1`, C 임의, 다른 파트 미합의)

로봇이 승인 뒤 안전모 보관함 (1.80, -3.25, -1.5708)에 먼저 들르고, 사람이 적재를 확인해야 인계점으로 갑니다. Gazebo 시험용이며 기본은 꺼져 있습니다. 켜면 **인계점도 (0.2, 2.9)에서 (-0.40, 2.9)로 바뀝니다**(C 실험값, 미합의. `run.sh`가 인자로 넘기며 YAML과 기본 시연은 그대로). 끄면 C에 넘기는 인자가 전과 같습니다. 켜면 C launch에 이 인자가 없어서 `ros2 run robot_mission mission_node`로 같은 YAML과 인자를 넘깁니다.

**적재 확인은 자동으로 하지 않습니다.** 그래서 `LOCKER=1`은 `auto`와 함께 쓰면 시작 전에 거부합니다.

```bash
# 터미널 1
LOCKER=1 bash tools/demo_front/run.sh

# 터미널 2: '준비됨' 뒤에. source와 ROS_DOMAIN_ID, GZ_PARTITION을 터미널 1과 같게
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=49 GZ_PARTITION=demo_front ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /mission_demo/approve std_srvs/srv/Trigger
python3 test/C/confirm_load.py status             # phase=loading이 될 때까지 다시 확인
ros2 run raspbot_bringup sim_helmet load          # 안전모를 싣는 동작 (A 도구)
python3 test/C/confirm_load.py confirm --mission-id <status의 mission_id> --operator <이름>
# 인계점 도착 뒤. 작업자의 추적 ID가 그대로면 바로 receive, 바뀌었으면 아래 두 줄을 먼저
python3 test/C/confirm_load.py targets            # 지금 보이는 사람과 추적 ID
python3 test/C/confirm_load.py reconfirm --mission-id <mission_id> --track-id <새 ID> --operator <이름>
ros2 service call /mission_demo/receive std_srvs/srv/Trigger
ros2 run raspbot_bringup sim_helmet unload        # 작업자에게 건넨 동작
```

- `confirm`은 `loaded`를 직접 입력해야 보냅니다. 입력 창이 없는 시험 환경에서는 적재를 확인한 뒤 `--loaded`를 붙입니다. 적재 대기가 아니면 보내지 않습니다.
- **인계점 (-0.40, 2.9)는 시연용 명목 위치입니다.** 작업자 (2.4, 2.9)와 2.8 m 떨어져 있어 **실제로 손으로 건네는 거리가 아닙니다.** B가 머리까지 보게 하려고 물러난 자리입니다.
- 도구가 `응답 없음`으로 끝나면 바로 다시 보내지 말고 `status`부터 봅니다. `loaded`가 true이거나 `target`이 새 ID면 이미 처리된 것입니다. 아직 대기 중일 때만 출력된 `--request-id`를 붙여 다시 보냅니다.
- `ambiguous_target`으로 거부되면 방금(약 3 s 안) 놓친 사람이 관측에 남아 있을 수 있습니다. 몇 초 뒤 새 요청으로 다시 합니다.
- 확인은 보관함에서 멈춘 뒤 120 s(시뮬 시각, C 임의) 안에 해야 합니다. 넘으면 미수령으로 대기점에 돌아가고 자동으로 다시 출동하지 않습니다.
- **작업자의 추적 ID가 바뀌었을 때:** 보관함에 다녀오는 동안 작업자가 시야를 벗어나면 B가 새 ID를 줄 수 있습니다. C는 ID를 저절로 바꾸지 않습니다. 운영자가 같은 작업자인지 눈으로 확인하고 `reconfirm`에 새 ID를 직접 적어야 합니다. 같은 카메라·세션에서 확정 미착용자가 정확히 1명일 때만 받고, 다른 사람이 함께 보이면 대개 거부합니다. 재확인은 수령이 아니며, 그 뒤 새 관측이 와야 `receive`를 받습니다.
- **재확인 전에 `swap.py`를 쓰지 마세요.** 착용 모델로 바꾸면 확정 미착용자가 없어 재확인이 거부됩니다.
- D 화면에는 아직 적재 확인 버튼이 없습니다. 도구는 ROS 토픽을 쓰므로 D 화면이 연결돼 있어도 됩니다. D가 없을 때는 `--via tcp`로 D와 같은 TCP 경로를 시험할 수 있습니다.
- `sim_helmet`은 보이는 모형만 붙입니다. C는 모형이 실제로 붙었는지 확인하지 않습니다.

**Gazebo 결과 (12-22, 실제 B, 화면 없음, 각 1회)**

| 인계점 | 결과 |
|---|---|
| 1차 (0.2, 2.9) | **수령 못 함.** 보관함 적재 확인까지는 됐으나, 도착 뒤 B가 미착용 작업자를 착용(`WORN`)으로 확정해 재확인이 `confirmed_state`로 거부됨. 운영자가 미수령 복귀시켜 `unreceived`로 끝남. 머리 윗부분이 화면에서 잘린 탓으로 추정. 종료할 때 D 프로세스가 세그폴트, B는 끝나지 않아 강제 종료(원인 미확인) |
| 2차 (-0.40, 2.9), 격리 사본 설정 | **완료.** 승인부터 복귀까지 192.8 s. 추적 ID가 1에서 10으로 바뀌어 운영자가 재확인하고, `swap.py` 뒤 수령해 `completed` |
| 3차 (-0.40, 2.9), 저장소의 `LOCKER=1` 그대로 | **완료.** 승인부터 복귀까지 234.3 s. 보관함으로 가던 중 Nav2 내부 응답 시간 초과로 이동이 `ABORTED`됨 → 운영자 `resume` → 적재 확인 → 추적 ID 1 → 7 재확인 → 수령 → `completed` |

3회 중 2회 완료했고, (-0.40, 2.9)에서는 2회 모두 완료했습니다. 횟수가 적어 반복성은 모릅니다. 120 s 초과 복귀와 자동 출동은 12-24에 Gazebo에서 확인했습니다([기록](../../docs/parts/C_임무_운영_통합/작업계획_및_진행기록.md#1224-최신-main-재시험과-c-수정-gazebo-모의)).

- **이동이 중단되면(`phase=operator_wait`, `reason=goal_aborted`):** 로봇이 멈춘 것을 확인하고 `ros2 service call /mission_demo/resume std_srvs/srv/Trigger`를 부릅니다. 적재 확인 전이면 보관함으로 다시 갑니다. 같은 지점의 중단 뒤 재개는 1번만 받습니다.
- **재개하면 `status`의 `reason`은 비워집니다(12-24 수정).** 멈췄던 이유는 임무 DB `dispatch_log`의 `waited_for`에 남습니다.

## 그 밖

- 손으로 시연할 때는 도착 뒤, 수령 전에 `python3 tools/demo_front/swap.py`로 작업자를 착용 모델로 바꿉니다(`off`를 붙이면 되돌림). 그 터미널에도 `source /opt/ros/jazzy/setup.bash && source install/setup.bash`와 같은 `ROS_DOMAIN_ID`·`GZ_PARTITION`이 필요합니다.
- `BAG=1`을 붙이면 B 관측·C 임무 상태·TF·odom을 `bag`으로 남깁니다.
- 같은 터미널의 `Ctrl+C`로 끝냅니다. 기동·준비 확인 중에 눌러도 '준비됨'이나 승인으로 넘어가지 않고 정리한 뒤 종료 코드 130으로 끝납니다(12-22 수정).
- A·B·C·D 파일은 바꾸지 않습니다.
- **알려진 문제:** 시스템 시각이 뒤로 가는 PC에서는 A `robot_status`가 끊겨 C가 `robot_state_lost`로 잠글 수 있습니다(B 협업요청 A-2 #5). 잠기면 로봇 정지를 확인하고 `recover`.
- B 원본 `health.min_rate_hz`(5)를 그대로 씁니다. 화면을 켜거나 시뮬이 느리면 B가 STALE이 되어 승인이 거부될 수 있습니다(12-19까지는 2로 낮춘 사본을 썼음).
- 12-19 화면 켠 실행에서 승인→수령→복귀를 1회 완료했습니다(그때는 사본 YAML, A `robot_status` 임시 수정 상태).
- **12-21 구 경로 실행 결과 (D가 A·B를 직접 구독하던 C 텔레메트리 도입 전 경로, `auto swap`, 화면 없음):** `auto_exit=0`, `RESULT 복귀 완료`. 같은 mission_id로 승인 0.4 s → 도착(receipt) 15.0 s → 착용 모델로 바꿈 19.8 s → 수령 27.8 s → 복귀 completed 51.3 s. D 연결 `kind=tcp, status=connected, env=gazebo`. 설정: C `mission.gazebo_demo.yaml`, B 설치 원본 `perception.yaml`(src와 sha256 같음), `use_fake_b=false`, `mission_watchdog:=true`, 격리 도메인·파티션·포트, B는 `B_ENTRYPOINT` 외부 RELIABLE 어댑터. B 로그에 STALE(1.5 Hz < 5.0 Hz) 1회 뒤 바로 CAMERA_OK 복귀, 종료 정리 중 rclpy `take_message` 예외 1건(원인 미확인). OUT 보호·D mock 확인·연결 실패 처리·C 텔레메트리 경로 수정 **전** 스크립트입니다. 1회 실행입니다.
- **12-21 최신 경로 실행 결과 (C 텔레메트리 TCP → D 어댑터, `auto swap`, 화면 없음, 각 1회):** 영상은 D HTTP에서 받은 새 프레임(200 응답)을 기준으로 셌고, 브라우저 화면은 측정하지 않았습니다. 두 실행 모두 B는 `B_ENTRYPOINT` 외부 RELIABLE 어댑터, D 텔레메트리 `source=c_tcp, connected=true`(끊김 0, 버림 0), D `mock.mission_link=false`입니다.

  | 카메라 프로필 | 결과 | D 새 프레임 | 영상 공백 | 시뮬 RTF |
  |---|---|---|---|---|
  | 기본 (`C_DEMO_CAMERA_HZ` 비움, A 원본 15 Hz) | **실패** `auto_exit=1`, 12.4 s `RESULT 도착 전 중단` (`phase=operator_wait, a_result=aborted, reason=goal_aborted`). Nav2 controller 로그: `Lookup would require extrapolation into the future. Requested time 53.006000 but the latest data is at time 53.004000` (odom→map TF 2 ms 부족) 뒤 `follow_path` 중단 | 560장 / 45.68 s = 전체 12.24 FPS (가장 긴 안정 구간 12.98) | 3.67 s 1회 | 전체 0.775 |
  | `C_DEMO_CAMERA_HZ=20` (C 실험, A 미합의) | **성공** `auto_exit=0`, 승인 0.5 s → 도착 15.0 s → 착용 바꿈 19.8 s → 수령 27.9 s → 복귀 completed 51.6 s, `RESULT 복귀 완료` | 1168장 / 85.65 s = 전체 평균 13.63 FPS, 가장 긴 안정 구간 14.96 FPS (10 s 구간 14.88~15.00) | 3.6 s 2회 | 전체 0.783 |

  두 실행 모두 영상 공백 동안 시뮬 시계도 거의 멈췄습니다(약 4 s 동안 sim 0.4~0.6 s). 각 1회라서, 20 Hz 프로필이 위 TF 중단을 막았다거나 성공의 원인이라고 판단할 근거는 없습니다. 반복성도 확인하지 않았습니다.
- 로그 기본 위치는 홈 아래 `ppe_runs/demo_front/<시각>`(git 밖), `OUT`으로 바꿀 수 있습니다.
