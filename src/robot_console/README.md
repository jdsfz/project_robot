# robot_console (D 관제 화면)

운영자가 로봇과 임무 상태를 보고, 출동 승인·취소 같은 **요청**을 C(임무·통합)에 보내는 웹 관제 화면입니다.
화면 배치는 F안(왼쪽 확인 필요 · 가운데 로봇 카드·큰 화면·임무 단계·입력 표 · 오른쪽 선택 로봇 상세)입니다. 가운데 큰 화면은 기본이 선택 로봇의 탑재 카메라이고, 지도는 그 오른쪽 위 작은 상자(미니맵)입니다. 작은 상자를 누르거나 Enter·Space를 누르면 지도가 커지고 카메라가 작은 상자로 들어가며, 작은 카메라를 다시 누르면 되돌아갑니다. 지도 필터·3D/평면 조작은 지도가 클 때만 보입니다. 어느 쪽이 큰지는 화면(브라우저)이 기억합니다. 서버 값·API는 그대로입니다. 모든 로봇 값은 로봇 ID로 나눕니다.
C의 관제 연동 계약이 아직 없어서, C 응답은 모의(mock)로 만들고 화면에 「모의」라고 표시합니다.

## 화면 규칙

`변경사항.md` 2~4장과 C 상세설계서 §7의 D 규칙을 따릅니다.

- **요청은 C에만 보냅니다.** D는 A(주행)에 직접 명령하지 않습니다. 버튼을 눌러도 즉시 실행되는 것이 아니라 요청이 하나 생깁니다.
  - **예외 하나: 비상 정지 켬·해제만** C를 거치지 않고 A의 `{접두어}/safety/estop`(`std_msgs/Bool`)에 바로 보냅니다(사용자 결정 12-21, A 요청). 이동·취소 등 다른 명령은 이 예외에 들지 않습니다.
- **요청은 3단계로 표시합니다.** 요청함 → C 처리(수락 또는 거부와 사유) → A 확인(실행 결과).
  - 기한 안에 C나 A의 응답이 없으면 "확인 안 됨 (C 무응답)" 또는 "확인 안 됨 (A 무응답)"으로 표시합니다. 완료로 바꾸지 않습니다.
  - 기한이 지난 뒤 응답이 오면 반영하되, "늦은 응답"으로 함께 표시합니다.
  - A 결과는 C가 수락한 요청에만 반영합니다.
- **취소 버튼은 비상 정지가 아닙니다.** 버튼 바로 아래와 확인 창에 항상 안내합니다. 비상 정지는 A의 안전 감시(`safety_monitor`)가 담당합니다.「비상 시에는 화면 위 비상 정지 버튼」을 함께 안내합니다.
- **비상 정지 버튼(머리줄은 전체, 로봇 2대 이상이면 로봇별 버튼 추가)** — 정지 자체는 A의 안전 감시가 하고, D는 `estop` 값을 낼 뿐입니다.
  - 「켬」은 확인 없이 한 번 눌러 바로 True를 내고(HTTP 요청 처리 안에서), 켠 동안 노드 타이머가 1 s마다 True를 다시 냅니다(브라우저가 끊겨도 계속. A가 재시작하면 estop이 False로 돌아가기 때문). 「해제」는 확인 창을 거쳐 False를 한 번만 내고 반복을 멈춥니다. 다른 곳(estop_key·명령줄)에서 켠 것은 D가 계속 풀지 않습니다. 노드 시작·종료 때는 아무것도 내지 않습니다.
  - 머리줄 버튼은 설정된 모든 로봇의 토픽에 같은 값을 냅니다. C 연결 상태와 무관합니다.
  - **로봇별 정지·해제(작업 31, 사용자 결정 12-28 오후).** 로봇이 2대 이상이면 왼쪽 로봇 카드마다 그 로봇 이름이 붙은 「R2 정지」·「R2 해제」가 있고, 머리줄 버튼은 「전체 비상 정지 켬」·「전체 비상 정지 해제」로 적힙니다. 로봇이 1대면 로봇별 버튼·줄이 없고 화면은 전과 같습니다.
    - 로봇별 「정지」는 그 로봇의 `{접두어}/safety/estop`에만 True를 바로 내고 1 s마다 그 로봇에만 다시 냅니다. 로봇별 「해제」는 확인 창(대상 로봇 이름, 「다른 곳에서 켠 비상 정지도 이 해제로 풀릴 수 있습니다」)을 거쳐 그 로봇에만 False를 한 번 내고 그 로봇의 반복을 멈춥니다. 다른 로봇에는 아무것도 내지 않습니다.
    - 일부만 켠 뒤 「전체 켬」을 누르면 모든 로봇에 True를 내고 반복합니다. 이미 켜 둔 로봇의 켠 시각은 바뀌지 않습니다. 「전체 해제」는 D가 켜지 않은 로봇에도 False를 한 번씩 냅니다(확인 창에 「관제가 켜지 않은 R1에도 해제를 보냅니다」로 적힘).
    - 확인 판정은 로봇별입니다. 그 로봇을 켠 시각부터 그 로봇의 stop_reason 기한 안에 그 로봇이 비상 정지를 알리는지 봅니다(단조 시계). 카드 아래 줄에 「관제 — 보낸 것」과 「로봇 — 알린 정지 사유·판정」을 나눠 적고, 머리줄에는 「R2에만 켬을 보내는 중」처럼 일부만 켠 상태와 어느 로봇이 어떤 판정인지 적습니다. 한 대라도 「확인 안 됨」이거나 D가 켜지 않았는데 비상 정지 중이면 머리줄과 그 로봇 줄이 빨간 배경이 됩니다.
  - 상태는 「D가 보낸 것」과 「A 확인(`/safety/stop_reason`)」을 나눠 보입니다. D가 켬을 보냈는데 stop_reason 기한 안에 A가 비상 정지로 바뀌지 않으면 「A 확인 안 됨」입니다. D가 켠 것이 아닌 비상 정지도 「비상 정지 중 (D가 켠 것 아님)」으로 보입니다.
  - 켬·해제는 요청 이력 맨 위 「비상 정지 기록」에 남습니다(C 요청 3단계가 아님). 로봇이 2대 이상이면 줄마다 「대상 R2」·「대상 전체(2대)」가 붙습니다. `POST /api/estop`, `/api/state`의 `estop` 키(아래 「HTTP API」).
- **입력마다 마지막 수신 시각을 보여 줍니다.** 기한이 지나면 "단절"로 바꾸고, 마지막 값은 흐리게 남겨서 현재값처럼 보이지 않게 합니다. 한 번도 받지 않은 입력은 "수신 전"입니다.
- **확인 필요** 목록은 서버가 만듭니다: C 출동 보류(운영자 승인 대기), 확인 안 된 요청, A 확인 대기 요청, 단절 입력. 원인이 풀리면 사라집니다. 한 번도 받지 않은 입력(수신 전)은 단절이 아니므로 넣지 않습니다.
- **배정 로봇은 C 값만 표시합니다.** C가 주지 않으면 「제공 안 됨」입니다. 로봇이 1대여도 D가 배정을 추정하지 않습니다.
- 버튼은 오른쪽에서 고른 로봇을 대상으로 하고 문구에 로봇 이름이 들어갑니다(「R1 취소 요청」). 자동 모드 켜기·끄기는 전체 대상입니다. 확인 창이 열린 채 선택 로봇이 바뀌면 창을 닫습니다.
- 셀 수 없는 값은 0으로 쓰지 않고 「수신 전」「제공 안 됨」으로 씁니다.
- 관제 서버(이 노드)와 브라우저의 연결이 끊기면 화면 전체를 흐리게 하고 "관제 서버 연결 끊김"을 표시합니다.

## 실행

    source /opt/ros/jazzy/setup.bash
    cd ~/project_robot
    colcon build --packages-up-to robot_console
    source install/setup.bash
    ros2 launch robot_console console.launch.py

브라우저에서 http://127.0.0.1:8080/ 을 엽니다. WSL에서 실행해도 Windows 브라우저에서 같은 주소로 열립니다.

launch 인자는 다음과 같습니다.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `fake_observations` | `true` | B의 `fake_observation_publisher`를 함께 실행 |
| `scenario` | `demo` | 가짜 관측 시나리오 (`demo`, `static`) |
| `mock_mode` | `normal` | 모의 C 응답 방식 (아래 표) |
| `use_sim_time` | `false` | Gazebo와 함께 쓸 때 `true` |
| `camera_transport` | 안 주면 `console.yaml` 값(`raw`) | 탑재 카메라 수신 방식. `raw`(`/camera/image_raw`) 또는 `compressed`(`/camera/image_raw/compressed`, 실물 Pi). 다른 값이면 노드가 시작하지 않음 (작업 27) |
| `mission_link` | 안 주면 `console.yaml` 값(`mock`) | 임무 연결. `mock`(모의) 또는 `tcp`(임무 서버, 주소는 `console.yaml`의 `mission_tcp_host`·`mission_tcp_port`) (작업 27) |
`camera_transport`·`mission_link`와 아래 로봇 목록 세 인자는 **준 경우에만** 노드에 넘깁니다(작업 30). 안 주면 `config/console.yaml`의 같은 이름 값이 쓰이므로, yaml만 고쳐도 launch 실행에 반영됩니다. 괄호 안은 저장소 `console.yaml`의 지금 값입니다. 나머지 인자(`fake_observations`·`scenario`·`mock_mode`·`use_sim_time`)는 전과 같이 표의 기본값이 항상 넘어갑니다.

| `mock_mode` | 동작 | 확인할 화면 |
|---|---|---|
| `normal` | C 수락 0.5초 뒤, A 확인 1.5초 뒤 | 3단계가 차례로 완료 |
| `c_reject` | C가 거부 | 거부 사유 표시 |
| `c_silent` | C 무응답 | 3초 뒤 "확인 안 됨 (C 무응답)" |
| `a_silent` | C 수락 후 A 무응답 | 10초 뒤 "확인 안 됨 (A 무응답)" |
| `a_fail` | A 실행 실패 | 실패 사유 표시 |

모의 C는 C의 임무 규칙을 흉내 내지 않습니다. 화면이 응답 순서와 기한을 바르게 표시하는지 확인하는 용도입니다.
Gazebo 영상과 위치까지 보려면 다른 터미널에서 `raspbot_bringup`의 `sim.launch.py`를 실행합니다.

### 로봇 목록

`robots`·`robot_names`·`robot_prefixes`는 같은 길이·같은 순서의 목록입니다. 기본은 1대(`r1`, 표시 이름 `R1`, 접두어 없음 = 지금 토픽)입니다.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `robots` | 안 주면 `console.yaml` 값(`[r1]`) | 로봇 ID 목록 |
| `robot_names` | 안 주면 `console.yaml` 값(`[R1]`) | 화면에 보일 이름 목록 |
| `robot_prefixes` | 안 주면 `console.yaml` 값(`['']`) | 로봇별 토픽 접두어 목록. 빈 값이면 접두어 없는 토픽(`/odom` 등) |

ID는 영문 소문자로 시작하고, 접두어는 비우거나 `/이름` 꼴이며 서로 달라야 합니다. 길이가 다르거나 이 규칙을 어기면 launch가 고쳐 주지 않고 노드가 사유를 로그에 남기고 시작하지 않습니다(이때 노드 프로세스는 1로 끝나지만 `ros2 launch` 자체는 0으로 끝납니다).

값은 한 대여도 대괄호로 묶은 문자열 목록으로 씁니다. `robots:=r1`처럼 목록이 아니거나 `robot_names:=[1,2]`처럼 문자열 목록이 아니면 고쳐서 받지 않고, 어느 인자가 틀렸는지와 형식 예를 담은 사유로 끝납니다(작업 30). launch 실행은 노드를 띄우기 전에 launch가 이 사유를 내고 1로 끝나고, `ros2 run … -p robots:=r1`처럼 노드를 직접 띄우면 노드가 같은 사유를 로그에 남기고 1로 끝납니다.

    robots='r1': 대괄호로 묶은 문자열 목록이어야 합니다 (예: robots:=[r1,r2], 한 대여도 대괄호를 씁니다)
 로봇 namespace 규칙은 팀 합의 전 잠정값입니다.

`ros2 launch`에 이 세 인자를 주면 그 값이 `config/console.yaml`의 같은 이름 값보다 뒤에 적용됩니다. 안 주면 넘기지 않으므로 `console.yaml`의 로봇 목록이 그대로 쓰입니다(작업 30. 그 전에는 안 줘도 1대 기본값이 넘어가 yaml 값이 가려졌습니다). 세 목록은 길이가 같아야 하므로, 일부만 주면 나머지는 yaml 값과 맞아야 합니다.

### 로봇 2대 실행 (작업 29)

    ros2 launch robot_console console.launch.py fake_observations:=false \
      robots:=[r1,r2] robot_names:=[R1,R2] robot_prefixes:=[/r1,/r2]

**확인 수준: PC 모의로 확인(12-28), 실물 미확인.** 다른 터미널에서 같은 `ROS_DOMAIN_ID`로 주행 쪽 모의 로봇 두 대(`ros2 launch raspbot_bringup real.launch.py mock:=true namespace:=r1 battery:=80.0`, `namespace:=r2`도 같게)를 띄워 확인했습니다. 두 로봇의 위치·상태·배터리·정지 사유가 따로 들어왔고, 카메라는 모의 로봇이 내지 않아 「수신 전」이었습니다.

- 로봇마다 `{접두어}/camera/image_raw`·`{접두어}/odom`·`{접두어}/robot/status`·`{접두어}/safety/stop_reason`을 구독합니다. 인식 결과(`/perception/observations`)·지도(`/map`)는 접두어 없는 공통 입력 하나입니다.
- **`fake_observations:=false`를 붙입니다.** 가짜 관측 노드는 접두어 없는 `/perception/observations` 하나에만 내고 로봇 수와 관계없이 같은 가짜 대상을 냅니다. 로봇 2대 실행에서 빼지 않으면(기본 `true`) 공통 「인식 결과」에 가짜 대상이 그대로 보입니다(12-28 확인).
- **머리줄의 「전체 비상 정지」 버튼은 설정된 모든 로봇의 `{접두어}/safety/estop`에 같은 값을 냅니다.** 위 예에서는 `/r1/safety/estop`과 `/r2/safety/estop` 둘 다입니다. **로봇을 골라 정지·해제할 수도 있습니다(작업 31, 사용자 결정 12-28 오후).** 로봇 카드 아래의 「R2 정지」·「R2 해제」는 `/r2/safety/estop`에만 냅니다. 모의 로봇 2대로 확인했습니다(12-28, 실물 미확인): R2만 켜면 `/r2/…`에만 True가 반복되고 `/r1/…`에는 아무것도 나가지 않았습니다.
- 같은 자리(둘 다 odom 원점 등)에 있는 로봇은 지도 표식이 겹칩니다. 표식 위치는 받은 값 그대로 두고, 크게 본 지도에서는 이름표를 위로 쌓아 둘 다 보이게 하며 작은 지도 창에는 아래쪽에 「겹쳐 보임 R1 R2」를 적습니다(작업 30). 이름표가 겹칠 만큼만 가까워도 나오는 표시라 같은 위치라고 단정하지 않도록 「같은 자리」에서 문구를 바꿨습니다(작업 32). 떨어져 있으면 전과 같이 각자 표식에 이름표가 붙습니다.
- 노드를 직접 띄울 때는 `ros2 run robot_console console_node --ros-args --params-file install/robot_console/share/robot_console/config/console.yaml -p "robots:=[r1,r2]" -p "robot_names:=[R1,R2]" -p "robot_prefixes:=[/r1,/r2]"`처럼 같은 값을 파라미터로 줍니다.

설정값(포트, 단절 기한, 응답 기한)은 `config/console.yaml`에 있습니다. 기한 값은 모두 팀 합의 전 잠정값입니다.

## 실물(Pi) 연결 (작업 27)

**확인 수준: PC 모의로 확인, 실물 미확인.** 아래 명령과 화면 값은 12-23에 PC 한 대에서 실물과 같은 조건(`raspbot_bringup real.launch.py mock:=true` + 640×480 JPEG 30 Hz·RELIABLE·깊이 100 시험 발행기, Gazebo·임무 서버·인식 노드·배터리 노드 없음)으로 돌려 확인한 것입니다. Pi를 실제로 연결한 결과가 아닙니다. Pi 쪽 실행 명령(카메라 포함)은 주행 쪽 문서를 따르며 여기서는 돌려 보지 않았습니다.

### 실행

PC(관제)와 Pi(로봇)의 `ROS_DOMAIN_ID`가 같아야 합니다. PC 모의 확인에서는 다른 실행과 섞이지 않게 격리 값 77을 썼습니다(실물에서는 Pi와 같은 값으로 바꿉니다).

    export ROS_DOMAIN_ID=77
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    ros2 launch robot_console console.launch.py fake_observations:=false camera_transport:=compressed

- `camera_transport:=compressed`: 실물 카메라는 압축 영상(`/camera/image_raw/compressed`)만 Wi-Fi로 받을 수 있습니다. 인자를 빼면 `console.yaml`의 값(저장소 기본 `raw`)대로 비압축 토픽을 구독해 카메라가 「수신 전」으로 남습니다. 실물 전용 PC라면 `console.yaml`의 `camera_transport`를 `compressed`로 바꿔 두고 인자를 빼도 됩니다(작업 30).
- `fake_observations:=false`: 가짜 인식 결과를 띄우지 않습니다(띄우면 실물 화면에 가짜 대상이 섞임).
- 임무 서버 없이 띄우면 임무 칸은 **모의** 값이고 화면에 「모의」라고 표시됩니다. 모의 임무를 빼려면 `mission_link:=tcp`를 덧붙입니다(또는 `console.yaml`의 `mission_link`를 `tcp`로). 임무 서버가 없으면 임무 서버 줄이 「수신 전 · 다시 접속 중」입니다.
- PC 모의에서 로봇 쪽은 다른 터미널에서 같은 `ROS_DOMAIN_ID`로 `ros2 launch raspbot_bringup real.launch.py mock:=true`(모터 없이)와 시험 발행기를 띄웠습니다.

### 연결 전 확인 순서

같은 터미널 설정(`ROS_DOMAIN_ID` 포함)에서 차례로 봅니다. 여기서 안 보이면 관제 화면도 「수신 전」입니다(화면 문제가 아니라 PC까지 토픽이 오지 않는 것).

1. `ros2 topic list` 에 `/odom`, `/robot/status`, `/safety/stop_reason`, `/camera/image_raw/compressed` 가 보이는지.
2. 토픽마다 `ros2 topic hz <토픽>` 으로 실제로 오는지. PC 모의에서 잰 값:

   | 토픽 | PC 모의 측정 |
   |---|---|
   | `/odom` | 20.0 Hz |
   | `/robot/status` | 5.0 Hz |
   | `/safety/stop_reason` | 20.0 Hz |
   | `/camera/image_raw/compressed` | 30.0 Hz (시험 발행기) |

3. 관제를 띄우고 화면 아래 「입력 연결」 표를 봅니다.

WSL2에서는 Pi 토픽이 PC에서 보이지 않은 사례가 있습니다(주행 쪽 12-22 기록, 원인 미확정). 1번에서 목록이 비면 화면이 아니라 네트워크 쪽을 먼저 봅니다.

### 입력별로 화면에 보여야 하는 것 (PC 모의로 확인, 실물 미확인)

| 입력 | 토픽 | 「입력 연결」 표 | 그 밖에 보이는 곳 |
|---|---|---|---|
| 위치·속도 | `/odom` | 위치 ● 0.0s | 로봇 카드 「위치 x, y · 각도」, 오른쪽 속도. 지도가 없어 「odom 기준 — 지도 아님」 |
| 로봇 상태 | `/robot/status` | 상태 ● 0.1s | 로봇 카드 「상태 대기」. 실물에는 위치 추정이 없어 「위치 무효 (로봇)」 |
| 카메라 | `/camera/image_raw/compressed` | 카메라 ● 0.0s | 가운데 영상, 왼쪽 위 「압축 jpeg · 해상도 정보 없음」, 영상 아래 「화면 N fps · 수신 30.0 Hz」 |
| 배터리 | `/robot/status` 안의 값 | 배터리 ● 0.1s | 오른쪽 배터리 칸 「로봇 모름」(아래 「아직 값이 없는 입력」) |
| 정지 사유 | `/safety/stop_reason` | 정지 사유 ● 0.0s | 머리줄 「로봇 정지 사유: 없음」, 로봇 카드 |
| 공통 입력 | — | 임무 서버 「● 모의」(또는 `mission_link:=tcp`면 「수신 전 · 다시 접속 중」), 인식 결과·지도·오류 「— 수신 전」, CCTV·CCTV 인식 결과 「꺼짐 (설정 없음)」 | 「확인 필요」는 비어 있음 |

영상(PC 모의 측정): 서버가 받은 프레임을 화면과 같은 방식으로 175초 받았을 때 30.0장/초, 건너뜀 0, 100 ms 넘는 공백 0. 브라우저 화면은 60초에 서버 프레임 1985장 중 1973장을 그렸습니다(11장을 한 번 건너뜀). `console_node` CPU는 한 코어의 약 5%입니다. 받은 JPEG는 다시 인코딩하지 않고 그대로 브라우저에 줍니다.

### 「수신 전」과 「단절」

- **수신 전**: 노드를 띄운 뒤 그 입력을 **한 번도 받지 못한 것**입니다. 발행하는 쪽이 없거나(실물에 아직 없는 입력), 토픽이 PC까지 오지 않거나, 설정(토픽 이름·`camera_transport`·`ROS_DOMAIN_ID`)이 맞지 않는 경우입니다. 「확인 필요」 목록에 올리지 않습니다. 볼 곳: 위 「연결 전 확인 순서」 1·2번.
- **단절**: 받다가 **기한(「입력」 표의 초)을 넘겨 끊긴 것**입니다. 마지막 값을 흐리게 남기고 「확인 필요」에 「입력 끊김」으로 올립니다. 볼 곳: 그 토픽의 `ros2 topic hz`(발행이 멈췄는지), 로봇 쪽 실행 창, 네트워크.
- 입력마다 따로 판정합니다. PC 모의에서 카메라 발행기만 멈추면 카메라만 「⨯ 단절」이 되고 나머지 넷은 그대로였으며, 로봇 쪽 실행만 멈추면 위치·상태·배터리·정지 사유 넷만 단절이 되고 카메라는 그대로였습니다.

### 아직 값이 없는 입력

| 입력 | 실물 조건에서 보이는 것 | 이유 |
|---|---|---|
| 배터리 | 「로봇 모름」, 입력 표는 ●(수신 중) | 실물에 배터리 값을 내는 노드가 아직 없어 로봇 상태 메시지가 「모름」으로 옵니다. 메시지 자체는 오고 있으므로 「수신 전」이 아니라 로봇이 모른다고 알린 값으로 보입니다 |
| 인식 결과 | 수신 전 | 인식 노드를 띄우지 않으면 발행이 없음 |
| 지도 | 수신 전, 지도 칸은 odom 기준 | 지도 서버 없음 |
| 임무 | 「모의」 또는 `mission_link:=tcp`에서 「수신 전」 | 임무 서버 없음 |
| CCTV·CCTV 인식 결과 | 꺼짐 (설정 없음) | 이번 범위 아님 |
| 오류 | 수신 전 | 계약 없음 |

## 입력

로봇 입력은 로봇마다 따로 판정합니다(`{접두어}`는 그 로봇의 `robot_prefixes` 값).

| 구분 | 항목 | 토픽 | 단절 기한(초) |
|---|---|---|---|
| 로봇 | 위치·속도 | `{접두어}/odom` (`nav_msgs/Odometry`, 속도는 twist 값) | 1.0 |
| 로봇 | 카메라 | `{접두어}/camera/image_raw` (`sensor_msgs/Image`) | 2.0 |
| 로봇 | 정지 사유 | `{접두어}/safety/stop_reason` (`std_msgs/UInt8`) | 1.0 |
| 로봇 | 로봇 상태, 배터리 | A `/robot/status` (RobotStatus v0.1) 한 메시지로 둘 다 기록, 기한 2초 | 안 오면 "수신 전", 2초 넘으면 "단절" |
| 공통 | B 관측 | `/perception/observations` (`TargetObservationArray`) | 2.0 |
| 공통 | 임무 | 모의 C 연결 | 2.0 |
| 공통 | 지도 | `/map` (`nav_msgs/OccupancyGrid`, 파라미터 `map_topic`) | 기한 없음(래치 토픽) |
| 공통 | CCTV | 설정 `cctv_topic`(기본 빈 값, 접두어 없음). `cctv_transport`: `raw`(`sensor_msgs/Image`)·`compressed`(`CompressedImage`) | 2.0 s. 설정이 없으면 「꺼짐」(단절 아님), 켰는데 받은 적 없으면 「수신 전」 |
| 공통 | 오류 | 아직 제공되지 않음 | 항상 "수신 전" |

지도(`/map`, Nav2 `map_server`)는 RELIABLE·TRANSIENT_LOCAL·깊이 1로 구독해 늦게 떠도 받습니다(작업 17). 래치 토픽이라 다시 안 올 수 있으므로 **시간이 지났다고 단절로 바꾸지 않고**, 받은 시각·크기·해상도를 보입니다(발행자 수가 0이면 그 사실만 덧붙임). 서버는 `/api/state`에 지도 메타(`seq`·`frame_id`·크기·해상도·원점)만 싣고, 그림은 `GET /api/map.png?seq=N`(PNG, 번호당 한 번 변환·캐시)으로 따로 줍니다. 값 매핑은 0~64 빈 곳(밝게), 65 이상 장애물(어둡게), -1 미지(회색)이며 보간·추정은 하지 않습니다. 지도를 받았으면 지도 칸은 지도의 `frame_id`(map) 기준이고, 로봇은 `/robot/status`의 `pose_valid=true`인 `pose`만 그립니다(위치 무효면 지도 위에 그리지 않고 문구로 알림, odom 값은 섞지 않음). 같은 프레임의 인식 결과·목표를 지도 위에 그립니다. 지도를 못 받았으면 odom 좌표를 그대로 그리고 「odom 기준 — 지도 아님」이라고 표시하며, 프레임이 다른 인식 결과 위치는 겹쳐 그리지 않고 개수만 알립니다.

B 관측은 1차 범위에 따라 안전모 상태만 표시합니다.

## 카메라 15 fps (작업 15, C-D2)

C의 「C-D2. 관제 화면 카메라 15 fps」 제안(`docs/parts/C_임무_운영_통합/협업요청.md`)을 **D 수용 12-21** 하고, C의 로컬 코드가 저장소에 없어 표의 이름·동작을 명세로 삼아 D가 새로 구현했습니다.

- 파라미터(`config/console.yaml`): `camera_reliability`(`auto` 기본·`reliable`·`best_effort`, 깊이 1. `auto`는 reliable로 구독하다 발행 QoS가 맞지 않으면 best_effort로 다시 구독하고 경고 로그), `camera_wait_sec`(기본 1.0 s, 0 이하이거나 `http_body_read_timeout` 이상이면 노드가 시작하지 않음). 모르는 값이면 시작을 거부합니다.
- 로봇마다 받은 프레임에 번호(1부터)를 붙이고, JPEG 변환은 프레임당 한 번만 합니다(브라우저가 여럿이어도 다시 변환하지 않음).
- 화면은 영상 요청을 상태 조회(0.5 s)와 따로 하나씩 반복합니다(`after` = 받은 `X-Frame-Seq`). 숨겨진 탭에서는 멈추고, 오류면 1 s 쉬었다 다시 합니다. 카메라 아래에 `화면 N fps · 수신 M Hz`(최근 3 s 평균)를 보입니다. 수신 Hz는 `/api/state`의 카메라 입력 `rx_hz`(키 추가)이고, 콘솔에서 `cameraStats()`로도 볼 수 있습니다.
- 화면 fps의 상한은 발행·전송 주기입니다. Gazebo 카메라는 `update_rate` 15(`simulation/models/raspbot/model.sdf`)이고, 이 WSL 환경에서는 640×480 raw가 약 4 Hz로만 도착했습니다(전송 쪽 한계, 측정은 작업 15 notes).

## 입력 경로: ROS 직접 구독 또는 중계 (작업 23, D-C3)

설정 `input_link`: `ros`(기본)는 로봇·인식 입력 다섯 가지(탑재 카메라, `/perception/observations`, `/odom`, `/robot/status`, `/safety/stop_reason`)를 ROS로 직접 구독합니다(지금까지와 같음). `telemetry`는 임무 서버의 **중계**(TCP)에만 붙어 그 다섯 구독을 만들지 않습니다. 다른 값이면 노드가 시작하지 않습니다(조용히 `ros`로 바꾸지 않음). `telemetry_host`(기본 `127.0.0.1`)·`telemetry_port`(기본 18766, 1~65535 정수가 아니면 시작 거부)를 씁니다.

- 지도(`/map`)·비상 정지 발행·CCTV(`cctv_topic`)는 어느 쪽이든 D가 직접 처리합니다.
- 중계 전문은 로봇 r1 하나·접두어 없음만 지원합니다. 그래서 `telemetry`일 때 `robots`가 이와 다르면 시작을 거부합니다. 영상은 `camera_transport`와 관계없이 압축 영상(JPEG)으로 받고, 영상 위 박스(관측의 `bbox`)는 쓰지 않습니다.
- 전문: 머리 `!4sBI`(표식 `CTM1`, 종류 1~5, 본문 1..4194304 바이트) + ROS CDR. 종류 1 `CompressedImage`, 2 `TargetObservationArray`, 3 `Odometry`, 4 `RobotStatus`, 5 `UInt8`. `CTM2` 같은 다른 판은 「지원하지 않는 전문 판」 형식 오류로 처리합니다(형식이 바뀌면 표식 끝 숫자를 올리기로 함). 임무 서버 코드를 가져오지 않고 `robot_console/telemetry_link.py`가 직접 구현합니다.
- 연결 관리: 백그라운드 스레드가 접속하고, 끊기거나 실패하면 1~5 s 간격으로 다시 접속합니다. **끊겨도 ROS 직접 구독으로 우회하지 않으며** 값은 기존 기한(`timeouts.*`)이 지나면 「단절」로 보입니다. 형식 오류(표식·종류·길이)는 연결을 닫고 다시 접속하고, 역직렬화 실패는 그 패킷만 버립니다. 둘 다 횟수와 마지막 오류를 `/api/state`에 남기며 같은 오류는 로그에 반복해 찍지 않습니다.
- 멈춘 중계: 연결은 열려 있는데 어떤 패킷도 `telemetry_silence_sec`(기본 3 s, 0보다 큰 수가 아니면 시작 거부)보다 오래 안 오면 상태가 `silent`가 되고 화면은 「수신 없음」·「중계에서 값 없음」으로 보입니다(중계 멈춤인지 입력이 모두 조용한 것인지 단정하지 않으며 「중계는 정상」으로 보이지 않음). 중계 전문에 heartbeat가 없어 둘을 구분할 수 없습니다. 이 상태가 `max(15, 5×silence)` s 계속되면 멈춘 연결로 보고 닫고 다시 접속하고, 패킷 한 개를 읽다가 5 s 넘게 멈춰도 닫고 다시 접속합니다(원격 PC에서 케이블이 빠져도 TCP가 알려 주지 않기 때문).
- `/api/state.input_link`: `ros`이면 `{mode: 'ros'}`, `telemetry`이면 `{mode, host, port, status(connecting 아직 연결된 적 없음 | ok | silent 연결은 열려 있으나 수신 없음 | lost), since, idle_s(마지막 패킷 뒤 경과), last_received, packets(종류별), format_errors, decode_errors, connects, disconnects, last_error}`. 중계로 받는 입력(`shared.observations`와 로봇의 camera·odom·robot_status·battery·stop_reason)에는 `via_relay`·`relay_down`이 붙습니다.
- 화면: 입력 연결 칸에 「입력 경로 — 중계 경유 ● 연결됨 / 연결 중 / 끊김」, 위쪽 칩, 그리고 단절한 입력 알약에 중계가 끊겨 있으면 「· 중계 끊김」(한 번도 연결되지 않았으면 「· 중계 연결 중」)을 덧붙입니다. 중계는 살아 있는데 값만 안 오면 덧붙이는 말 없이 「단절」입니다. `ros`일 때 화면은 지금과 같습니다.
- 한계: 중계 주소는 임무 서버가 `127.0.0.1`만 열어 같은 PC에서만 씁니다. 접속한 뒤 새로 들어온 값만 받으므로 연결 직후에는 다음 메시지가 올 때까지 일부 입력이 「수신 전」일 수 있습니다. 임무 서버의 시연 스크립트(`tools/demo_front/run.sh`)는 아직 이 경로를 쓰지 않고 임무 서버의 어댑터(`telemetry_console`)를 씁니다. 어댑터와 이 설정은 따로 동작합니다(어댑터는 `input_link: ros`로 띄우며 서로 영향이 없음).

실행 예(같은 PC, 중계 서버가 먼저 떠 있어야 함):

```bash
ros2 run robot_console console_node --ros-args -p input_link:=telemetry -p telemetry_port:=18766 \
  -p use_sim_time:=true -p mission_link:=tcp -p mission_tcp_port:=<임무 포트> -p http_port:=<웹 포트>
```

### 중계 2판 (CTM2) (작업 33)

위 설명은 전문 1판(`telemetry_version: 1`, 기본) 기준입니다. `telemetry_version: 2`를 주면 임무 서버 중계의 새 판(CTM2)에 붙습니다. 정수 1·2만 받고, 다른 값이거나 `input_link: ros`와 2의 조합이면 노드가 시작하지 않습니다. 중계도 같은 판(`C_TELEMETRY_VERSION=2`)으로 떠 있어야 하며, 판이 다르면 「지원하지 않는 전문 판」으로 보이고 계속 다시 접속합니다. 1판으로 두면 동작은 전과 같습니다.

```bash
# 로봇 1대
ros2 launch robot_console console.launch.py fake_observations:=false \
  input_link:=telemetry telemetry_version:=2 telemetry_port:=18766
# 로봇 2대 (중계도 C_TELEMETRY_ROBOTS=r1,r2 로 떠 있어야 함). 목록 셋의 길이는 같아야 하므로
# robot_names·robot_prefixes도 2개를 준다 (robot_prefixes 값은 2판에서 쓰이지 않음)
ros2 launch robot_console console.launch.py fake_observations:=false \
  input_link:=telemetry telemetry_version:=2 robots:=[r1,r2] robot_names:=[R1,R2] robot_prefixes:=[/r1,/r2]
# CCTV 영상·CCTV 인식 결과를 보이려면 (2판에서는 구독할 이름이 아니라 「켬」 표시. 빈 값이 아닌 문자열이면 됨)
# on·true·1 같은 값은 bool·정수로 읽혀 노드가 시작하지 못하므로 토픽 이름처럼 문자열로 읽히는 값을 준다
ros2 run robot_console console_node --ros-args -p input_link:=telemetry -p telemetry_version:=2 \
  -p cctv_topic:=/cctv/image_raw/compressed -p cctv_observations_topic:=/perception/cctv/observations
```

launch 인자 `input_link`·`telemetry_version`·`telemetry_host`·`telemetry_port`는 준 경우에만 노드에 넘기고, 안 주면 `console.yaml` 값이 쓰입니다.

| | `ros` | `telemetry` 1판 (CTM1) | `telemetry` 2판 (CTM2) |
|---|---|---|---|
| 전문 머리 | — | `!4sBI` (표식·종류·길이) | `!4sBBI` (표식·종류·로봇 번호·길이) |
| 로봇별 입력 다섯 가지 | ROS 직접 구독 | 중계 (종류 1~5) | 중계 (종류 1~5, 로봇 번호 1·2) |
| 지도 | `/map` 직접 구독 | `/map` 직접 구독 | 중계 (종류 6) |
| CCTV 영상·CCTV 인식 결과 | 직접 구독 | 직접 구독 | 중계 (종류 7·8) |
| 비상 정지 | `{접두어}/safety/estop` 직접 발행 | 직접 발행 | 같은 TCP로 중계에 보냄 (종류 9), 중계가 로봇에 냄 |
| 관제 노드의 ROS 구독·발행 | 있음 | 지도·CCTV·비상 정지만 | **없음** (`/parameter_events`·`/rosout`만) |
| 로봇 구성 | `robots`·`robot_prefixes` | r1 하나·접두어 없음 | `[r1]` 또는 `[r1, r2]` (번호 1→r1, 2→r2) |
| 연결 확인 전문 | — | 없음 | 종류 0 (중계가 보낼 것이 없을 때 1 s마다) |
| 수신이 끊겼을 때 | 입력별 기한 | `silent` 뒤 `max(15, 5×silence)` s에 재접속 | `telemetry_silence_sec`(기본 3 s) 무수신이면 바로 끊고 재접속 |

2판에서 알아 둘 것:

- **로봇 번호.** 전문의 로봇 번호 1은 `r1`, 2는 `r2`로만 읽습니다. 설정(`robots`)에 없는 번호의 전문은 버리고 `/api/state.input_link.dropped`에 셉니다(형식 오류가 아니라 연결은 유지). `robot_prefixes`는 받고 형식 검사도 하지만 **쓰이지 않습니다**(토픽 접두어는 중계 쪽 설정이 정함). 빈 값이 아니면 시작할 때 로그로 알립니다.
- **CCTV 켬.** `cctv_topic`·`cctv_observations_topic`은 구독할 토픽 이름이 아니라 「켬」 표시로만 쓰입니다. 빈 값이 아니면 중계가 준 값을 보이고, 빈 값이면 받은 전문을 버리고 셉니다. `cctv_transport`는 쓰이지 않습니다(늘 압축 영상).
- **「연결됨」의 뜻.** TCP 접속만으로는 「연결됨」이 아닙니다. 이 연결에서 올바른 2판 머리를 한 번 받은 뒤부터 「연결됨」이고 그때부터 비상 정지를 보낼 수 있습니다(판이 다른 중계에 정지 요청을 보낸 것으로 세지 않기 위함).
- **연결 확인 전문(종류 0)** 은 수신 시각만 갱신합니다. 입력 값이 아니므로 로봇·지도 칸은 「수신 전」 그대로입니다. 값이 계속 흐르면 중계는 이 전문을 보내지 않습니다.
- **비상 정지 경로.** 「켬」은 누른 요청 처리 안에서 바로 1번 보내고 켠 동안 1 s마다 다시 보냅니다. 「해제」는 1번만 보냅니다. 대상은 늘 로봇 ID별로 보냅니다(전체 = 설정된 로봇마다 한 전문씩, 빈 대상 「모두」는 쓰지 않음 — 관제가 모르는 로봇을 켜거나 풀지 않게).
  - **보낼 수 없으면 쌓아 두지 않습니다.** 중계가 끊겼거나 이 연결에서 아직 받은 것이 없으면 `POST /api/estop`이 503과 사유를 돌려주고 화면에 「정지 요청을 보낼 수 없음(중계 끊김)」을 보입니다. 이때 **현장의 정지 수단을 쓰세요.**
  - 실패한 「켬」은 관제가 켬 상태로 기억합니다. 다시 연결되면 바로 보내고 1 s 반복을 이어갑니다(정지 쪽이 안전한 방향). 실패한 「해제」는 상태를 바꾸지 않고 **나중에 보내지도 않습니다.** 다시 연결된 뒤 로봇 주변을 확인하고 다시 눌러야 합니다.
  - 「보냄」은 중계 소켓에 썼다는 뜻이지 로봇이 받았다는 뜻이 아닙니다. 확인은 로봇의 정지 사유(종류 5)로만 판정합니다. 중계가 끊겼거나 지금 연결에서 새 정지 사유를 못 받은 로봇은 옛 값으로 「확인」을 보이지 않고 「지금 정지 여부 모름」으로 보입니다.
  - 해제 확인 창은 중계를 거쳐 **늦게 닿을 수 있음**과 로봇 주변 확인을 안내합니다.
- **`/api/state`에 더한 키**(기존 키는 그대로): `input_link.version`, `version_mismatch`, `ready`, `packets`의 종류(연결 확인·지도·CCTV 포함), `dropped`·`dropped_by`, `estop_sent`, `estop_send_failures`, `last_estop{on, targets, wall, age_s(단조 경과)}`, `last_estop_failure`; `estop.path`(`ros`|`relay`), `estop.can_send`, `estop.reason_stale_robots`; `observations_by_robot`(2판만, 화면에는 아직 쓰지 않음).

한계와 **확인하지 않은 것**:

- 같은 PC의 실제 `telemetry_server`(2판)와 모의 로봇(`real.launch.py mock:=true`)으로 1대·2대를 한 번씩 확인했습니다. **SSH 터널 경유, 실물 로봇(Pi)에서는 확인하지 않았습니다.** 3 s 무수신 기한과 1 s 연결 확인 주기도 실물·터널에서 재지 않은 잠정값입니다.
- **늦은 해제를 관제는 막지 않습니다.** 터널·망이 밀리면 해제가 누른 뒤 한참 지나 로봇에 닿을 수 있고, 관제는 얼마나 늦게 닿았는지 알 수 없습니다(전문에 보낸 시각이 없음. 해제 신선도 확인·원격 해제 제한은 이번 범위 밖). 중계 쪽에는 자기 프로세스가 멈췄다 돌 때 쌓인 해제를 버리는 장치가 있으나(임무 서버 `telemetry_server.py` 설명) 관제 쪽에서 이를 시험하지 않았습니다.
- 켬의 1 s 반복도 중계가 받은 순서대로 로봇에 낼 뿐이므로, 중계가 멈춘 동안에는 로봇에 닿지 않습니다. 소프트웨어 정지 요청이며 하드웨어 정지와 같지 않습니다.
- 로봇 2대일 때 인식 결과(종류 2) 공통 칸은 첫 로봇 것만 보입니다. 로봇별 값은 `/api/state.observations_by_robot`에만 있습니다.
- 기본값은 여전히 1판이며 임무 서버의 시연 스크립트·어댑터는 이 경로를 쓰지 않습니다.

## CCTV 영상 (작업 19)

설정 `cctv_topic`(기본 빈 값 = 꺼짐, 구독을 만들지 않음)에 토픽을 주면(예: `-p cctv_topic:=/cctv/image_raw`) 그 토픽 하나를 공통 입력으로 구독합니다. `cctv_transport`는 `raw`·`compressed`만 받고 다른 값이면 노드가 시작하지 않습니다. 신뢰성은 `camera_reliability`를 그대로 씁니다(auto면 reliable로 받다가 맞지 않으면 best_effort로 다시 구독). 화면은 가운데 카메라 칸 오른쪽 아래의 작은 영상이며, 눌러 탑재 카메라와 맞바꿔 크게 봅니다. 크게 볼 때 이름·해상도·**영상 헤더 stamp**(시뮬 시간일 수 있음)·마지막 수신·수신 Hz를 보입니다. 이번 범위는 영상뿐이며 CCTV 관측(박스)은 그리지 않습니다.

**임무 서버의 텔레메트리 어댑터(`robot_mission.telemetry_console`)로 띄울 때는 CCTV를 켜지 마세요.** 어댑터는 자기가 잡지 않은 영상 구독이 생기면 시작을 거부합니다(기본값은 꺼짐이라 영향 없음).

## 사유 코드 문구 (작업 22)

임무 서버가 보내는 사유 코드(거부·보류·자동 모드 꺼짐·임무 사유)는 `console_state.py`의 문구표로 한국어로 보입니다. 표는 둘입니다: 처음부터 있던 `REASON_LABELS`(문구는 바꾸지 않음)와 작업 22에서 더한 `EXTRA_REASON_LABELS`이며, 화면에는 합친 표(`/api/state`의 `reason_labels`)가 갑니다. 대상은 인터페이스 문서 8.7절의 코드와 임무 서버 코드가 실제로 내는 사유입니다. 문구 뜻은 임무 서버 코드의 조건에서 가져왔고(뜻이 분명하지 않은 것은 코드 주석에 `TODO(미확정)`), 표에 없는 코드는 **받은 그대로** 보입니다(`not_receipt phase=…`처럼 값이 붙은 코드는 앞 단어 문구 + 원문). 임무 이력·통계 화면의 사유와 결과 사유도 같은 표를 거치며, 원래 코드는 글자 위에 마우스를 올리면(title) 보입니다. 사유 코드의 이름과 뜻은 임무 서버 임의이며 고정 계약이 아닙니다.

## CCTV 인식 결과 (작업 25)

| 파라미터 | 기본 | 뜻 |
|---|---|---|
| `cctv_observations_topic` | `''` (꺼짐) | CCTV 인식 결과 토픽(`TargetObservationArray`). 빈 값이면 구독을 만들지 않는다. 이름은 합의 전이라 설정으로 받는다(인식 쪽 제안 `/perception/cctv/observations`) |
| `timeouts.cctv_observations` | 2.0 s | 마지막 수신 뒤 이 시간이 지나면 「단절」 |

켜려면 `ros2 run robot_console console_node --ros-args -p cctv_observations_topic:=/perception/cctv/observations`. 공통 입력이라 로봇 접두어를 붙이지 않고, QoS는 `/perception/observations`와 같습니다. `input_link: telemetry`여도 이 입력은 D가 직접 구독합니다(중계 종류 1~5에 없음, 「중계 경유」 표시 없음).

- 「인식 결과」 탭은 **탑재 카메라 쪽**과 **CCTV 쪽**을 따로 보입니다(묶음마다 받은 `camera_id` 그대로·`source`·`frame`·입력 상태 알약). 두 영상원의 대상은 합치거나 같은 사람으로 묶지 않으며, `track_id`는 영상원 안에서만 쓰는 번호라 서로 비교하는 표시가 없습니다. 꺼져 있으면 「꺼짐 (설정 없음)」, 받은 적이 없으면 「수신 전」(단절 아님)입니다.
- 지도: CCTV 관측 중 위치가 유효한 대상을 ◆ 모양(탑재 카메라 쪽은 ▲ ●)에 「CCTV 번호」 꼬리표로 그리고, 지도 위 줄에 「◆ CCTV 인식 대상 n」을 둡니다. 프레임이 지도와 다르면 그리지 않고 「CCTV 대상 n개는 프레임(…)이 달라 그리지 않음」으로 알립니다. 단절이면 흐리게 보입니다.
- 지도 위 줄 (작업 26): CCTV 쪽 미착용(확정) 수를 탑재 카메라 쪽 「▲ 미착용(확정) n」과 더하지 않고 「◆ CCTV 인식 대상 n · 미착용(확정) m」으로 따로 보입니다(두 영상원이 같은 사람을 볼 수 있음). 두 수 모두 위치가 유효한 확정 미착용만 셉니다. 확정 미착용인데 위치가 무효라 세지 않은 대상이 있으면 그 수 옆에 「· 위치 무효 N건 제외」를 덧붙입니다(작업 32. 예: 「▲ 미착용(확정) 1 · 위치 무효 1건 제외」). 0건이면 덧붙이지 않고, 관측이 「수신 전」이면 붙이지 않으며, 「단절」이면 마지막 값 기준으로 흐리게 보이고 단절 표시가 함께 붙습니다. 세는 규칙은 그대로라 인식 결과 목록의 확정 미착용 건수 = 지도 위 수 + 제외 건수입니다. 문구가 붙어 지도 위 줄이 두 줄이 되면(넓은 화면) 그 아래 프레임 줄을 둘째 줄 아래로 내립니다.
- 관측이 단절이면 (작업 26) 그 영상원의 지도 표식을 흐리게·꼬리표를 점선으로 그리고(탑재 카메라 쪽도 CCTV 쪽과 같음), 지도 위 줄의 수를 흐리게 한 뒤 옆에 「단절」을 붙입니다. 그 수는 마지막으로 받은 값입니다.
- 「입력 연결」 공통 입력에 「CCTV 인식 결과」 줄이 있습니다.
- 이번 범위가 아닌 것: 영상 위 박스(박스 좌표와 영상 해상도의 관계 미확인), 구역 이벤트, CCTV 관측으로 승인·출동 요청 만들기.
- **임무 서버의 텔레메트리 어댑터(`robot_mission.telemetry_console`)로 띄울 때는 켜지 마세요.** 어댑터는 자기가 잡지 않은 관측 구독이 생기면 시작을 거부합니다(기본값은 꺼짐이라 영향 없음).

## 통계·이력 화면 구성 (작업 24)

값과 세는 규칙은 그대로이고 배치만 정리했습니다(실시간 화면은 그대로).

- **통계**: DB(또는 실행·환경 묶음)마다 「전체 임무·끝남·진행 중·성공률·미수령(따로 셈)·잠김」을 작은 이름 + 큰 숫자 격자로 보입니다. 성공률을 계산하지 않을 때는 숫자 대신 흐린 「계산 안 함」과 이유(끝난 임무 없음) 한 줄이며 0과 섞지 않습니다. 「성공률 = 완료 ÷ 끝난 임무 · 목표·합격선 미정」 한 줄은 접지 않습니다. 제목 아래 머리줄에 DB 번호(n / N)·파일(끝부분, 전체 경로는 마우스를 올리면)·형식 알림(버전 0이면 「버전 0 · 실행 구분 없음」)을 둡니다.
- **이력 상세**: 머리줄에 임무 ID(가운데를 줄이고 전체는 title, 「복사」 단추)와 마지막 단계 알약, 그 아래 시각 범위·실행(환경) 정보. 숫자 묶음은 전이 수·걸린 시간·관련 요청 수. **걸린 시간** = 마지막 전이 시각 − 첫 전이 시각이며, 모든 전이에 PC 시각이 있으면 PC 시각(「걸린 시간 (PC)」), 아니면 ROS 시각(「걸린 시간 (ROS)」)으로 계산합니다. 전이가 1건 이하이거나 시각이 없거나 ROS 시각이 뒤로 가면(실행이 바뀜) 계산하지 않고 「계산 안 함」과 이유를 보이며, 마지막 단계가 끝난 단계가 아니면 「진행 중」을 덧붙입니다(서버가 순수 함수 `mission_history.elapsed_of`로 계산해 `elapsed`로 줌). 관련 요청 표를 읽지 못했으면 0이 아니라 「값 없음」입니다. 마지막 사유는 있을 때만 숫자 묶음 아래 한 줄로 보입니다.
- **빈 PC 시각 열**: 전이 표(요청 표도 같은 규칙)에서 모든 행에 PC 시각이 없을 때만 열을 숨기고 머리줄에 「PC 시각 기록 없음」을 한 번 적습니다. 한 행이라도 있으면 열을 보이고 없는 행은 「시각 없음」입니다.
- **아래 상태 줄**: 통계·이력(목록·상세) 아래에 기록 수, DB 형식 버전, 마지막 읽은 시각, 「읽기 전용」. 예전 맨 위 DB 설명 상자는 없앴습니다.
- **접힌 설명**: 시각 열 설명·세는 방법 설명(DB 경로, 인터페이스 문서 쪽수, 시각 열 뜻, 묶음 설명, 성공률 설명)은 「설명 보기」를 눌러야 나오고 문구는 그대로입니다. 펼친 상태는 새로고침으로 다시 그려도 유지됩니다.

## 임무 이력 (작업 18, 작업 21)

**스키마 버전(작업 21)**: DB의 `PRAGMA user_version`을 읽어 화면 맨 위에 보입니다(0: 「12-22 이전 형식: 실제 시각·실행 구분 없음」, 1: 지금, 그보다 크면 「모르는 형식(버전 N)」이며 알고 있는 열로 읽을 수 있으면 읽음). 버전만 믿지 않고 `wall_ms`·`run_id`·`runs`가 실제로 있는지도 보며, 버전 1인데 없으면 그 사실을 알리고 있는 열만 읽습니다. 시각 두 가지를 섞지 않습니다: **PC 시각**은 임무 서버가 기록한 PC 벽시계(`wall_ms`, UTC ms)를 이 브라우저의 현지 시각으로 보인 것이고(없으면 「시각 없음」), **ROS 시각**은 전과 같은 ns 값(시뮬 시간일 수 있음)입니다. 순서는 시각이 아니라 `seq`입니다. 전이·요청 줄의 `run_id`는 앞 8자만 보이고 전체는 마우스를 올리면 보입니다.

**날짜 검색**: 목록 위의 날짜 두 칸(이 PC 날짜). 임무가 **처음 기록된 행의 `wall_ms`** 기준이며 시작 이상·끝 미만입니다(끝 날짜는 그 날 24시까지 포함하도록 다음 날 0시 미만으로 보냄). 시각 없는 임무는 조건이 있으면 빼고 개수를 알립니다. 버전 0 파일은 날짜 조건을 쓸 수 없어 조건 없이 보이며 그렇게 표시합니다.

설정 `mission_db_path`(기본 빈 값 = 꺼짐)에 임무 서버의 SQLite 파일 경로를 주면, 왼쪽 「임무 이력」 탭이 임무 목록·전이·관련 요청을 보입니다. **읽기 전용**(`file:…?mode=ro`)이고 조회마다 열었다 바로 닫으며 트랜잭션을 남기지 않습니다. 임무 서버는 WAL이 아니라 읽는 동안 쓰기가 기다리므로, 0.2 s 안에 못 열면 「임무 서버가 쓰는 중」으로 알리고 포기합니다. 임무 서버 DB 스키마는 아직 문서가 없어 현재 코드(`events`·`d_requests`·`d_replies`) 기준으로 읽고, 표·열이 달라지면 그 부분만 「읽을 수 없음」으로 둡니다. 시각은 임무 서버가 남긴 ns 값 그대로(시뮬 시간일 수 있어 벽시계로 바꾸지 않음)입니다. 임무 서버 `db_path`가 `:memory:`(기본)이면 읽을 수 없습니다.

### 통계 (작업 20, D-14)

「임무 이력」 탭의 「통계」 보기가 같은 DB를 읽어 셉니다(열 때·새로고침 때만, 읽기 전용 규칙은 위와 같음). `mission_db_path`와 `mission_db_paths`(선택, 목록)의 DB마다 따로 셉니다. 임무마다 **마지막 상태**로 분류합니다.

- 끝남: 단계가 `completed`·`unreceived`·`cancelled`·`rejected`. 그 밖은 **잠김**(복구 잠금: `recovering` 또는 단계 `failed`. 임무 서버 코드에서 `failed`는 끝난 단계가 아니라 복구 잠금) 또는 **진행 중**.
- 성공률 = `completed` ÷ 끝난 임무. 진행 중·잠김은 분모에서 빼고, 끝난 임무가 없으면 「계산 안 함」입니다. 미수령(`unreceived`)은 임무 서버에 성공 정의가 없어 성공에 넣지 않고 따로 셉니다. 목표 성공률·합격선은 합의 전이라 판정하지 않습니다.
- 실패 원인: 완료가 아닌 임무의 마지막 `reason`(비면 단계), 그리고 임무 중 한 번이라도 나온 `reason`(그 임무 수와 그중 완료 수)을 따로 셉니다. 모르는 값은 받은 글자 그대로입니다.
- 실행·환경 구분(작업 21): 스키마 버전 1 파일은 임무가 **처음 기록된 행의 `run_id`**로 `runs` 표를 찾아 환경(`env`, 받은 글자 그대로: `mock`·`gazebo`·`real` 등)별과 실행별(실행 ID, 시작 PC 시각, `env`, `config_version`)로 나눠 같은 수·성공률·사유를 셉니다. 한 임무가 실행 둘에 걸쳐도 처음 실행에 한 번만 셉니다. `run_id`가 없거나(12-22 이전 행) `runs`에 없는 ID는 「환경 미상」이고, 전체 합계도 함께 보입니다. 버전 0 파일은 구분 정보가 없어 한 묶음입니다. 파일 이름·경로·시각으로 환경을 추정하지 않습니다.

## HTTP API

| 메서드 | 경로 | 설명 |
|---|---|---|
| GET | `/` | 관제 화면 |
| GET | `/api/state` | 상태 (JSON, 아래 형태) |
| GET | `/api/map.png?seq=N` | 지도 그림(PNG, `X-Map-Seq`). 지도가 없거나 그릴 수 없으면 404, `seq`가 지금 번호와 다르면 404 + `X-Map-Seq`, `seq`가 숫자가 아니면 400 |
| GET | `/api/cctv.jpg[?after=N]` | CCTV 마지막 영상. `/api/camera.jpg`와 같은 규칙·응답 코드(`robot` 인자 없음): `after` 없이 부르면 마지막 프레임(없으면 404), `after=N`이면 번호가 다른 새 프레임을 `camera_wait_sec`까지 기다려 200 JPEG + `X-Frame-Seq`, 없으면 204. `after`가 올바른 정수가 아니면 400, 변환 실패는 404 + `X-Frame-Seq`. `cctv_topic`이 빈 값(꺼짐)이면 404 |
| GET | `/api/history/stats` | 임무 통계(작업 20). `mission_db_path`·`mission_db_paths`의 DB마다 `databases[]`에 따로(`total`·`ended`·`open`·`locked`·`results`·`success_rate`(없으면 null)·`final_reasons`·`seen_reasons`·`missions`). DB가 하나도 설정되지 않았으면 200 + `status: disabled`. 각 DB의 상태 문구 규칙은 이력과 같음 |
| GET | `/api/history/missions?q=&limit=&since_ms=&until_ms=` | 임무 이력 목록(작업 18·21). `q`는 임무 ID 부분 검색(대소문자 무시), `limit` 1~500(기본 50), `since_ms`(이상)·`until_ms`(미만)는 UTC Unix ms로 0 이상 15자리 이하 정수, 비면 조건 없음, 숫자가 아니거나 시작이 끝 이상이면 400(`date_filter`에 적용 여부·제외 개수). 응답에 `schema_version`·`schema_text`. 아니면 400. 설정 `mission_db_path`가 빈 값·`:memory:`·파일 없음·잠김이면 **200** + `status`(`disabled`·`memory`·`no_file`·`locked`·`error`)와 `message`. 화면이 열 때·새로고침 때만 부르며 `/api/state`에는 싣지 않음 |
| GET | `/api/history/mission?mid=` | 임무 하나의 시간순 전이(`transitions`)와 관련 요청(`requests`). `mid`가 없거나 128자 초과면 400, DB는 읽혔는데 그 임무가 없으면 404. 표·열을 못 읽으면 그 부분만 `*_status.ok=false` |
| GET | `/api/camera.jpg?robot=r1` | 그 로봇의 마지막 카메라 영상. 영상이 없거나 모르는 로봇이면 404 |
| GET | `/api/camera.jpg?robot=r1&after=N` | 카메라 새 프레임 대기(C-D2). 번호가 `N`과 **다른** 프레임이 있으면 바로, 없으면 `camera_wait_sec`까지 기다려 200 JPEG + `X-Frame-Seq`(그 프레임 번호). 프레임이 없거나 기한 안에 새 프레임이 없으면 204. `after`가 0 이상 18자리 이하 정수가 아니면 400, 모르는 로봇은 404(헤더 없음), 그 프레임의 JPEG 변환 실패는 404 + `X-Frame-Seq`. 노드를 다시 띄우면 번호가 1부터 다시 시작하므로 `after`가 서버 번호보다 크면 기다리지 않고 마지막 프레임을 줌 |
| POST | `/api/request` | 요청 생성. 본문 `{"kind", "robot_id", "mission_id", "operator", "hold_id", "args"}` (아래 응답 코드) |
| POST | `/api/estop` | 비상 정지. 본문 `{"on": true/false, "operator", "robot"}`. `robot`은 선택(작업 31): 없거나 `null`이면 설정된 모든 로봇, 설정된 로봇 ID면 그 로봇만. 모르는 ID·문자열이 아닌 값은 400이고 아무것도 내지 않음(전부로 바꿔 내지 않음). `on`이 bool이 아니면 400. 받은 처리 안에서 바로 대상 로봇의 `{접두어}/safety/estop`에 냄. 응답 `{on, operator, wall, latency_ms, robot, robots}`(`robot`은 받은 대상·전부면 `null`, `robots`는 값을 낸 로봇 ID 목록) |

`/api/state`의 주요 키: `shared`(공통 입력별 상태), `robots`(`{robot_id: {name, prefix, inputs}}`), `robot_order`, `requests`(최신순, 요청마다 `robot_id`, 단조 시계로 잰 경과 `sent_elapsed_s`·`c_elapsed_s`), `attention`(확인 필요 항목, 서버가 정렬, 관제가 잴 수 있는 항목은 `elapsed_s`), `reply_timeouts`, `request_kinds`, `fleet_kinds`, `request_hints`(종류별 C 수락 조건 안내), `no_a_kinds`(C 수락에서 끝나는 종류, A 단계 없음), `mock`, `cctv`(`{enabled, topic, transport, name}`, 작업 19; `shared.cctv`에도 `enabled`·`rx_hz`가 붙음). 입력마다 `status`(`ok`·`stale`·`never`), `last_received`, `age_s`, `timeout_s`, `value`가 있습니다.

`/api/state`의 `estop` 키(작업 31에서 로봇별 값을 더함. 기존 키는 그대로이고 로봇이 1대면 값도 전과 같습니다):

| 키 | 뜻 (일부 로봇만 켠 경우 포함) |
|---|---|
| `sending` | 한 대에라도 켬을 보내는 중이면 `true` |
| `on_since` | 켬을 보내는 로봇들 가운데 가장 먼저 켠 시각(벽시계). 아무 데도 안 보내면 `null` |
| `last_on`·`last_off` | 어느 로봇에든 마지막으로 True(1 s 반복 포함)·False를 낸 시각 |
| `confirmation` | 로봇별 판정을 하나로 줄인 값. `unconfirmed` → `other` → `waiting` → `confirmed` → `none` 순서로 가장 앞선 것. 한 대라도 `unconfirmed`·`other`면 전체도 그 값(경고)이라, 다른 로봇의 `confirmed`에 가려지지 않음 |
| `repeat_sec`·`last_latency_ms`·`robots` | 반복 주기, 마지막 요청의 수신→발행 지연(ms), 설정된 로봇 ID 목록 |
| `log` | 켬·해제 기록(최신순). 기존 키 `kind`·`label`·`operator`·`wall`·`latency_ms`에 `robot`(받은 대상, 전부면 `null`)·`robots`(값을 낸 로봇 ID 목록)를 더함. 요청 한 건에 한 줄 |
| `per_robot` (새 키) | `{로봇 ID: {sending, on_since, last_on, last_off, confirmation}}`. `confirmation`은 그 로봇만 본 판정: `none`(안 보냄·비상 정지 아님), `waiting`(켠 뒤 그 로봇의 stop_reason 기한 전), `confirmed`(그 로봇이 비상 정지를 알림), `unconfirmed`(기한이 지나도 알리지 않음·단절·수신 전), `other`(D가 안 켰는데 그 로봇이 비상 정지 중) |
| `sending_robots` (새 키) | 켬을 보내는 로봇 ID 목록(설정 순서) |

`POST /api/request` 응답 코드:

| 코드 | 경우 |
|---|---|
| 200 | 요청 생성. 본문은 생성된 요청 |
| 400 | 본문이 JSON 객체가 아님(배열·문자열·숫자), 깨진 JSON·UTF-8, `Content-Length`가 0 이상의 정수가 아님, 본문이 선언 길이보다 짧음, `robot_id` 없음·목록 밖·전체 요청에 `robot_id` 있음, 잘못된 요청 종류, 종류별 `args` 위반(모르는 인자, `close_on_site`의 `on_site_confirmed`가 true/false가 아님, `reason`이 512자 초과) |
| 408 | 선언한 길이만큼 본문이 `http_body_read_timeout` 안에 오지 않음 |
| 411 | `Content-Length` 없음 |
| 413 | `Content-Length`가 `http_max_body_bytes` 초과 |
| 415 | `Content-Type`이 `application/json`이 아님. 다른 웹 페이지가 교차 출처 단순 요청(폼·`text/plain`)으로 요청을 만들지 못하게 한다 |
| 500 | 예상 밖 서버 오류(노드 로그에 기록) |

오류 응답 본문은 `{"error": "사유"}`입니다. 411·413·415와 400의 길이 오류는 본문을 읽지 않고 연결을 닫습니다.

화면은 모든 조회·요청에 `ui_fetch_timeout` 제한 시간을 두고, 앞 조회가 끝난 뒤 `ui_poll_interval`만큼 쉬고 다음 조회를 합니다. 서버가 연결만 받고 응답하지 않아도 제한 시간 뒤 "관제 서버 연결 끊김"을 표시합니다. 요청 버튼의 응답이 제한 시간을 넘으면 접수 여부가 확인되지 않았다고 알리고, 요청 이력에서 확인하게 합니다.

요청 종류(`kind`)는 `approve`(출동 승인), `cancel`(취소), `auto_on`, `auto_off`(자동 모드 켜기·끄기), `pickup`(수령 확인)과 D-10 복구 요청 `return_unreceived`(미수령 복귀), `resume`(재개), `recover`(복구 잠금 해제), `close_on_site`(현장 종료)입니다. `args`는 `reason`(선택, 512자 이하)만 받고, `close_on_site`는 `on_site_confirmed`(true/false, 필수)도 받습니다. `recover`·`close_on_site`는 C 처리로 끝나고 A 확인 단계가 없습니다. `auto_on`·`auto_off`는 전체 대상이라 `robot_id`를 넣지 않고, 나머지는 로봇 목록 안의 `robot_id`가 꼭 있어야 합니다.

서버에는 인증이 없습니다. 기본으로 `127.0.0.1`에서만 열며, 다른 PC에서 보려면 시험망에서만 `http_host`를 `0.0.0.0`으로 바꿉니다.

## 타이머 시계와 종료 (작업 28)

**주기 타이머는 단조 시계로 돕니다.** 노드의 타이머 3개(임무 연결·요청 기한 처리 0.2 s, 비상 정지 반복 0.1 s, 지도 발행자 수 1 s)는 시스템 시각이 아니라 단조 시계(`STEADY_TIME`)를 씁니다.

- 시스템 시각이 뒤로 가도 타이머가 멈추지 않습니다. 개발 PC 환경에서 관찰: 이 PC(WSL2)는 벽시계가 약 32.5초마다 약 2.9초 뒤로 가고, 고치기 전에는 그때마다 세 타이머가 3.0~4.0초 멈췄습니다(130초 측정, 역행 4회). 비상 정지는 요청을 받은 스레드에서 바로 내므로 첫 True는 늦지 않았지만(1~16 ms), 1초마다 다시 내는 True가 그 구간에서 2.9~3.0초로 벌어졌습니다. 고친 뒤 같은 측정에서 타이머 최대 간격은 0.21·0.11·1.01초, 반복 간격은 1.0~1.1초입니다. 실물 PC·Pi에서 같은 역행이 있는지는 확인하지 않았습니다.
- `use_sim_time:=true`여도 타이머는 실제 시간으로 돕니다. 세 타이머가 하는 일(요청 기한, 비상 정지 반복, 발행자 수)은 모두 단조 시계로 재며 시뮬레이션 시간에 맞출 것이 없습니다. 고치기 전에는 시뮬레이션 시계가 멈추면 비상 정지 반복도 멈췄습니다.
- 기한·앞뒤 판정도 단조 시계로 합니다. 비상 정지 「로봇 확인 대기 → 확인 안 됨」 기한과 「자동 모드가 요청 없이 꺼짐」 판단을 벽시계 차이로 재던 것을 고쳤습니다. 화면에 보이는 시각(마지막 수신, 켠 시각 등)은 벽시계 그대로입니다.
- 화면의 경과 표시 가운데 관제가 직접 찍은 시각에서 재는 것(요청의 「임무 서버 응답 대기 N초」 「로봇 확인 대기 N초」, 확인 필요 목록의 요청·입력 단절 경과)은 서버가 단조 시계로 계산한 값을 씁니다(작업 32). `/api/state`의 `requests[]`에 `sent_elapsed_s`(보낸 뒤)·`c_elapsed_s`(임무 서버 수락 뒤, 그 단계에 들어간 적 없으면 `null`)가, `attention[]`에 `elapsed_s`가 추가됐습니다(초, 소수 둘째 자리). 벽시계가 뒤로 가도 줄어들지 않습니다. 벽시계 값(`sent_wall`·`c_wall`·`since`)은 그대로 두고 「몇 시 몇 분」 표시에 씁니다. 판정(기한 초과)은 전과 같이 서버가 단조 시계로 합니다.
- 남은 것: 임무 서버가 준 시각에서 재는 경과(승인 대기 「임무 서버 승인 대기 N초」)는 관제가 단조 값으로 바꿀 수 없어 벽시계 차이 그대로입니다(`attention[].elapsed_s`는 `null`). 벽시계가 뒤로 가면 이 표시만 그만큼 줄어듭니다.

**종료**: Ctrl+C(SIGINT)·SIGTERM·launch 종료에서 traceback 없이 종료 코드 0으로 끝납니다. 정리 순서는 중계 수신 → 임무 연결 → HTTP 서버 → 노드입니다. 종료 신호와 겹쳐 rclpy가 내는 `RCLError`(context is not valid)는 종료로 처리하고, 종료 중이 아닌 때의 `RCLError`는 그대로 오류로 드러납니다. 30 Hz 압축 영상을 받고 화면 클라이언트 3개가 붙은 상태에서 SIGINT 80회·SIGTERM 5회를 내려 traceback 0, 0이 아닌 종료 코드 0이었습니다(고치기 전: 같은 조건 SIGINT 20회 중 1회 traceback·종료 코드 1).

## 구성

| 파일 | 내용 |
|---|---|
| `robot_console/console_state.py` | 입력 단절 판정, 요청 3단계 추적, 로봇 목록·요청 대상 판정, 확인 필요 목록, `/api/state` 형태 (ROS 없이 시험 가능) |
| `robot_console/mission_link.py` | C 연결. 지금은 `MockMissionLink`만 있음 |
| `robot_console/console_node.py` | ROS 구독, 주기 처리, HTTP 서버 |
| `robot_console/web_api.py` | HTTP 요청 판정과 핸들러 (ROS 없이 시험 가능) |
| `web/index.html` | 화면 (외부 라이브러리 없이 `/api/state`를 주기적으로 조회) |

## 아직 없는 것

- **C 관제 연동 계약**: 요청을 받는 방법, 수락·거부 응답, A 실행 결과 전달, 임무 상태 조회. 계약이 정해지면 `MockMissionLink`와 같은 형태(`submit`, `poll`, `snapshot`)로 실제 연결을 추가합니다.
- **A 제공 정보**: 로봇 상태, 지도, 배터리 토픽.
- 지도(현재는 odom 좌표 그림), 기록 조회 화면.
- C 임무 상태 ID 목록: 화면의 임무 단계 줄은 지금 모의 상태 ID(`PENDING`·`NAVIGATING`·`RETURNING`)만 단계로 바꾸고, 모르는 ID는 그대로 「알 수 없는 상태」로 보입니다.

## 시험

    colcon test --packages-select robot_console
    colcon test-result --verbose --test-result-base build/robot_console

`test_console_state.py`는 단절 판정과 요청 단계 전이를, `test_mission_link.py`는 모의 C의 모드별 응답을, `test_console_fleet.py`는 로봇 목록·요청 대상·확인 필요 목록·상태 형태를, `test_console_launch.py`는 launch 인자가 노드에 넘어가는 방식(준 것만 전달, 잘못된 목록 거부)을, `test_robot_tags.py`는 같은 자리 로봇의 지도 이름표 겹침 계산과 로봇 카드 줄바꿈 규칙을, `test_web_api.py`는 HTTP 요청 판정과 응답 코드를, `test_estop_per_robot.py`는 로봇별 비상 정지(대상별 켬·반복·해제, 로봇별 확인 판정, 대상 거부, 실제 노드가 어느 토픽에 내는지, 로봇 1대·2대 화면 문구와 버튼)를를, `test_display_fixes.py`는 미착용(확정) 수 옆 「위치 무효 N건 제외」 문구, 단조 시계 경과 값(벽시계가 뒤로 가도 줄지 않음), 「겹쳐 보임」 문구, 지도 위 줄이 두 줄일 때 프레임 줄 자리를 시험합니다.
