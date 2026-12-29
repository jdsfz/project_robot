# C 임무 패키지 설치와 복구

대상은 Ubuntu 24.04 ARM64와 ROS 2 Jazzy다. 설치는 서비스나 모터, 카메라, 임무 노드를 시작하지 않는다. PC에서 만든 소스 묶음에는 공통 메시지, B 인식 코드, C 임무 코드와 설치 도구가 들어 있다. A 주행, D 관제, 모델 가중치, 토큰, 임무 DB와 실측 설정은 별도로 관리한다. 설정과 장비 등록값을 소스에 넣지 않는다.

## 1. 묶음 준비

개발 PC의 저장소 루트에서 `python3 tools/c_deploy/pack.py`를 실행한다. `build/c-release/`의 두 파일을 대상 장비의 빈 폴더에 복사한다. 전송 전에 신뢰할 수 있는 경로에서 해시를 확인한다. 동봉한 해시는 전송 오류 검사용이다. 설치 대상에서 일반 계정으로 다음을 실행한다.

```bash
sha256sum -c robot-c.tar.gz.sha256
tar -xzf robot-c.tar.gz
cd robot-c
python3 tools/c_deploy/release.py verify
cat source.json
```

`source.json`은 기준 커밋과 작업 트리 수정 여부를 나타낸다. 정확한 파일 목록과 SHA256은 `manifest.json`에 있다. A·B의 기존 Pi 초기 설정을 사용했다면 C 단계부터 진행한다. C의 의존성 도구는 별도로 사용하며 기존 설치 스크립트를 수정하지 않는다. 기본 실행은 예상 명령만 출력한다.

```bash
bash tools/c_deploy/pi_deps.sh --help
bash tools/c_deploy/pi_deps.sh                  # 임무 패키지 의존성 미리보기
bash tools/c_deploy/pi_deps.sh --device-only    # 조회 전용 의존성 미리보기
# 대상 Pi에서만 필요한 한 줄에 --install을 추가하면 apt 설치를 진행한다.
```

## 2. 역할 선택

### 로봇 Pi 5 임무 패키지

의존성을 준비한 다음 임무가 없고 관련 노드가 모두 종료된 상태에서 실행한다. 업데이트도 동일하다. 설치 전 DB와 외부 설정을 백업한다. 설치 중에는 기존 릴리스와 DB를 건드리지 않는다. 패키지 빌드와 설치 검사에 성공하면 `current` 링크가 전환된다.

```bash
python3 tools/c_deploy/release.py install
python3 tools/c_deploy/release.py check
C_ROOT="$HOME/.local/share/robot-c"
C_RELEASE=$(readlink -e "$C_ROOT/current")
source /opt/ros/jazzy/setup.bash
source "$C_RELEASE/install/local_setup.bash"
ros2 pkg prefix robot_mission
```

`INSTALL_OK`는 메시지 타입과 설치한 파일, 파이썬 모듈 경로, 진입점 검사를 통과했다는 뜻이다. 화면에 나온 `mission_node` 경로와 `interface_sha256`를 기록한다. 기존 작업공간을 source한 터미널은 닫고 새 셸을 사용한다. Pi에 설치할 때 `--host-test`를 쓰지 않는다.

### CCTV·보조 Pi 또는 조회 응답기만 필요한 장비

응답기만 설치하면 C 임무와 B 인식을 빌드할 필요가 없다. 설치와 기본 점검에는 Python과 psutil, 실행에는 ROS 2 Jazzy와 관측 메시지 패키지가 필요하다. 아래 예시는 장비 한 대의 로컬 점검용이다. 팀에서 정한 ROS_DOMAIN_ID(0~101)와 탐색 범위를 지정한다. LOCALHOST는 탐색 범위를 제한하며 방화벽이나 인증을 제공하지 않는다. 이 모드에서는 ROS_STATIC_PEERS를 비운다. 다른 장비와 통신하려면 격리된 시험망에서 탐색 범위와 상대 주소를 별도로 확인한다.

```bash
: "${ROS_DOMAIN_ID:?팀 도메인을 먼저 지정}"
python3 tools/c_deploy/device.py install --prefix "$HOME/robot-device-v1" \
  --device-id cctv-pi --domain-id "$ROS_DOMAIN_ID" --discovery LOCALHOST
"$HOME/robot-device-v1/device" check
"$HOME/robot-device-v1/device" check --ros
```

장비 ID는 `robot-pi`, `sub-pi`, `cctv-pi` 중 배정된 값이다. 기본 목록에는 개별 보드가 등록되지 않았다. 최초 현장 확인 때 출력한 board_id를 별도 장비 파일에 등록하고 다음 설치에 `--devices-file /절대경로/devices.json`을 지정한다. 장비 교체 시 등록을 다시 확인한다. 설치 폴더를 덮어쓰지 않는다. 업데이트는 새 폴더에 설치하고 복구는 이전 폴더의 실행 파일을 선택한다.

현장 승인 뒤 응답기만 켤 때는 해당 폴더의 `device run`을 사용한다. 전체 설치본에서는 `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`를 명시한 후 `ros2 launch robot_mission device_agent.launch.py device_id:=cctv-pi devices_file:=/절대경로/devices.json`을 쓸 수 있다. 두 방식을 동시에 실행하지 않는다. 임무 제어와 조회 응답기의 통신 범위를 분리한다.

## 3. 실물 설정 검사

로봇 Pi 임무 패키지의 환경을 불러온 셸에서 실제 지점·배터리·적재·시간 값이 비어 있는 템플릿이 거부되는지 확인한다. 이 단계는 종료 코드 1이 정상이다.

```bash
python3 "$C_RELEASE/source/tools/c_link_eval/real_preflight.py" --json
```

로봇 Pi의 board_id는 위 조회 응답기 설치 예시에서 새 폴더와 --device-id robot-pi를 지정하고 해당 폴더의 `device check` 출력으로 확인한다. 응답기를 시작할 필요는 없다.

실측값이 확보된 뒤에만 `$HOME/.config/robot-c`에 외부 YAML과 등록된 장비 JSON을 준비한다. 원본은 `$C_RELEASE/source/src/robot_mission/config/`에 있다. 설치 검사는 소스에서 복사한 모듈과 설정·메시지 정의의 해시를 확인한다. 빌드 과정에서 생성된 실행 파일과 메시지 코드 전체의 손상은 검출하지 못할 수 있다. 설치 폴더는 수정하지 않는다. 설정 폴더와 DB 폴더는 0700, 인증 정보와 설정은 0600으로 관리한다. 인증 정보는 소스와 명령 기록에 남기지 않는다.

```bash
: "${ROS_DOMAIN_ID:?팀 도메인을 먼저 지정}"
: "${A_INTERFACE_SHARE:?A 설치본의 project_robot_interfaces 공유 폴더를 먼저 지정}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p -m 700 "$HOME/.local/state/robot-c"
python3 "$C_RELEASE/source/tools/c_deploy/field.py" \
  --yaml "$HOME/.config/robot-c/mission.real.yaml" \
  --devices "$HOME/.config/robot-c/devices.json" --device robot-pi \
  --db "$HOME/.local/state/robot-c/mission.db" \
  --interface-share "$A_INTERFACE_SHARE"
```

C 설치본을 불러오지 않고 A 작업공간만 불러온 별도 셸에서 `ros2 pkg prefix --share project_robot_interfaces`로 확인한 경로를 사용한다. Gazebo와 같은 좌표는 실측 증거가 있을 때만 `--verified-points /절대경로/기록.json`을 추가한다. 점검기는 실물 설정, 보드와 모델, 메시지 정의, 외부 DB 경로를 대조하고 검토용 명령만 표시한다. 출력 명령을 자동 실행하지 않는다. 실물 모드에 DB 절대 경로가 없거나 YAML과 인자가 충돌하면 시작을 거부한다. 실행 전 C 패키지 세 개의 경로가 검사한 릴리스와 일치하는지 확인한다. LOCALHOST에서는 원격 CCTV를 직접 발견할 수 없다. 실제 입력 경로와 독립 정지 수단은 P3-4에서 따로 확인한다.

## 4. 롤백과 PC 검증

롤백은 압축을 푼 robot-c 디렉터리에서 설치 시 출력된 이전 ID를 PREVIOUS_ID에 지정하고 실행한다. 매번 새 셸에서 활성 경로를 다시 읽는다. 이전 버전과 DB 형식의 호환성, 미종료 임무 및 복구 잠금을 운영자가 확인한다. DB를 초기화하거나 잠금을 자동 해제하지 않는다.

```bash
python3 tools/c_deploy/release.py rollback "$PREVIOUS_ID"
python3 tools/c_deploy/release.py check
```

PC 검증에는 별도 루트를 지정한다. 설치 위치는 그 아래 `host-test/`로 한정된다.

```bash
T=$(mktemp -d)
python3 tools/c_deploy/release.py --host-test --root "$T" install
python3 tools/c_deploy/release.py --host-test --root "$T" check
```
