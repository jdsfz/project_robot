# Pi 4 (CCTV) 측정 요청 (12-22)

CCTV용 Raspberry Pi 4와 같은 네트워크의 PC에서 SSH로 작업하는 사람(또는 LLM)에게 그대로 전달하는 요청문입니다. 접속 주소와 계정은 저장소에 적지 않고 따로 전달합니다. 로봇 Pi 5 측정([Pi_측정_요청_1222.md](Pi_측정_요청_1222.md))은 Pi 4에 그대로 쓸 수 없어 CCTV 쪽을 따로 재는 요청입니다.

## 지켜야 할 것

- 사람 촬영은 하지 않고 영상·사진은 저장하지 않습니다. 카메라는 벽이나 빈 장면을 향하게 둡니다.
- Pi와 PC에 프로그램 설치, 방화벽·네트워크 설정 변경, WSL 종료·재시작은 먼저 실행할 명령을 보여 주고 **승인을 받습니다.** 임시로 바꾼 것은 되돌리고 되돌렸는지 확인합니다.
- 못 잰 항목은 추정하지 말고 "미확인"과 이유를 적습니다.
- 로봇 Pi 5와 호스트명·IP가 겹치지 않아야 합니다. 호스트명은 Pi에 설정된 `cctvpi-desktop`을 그대로 쓰고 바꾸지 않습니다(12-23).

## 현재 상태

- Raspberry Pi 4, 마이크로SD 16 GB(이전에 로봇 Pi 5에서 쓰던 카드를 새 이미지로 다시 쓴 것). OS만 설치된 상태이며 아직 아무것도 설정하지 않았습니다.
- 카메라는 **Raspberry Pi Camera Rev 1.3**(OV5647 센서, CSI 연결)로 적혀 있다고 전달받았습니다. 직접 확인한 값은 아닙니다(0번에서 확인).
- CSI 카메라는 MJPEG를 직접 내보내지 않고 센서 원본(raw)을 받아 **Pi 4 CPU가 JPEG로 압축**해야 합니다(Pi 5의 USB 웹캠은 카메라가 MJPG를 출력). 그래서 Pi 5와 같은 방식으로 `/dev/video0`을 읽을 수 없을 수 있고, 같은 CPU 사용률·fps가 나온다고 볼 수 없습니다.
- 이 Pi는 CCTV 영상을 PC로 보내는 역할입니다(DEC-011). 인식은 PC에서 하는 것이 제안이라 추론 속도는 재지 않습니다.

## 측정 항목

### 0. 기본 정보 (읽기만, 설치 없음)

- `cat /etc/os-release`, `uname -a`, `cat /proc/device-tree/model`, `nproc`, `free -h`, `df -h`
- `lsusb`, `v4l2-ctl --list-devices`(없으면 "미설치"로 적고 설치하지 않음), `ls /dev/video*`, `vcgencmd get_camera`
- 카메라 종류와 지원 형식·해상도·fps(`v4l2-ctl --list-formats-ext`가 되면)
- CSI 카메라 인식 여부: `vcgencmd get_camera`(안 되면 "미확인"), `dmesg | grep -i -E "ov5647|unicam|camera"`, `ls /dev/media* /dev/v4l-subdev*`, `/boot/firmware/config.txt`의 `camera_auto_detect`·`dtoverlay`, `libcamera-hello --list-cameras` 또는 `rpicam-hello --list-cameras`(없으면 "미설치"로 적고 설치하지 않음)
- 호스트명, `wlan0`·`eth0` IP

### 1. Wi-Fi 접속 확인 (가장 먼저)

목적: 2.4 GHz는 Pi 5 기준 19 fps에 확인 응답 p95 2.4초라 쓸 수 없었습니다. Pi 4도 5 GHz에 붙어야 합니다.

- `iw dev wlan0 link`로 SSID·주파수·채널·신호·비트레이트, `iw dev wlan0 get power_save`(절전 상태)
- 5 GHz(`U_CLASS_5G`, 채널 149)가 아니면 접속 방법만 보고하고, 설정 변경은 명령을 보여 주고 승인받은 뒤 합니다.
- `ping -I wlan0 -c 100 -i 0.2 <PC 주소>`의 손실률·평균·최대

### 2. 카메라 단독 성능

- 카메라 노드나 다른 프로그램이 이미 쓰는지 확인(`fuser /dev/video0`)
- CSI 카메라는 장치가 raw로만 열리고 MJPEG가 안 나올 수 있습니다. 쓸 수 있는 도구가 있으면(`rpicam-vid --codec mjpeg`, `libcamera-vid`, 또는 GStreamer `libcamerasrc`) 그것으로, 없으면 어떤 경로가 안 되는지만 적고 설치는 승인받은 뒤 합니다. 소프트웨어 JPEG 압축의 **CPU 사용률이 핵심 값**입니다.
- MJPEG 640×480 30 fps 요청으로 **60초 3회** 캡처만 하고(저장하지 않음, 버림) 회차별 실제 fps, 프레임 크기 평균, 프로세스 CPU 사용률(`top -b` 또는 `pidstat`), 온도 변화(`vcgencmd measure_temp` 시작·끝, `vcgencmd get_throttled`)를 기록합니다.
- 해당 형식이나 해상도가 안 되면 되는 조합과 fps를 적습니다.

### 3. 영상 전송 (5 GHz)

목적: Pi 5(12-22)는 28.81 fps·12.65 Mbit/s였습니다. Pi 4는 CPU·Wi-Fi 칩이 달라 같은 값이 나올지 모릅니다.

- Pi가 `wlan0`으로 PC에 접속해 640×480 MJPEG 30 fps를 **60초씩 3회** 보냅니다. 영상은 저장하지 않습니다.
- PC 수신 쪽에서 프레임이 완전히 도착한 시각을 `time.perf_counter()`로 기록합니다.
- 기록: 회차별 수신 프레임 수·fps·Mbit/s, 프레임 간격 평균·중앙값·p95·p99·**최대**, 간격 **200 ms 초과 횟수**와 **1000 ms 초과 횟수**, 가장 긴 간격이 생긴 시각(회차 시작 기준 초)
- 같은 회차에서 `ping -I wlan0 -i 0.2`를 같이 돌려 간격이 긴 시각에 ping도 튀는지 봅니다.
- 보내는 동안 Pi 4의 CPU 사용률과 온도를 같이 적습니다.

### 4. 시계

- `timedatectl`, `chronyc tracking`(또는 `timedatectl timesync-status`)의 동기화 소스·오프셋
- PC가 TCP 서버를 돌리고 Pi가 접속해 시각 요청·응답을 20회 주고받습니다. `offset = Pi 시각 − (요청 보낸 PC 시각 + 응답 받은 PC 시각)/2`와 왕복 시간을 구해 **offset 중앙값·최소·최대**를 적습니다(왕복이 가장 짧은 5회 요약 포함).
- Pi 4에는 RTC가 없어 부팅 직후 시각이 틀릴 수 있습니다. 부팅 뒤 동기화까지 걸린 시간(`journalctl -b`의 시각 조정 로그)을 적습니다.

### 5. 로봇 Pi 5와 동시 전송 (로봇 Pi 5가 준비되었을 때만)

목적: 로봇+CCTV 동시 전송은 합계 약 25 Mbit/s로 계산만 했고 측정한 적이 없습니다.

- 두 Pi가 같은 5 GHz 공유기에서 **60초 동시에** 640×480 MJPEG 30 fps를 보냅니다. Pi별 fps·프레임 간격 최대·200 ms 초과 횟수를 3번과 같은 형식으로 적습니다.
- 로봇 Pi 5가 아직 새 이미지 설정 전이면 "미확인(상대 Pi 미준비)"로 적습니다.

## 보고 형식

| 항목 | 결과(값·단위) | 실행한 명령 | 측정 시각 | 미확인이면 이유 |
|---|---|---|---|---|

2번·3번·5번은 회차별 표를 따로 붙이고, 4번은 offset 20개 값을 목록으로 붙입니다. 임시로 바꾼 설정(방화벽 규칙, 호스트명, Wi-Fi 설정 등)을 되돌렸는지 마지막에 적습니다.
