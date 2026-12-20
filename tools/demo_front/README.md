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
bash tools/demo_front/run.sh          # 화면과 함께 띄우고 서비스는 손으로 호출
GZ_FLAGS="-r -s" bash tools/demo_front/run.sh auto   # 화면 없이 승인→수령→복귀 자동 점검
```

- 손으로 시연할 때는 도착 뒤, 수령 전에 `python3 tools/demo_front/swap.py`로 작업자를 착용 모델로 바꿉니다(`off`를 붙이면 되돌림). 그 터미널에도 `source /opt/ros/jazzy/setup.bash && source install/setup.bash`가 필요합니다.
- `auto swap`은 도착 뒤 작업자를 착용 모델로 바꾼 뒤 수령합니다. `BAG=1`을 붙이면 B 관측·C 임무 상태·TF·odom을 `bag`으로 남깁니다.
- 같은 터미널의 `Ctrl+C`로 끝냅니다. 이 스크립트가 띄운 프로세스만 종료합니다.
- A·C 파일은 바꾸지 않습니다. 시작 위치는 `nav.launch.py` 인자, 지점은 `mission.gazebo.yaml` 사본으로 넘깁니다.
- **알려진 문제:** 시스템 시각이 뒤로 가는 PC(이 WSL)에서는 A `robot_status`가 끊겨 C가 `robot_state_lost`로 잠글 수 있습니다(B 협업요청 A-2 #5). 잠기면 로봇 정지를 확인하고 `recover`.
- 화면을 켜면 시뮬이 느려지므로 이 스크립트는 B의 `health.min_rate_hz`를 5 → 2로 낮춘 사본을 씁니다. 지연 0.5초·끊김 2초 검사는 그대로입니다.
- 12-19 화면 켠 실행에서 승인→수령→복귀를 1회 완료했습니다(A `robot_status` 타이머를 빌드 사본에서 임시 수정한 상태). 서비스를 손으로 부르는 방식은 시험하지 않았습니다.
- 로그는 `~/ppe_runs/demo_front/`(git 밖). 인식 모델 가상환경 `~/venvs/ppe-train`(`PPE_VENV`로 변경)이 필요합니다.
