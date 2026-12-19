# B↔C 연동 시험 스크립트 (12-18)

Gazebo에서 실제 B 인식 노드와 C `mission_node`·모의 A(`mock_a`)를 함께 띄워 예외 시나리오를 확인한 스크립트입니다. 결과는 [B 진행기록 4장 12-18](../../docs/parts/B_영상인식_대상관리/작업계획_및_진행기록.md)과 B 협업요청 C-2.2에 있습니다.

```bash
colcon build            # 먼저 빌드
bash tools/c_link_eval/run.sh <모드>
```

| 모드 | 내용 |
|---|---|
| `kill` | 이동 중 B 노드 종료 |
| `empty` | 사람 없는 장면에서 승인 |
| `cam` | 이동 중 영상만 끊기 (`relay.py` 종료) |
| `restart` | 이동 중 B 재시작, `session_id` 변경 확인 |
| `lat` | 촬영→B 출력 지연 60초 측정 |

- 필요: ROS 2 Jazzy, 인식 모델 가상환경 `~/venvs/ppe-train`, 가중치(`perception.yaml` 참고).
- 로그는 git 밖 `~/ppe_runs/c_link_eval/`(환경 변수 `OUT`으로 변경)에 남습니다. 12-18 원본 로그는 `~/ppe_runs/gazebo_c_1218/`.
- 시험 중 `pkill -f perception_node`·`relay.py`를 실행하므로, 같은 PC에서 따로 띄운 같은 이름의 프로세스도 종료됩니다.
- **12-18 시점 C 코드 기준입니다.** 저장소에 올리며 경로만 바꿨고, 이후 바뀐 C 임무 노드로는 다시 실행해 보지 않았습니다.
