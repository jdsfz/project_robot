# P1 로그 보존과 용량 확인

저장소 루트에서 [C 로그 관리 도구](../../../../src/robot_mission/robot_mission/project_logs.py)를 실행한다. 다음 명령은 파일의 크기와 보존 기간만 읽는다.

```bash
log_tool=src/robot_mission/robot_mission/project_logs.py
python3 "$log_tool" audit --days 30 --budget-mib 128
```

- `total_bytes`는 `log/C` 아래 일반 파일 크기의 합계다. 파일시스템의 실제 할당량과 차이가 있을 수 있다. 심볼릭 링크와 링크 대상은 제외한다.
- `bytes_by_kind`에서 Gazebo, P1, 실물, LLM을 따로 확인한다. `pending` 등 다른 폴더는 `other`에 포함한다. `legacy_p1_bytes`는 P1 소계 중 기존 날짜 형식으로 기록한 양이다.
- `expired_runs`와 `expired_bytes`는 점검 기준일보다 오래된 완료 표시가 있는 관리 폴더와 파일 크기를 보여 준다. `retained_bytes`는 이를 제외한 크기다.
- `--budget-mib`를 생략하면 용량 한도는 설정되지 않는다. 지정하면 `over_budget_bytes`에 초과량을 표시한다. 128 MiB는 점검 예시다. 용량을 초과해도 기록을 중단하거나 파일을 삭제하지 않는다.
- `--days`는 모의 점검에만 적용한다. 해당 옵션은 기존 `expired` 명령의 30일 보존 기준을 변경하지 않는다. `audit`에는 삭제 옵션이 없다.

## 새 P1 실행 관리

```bash
root=$(python3 "$log_tool" new p1)
```

생성된 `log/C/p1/YYYY-MM-DD/HHMMSS-ID` 아래에 한 번의 전체 시험 기록을 모은다. 모든 하위 시험과 ROS·Gazebo 프로세스가 종료되고 판정 기록까지 생성된 뒤에만 `python3 "$log_tool" finish "$root"`를 실행한다. 이 명령이 남기는 완료 표시는 시험 성공 여부를 뜻하지 않는다. 진행 중이거나 완료 표시가 없는 폴더, 기존 `log/C/p1/YYYYMMDD-HHMMSS` 형식, 미전송 기록 폴더는 용량 점검에 포함하되 정리 후보에서 제외한다.

## 2026-12-30 점검 결과

| 항목 | 점검 시점의 파일 크기 |
|---|---:|
| 기존 Gazebo | 43,500,086 B |
| 기존 P1 | 11,892,336 B |
| 전체 | 55,392,422 B |
| 30일 초과 완료 기록 | 0 B |
| 128 MiB 예시 기준 초과 | 0 B |
| 1 MiB 예시 기준 초과 | 54,343,846 B |

두 점검에서 실제 삭제는 수행하지 않았다. 기존 로그와 신규 보존 검사 테스트 12건이 통과했다. 시험 중인 워크스페이스의 크기는 측정 이후 변할 수 있다.
