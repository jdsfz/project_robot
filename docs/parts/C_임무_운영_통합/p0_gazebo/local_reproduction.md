# 로컬 LLM 비교와 Gazebo 연동 재현 절차

2026-12-29 · C 임의 절차, 다른 파트 미합의

이 문서는 실행 방법과 해석 한계만 적는다. 시험 결과나 모델 추천은 담지 않는다. 실물 Pi·모터·카메라는 필요 없고 접속하지도 않는다. 모든 명령은 저장소 루트의 bash에서 실행한다.

| 도구 | 하는 일 | ROS·Gazebo |
|---|---|---|
| `tools/c_link_eval/p0_benchmark.py` | 고정된 상태 20개를 모델에 두 번씩 물어 규칙과 비교 | 불필요 |
| `tools/c_link_eval/p0_local.sh` | 로컬 모델 서버, Gazebo, Nav2, 인식, 임무 노드를 함께 실행 | 필요 |

## 1. 모델 지정

파일은 미리 준비되어 있어야 한다. 아래 명령은 내려받기를 하지 않는다. 경로는 비교할 모델에 맞게 바꾼다.

```bash
export ONBOARD_MODEL_FILE="$PWD/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf"
export LLAMA_SERVER="$(find "$PWD/build/onboard-llm" -type f -name llama-server -print -quit)"
export LD_LIBRARY_PATH="$(dirname "$LLAMA_SERVER"):${LD_LIBRARY_PATH:-}"
export ONBOARD_THREADS=2
bash tools/c_link_eval/start_local_model.sh --check
sha256sum "$ONBOARD_MODEL_FILE"
"$LLAMA_SERVER" --version
```

`--check`는 파일만 확인하고 모델을 실행하지 않는다. 해시, 서버 버전, 스레드 수, PC 사양을 결과와 함께 기록한다. 모델마다 라이선스가 다르다. `start_local_model.sh`는 위 EXAONE 모델을 "비상업(NC)"으로 안내한다.

## 2. 모델만 비교

`p0_benchmark.py`를 직접 실행하면 **`ONBOARD_MODEL_FILE`을 무시하고** `build/onboard-llm/*.gguf`를 모두 차례로 시험한다. 지정한 모델 하나만 시험하려면 같은 파일의 `evaluate`를 부른다.

```bash
bench=$(mktemp -d)
PYTHONPATH="$PWD/src/robot_mission:$PWD/tools/c_link_eval" python3 - "$bench" <<'PY'
import os, sys
from pathlib import Path
from p0_benchmark import evaluate
evaluate(Path(os.environ['ONBOARD_MODEL_FILE']), Path(os.environ['LLAMA_SERVER']),
         Path(sys.argv[1]), 18160)
PY
```

폴더 안의 모델을 모두 비교할 때는 아직 없는 출력 폴더를 준다.

```bash
PYTHONPATH="$PWD/src/robot_mission" python3 tools/c_link_eval/p0_benchmark.py "$bench/all"
```

- 모델과 같은 폴더의 `model.json` 또는 `*-GGUF.json`에 같은 SHA-256이 있어야 한다. 없으면 `missing verified hash`로 멈춘다.
- 스레드 수는 스크립트가 2로 고정한다. `ONBOARD_THREADS`를 바꿔도 적용되지 않는다.
- 포트는 18160번부터 모델마다 하나씩 쓴다. 비어 있어야 한다.
- 결과는 `<모델>.json`, 서버 기록은 `<모델>.log`에 남는다. 한 모델이 실패하면 뒤의 모델은 실행되지 않는다.

| 항목 | 뜻 |
|---|---|
| `n` | 집계한 응답 수. 20개 상태 × 2회이며 준비 요청 1회는 뺀다 |
| `valid` | 형식에 맞게 `proceed`, `hold`, `return_base` 중 하나를 고른 수. 상황에 맞는지는 보지 않는다 |
| `correct` | `valid`이면서 `rule()`이 정한 동작과 같은 수. 선택 이유는 비교하지 않는다 |
| `median_ms`, `p95_ms` | 실패와 시간 초과까지 포함한 응답 시간 |
| `load_s`, `peak_mib` | 서버 준비 시간, 서버 프로세스의 최대 상주 메모리 |

## 3. Gazebo와 함께 실행

[시험 기록의 재현 절](README.md#재현)에서 환경 변수 설정, 빌드, `source`까지만 먼저 한다. `p0_stack.py`는 따로 켜지 않는다. `p0_local.sh`가 직접 켜므로 두 번 실행하면 충돌한다. 1절의 변수를 설정한 같은 셸에서 이어서 실행한다.

```bash
export ONBOARD_LOCAL_PORT=18081
unset P0_HAIKU
out="$(mktemp -d)/local"
bash tools/c_link_eval/p0_local.sh "$out" normal-1 internet-moving internet-receipt
echo "종료 코드: $?"
```

- `ONBOARD_MODEL_FILE`을 생략하면 스크립트가 EXAONE 기본 경로를 쓴다. 모델을 비교할 때는 항상 직접 지정하고 `$out/llama.log`에서 읽은 파일을 확인한다.
- 출력 폴더는 없어야 하고 상위 폴더는 있어야 한다. 모델을 바꿀 때마다 새 폴더를 쓴다.
- `P0_HAIKU=1`이면 실제 외부 API도 호출한다. 로컬 전용 시험에서는 설정하지 않는다.
- 시나리오를 생략하면 위 세 가지를 실행한다. 정상 배송 반복은 `normal-1`부터 `normal-9`까지 지정할 수 있다.

| 위치 (`$out` 기준) | 내용 |
|---|---|
| `llama.log` | 모델 서버 기록 |
| `test/live/*.log` | Gazebo, Nav2, 인식 기록 |
| `test/suite/<시나리오>/` | `mission.db`, `mission.log`, `events.jsonl`, `result`, 화면 |
| `test/suite/report.json` | 시나리오별 판정 |

`report.json`에서 `passed`, `local_proceed`, `offline`을 함께 본다. `evidence`의 결정 기록에서는 `model`이 `local-only`, `local_backend`가 `llama.cpp`인지 확인한다. `local_backend`가 `rule`이면 LLM 시험이 아니다.

`result`의 0은 시험기가 끝까지 진행했다는 뜻이고, 3은 예상하지 못한 미수령 복귀다. 0만으로 합격 처리하지 않는다. 그 밖의 코드가 나오면 남은 시나리오와 `report.json` 없이 중단된다. 계획한 횟수를 분모로 두고 완료, 미수령 복귀, 시험기 오류, 미실행을 나눠 적는다. 실패한 회차도 지우지 않는다.

## 4. 해석 한계

기존 기록에서 그대로 인용한 한계다.

> "Pi 에서 돌려 보지 않았다." — `tools/c_link_eval/start_local_model.sh`

> "물리 케이블·전원·모든 DDS 경로의 단절은 시험하지 않았다." — [README.md](README.md)

> "시험기의 수령 서비스 호출은 실제 물품 전달이나 안전모 착용을 증명하지 않는다." — [README.md](README.md)

스크립트 구조에서 나오는 한계는 다음과 같다.

- `correct`는 C가 정한 규칙과의 일치 수다. 독립된 정답률이나 안전성 지표가 아니다.
- 프롬프트(`action_prompt`)에 상황별 정답 표가 들어 있다. 이 시험은 표를 따르는지 보는 것이며 스스로 상황을 판단하는 능력은 보지 않는다. 프롬프트나 선택지가 바뀌면 이전 결과와 직접 비교하지 않는다.
- 상태가 20개뿐이고 같은 상태를 두 번 묻는다. 두 번째 응답을 새로운 사례로 보지 않는다. 작은 차이로 모델 순위를 정하지 않는다.
- 모델만 비교할 때는 Gazebo와 인식 부하가 없다. PC에서 잰 시간과 메모리로 Pi 5의 속도, 발열, 동시 실행 가능 여부를 판단하지 않는다.
- Gazebo 연동(`p0_runtime.py`)은 규칙과 다른 LLM 답을 거절하고, 표시되는 이유 문구도 규칙에서 가져온다. 따라서 통과한 회차의 `local`은 항상 규칙과 같다. 오답 수는 이 값으로 알 수 없으므로 모델 비교 결과와 거절 기록을 따로 본다.
- 인터넷 단절은 시험 토픽으로 만든 모의 상태다. PC의 실제 인터넷은 끊지 않는다.
- 인터넷·CCTV 상실에 따른 복귀는 C의 규칙이 결정한다. 복귀 성공을 LLM의 판단 능력으로 해석하지 않는다.
- 한 번 실행하는 동안 Gazebo, Nav2, 인식, 모델 서버는 계속 켜져 있다. 시나리오마다 새로 만드는 것은 임무 노드와 DB뿐이므로 서로 완전히 독립된 시험이 아니다.
