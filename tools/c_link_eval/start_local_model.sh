#!/usr/bin/env bash
# 온보드 참고 판단(onboard_inference.py)용 로컬 모델 서버 시작 예제. C 임의, 다른 파트 미합의.
# 이미 있는 llama-server 와 GGUF 파일만 쓴다. 설치·다운로드는 하지 않는다. Pi 에서 돌려 보지 않았다.
#
#   bash tools/c_link_eval/start_local_model.sh --check          # 파일만 확인하고 끝낸다
#   bash tools/c_link_eval/start_local_model.sh                  # 모델 서버만 띄운다
#   bash tools/c_link_eval/start_local_model.sh -- <명령> ...    # 서버와 명령을 함께 시작한다
#     예: ... -- ros2 run robot_mission mission_node
#     명령이 끝나면 서버도 끈다. 서버를 못 띄워도 명령은 그대로 돈다 (로컬 판단만 unavailable).
#     모델을 읽는 동안에도 기다리지 않는다. 그동안 로컬 판단은 '로컬 모델 준비 중'이다.
#
# 환경 변수
#   ONBOARD_MODEL_FILE   GGUF 파일 (필수). 추천: LGAI-EXAONE/EXAONE-4.0-1.2B-GGUF 의
#                        EXAONE-4.0-1.2B-Q4_K_M.gguf (약 812 MB, llama.cpp b5932 이상).
#                        이 모델의 라이선스는 비상업(NC)이다. 받기 전에 조건을 확인한다.
#   LLAMA_SERVER         llama-server 경로 (기본: PATH 에서 찾음)
#   ONBOARD_LOCAL_PORT   포트 (기본 18081). mission_node 쪽에도 같은 값을 준다
#   ONBOARD_THREADS      CPU 스레드 (기본 2: 주행·임무 노드 몫을 남긴다)
# API 판단은 mission_node 쪽 환경에 ANTHROPIC_API_KEY 를 준다. 이 서버에는 넘기지 않는다.
set -u

die() { echo "[로컬 모델] $*" >&2; exit 2; }

check() {
  SERVER=$(command -v -- "${LLAMA_SERVER:-llama-server}") || {
    echo "[로컬 모델] llama-server 없음: LLAMA_SERVER 에 경로를 주세요" >&2; return 1; }
  MODEL=${ONBOARD_MODEL_FILE:-}
  [ -n "$MODEL" ] || { echo "[로컬 모델] ONBOARD_MODEL_FILE 이 비어 있음" >&2; return 1; }
  [ -f "$MODEL" ] && [ -r "$MODEL" ] || {
    echo "[로컬 모델] 모델 파일을 읽을 수 없음: $MODEL" >&2; return 1; }
  [ "$(head -c 4 -- "$MODEL" | tr -d '\0')" = GGUF ] || {
    echo "[로컬 모델] GGUF 파일이 아님: $MODEL" >&2; return 1; }
}

PORT=${ONBOARD_LOCAL_PORT:-18081}
THREADS=${ONBOARD_THREADS:-2}
[[ $PORT =~ ^[1-9][0-9]{0,4}$ ]] && [ "$PORT" -le 65535 ] || die "포트가 잘못됨: $PORT"
[[ $THREADS =~ ^[1-9][0-9]{0,2}$ ]] || die "ONBOARD_THREADS 가 잘못됨: $THREADS"

serve() {     # 주소는 127.0.0.1 로 고정: 다른 기기에서 접속할 수 없다
  exec env -u ANTHROPIC_API_KEY nice -n 10 "$SERVER" -m "$MODEL" -a onboard-local \
    --host 127.0.0.1 --port "$PORT" -c 2048 -np 1 -t "$THREADS" --jinja --no-webui
}

case ${1:-} in
  --check)
    [ $# -eq 1 ] || die "--check 뒤에는 인자를 쓰지 않음"
    check || exit 2
    echo "[로컬 모델] 확인됨: $SERVER / $MODEL / 127.0.0.1:$PORT (실행하지 않음)" ;;
  '')
    check || exit 2
    serve ;;
  --)
    shift
    [ $# -gt 0 ] || die "-- 뒤에 명령이 없음"
    if check; then
      serve >&2 &
      PID=$!
      trap 'kill "$PID" 2>/dev/null; wait "$PID" 2>/dev/null' EXIT
    else
      echo "[로컬 모델] 서버 없이 명령만 시작" >&2
    fi
    "$@" ;;
  *) die "사용법: $0 [--check | -- 명령 ...]" ;;
esac
