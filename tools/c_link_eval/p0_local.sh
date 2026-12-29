#!/usr/bin/env bash
# Local-only by default. P0_HAIKU=1 additionally uses the real external API.
set -eu
source tools/c_link_eval/p0_logs.sh
export P0_LOCAL_LLM=1
export ONBOARD_LOCAL_PORT=${ONBOARD_LOCAL_PORT:-18081}
export ONBOARD_MODEL_FILE=${ONBOARD_MODEL_FILE:-"$PWD/build/onboard-llm/EXAONE-4.0-1.2B-Q4_K_M.gguf"}
if [[ -z ${LLAMA_SERVER:-} ]]; then
  LLAMA_SERVER=$(find "$PWD/build/onboard-llm" -type f -name llama-server -print -quit)
  export LLAMA_SERVER
fi
export LD_LIBRARY_PATH="$(dirname "$LLAMA_SERVER"):${LD_LIBRARY_PATH:-}"
bash tools/c_link_eval/start_local_model.sh --check
bash tools/c_link_eval/start_local_model.sh >"$root/llama.log" 2>&1 &
server=$!
cleanup() {
  kill -TERM "$server" 2>/dev/null || true
  wait "$server" || true
}
trap 'cleanup; finish_logs' EXIT
trap 'exit 130' INT TERM
for ((i=0;i<90;i++)); do
  kill -0 "$server"
  if curl --noproxy '*' -sf --max-time 2 "http://127.0.0.1:$ONBOARD_LOCAL_PORT/health" >/dev/null; then
    kill -0 "$server"
    grep -q 'listening' "$root/llama.log" || { sleep 1; continue; }
    if [[ $# == 0 ]]; then set -- normal-1 internet-moving internet-receipt; fi
    bash tools/c_link_eval/p0_repeat.sh "$root/test" "$@"
    exit 0
  fi
  sleep 1
done
echo 'Local inference server unavailable' >&2
exit 1
