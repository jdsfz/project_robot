#!/usr/bin/env bash
# WSL의 D3D12 종료 충돌을 피하려고 시험 서버에서만 Mesa 소프트웨어 렌더링을 사용한다.
set -eu
if [[ $# != 1 || ! -f $1 || ${GZ_IP:-} != 127.0.0.1 || -z ${GZ_PARTITION:-} ]]; then
    echo "Expected a local SDF file, GZ_IP=127.0.0.1 and a dedicated GZ_PARTITION" >&2
    exit 2
fi
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
exec gz sim -r -s --headless-rendering "$(realpath -- "$1")"
