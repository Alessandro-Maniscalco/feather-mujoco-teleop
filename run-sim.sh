#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ${1:-} == --help ]]; then
    printf '%s\n' 'Use --adb-wifi as the first argument for Wi-Fi Android debugging.' \
      'Add --handoff-practice after --adb-wifi for the pickup and handoff scene.'
    exec .venv/bin/python -B minimal/preview.py --help
fi

if [[ ! -x .venv/bin/python || ! -f local-model/configuration.json ]]; then
    printf '%s\n' 'Complete docs/QUEST_4310_SETUP.md before starting Feather.' >&2
    exit 1
fi

local_bin="$HOME/.local/share/feather-quest/bin"
if [[ -x "$local_bin/livekit-server" ]]; then
    export PATH="$local_bin:$PATH"
fi
if [[ $(uname -s) == Darwin ]]; then
    export MUJOCO_GL=cgl
else
    export MUJOCO_GL=egl
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

mkdir -p output
run_directory=$(mktemp -d "$PWD/output/feather-sim.XXXXXXXX")
printf 'Session output: %s\n' "$run_directory/session"
if [[ ${1:-} == --adb-wifi ]]; then
    shift
    if [[ ${1:-} == --handoff-practice ]]; then
        shift
        .venv/bin/python -B minimal/adb_wifi_preview.py "$PWD/local-model/configuration.json" "$run_directory" --handoff-practice
    else
        .venv/bin/python -B minimal/adb_wifi_preview.py "$PWD/local-model/configuration.json" "$run_directory"
    fi
    set -- --network-rejoin --latency-profile wan-mujoco-v1 \
        --configuration "$run_directory/adb-wifi-configuration.json" "$@"
fi
exec .venv/bin/python -B minimal/preview.py --seconds 120 \
    --configuration "$PWD/local-model/configuration.json" \
    --output "$run_directory/session" "$@"
