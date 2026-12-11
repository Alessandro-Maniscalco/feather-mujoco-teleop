#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
umask 077

if [[ $(uname -s) != Darwin || $(uname -m) != arm64 ]]; then
    echo 'This setup requires native Apple Silicon macOS.' >&2
    exit 1
fi
if [[ $# != 1 ]]; then
    echo 'Usage: ./setup-macos.sh /path/to/feather-4310-model-inputs-20261202.tar.gz' >&2
    exit 2
fi
for dependency in uv npm ffmpeg livekit-server; do
    command -v "$dependency" >/dev/null || { echo "Install $dependency first." >&2; exit 1; }
done
xcrun --find clang >/dev/null

archive=$1
digest=efa697a78751035415f71b85df88bfe37b984a23301a5194abcae5a66d6b1db0
actual=$(shasum -a 256 < "$archive")
if [[ ${actual%% *} != "$digest" ]]; then
    echo 'The model-input archive does not match the pinned SHA-256.' >&2
    exit 1
fi

if [[ ! -e feather-4310-model-inputs ]]; then
    tar -xzf "$archive"
fi
candidate=$PWD/neck-follow/candidate
UV_PROJECT_ENVIRONMENT="$PWD/.venv" uv sync --project "$candidate" --frozen --python 3.12 --extra test --extra avc
npm --prefix "$candidate/operator/preview" ci --omit=dev --ignore-scripts
.venv/bin/python -B bootstrap_assets.py --model-root feather-4310-model-inputs/carm \
    --collision-profile feather-4310-model-inputs/collision_parts.json
if [[ ! -e local-model ]]; then
    .venv/bin/python -B minimal/build_feather_grippers.py \
        "$candidate" feather-4310-model-inputs/tools local-model
fi

export PYTHONPATH="$PWD/minimal:$candidate/src"
export MUJOCO_GL=cgl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv/bin/python -B - <<'PY'
from pathlib import Path

from native_driver import sdk
from runtime import configuration
from teleop_v2 import distance_batch, macos_preview

macos_preview.build()
distance_batch.build()
sdk.build()
sdk.prepare()
selected = configuration(Path('neck-follow/candidate'), Path('local-model/configuration.json'))
plant = selected.plant()
if len(plant.gripper_actuators) != 4:
    raise SystemExit('Expected the generated Linear 4310 model.')
print('Native Apple Silicon setup is ready.')
PY
