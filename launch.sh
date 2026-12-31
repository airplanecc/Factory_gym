#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
local_gym="$project_dir/../../../EmbodiedTaskScene/roboverse/third_party/isaacgym"
local_python="${HOME}/.conda/envs/virtualhome/bin/python"

gym_python="${ISAAC_GYM_PYTHON:-python}"
if [[ -z "${ISAAC_GYM_PYTHON:-}" && -x "$local_python" && -d "$local_gym/python/isaacgym" ]]; then
    gym_python="$local_python"
fi
if [[ -z "${ISAAC_GYM_ROOT:-}" && -d "$local_gym/python/isaacgym" ]]; then
    ISAAC_GYM_ROOT="$local_gym"
fi
if [[ -n "${ISAAC_GYM_ROOT:-}" ]]; then
    export PYTHONPATH="$ISAAC_GYM_ROOT/python${PYTHONPATH:+:$PYTHONPATH}"
fi

python_lib=$("$gym_python" -c 'import sys; from pathlib import Path; print(Path(sys.prefix) / "lib")')
export LD_LIBRARY_PATH="$python_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONDONTWRITEBYTECODE=1
if [[ "${1:-}" == patrol ]]; then
    exec "$gym_python" "$project_dir/patrol.py"
fi
exec "$gym_python" "$project_dir/run.py" "$@"
