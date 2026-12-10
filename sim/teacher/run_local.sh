#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
venv=${MTRX_SIM_VENV:-"$HOME/.venvs/mtrx3700-sim"}
python="$venv/bin/python"
if [ ! -x "$python" ]; then
  echo "Missing simulation environment: $venv; see sim/teacher/LOCAL_RUN.md" >&2
  exit 1
fi
"$python" -c 'import numpy, matplotlib, PIL' || { echo "Install requirements.txt in $venv; see LOCAL_RUN.md" >&2; exit 1; }
exec "$python" "$here/run.py" "$@"
