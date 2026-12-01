#!/usr/bin/env bash
set -euo pipefail
TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$TASK_ROOT"
TASK_PYTHON="${ISAAC_PYTHON:-python3}"
exec "$TASK_PYTHON" "$TASK_ROOT/run_with_usd.py" "$TASK_ROOT/assemble_scene.py"
