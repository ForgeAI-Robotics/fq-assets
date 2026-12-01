#!/usr/bin/env bash
set -euo pipefail
TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# The caller may still be inside a removed legacy asset directory.
cd -- "$TASK_ROOT"
export PYTHONDONTWRITEBYTECODE=1
export OMNI_KIT_ACCEPT_EULA=YES
export XDG_CACHE_HOME="$TASK_ROOT/runtime/cache"
mkdir -p "$XDG_CACHE_HOME" "$TASK_ROOT/logs"
unset PYTHONPATH
exec "${ISAAC_PYTHON:-python3}" "$TASK_ROOT/open_isaac.py" "$@"
