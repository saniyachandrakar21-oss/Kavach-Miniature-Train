#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

echo "Starting Kavach Miniature Train Hardware Dashboard..."
if [ -x ".venv/bin/python" ]; then
  exec .venv/bin/python kavach_manager.py --dashboard
else
  exec python3 kavach_manager.py --dashboard
fi
