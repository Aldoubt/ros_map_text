#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${SCRIPT_DIR}/.venv"

if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
  echo "Virtual environment not found: ${VENV_DIR}" >&2
  echo "Please run: bash tools/semantic_map_gui/setup_venv.sh" >&2
  exit 1
fi

source "${VENV_DIR}/bin/activate"
python "${SCRIPT_DIR}/semantic_map_gui.py" "$@"
