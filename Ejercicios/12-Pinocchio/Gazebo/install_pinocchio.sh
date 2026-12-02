#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python3 -m venv "${workspace_dir}/.venv"
"${workspace_dir}/.venv/bin/python" -m pip install \
  -r "${workspace_dir}/requirements-pinocchio.txt"
