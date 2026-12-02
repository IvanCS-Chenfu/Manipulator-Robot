#!/usr/bin/env bash

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python_path="${workspace_dir}/.venv/bin/python"
if [[ ! -x "${python_path}" ]]; then
  echo "No existe ${python_path}; ejecuta bash install_pinocchio.sh desde el workspace." >&2
  return 1 2>/dev/null || exit 1
fi

export PINOCCHIO_PYTHON_SITES="$("${python_path}" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
unset workspace_dir python_path
