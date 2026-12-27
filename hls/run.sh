#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
XLS_DIR="${XLS_DIR:-$(dirname "$(command -v interpreter_main 2>/dev/null || echo ./xls/interpreter_main)")}"
STDLIB="${XLS_DIR}/xls/dslx/stdlib"
STAGE1_DIR="${STAGE1_DIR:-${ROOT}/hls/stage1-xls}"
DSLX_PATH="${STAGE1_DIR}:${ROOT}/hls"

usage() {
  echo "Usage: $0 {typecheck|test} [file.x ...]"
  exit 1
}

[[ $# -lt 1 ]] && usage
CMD="$1"
shift

if [[ $# -gt 0 ]]; then
  FILES=("$@")
else
  mapfile -t FILES < <(find "${STAGE1_DIR}" -name '*.x' | sort)
fi

if [[ ${#FILES[@]} -eq 0 ]]; then
  echo "No .x files found under ${STAGE1_DIR}"
  exit 1
fi

case "${CMD}" in
  typecheck)
    for f in "${FILES[@]}"; do
      echo "[typecheck] ${f}"
      "${XLS_DIR}/parse_and_typecheck_dslx_main" \
        --dslx_stdlib_path="${STDLIB}" \
        --dslx_path="${DSLX_PATH}" \
        "${f}"
    done
    ;;
  test)
    for f in "${FILES[@]}"; do
      echo "[test] ${f}"
      "${XLS_DIR}/interpreter_main" \
        --dslx_stdlib_path="${STDLIB}" \
        --dslx_path="${DSLX_PATH}" \
        "${f}"
    done
    ;;
  *)
    usage
    ;;
esac
