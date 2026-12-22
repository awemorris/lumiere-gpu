#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

XLS_DIR="${XLS_DIR:-/home/awe/tools/xls}"
INTERPRETER="${XLS_DIR}/interpreter_main"
PARSE_TYPECHECK="${XLS_DIR}/parse_and_typecheck_dslx_main"
IR_CONVERTER="${XLS_DIR}/ir_converter_main"
OPT_MAIN="${XLS_DIR}/opt_main"
CODEGEN="${XLS_DIR}/codegen_main"
DSLX_STDLIB="${XLS_DIR}/xls/dslx/stdlib"
DSLX_PATH="${SCRIPT_DIR}/gpu-1.0:${SCRIPT_DIR}"

if [[ ! -x "${INTERPRETER}" ]]; then
  echo "ERROR: XLS interpreter_main not found at ${INTERPRETER}" >&2
  echo "Set XLS_DIR=/path/to/xls or install Google XLS into /home/awe/tools/xls" >&2
  exit 1
fi

usage() {
  cat <<EOF
Usage: $0 <command> [args...]

Commands:
  test [file_or_dir...]     Run DSLX #[test] suites (default: all .x under hls/gpu-1.0/)
  typecheck [file...]       Parse and typecheck DSLX files
  codegen <file.x> <top> [combinational|pipeline] [stages]
                            Convert DSLX -> IR -> Opt IR -> Verilog (outputs to hls/build/)
  clean                     Remove hls/build/
EOF
}

collect_x_files() {
  if [[ $# -gt 0 ]]; then
    for arg in "$@"; do
      if [[ -d "${arg}" ]]; then
        find "${arg}" -name '*.x' | sort
      else
        echo "${arg}"
      fi
    done
  else
    find "${SCRIPT_DIR}/gpu-1.0" -name '*.x' | sort
  fi
}

cmd="${1:-test}"
shift || true

case "${cmd}" in
  test)
    mapfile -t files < <(collect_x_files "$@")
    if [[ ${#files[@]} -eq 0 ]]; then
      echo "No .x files found."
      exit 0
    fi
    passed=0
    failed=0
    for f in "${files[@]}"; do
      echo "=== Testing ${f} ==="
      if "${INTERPRETER}" \
          --dslx_stdlib_path="${DSLX_STDLIB}" \
          --dslx_path="${DSLX_PATH}" \
          "${f}"; then
        passed=$((passed + 1))
      else
        failed=$((failed + 1))
      fi
    done
    echo "Summary: ${passed} file(s) passed, ${failed} file(s) failed."
    [[ ${failed} -eq 0 ]]
    ;;
  typecheck)
    mapfile -t files < <(collect_x_files "$@")
    for f in "${files[@]}"; do
      echo "=== Typechecking ${f} ==="
      "${PARSE_TYPECHECK}" \
        --dslx_stdlib_path="${DSLX_STDLIB}" \
        --dslx_path="${DSLX_PATH}" \
        "${f}" >/dev/null
    done
    echo "Typechecked ${#files[@]} file(s) OK."
    ;;
  codegen)
    if [[ $# -lt 2 ]]; then
      usage
      exit 1
    fi
    src="$1"
    top="$2"
    gen="${3:-combinational}"
    stages="${4:-1}"
    build_dir="${SCRIPT_DIR}/build"
    mkdir -p "${build_dir}"
    base="$(basename "${src}" .x)_${top}"
    ir_file="${build_dir}/${base}.ir"
    opt_file="${build_dir}/${base}.opt.ir"
    v_file="${build_dir}/${base}.v"

    "${IR_CONVERTER}" \
      --dslx_stdlib_path="${DSLX_STDLIB}" \
      --dslx_path="${DSLX_PATH}" \
      --top="${top}" \
      "${src}" > "${ir_file}"

    "${OPT_MAIN}" "${ir_file}" > "${opt_file}"

    if [[ "${gen}" == "pipeline" ]]; then
      "${CODEGEN}" \
        --generator=pipeline \
        --pipeline_stages="${stages}" \
        --delay_model=unit \
        --reset=rst \
        --reset_active_low=false \
        "${opt_file}" > "${v_file}"
    else
      "${CODEGEN}" \
        --generator=combinational \
        "${opt_file}" > "${v_file}"
    fi
    echo "Generated ${v_file} ($(wc -l < "${v_file}") lines)"
    ;;
  clean)
    rm -rf "${SCRIPT_DIR}/build"
    ;;
  *)
    usage
    exit 1
    ;;
esac
