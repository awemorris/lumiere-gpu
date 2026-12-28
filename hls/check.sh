#!/bin/sh
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib
#
# Typechecks the DSLX files, runs their tests, and converts them to XLS IR.
#
#   sh hls/check.sh [FILE.x ...]	(default: every file of hls/atg3)
#
# XLS_DIR is the directory of the XLS binaries (default ~/tools/xls).  The IR
# goes to build/hls/.  Exits non-zero when a file fails.
set -u
hls=$(cd "$(dirname "$0")" && pwd)
xls=${XLS_DIR:-$HOME/tools/xls}
out=$(dirname "$hls")/build/hls
std="--dslx_stdlib_path=$xls/xls/dslx/stdlib"
path="--dslx_path=$hls/atg3"

[ -x "$xls/interpreter_main" ] || { echo "check.sh: no XLS binaries in $xls (set XLS_DIR)" >&2; exit 2; }
mkdir -p "$out" || exit 1
[ $# -gt 0 ] || set -- "$hls"/atg3/*/*.x

rc=0
for f in "$@"; do
	name=$(basename "$f" .x)
	if ! timeout 600 "$xls/parse_and_typecheck_dslx_main" "$std" "$path" \
		--warnings_as_errors=true "$f" >/dev/null; then
		echo "FAIL $name (typecheck)"
		rc=1
	elif ! timeout 1800 "$xls/interpreter_main" "$std" "$path" --compare=none "$f" \
		>"$out/$name.log" 2>&1; then
		tail -n 20 "$out/$name.log"
		echo "FAIL $name (tests, $out/$name.log)"
		rc=1
	elif ! timeout 900 "$xls/ir_converter_main" "$std" "$path" \
		--warnings_as_errors=true "$f" >"$out/$name.ir"; then
		echo "FAIL $name (IR conversion)"
		rc=1
	else
		echo "PASS $name"
	fi
done
exit $rc
