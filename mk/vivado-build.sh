#!/bin/bash
# Builds a board top with Vivado in non-project batch mode
# (mk/vivado-build.tcl).  Output stays under build/vivado/ (not in git).
#   mk/vivado-build.sh BOARD TOP     e.g. mk/vivado-build.sh kc705 atg_kc705_top
# BOARD is a directory of boards/ with TOP.v and TOP.xdc; the part is the
# board's (kc705: xc7k325tffg900-2; PART overrides).
# VIVADO is the installation's settings64.sh (default
# $HOME/opt/amd/2026.1/Vivado/settings64.sh).  Vivado 2026.1 needs a
# license file even for the free parts: XILINXD_LICENSE_FILE, by default
# $HOME/Xilinx.lic when it exists.  Debian 13 has no libncurses.so.5,
# which Vivado's Tcl start-up loads; the installation's Ubuntu/24 directory
# has one, so it goes first on LD_LIBRARY_PATH when the host lacks it.
# Standard input is /dev/null (Vivado waits on it after an error).
# Prints the utilisation's main rows, WNS/WHS and the bitstream's hash.
# VIVADO_TIMEOUT (default 1800 s) bounds the run.  VIVADO_IP names a
# directory of generated IP cores (boards/BOARD/ip.tcl's OUT) that the
# build reads (kc705: the MIG, the PCIe bridge and the AXI cores).
# VIVADO_LOCK (default /tmp/zedbsd-vivado.lock): the run holds it, one
# Vivado at a time on the host.  VIVADO_OUT replaces the output directory
# (default build/vivado/TOP).  VIVADO_STRATEGY, VIVADO_*_DIRECTIVE and
# VIVADO_FROM_SYNTH: mk/vivado-build.tcl.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu
trap 'sync' EXIT
[ $# -eq 2 ] || { echo "usage: vivado-build.sh BOARD TOP" >&2; exit 2; }
root=$(cd "$(dirname -- "$0")/.." && pwd)
board=$1
top=$2
topdir=$root/boards/$board
board_tcl=$topdir/board.tcl
BOARD_PART=
BOARD_XDC=$top.xdc
BOARD_TIMEOUT=
BOARD_REQUIRE_EMPTY_OUT=0
BOARD_STRICT_LOG_CHECK=0
BOARD_GENERATE_IP=0
BOARD_IP_NAMES=
BOARD_INIT_MAKE_DIR=
BOARD_INIT_MAKE_TARGET=
BOARD_INIT_SRC=
BOARD_INIT_DEST=
BOARD_GEN_CONFIG_VH=0
if [ -f "$board_tcl" ]; then
	eval "$(tclsh "$board_tcl" shell-config "$root" "$topdir" "$top")"
	VIVADO_META_GIT_SHA=$(git -C "$root" rev-parse HEAD 2>/dev/null || echo unknown)
	if [ -z "$(git -C "$root" status --porcelain 2>/dev/null)" ]; then
		VIVADO_META_GIT_STATUS=clean
	else
		VIVADO_META_GIT_STATUS=dirty
	fi
fi
[ -f "$topdir/$top.v" ] && [ -f "$topdir/$BOARD_XDC" ] || {
	echo "vivado-build: no $topdir/$top.v or $BOARD_XDC" >&2
	exit 2
}
case $board in
kc705) part=${PART:-xc7k325tffg900-2} ;;
zcu106) part=${PART:-xczu7ev-ffvc1156-2-e} ;;
xcku5p) part=${PART:-xcku5p-ffvb676-2-i} ;;
*)
	if [ -n "$BOARD_PART" ]; then
		part=${PART:-$BOARD_PART}
	else
		part=${PART:?PART is needed for board $board}
	fi
	;;
esac
# A vivado on PATH is used as it is; otherwise VIVADO names settings64.sh.
if ! command -v vivado >/dev/null 2>&1; then
	settings=${VIVADO:-$HOME/opt/amd/2026.1/Vivado/settings64.sh}
	[ -f "$settings" ] || { echo "vivado-build: no vivado on PATH and no $settings" >&2; exit 1; }
	. "$settings"
fi
if [ -z "${XILINXD_LICENSE_FILE:-}" ] && [ -f "$HOME/Xilinx.lic" ]; then
	XILINXD_LICENSE_FILE=$HOME/Xilinx.lic
	export XILINXD_LICENSE_FILE
fi
: "${XILINX_VIVADO:=$(dirname -- "$(dirname -- "$(command -v vivado)")")}"
if ! /sbin/ldconfig -p | grep -q 'libncurses\.so\.5 '; then
	LD_LIBRARY_PATH=$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
	export LD_LIBRARY_PATH
fi
out=${VIVADO_OUT:-$root/build/vivado/$top}
if [ "$BOARD_REQUIRE_EMPTY_OUT" = "1" ] && [ -d "$out" ]; then
	if [ -n "$(ls -A "$out" 2>/dev/null)" ]; then
		echo "vivado-build: ERROR: output directory is not empty: $out" >&2
		echo "vivado-build: specify an empty VIVADO_OUT directory (existing files are never deleted)" >&2
		exit 1
	fi
fi
mkdir -p "$out"
out=$(cd "$out" && pwd)
if [ -n "${VIVADO_IP:-}" ]; then
	if [ -d "$VIVADO_IP" ]; then
		VIVADO_IP=$(cd "$VIVADO_IP" && pwd)
	elif [ -d "$(dirname -- "$VIVADO_IP")" ]; then
		VIVADO_IP=$(cd "$(dirname -- "$VIVADO_IP")" && pwd)/$(basename -- "$VIVADO_IP")
	fi
fi
start=$(date +%s)
vivado_timeout=${VIVADO_TIMEOUT:-${BOARD_TIMEOUT:-1800}}
if [ "$BOARD_GENERATE_IP" = "1" ]; then
	if [ -z "${VIVADO_FROM_SYNTH:-}" ]; then
		if [ -z "${VIVADO_IP:-}" ]; then
			VIVADO_IP=$out/ip
			mkdir -p "$VIVADO_IP"
			ip_rc=0
			(cd "$out" && timeout "$vivado_timeout" "$root/mk/vivado-cmd.sh" -mode batch -nojournal \
				-log ip.log -source "$board_tcl" -tclargs gen_ip "$VIVADO_IP" </dev/null >/dev/null) || ip_rc=$?
			sync
			if [ $ip_rc -ne 0 ]; then
				grep -E '^(ERROR|CRITICAL WARNING)' "$out/ip.log" | head -20 >&2 || true
				echo "vivado-build: IP generation failed rc $ip_rc (log $out/ip.log)" >&2
				exit 1
			fi
			if [ "$BOARD_STRICT_LOG_CHECK" = "1" ]; then
				if ! tclsh "$board_tcl" check-log "$out/ip.log"; then
					echo "vivado-build: IP generation strict log check failed (log $out/ip.log)" >&2
					exit 1
				fi
			fi
		fi
		for ip_name in $BOARD_IP_NAMES; do
			if [ ! -f "$VIVADO_IP/$ip_name/$ip_name.xci" ]; then
				echo "vivado-build: ERROR: missing IP core $VIVADO_IP/$ip_name/$ip_name.xci" >&2
				exit 1
			fi
		done
	fi
else
	if [ -z "${VIVADO_IP:-}" ] && [ -d "$root/build/vivado/${board}_ip" ]; then
		VIVADO_IP=$root/build/vivado/${board}_ip
	fi
fi
if [ "$BOARD_GEN_CONFIG_VH" = "1" ] && [ -z "${VIVADO_FROM_SYNTH:-}" ]; then
	if [ ! -f "$root/include/atg_config.vh" ]; then
		make -C "$root" include/atg_config.vh >/dev/null
	fi
fi
if [ -n "$BOARD_INIT_SRC" ] && [ -z "${VIVADO_FROM_SYNTH:-}" ]; then
	if [ -n "$BOARD_INIT_MAKE_DIR" ] && [ -n "$BOARD_INIT_MAKE_TARGET" ] && [ "${VIVADO_SKIP_INIT_BUILD:-0}" != "1" ]; then
		make -C "$root/$BOARD_INIT_MAKE_DIR" "$BOARD_INIT_MAKE_TARGET"
	fi
	if [ ! -s "$root/$BOARD_INIT_SRC" ]; then
		echo "vivado-build: ERROR: missing or empty init file: $root/$BOARD_INIT_SRC" >&2
		exit 1
	fi
	cp "$root/$BOARD_INIT_SRC" "$out/$BOARD_INIT_DEST"
fi
if [ -f "$board_tcl" ]; then
	if [ -n "$BOARD_INIT_DEST" ] && [ -f "$out/$BOARD_INIT_DEST" ]; then
		VIVADO_META_INIT_SHA256=$(sha256sum "$out/$BOARD_INIT_DEST" | awk '{print $1}')
	else
		VIVADO_META_INIT_SHA256=none
	fi
	VIVADO_META_IP_SHA256=none
	if [ -n "${VIVADO_IP:-}" ] && [ -d "$VIVADO_IP" ]; then
		ip_hashes=$(find "$VIVADO_IP" -type f \( -name '*.xci' -o -name '*.dcp' \) | LC_ALL=C sort | while read -r f; do
			rel=${f#"$VIVADO_IP"/}
			printf '%s=%s ' "$rel" "$(sha256sum "$f" | awk '{print $1}')"
		done)
		if [ -n "$ip_hashes" ]; then
			VIVADO_META_IP_SHA256=${ip_hashes% }
		fi
	fi
	export VIVADO_META_GIT_SHA VIVADO_META_GIT_STATUS VIVADO_META_INIT_SHA256 VIVADO_META_IP_SHA256
fi
rc=0
# Vivado writes its .Xil scratch into the current directory.
(cd "$out" && timeout "$vivado_timeout" "$root/mk/vivado-cmd.sh" -mode batch -nojournal \
	-log vivado.log -source "$root/mk/vivado-build.tcl" \
	-tclargs "$root" "$topdir" "$top" "$out" "$part" "${VIVADO_IP:-}" </dev/null >/dev/null) || rc=$?
sync
if [ $rc -ne 0 ]; then
	grep -E '^(ERROR|CRITICAL WARNING)' "$out/vivado.log" | head -20 >&2 || true
	echo "vivado-build: failed rc $rc (log $out/vivado.log)" >&2
	exit 1
fi
if [ "$BOARD_STRICT_LOG_CHECK" = "1" ]; then
	if ! tclsh "$board_tcl" check-log "$out/vivado.log"; then
		echo "vivado-build: strict log check failed (log $out/vivado.log)" >&2
		exit 1
	fi
	if [ -f "$out/$top.unchecked.bit" ]; then
		mv "$out/$top.unchecked.bit" "$out/$top.bit"
	fi
fi
grep -E '^\| (Slice LUTs|Slice Registers|Block RAM Tile|DSPs|Bonded IOB|BUFGCTRL) ' \
	"$out/utilization.rpt" | head -8
grep -E '^vivado-build:' "$out/vivado.log" | tail -1
echo "vivado-build: $(grep -c '^WARNING' "$out/vivado.log") warnings, $(grep -c '^CRITICAL WARNING' "$out/vivado.log") critical, $(( $(date +%s) - start )) s"
if [ -f "$out/$top.bit" ]; then
	echo "vivado-build: $out/$top.bit $(wc -c < "$out/$top.bit") bytes, sha256 $(sha256sum "$out/$top.bit" | cut -c1-16)"
elif [ -f "$out/timing_summary.rpt" ]; then
	grep -A 2 'Design Timing Summary' "$out/timing_summary.rpt" || true
fi
