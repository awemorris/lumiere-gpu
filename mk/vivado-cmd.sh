#!/bin/bash
# Runs Vivado batch commands with host process locking (flock /tmp/vivado.lock)
# and a sync after completion.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu

trap 'sync' EXIT

if ! command -v vivado >/dev/null 2>&1; then
	settings=${VIVADO:-$HOME/opt/amd/2026.1/Vivado/settings64.sh}
	[ -f "$settings" ] || { echo "vivado-cmd: no vivado on PATH and no $settings" >&2; exit 1; }
	. "$settings"
fi

if [ -z "${XILINXD_LICENSE_FILE:-}" ] && [ -f "$HOME/Xilinx.lic" ]; then
	XILINXD_LICENSE_FILE=$HOME/Xilinx.lic
	export XILINXD_LICENSE_FILE
fi

VIVADO_BIN=$(command -v vivado || true)
if [ -z "$VIVADO_BIN" ] || [ ! -x "$VIVADO_BIN" ]; then
	echo "vivado-cmd: vivado binary not found" >&2
	exit 1
fi

VIVADO_REAL=$(readlink -f "$VIVADO_BIN" 2>/dev/null || echo "$VIVADO_BIN")
if [ -z "${XILINX_VIVADO:-}" ]; then
	vivado_root=$(dirname -- "$(dirname -- "$VIVADO_REAL")")
	if [ -f "$vivado_root/settings64.sh" ] || [ -d "$vivado_root/lib/lnx64.o" ]; then
		XILINX_VIVADO=$vivado_root
		export XILINX_VIVADO
	fi
fi
if [ -n "${XILINX_VIVADO:-}" ] && ! /sbin/ldconfig -p | grep -q 'libncurses\.so\.5 ' && [ -d "$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24" ]; then
	LD_LIBRARY_PATH=$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
	export LD_LIBRARY_PATH
fi

export VIVADO_THREADS="${VIVADO_THREADS:-4}"
export VIVADO_MAX_THREADS="${VIVADO_MAX_THREADS:-4}"

has_mode=0
for arg in "$@"; do
	if [ "$arg" = "-mode" ]; then
		has_mode=1
		break
	fi
done

# Limit Vivado processes across the host (default 1 via /tmp/vivado.lock;
# OOC may set VIVADO_SLOTS=3 for up to 3 concurrent runs), at most 4 threads, and sync.
slots=${VIVADO_SLOTS:-1}
if [ "$slots" -gt 1 ]; then
	lockdir=/tmp/lumiere_ooc_locks
	mkdir -p "$lockdir"
	got=0
	while [ "$got" -eq 0 ]; do
		i=0
		while [ "$i" -lt "$slots" ]; do
			exec 9>"$lockdir/slot_${i}.lock"
			if flock -n -x 9; then
				got=1
				break
			fi
			i=$((i + 1))
		done
		if [ "$got" -eq 0 ]; then
			sleep 0.5
		fi
	done
else
	exec 9>/tmp/vivado.lock
	flock -x 9
fi

rc=0
if [ "$has_mode" -eq 1 ]; then
	"$VIVADO_BIN" "$@" </dev/null || rc=$?
else
	"$VIVADO_BIN" -mode batch -nojournal "$@" </dev/null || rc=$?
fi

sync
exit $rc
