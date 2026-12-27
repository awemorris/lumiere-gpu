#!/bin/bash
# Runs Vivado batch commands with host process locking (flock /tmp/vivado.lock)
# and a sync after completion.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu

trap 'sync' EXIT

if [ "${VIVADO_CMD_ACTIVE:-0}" = "1" ]; then
	echo "vivado-cmd: PATH vivado loops back into this script; set VIVADO to settings64.sh" >&2
	exit 1
fi
export VIVADO_CMD_ACTIVE=1

root=$(cd -- "$(dirname -- "$0")/.." && pwd)
VIVADO_CALLER=vivado-cmd
. "$root/mk/vivado-env.sh"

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
