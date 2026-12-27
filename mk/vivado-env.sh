# Resolves the Vivado binary and environment for batch build scripts.
# Lookup order: explicit VIVADO (settings64.sh) -> PATH vivado -> default settings64.sh.
# Sets VIVADO_BIN, XILINX_VIVADO, XILINXD_LICENSE_FILE, and LD_LIBRARY_PATH.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

_vivado_caller=${VIVADO_CALLER:-vivado-env}

_vivado_load_settings() {
	_vivado_settings=$1
	[ -f "$_vivado_settings" ] || {
		echo "$_vivado_caller: settings file not found: $_vivado_settings" >&2
		exit 1
	}
	_vivado_nounset=0
	case $- in
		*u*) _vivado_nounset=1; set +u ;;
	esac
	. "$_vivado_settings"
	if [ "$_vivado_nounset" -eq 1 ]; then
		set -u
	fi
	_vivado_settings_real=$(readlink -f "$_vivado_settings" 2>/dev/null || echo "$_vivado_settings")
	_vivado_dir=$(cd -- "$(dirname -- "$_vivado_settings_real")" && pwd)
	VIVADO_BIN="$_vivado_dir/bin/vivado"
	[ -x "$VIVADO_BIN" ] || {
		echo "$_vivado_caller: vivado binary not found at $VIVADO_BIN" >&2
		exit 1
	}
	XILINX_VIVADO=$_vivado_dir
	export XILINX_VIVADO
}

if [ -n "${VIVADO:-}" ]; then
	_vivado_load_settings "$VIVADO"
elif VIVADO_BIN=$(command -v vivado 2>/dev/null || true) && [ -n "$VIVADO_BIN" ] && [ -x "$VIVADO_BIN" ]; then
	_vivado_real=$(readlink -f "$VIVADO_BIN" 2>/dev/null || echo "$VIVADO_BIN")
	if [ -z "${XILINX_VIVADO:-}" ]; then
		_vivado_root=$(dirname -- "$(dirname -- "$_vivado_real")")
		if [ -f "$_vivado_root/settings64.sh" ] || [ -d "$_vivado_root/lib/lnx64.o" ]; then
			XILINX_VIVADO=$_vivado_root
			export XILINX_VIVADO
		fi
	fi
else
	_vivado_default="$HOME/opt/amd/2026.1/Vivado/settings64.sh"
	[ -f "$_vivado_default" ] || {
		echo "$_vivado_caller: no vivado on PATH and no $_vivado_default; set VIVADO=/path/to/Vivado/settings64.sh or add vivado to PATH" >&2
		exit 1
	}
	_vivado_load_settings "$_vivado_default"
fi

if [ -z "${XILINXD_LICENSE_FILE:-}" ] && [ -f "$HOME/Xilinx.lic" ]; then
	XILINXD_LICENSE_FILE=$HOME/Xilinx.lic
	export XILINXD_LICENSE_FILE
fi

if [ -n "${XILINX_VIVADO:-}" ] && ! /sbin/ldconfig -p | grep -q 'libncurses\.so\.5 ' && [ -d "$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24" ]; then
	LD_LIBRARY_PATH=$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
	export LD_LIBRARY_PATH
fi
