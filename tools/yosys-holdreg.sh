#!/bin/sh
# For each RTL file: yosys proc with SYNTH_KINTEX_ULTRASCALE, then list the
# registers that came from an async-reset always but became a plain $dff
# (assigned in the always, not in its reset branch): Vivado times such a
# register as FDCP/FDCPE and reports Netlist 29-358 / Synth 8-7137.
# Output: file:line module reg.  The yosys logs stay in OUT (default
# build/tmp/rtl-check/ys) for yosys-multiproc.py.
#   tools/yosys-holdreg.sh FILE...
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
root=$(cd "$(dirname -- "$0")/.." && pwd)
cd "$root" || exit 1
out=${RTL_CHECK_OUT:-build/tmp/rtl-check}/ys
mkdir -p "$out" || exit 1
inc=
[ -d "${RTL_CHECK_OUT:-build/tmp/rtl-check}/include" ] && inc="-I${RTL_CHECK_OUT:-build/tmp/rtl-check}/include"
for f in "$@"; do
	b=$(echo "$f" | tr '/' '_')
	timeout 300 yosys -p "read_verilog -DSYNTH_KINTEX_ULTRASCALE $inc -Iinclude $f; proc" >"$out/$b.log" 2>&1 || { echo "YOSYS-FAIL $f"; continue; }
	/usr/bin/python3 - "$out/$b.log" <<'PY'
import sys,re
L=open(sys.argv[1]).read().split('\n')
cache={}
def line(fn,n):
    if fn not in cache:
        try: cache[fn]=open(fn).read().split('\n')
        except: cache[fn]=[]
    a=cache[fn]
    return a[n-1] if 0<n<=len(a) else ''
for i,l in enumerate(L):
    m=re.match(r"Creating register for signal `\\(\S+)\.\\(\S+)' using process `\\\S+\.\$proc\$(\S+):(\d+)\$\d+'",l)
    if not m: continue
    if i+1<len(L) and 'created $dff cell' in L[i+1]:
        src=line(m.group(3),int(m.group(4)))
        txt='\n'.join(cache[m.group(3)])
        if re.search(r'\binteger\b[^;]*\b'+re.escape(m.group(2))+r'\b',txt): continue
        if re.search(r'or\s+(pos|neg)edge',src):
            print('%s:%s %s %s'%(m.group(3),m.group(4),m.group(1),m.group(2)))
PY
done
