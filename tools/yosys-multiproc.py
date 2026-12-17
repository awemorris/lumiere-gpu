#!/usr/bin/python3
# From the yosys logs of yosys-holdreg.sh: a register that two or more
# async-reset always blocks give slices of (Vivado: Synth 8-7137 and a
# register held through reset).  Output: file module reg always@lines.
#   tools/yosys-multiproc.py LOG...   (the logs yosys-holdreg.sh wrote)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
import sys,re,glob,collections,os
cache={}
def line(fn,n):
    if fn not in cache:
        try: cache[fn]=open(fn).read().split('\n')
        except: cache[fn]=[]
    a=cache[fn]; return a[n-1] if 0<n<=len(a) else ''
for lg in sys.argv[1:]:
    d=collections.defaultdict(set)
    for l in open(lg):
        m=re.match(r"Creating register for signal `\\(\S+)\.\\(\S+)(?: \[[0-9:]+\])?' using process `\\\S+\.\$proc\$(\S+):(\d+)\$\d+'",l)
        if not m: continue
        if re.search(r'or\s+(pos|neg)edge',line(m.group(3),int(m.group(4)))):
            d[(m.group(1),m.group(2),m.group(3))].add(int(m.group(4)))
    for (mod,sig,fn),s in sorted(d.items()):
        if len(s)>1 and '.' not in sig:
            print('%s %s %s always@%s'%(fn,mod,sig,','.join(map(str,sorted(s)))))
