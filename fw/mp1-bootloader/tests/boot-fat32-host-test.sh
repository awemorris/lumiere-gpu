#!/bin/sh
# Builds and runs tests/boot-fat32-host-test.c against fat32-read.c and
# fat-directory.c, and builds the reader for riscv64 to see that it needs no C
# library.
#
#   sh tests/boot-fat32-host-test.sh [OUTDIR]
#
# The riscv64 build is made with the gcc cross compiler (CROSS names its
# prefix, riscv64-linux-gnu- by default) and also with clang (CLANG, by
# default clang of CLANG_BIN or of the PATH).  Without that clang it runs the
# rest and exits 77.
# The FAT32 images are made with mtools (mformat, mmd, mcopy).  Without them,
# without the host's gcc or clang, or without the riscv64 cross tools, nothing
# is run: it says so and exits 77.
# Nothing is removed: without an OUTDIR a new directory is made under
# build/tmp each run, and its path is printed; with one, its files are
# rewritten.  The host build runs with gcc and with clang, both with the
# address and undefined behaviour sanitizers.  The last line is "PASS" or
# "FAIL".
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -u
LOADER=$(cd "$(dirname -- "$0")/.." && pwd)
REPO=$(cd "$LOADER/../.." && pwd)
RISCV=${CROSS:-riscv64-linux-gnu-}
CLANG=${CLANG:-${CLANG_BIN:+$CLANG_BIN/}clang}

for tool in mformat mmd mcopy gcc clang "${RISCV}gcc" "${RISCV}ld" "${RISCV}nm" "${RISCV}size"; do
    command -v "$tool" >/dev/null 2>&1 || { echo "skip: $tool is not on this host"; exit 77; }
done

mkdir -p "$REPO/build/tmp"
WORK=${1:-$(mktemp -d "$REPO/build/tmp/boot-fat32.XXXXXX")}
mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd)
echo "work directory: $WORK"
export TMPDIR="$WORK"
export MTOOLS_SKIP_CHECK=1

fail() {
    echo "$*"
    echo FAIL
    exit 1
}

SOURCES="$LOADER/fat32-read.c $LOADER/fat-directory.c"
FLAGS="-std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -D_DEFAULT_SOURCE -I$LOADER"

for cc in gcc clang; do
    $cc $FLAGS $SOURCES "$LOADER/tests/boot-fat32-host-test.c" -o "$WORK/test-$cc" || fail "BUILD FAILED ($cc)"
done

"$WORK/test-gcc" generate "$WORK" || fail "generating the files failed"

# Sizes: at least 65525 clusters each; the images are sparse.
for shape in "1 80000" "4 300000" "64 4300000"; do
    set -- $shape
    spc=$1
    total=$2
    img="$WORK/disk-$spc.img"
    at="$img@@1M"
    truncate -s 0 "$img" && truncate -s $(( (2048 + total) * 512 )) "$img" || fail "cannot make $img"
    timeout 120 mformat -i "$at" -F -c "$spc" -T "$total" -H 2048 -N 1234abcd -v ZBOOT :: || fail "mformat $spc"
    timeout 60 mmd -i "$at" ::dir ::dir/sub ::many ::full || fail "mmd $spc"
    very_long=$(printf 'L%.0s' $(seq 1 200))
    for name in one.bin sector.bin empty.bin lower.txt big.bin \
        A-Long-File-Name.For.The.Kernel-Image.bin "$very_long"; do
        timeout 60 mcopy -i "$at" "$WORK/content/$name" "::$name" || fail "mcopy $name"
    done
    timeout 60 mcopy -i "$at" "$WORK/content/cluster-$spc.bin" ::cluster.bin || fail "mcopy cluster"
    timeout 60 mcopy -i "$at" "$WORK/content/three-$spc.bin" ::three.bin || fail "mcopy three"
    timeout 60 mcopy -i "$at" "$WORK/content/deep.bin" ::dir/sub/deep.bin || fail "mcopy deep"
    timeout 120 mcopy -i "$at" "$WORK"/content/many/* ::many/ || fail "mcopy many"
    timeout 60 mcopy -i "$at" "$WORK"/content/full/* ::full/ || fail "mcopy full"
done

for cc in gcc clang; do
    echo "== $cc =="
    timeout 600 "$WORK/test-$cc" run "$WORK" || fail "test FAILED ($cc)"
done

# The reader and the name search link into one object that needs nothing else.
# They are compiled with the flags of the loader's Makefile, which also turn off
# what a compiler may do by default.
RVFLAGS="-march=rv64ima_zicsr_zifencei -mabi=lp64 -mcmodel=medany -mno-relax -ffreestanding -fno-pic -fno-pie"
RVFLAGS="$RVFLAGS -fno-stack-protector -fno-asynchronous-unwind-tables -Os -Wall -Wextra -Werror -I$LOADER"

# Builds the reader and the name search with one compiler: NAME COMPILER...
riscv_build() {
    name=$1
    shift
    echo "== riscv64 $name =="
    out="$WORK/riscv64-$name"
    mkdir -p "$out"
    "$@" $RVFLAGS -c "$LOADER/fat32-read.c" -o "$out/fat32-read.o" || fail "riscv64 build ($name)"
    "$@" $RVFLAGS -c "$LOADER/fat-directory.c" -o "$out/fat-directory.o" || fail "riscv64 build ($name)"
    ${RISCV}ld -r "$out/fat32-read.o" "$out/fat-directory.o" -o "$out/fat32.o" || fail "riscv64 link ($name)"
    undefined=$(${RISCV}nm -u "$out/fat32.o") || fail "nm ($name)"
    [ -z "$undefined" ] || fail "undefined symbols ($name): $undefined"
    ${RISCV}size "$out/fat32-read.o" "$out/fat-directory.o" "$out/fat32.o" || fail "size ($name)"
}

riscv_build gcc ${RISCV}gcc

if command -v "$CLANG" >/dev/null 2>&1; then
    riscv_build clang "$CLANG" --target=riscv64-unknown-elf
else
    echo "skip: riscv64 build not made: clang ($CLANG)"
    exit 77
fi

echo PASS
