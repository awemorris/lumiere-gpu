Moonphaser SoC v1 boot loader
=============================

The boot loader of Moonphaser SoC v1.  It brings the machine from the boot ROM
to a supervisor-mode kernel on an SD card:

    boot ROM -> stage 1 -> stage 2 -> SBI firmware -> supervisor-mode kernel
                (this directory)      (../mp1-sbi)

The boot ROM reads the header in block 0 of the card, loads the 32 blocks it
names and runs them, which is stage 1.  Stage 1 loads stage 2 from the card,
and stage 2 loads the firmware, the device tree, the kernel and an optional
initial ramdisk from a FAT32 partition.  It does not depend on any operating
system and builds with an ordinary riscv64 gcc or clang.

Quick start
-----------

To build you need `make`, the riscv64 gcc cross tools
(`riscv64-linux-gnu-gcc` and binutils) or clang with `ld.lld` and
`llvm-objcopy`, a C compiler for the host, `dtc` (the device tree compiler),
Python 3 and mtools.  Neither building nor writing a card image needs root.

    make                    # build/mp1/stage1.bin, stage2.bin and mp1.dtb
    make hello-card         # build/mp1/hello-card.img

(run here; `build/` is the one at the top of the repository).

The hello card holds the loader, the firmware and a small program in `hello/`
in the kernel's place, so the board can be tried without an operating system.
Copy it to a card, replacing `/dev/sdX` with the card's device, which must not
be a disk you want to keep:

    sudo dd if=../../build/mp1/hello-card.img of=/dev/sdX bs=4M conv=fsync

Connect to the serial port at 115200 baud, 8 data bits, no parity, 1 stop bit.
After the boot ROM's and the loader's messages the firmware says
`SBI: Moonphaser firmware, boot hart 0000000000000000`, and the program
reports what it was handed:

    payload: hart 0
    payload: dtb d00dfeed
    payload: bootargs boot0=UUID=4D50-3146
    payload: initrd none
    payload: bss zero
    payload: data crc 68b44fbb
    payload: hart 1 up
    payload: done

What can run on this SoC
------------------------

**The CPU has no compressed instructions (the C extension).**  The riscv64
binaries of ordinary distributions are built for C, so they do not run.  The
kernel has to be built without it (for Linux, `CONFIG_RISCV_ISA_C=n`), and so
does all of user space, with the C library and the compiler's runtime:
`-march=rv64imafd_zicsr_zifencei -mabi=lp64d`.

Booting Linux
-------------

This version of the loader does not read a Linux `Image` yet.

Booting another kernel
----------------------

The kernel is a little-endian ELF64 executable for RISC-V with:

- at most 8 program headers, within the file's first 512 bytes;
- its `PT_LOAD` segments in ascending order, the lowest at physical address
  0x80200000, all of them within 16 MiB from there;
- each segment's virtual address equal to 0xffffffff80000000 plus its
  physical address less 0x80200000, and its alignment a power of two of
  4096 or more;
- its entry point 0xffffffff80000000, in an executable segment.

The loader copies the segments to their physical addresses and clears their
bss.  The firmware enters the kernel at 0x80200000 in supervisor mode with
translation off, the hart number in `a0` and the device tree's address in
`a1`.  The memory the loader fills:

| Address | Contents |
| --- | --- |
| 0x80000000 | the SBI firmware |
| 0x80100000 | the device tree |
| 0x80200000 | the kernel |
| 0x88000000 | the initial ramdisk, if there is one |

Card layout
-----------

The card has a GPT or an MBR partition table.  Blocks are 512 bytes.

| Block | Contents |
| --- | --- |
| 0 | bytes 0 to 27: the header the boot ROM reads ("MPBT"); bytes 440 to 511: the MBR's table (the protective MBR of a GPT) and `55 AA` |
| 1 to 33 | the header and the entries of a GPT; unused with an MBR |
| 34 to 63 | unused |
| 64 | a copy of the header in block 0, the rest of the block zero |
| 65 to 95 | stage 1 (at most 15872 bytes) |
| 96 to 1055 | stage 2, with its 64-byte header (at most 480 KiB) |
| 1056 to 2015 | a copy of stage 2 |
| 2016 to 2047 | unused |
| 2048 and up | partitions; none may start earlier |
| the last 33 blocks | the backup of a GPT |

`tools/mp1-card.py` writes a GPT whose first usable block is 2048, so that
partition tools put no partition over the loader, with the boot partition
`mp1-boot` (FAT32) first and then the partitions it is given.  A GPT's entries
must end before block 64 (at most 248 entries of 128 bytes), and at most 16 of
them may be in use.

Files on the boot partition
---------------------------

| File | Contents | Limit |
| --- | --- | --- |
| `/zedbsd.cfg` | the configuration | 4096 bytes |
| `/sbi.bin` | the SBI firmware, placed at 0x80000000 | 1 MiB |
| `/mp1.dtb` | the device tree, placed at 0x80100000 | 520192 bytes |
| the file `kernel=` names | the kernel | 16 MiB in memory |
| `/ramdisk.img` | the initial ramdisk, placed at 0x88000000; it may be absent | 922746880 bytes |

The configuration has the name `zedbsd.cfg`, but its form is plain: one line
`kernel=FILE` and then one argument of the kernel a line, `name=value`.  The
arguments are joined by spaces into the kernel's command line, at most 3071
bytes, and go to the kernel as they are.  A line is at most 511 bytes of
printable ASCII without blanks, quotes, `#`, `;` or `\`, and there are at most
64 lines.  Without a `boot0=` line the loader puts `boot0=UUID=` and the FAT32
volume's serial first.  `mp1-card.py` writes the kernel as `vmunix`, so a
configuration it takes has `kernel=vmunix`.

Device tree
-----------

`dts/mp1.dts` is the SoC's tree; `make` builds `mp1.dtb` from it.  Stage 2
writes into the tree the card carries, without changing its size:

- the command line into `/chosen` `bootargs`, which must have room for it;
- the ramdisk's first and last-plus-one addresses into `/chosen`
  `linux,initrd-start` and `linux,initrd-end`, which must be there with a
  ramdisk and are written as zero without one;
- the CPU clock the SoC reports into `/cpus/timebase-frequency` and each cpu
  node's `clock-frequency`, and the peripheral clock into `clock-frequency` of
  `/clock-periph` and of `/soc/serial@10000000`.  A register that reads below
  10 MHz or above 1 GHz is not written and the tree's value stays; the
  properties must be there, except the serial port's.

A tree of your own needs those places.  The peripheral clock has to stay
100 MHz, which the boot ROM assumes for the serial port and the card.  The
firmware then adds a memory reservation of the memory it takes.

Writing a card image
--------------------

    make card KERNEL=path/to/kernel [CONFIG=file] [RAMDISK=file] \
        [PARTITIONS="NAME,TYPE,FILE ..."] [CARD=out.img]

builds what is missing and writes the image (`build/mp1/card.img` by
default).  The paths are relative to this directory, or absolute.  `TYPE` is a
GPT type GUID or `linux`; each file of `PARTITIONS` is the contents of one
partition, in whole sectors, for example an ext4 file system made with
`mke2fs -t ext4 -d DIR FILE 512M`.  `tools/mp1-card.py` takes more options
(`--boot-mib`, `--volume-label`), and `mp1-card.py check` compares an image
with its inputs.  On Debian `mke2fs` and `sgdisk` are in `/usr/sbin`, which
may not be in an ordinary user's `PATH`.

Copy the image to a card with `dd`.  After writing it to a larger card, run
`sgdisk -e` (or let `parted` fix the table): the backup GPT moves to the end
of the card and the old one is removed.

Repairing a card
----------------

`tools/mp1-stage.py` writes the loader's part of an image and checks it; it
writes to regular files only.

    mp1-stage.py seal stage2.raw stage2.bin
    mp1-stage.py install --stage1 stage1.bin --stage2 stage2.bin card.img
    mp1-stage.py check card.img

`install` needs an image with a GPT or an MBR that names partitions, all
starting at block 2048 or later; a GPT's entries must not lie over the loader,
and a damaged primary GPT must be repaired first.  It writes the two copies of
stage 2, stage 1, the copy of the header and the first 28 bytes of block 0, in
that order and only where they differ.  If it is interrupted, run it again.
The order protects only what is written in that order: a card that was cut off
while an image was being copied to it must be copied again.  `check` verifies
the ROM's header, that stage 1 is there (by its first instruction) and both
copies of stage 2 as stage 1 does, and prints the state of each copy, of the
copy of the header and of the partition table; it fails when the ROM or
stage 1 would stop.

`fdisk` `g` or `o`, `sgdisk -Z` and other tools that write block 0 anew erase
the ROM's header; run `install` again after them.

When it does not start
----------------------

When a stage cannot go on, it writes one line `loader: what: how` to the
serial console, shows a code on the LEDs and waits.  It does not restart the
machine.

| LED | Meaning |
| --- | --- |
| 0xB1 | stage 1 cannot initialize the SD card |
| 0xB2 | neither copy of stage 2 can be read, or both are damaged (the probe also uses it for a bad record) |
| 0xC1 | the SD card cannot be read |
| 0xC2 | the partition table (GPT or MBR) or the FAT32 volume |
| 0xC3 | the configuration file |
| 0xC4 | a file is missing, too large, too small or empty |
| 0xC5 | the kernel's form |
| 0xC6 | the device tree |
| 0xCF | an exception |

When none of several partitions of a GPT can be used, stage 2 writes one line
for each and shows the code of the first one's reason, which may be 0xC1 or
0xC3.

The boot ROM's own codes are 0xAA and 0xE1 to 0xE7.

How the stages work
-------------------

Stage 1 initializes the SD card from the start (trying up to three times),
then reads stage 2: the header first, whose checksum is verified before
anything in it is used, then the rest, whose CRC-32 is verified.  If the slot
at block 96 is bad, the copy at block 1056 is tried.  It enters stage 2 with
the address of a record in `a0`: the magic "MPH1", a version, the size,
whether the card is addressed by block, the card's relative address, and which
copy was used.  Stage 2 goes on with the card without initializing it again.
The time limits and the card clock follow the CPU and peripheral clock rates
that the system registers report.  `stage2-probe.c` is a small stand-in for
stage 2 that only reports what stage 1 passed to it, for testing stage 1.

Stage 2 looks for a GPT when the table in block 0 has an entry of the
protective type, also in a hybrid MBR.  It takes the primary table, or the
backup when the primary is damaged, which it reports on the console.  The
table is used only if all of it is sound.  Of its partitions whose type is
Microsoft basic data or EFI System, it takes the first that holds a FAT32
volume with `/zedbsd.cfg`.  Without a GPT it takes the first FAT32 partition
of the MBR.

It finds every file and checks every size before the first long read.  The
tree is checked to its end after it is written, so that a damaged one stops
the loader here and not the firmware.  Stage 2 says on the console when it
wrote a clock rate the tree did not have (`timebase 300000000 Hz`,
`peripheral clock 150000000 Hz`) and when a register is out of range.  Then it
enters the firmware at 0x80000000 with 0 in `a0` and `a2` and the device
tree's address in `a1`.

The main part of stage 2, `boot-plan.c` and `fdt-fill.c`, touches no hardware,
so it also runs on a host: in the tests, and in `tests/mp1-place.c`, which
loads a card image as stage 2 does and writes what would be in memory to
files.

The memory the two stages use:

| Address | Contents |
| --- | --- |
| 0xBF000000 | stage 1 as the ROM loads it (16 KiB); it is entered at 0xBF000200 |
| 0xBF004000 | stage 1's bss and stack, below 0xBF010000 |
| 0xBF010000 | the record stage 1 passes to stage 2 |
| 0xBF020000 | stage 2 (image and bss), up to 0xBF100000 |
| 0xBF100000 | stage 2's stack, down from 0xBF110000 |

Building with other options
---------------------------

    make CROSS=riscv64-unknown-elf-          # another gcc cross toolchain
    make TOOLCHAIN=clang                     # clang, ld.lld, llvm-objcopy
    make TOOLCHAIN=clang CLANG_BIN=DIR       # those of DIR
    make OUT=DIR                             # outputs elsewhere

`OUT` is one path without spaces; make stops before it does anything else when
it is empty or has a space, a tab or a newline.  The same settings work in `../mp1-sbi`,
and what the two Makefiles share is in `../mp1-common`.

Testing
-------

    make check
    make -C ../mp1-sbi check

run the tests on the host: stage 1 and the SD card code against a model of the
controller and a card, stage 2 against generated card images, the FAT32
reader, `mp1-card.py`, and the firmware's protection setup.  They need gcc and
clang for the host, at least one of the two sets of riscv64 tools, `dtc`,
mtools, `sfdisk` and Python 3; `sgdisk` adds a few checks.  A test that lacks
a tool makes `make check` fail.  The firmware's reading of the device tree
(`dtb.c` and `fdt-walk.c`) is not looked at by these tests.

Notes for zedBSD
----------------

People who run Linux need not read this.

zedBSD takes this source at a fixed revision.  Its card has the partitions
`zedBSD-root-sd` (the UFS root) and `zedBSD-swap`, and its `zedbsd.cfg`
names the root by `rootpart=`: `PARTLABEL=zedBSD-root` for the root in the
ramdisk, `PARTLABEL=zedBSD-root-sd` for the one on the card.  The kernel
chooses none when two partitions have the name it looks for, so two cards
written from the same image, or disks with partitions of the same names, must
not be attached at the same time.  A line `rootpart=PARTUUID=4d503153-02`,
which names a partition of a card with an MBR, does not work on a card with a
GPT.  The kernel is `vmunix`.

The configuration's parser is zedBSD's: a relative value of `overlay-root`,
`overlay-data` or `swap0` to `swap3` names a file of the boot partition and is
given to the kernel as `boot0:FILE`.

License
-------

zlib License; see `LICENSE` at the top of the repository.  The loader came
from zedBSD's `bootloader/` directory; its last version there is zedBSD commit
96187e263ada0e46a4445501dfba02c3248d831a.
