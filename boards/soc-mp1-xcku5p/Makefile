# Moonphaser SoC v1 — HamGeek XCKU5P Makefile (xcku5p-ffvb676-2-i)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT        := $(abspath ../..)
TOP         := moonphaser_xcku5p_top
GPU_RTL_DIR := $(ROOT)/rtl/gpu/gpu-v003-ultrascale+
MPU_RTL_DIR := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
LIB_RTL_DIR := $(ROOT)/rtl/lib/lib-v003-ultrascale+
PERIPH_DIR  := $(ROOT)/rtl/soc/mp1
BSP_DIR     := $(ROOT)/boards/bsp
STUBS       := $(ROOT)/sim/lint/xilinx_stubs.v

PERIPH_SRCS := \
	$(PERIPH_DIR)/sdio/mp_sdio_crc.v \
	$(PERIPH_DIR)/sdio/mp_sdio.v \
	$(PERIPH_DIR)/eth/mp_eth_crc32.v \
	$(PERIPH_DIR)/eth/mp_eth_mdio.v \
	$(PERIPH_DIR)/eth/mp_eth_dma.v \
	$(PERIPH_DIR)/eth/mp_eth_gmii.v \
	$(PERIPH_DIR)/uart/mp_uart16550.v \
	$(PERIPH_DIR)/sysregs/mp_sysregs.v \
	$(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v \
	$(PERIPH_DIR)/sysregs/mp_fan_pwm_out.v \
	$(PERIPH_DIR)/bootrom/mp_bootrom.v \
	$(PERIPH_DIR)/bootrom/mp_ocm.v \
	$(PERIPH_DIR)/axi/mp_soc_xbar.v \
	$(PERIPH_DIR)/jtag/mp_jtag_debug.v \
	$(PERIPH_DIR)/jtag/mp_jtag_ddr_mux.v

PCIERP_SRCS := \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_csr.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_ecam.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_out_mmio.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_rq_arb.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_rc_demux.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_inb_dma.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_core.v \
	$(PERIPH_DIR)/pcierp/mp_pcie_rp_xcku5p.v

PCIERP_STUB := $(PERIPH_DIR)/pcierp/mp_pcie4_uscale_plus_rp_stub.v

BOARD_SRCS := \
	$(CURDIR)/lib/moonphaser_clk.v \
	$(CURDIR)/lib/moonphaser_mig.v \
	$(CURDIR)/lib/moonphaser_jtag.v \
	$(CURDIR)/lib/moonphaser_jtag_dbg.v \
	$(CURDIR)/moonphaser_xcku5p_top.v

.PHONY: all synth bootrom lint-periph lint-top lint-board-tcl test-error-regs test-ddr-alias test-ddr-alias-top test-disp-only clean

all:
	$(ROOT)/mk/vivado-build.sh soc-mp1-xcku5p $(TOP)

synth:
	VIVADO_SYNTH_ONLY=1 $(ROOT)/mk/vivado-build.sh soc-mp1-xcku5p $(TOP)

bootrom:
	$(MAKE) -C $(ROOT)/fw/mp1-bootrom all

lint-periph:
	verilator --lint-only -Wall --top-module mp_uart16550 $(PERIPH_DIR)/uart/mp_uart16550.v
	verilator --lint-only -Wall --top-module mp_sysregs   $(PERIPH_DIR)/sysregs/mp_sysregs.v
	verilator --lint-only -Wall --top-module mp_ddr_err_rec \
		$(LIB_RTL_DIR)/arith/am_add.v $(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v
	verilator --lint-only -Wall --top-module mp_fan_pwm_out $(PERIPH_DIR)/sysregs/mp_fan_pwm_out.v
	verilator --lint-only -Wall --top-module mp_bootrom   $(PERIPH_DIR)/bootrom/mp_bootrom.v
	verilator --lint-only -Wall --top-module mp_ocm       $(PERIPH_DIR)/bootrom/mp_ocm.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_sdio \
		$(PERIPH_DIR)/sdio/mp_sdio_crc.v $(PERIPH_DIR)/sdio/mp_sdio.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_eth_gmii \
		$(PERIPH_DIR)/eth/mp_eth_crc32.v $(PERIPH_DIR)/eth/mp_eth_mdio.v \
		$(PERIPH_DIR)/eth/mp_eth_dma.v $(PERIPH_DIR)/eth/mp_eth_gmii.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_soc_xbar \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v
	verilator --lint-only -Wall --top-module mp_jtag_debug \
		$(LIB_RTL_DIR)/bus/am_sync.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v
	verilator --lint-only -Wall --top-module mp_jtag_ddr_mux \
		$(PERIPH_DIR)/jtag/mp_jtag_ddr_mux.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_pcie_rp_xcku5p \
		$(PCIERP_SRCS) $(PCIERP_STUB) $(STUBS)

lint-top:
	verilator --lint-only -Wall -DSYNTH_KINTEX_ULTRASCALE -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT \
		-I$(ROOT)/include -I$(GPU_RTL_DIR)/rop -I$(MPU_RTL_DIR)/include \
		--top-module $(TOP) \
		$(BOARD_SRCS) $(PERIPH_SRCS) $(PCIERP_SRCS) $(PCIERP_STUB) \
		$(ROOT)/rtl/soc/mp1/mpu/sukuna_top.v \
		$(shell find $(MPU_RTL_DIR) -name '*.v' | sort) \
		$(shell find $(GPU_RTL_DIR) -name '*.v' | sort) \
		$(shell find $(LIB_RTL_DIR) -name '*.v' | sort) \
		$(BSP_DIR)/generic/am_jtag_regs.v \
		$(STUBS)

lint-board-tcl:
	@set -e; \
	$(MAKE) -C $(ROOT) include/atg_config.vh >/dev/null; \
	files=$$(printf 'set ::vivado_build_board_sourcing 1; source board.tcl; puts [join [board_rtl_files %s %s %s] " "]\n' "$(ROOT)" "$(CURDIR)" "$(TOP)" | tclsh); \
	incdirs=$$(printf 'set ::vivado_build_board_sourcing 1; source board.tcl; set out {}; foreach d [board_include_dirs %s %s] { lappend out "-I$$d" }; puts [join $$out " "]\n' "$(ROOT)" "$(CURDIR)" | tclsh); \
	extras=$$(printf 'set ::vivado_build_board_sourcing 1; source board.tcl; set out {}; set a [board_synth_extra_args %s %s %s xcku5p]; for {set i 0} {$$i < [llength $$a]} {incr i} { set k [lindex $$a $$i]; if {$$k eq "-verilog_define"} { incr i; lappend out "-D[lindex $$a $$i]" } elseif {$$k eq "-generic"} { incr i; lappend out "-G[lindex $$a $$i]" } }; puts [join $$out " "]\n' "$(ROOT)" "$(CURDIR)" "$(TOP)" | tclsh); \
	verilator --lint-only -DSYNTH_KINTEX_ULTRASCALE -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
		$$incdirs $$extras --top-module $(TOP) $$files $(STUBS)

test-error-regs: lint-periph lint-board-tcl
	python3 $(ROOT)/hls/arith_lint.py $(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v
	cd $(ROOT) && ./sim/run.sh mp_ddr_err_rec mp_err_intg
	mkdir -p $(ROOT)/build/sim
	gcc -O2 -Wall -Wextra -Werror -DMP1_JTAG_SIM -Dmain=mp1_jtag_main \
		-I$(ROOT)/tools/mp1-jtag -c $(ROOT)/tools/mp1-jtag/mp1-jtag.c \
		-o $(ROOT)/build/sim/mp1_jtag_sim.o
	g++ -O2 -Wall -Wextra -Werror -I$(ROOT)/tools/mp1-jtag \
		$(ROOT)/sim/tb/tb_mp1_jtag_errs.cpp $(ROOT)/build/sim/mp1_jtag_sim.o \
		-o $(ROOT)/build/sim/tb_mp1_jtag_errs
	$(ROOT)/build/sim/tb_mp1_jtag_errs
	rm -f $(ROOT)/build/sim/tb_mp1_jtag_errs_rtl
	verilator --cc --exe --build -j 2 -Wall --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp1_jtag_errs_rtl \
		-o ../tb_mp1_jtag_errs_rtl \
		-CFLAGS "-O2 -Wall -Wextra -Werror -I$(ROOT)/tools/mp1-jtag" \
		-LDFLAGS "$(ROOT)/build/sim/mp1_jtag_sim.o" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(ROOT)/sim/tb/tb_mp1_jtag_errs_rtl.cpp
	$(ROOT)/build/sim/tb_mp1_jtag_errs_rtl
	rm -f $(ROOT)/build/sim/tb_mp1_jtag_reset_overlap
	verilator --cc --exe --build -j 1 -Wall --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp1_jtag_reset_overlap \
		-o ../tb_mp1_jtag_reset_overlap \
		-CFLAGS "-O2 -Wall -Wextra -Werror -I$(ROOT)/tools/mp1-jtag" \
		-LDFLAGS "$(ROOT)/build/sim/mp1_jtag_sim.o" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(ROOT)/sim/tb/tb_mp1_jtag_reset_overlap.cpp
	$(ROOT)/build/sim/tb_mp1_jtag_reset_overlap
	rm -f $(ROOT)/build/sim/tb_mp_jtag_rst_replay
	verilator --cc --exe --build -j 2 -Wall --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp_jtag_rst_replay \
		-o ../tb_mp_jtag_rst_replay \
		-CFLAGS "-O2 -Wall -Wextra -Werror" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(ROOT)/sim/tb/tb_mp_jtag_rst_replay.cpp
	$(ROOT)/build/sim/tb_mp_jtag_rst_replay
	rm -f $(ROOT)/build/sim/tb_mp1_jtag_ctrl_old_rtl $(ROOT)/build/sim/mp_jtag_debug_1e7302d3.v
	git -C $(ROOT) show 1e7302d3:rtl/soc/mp1/jtag/mp_jtag_debug.v > $(ROOT)/build/sim/mp_jtag_debug_1e7302d3.v
	verilator --cc --exe --build -j 2 -Wall -Wno-DECLFILENAME --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp1_jtag_ctrl_old_rtl \
		-o ../tb_mp1_jtag_ctrl_old_rtl \
		-CFLAGS "-O2 -Wall -Wextra -Werror -I$(ROOT)/tools/mp1-jtag" \
		-LDFLAGS "$(ROOT)/build/sim/mp1_jtag_sim.o" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(ROOT)/build/sim/mp_jtag_debug_1e7302d3.v \
		$(ROOT)/sim/tb/tb_mp1_jtag_ctrl_old_rtl.cpp
	$(ROOT)/build/sim/tb_mp1_jtag_ctrl_old_rtl
	rm -f $(ROOT)/build/sim/tb_mp1_jtag_errs_old_rtl
	verilator --cc --exe --build -j 1 -Wall -Wno-DECLFILENAME --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp1_jtag_errs_old_rtl \
		-o ../tb_mp1_jtag_errs_old_rtl \
		-CFLAGS "-O2 -Wall -Wextra -Werror -I$(ROOT)/tools/mp1-jtag" \
		-LDFLAGS "$(ROOT)/build/sim/mp1_jtag_sim.o" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(ROOT)/build/sim/mp_jtag_debug_1e7302d3.v \
		$(ROOT)/sim/tb/tb_mp1_jtag_errs_old_rtl.cpp
	$(ROOT)/build/sim/tb_mp1_jtag_errs_old_rtl
	rm -f $(ROOT)/build/sim/tb_mp_jtag_uart_fifo_old $(ROOT)/build/sim/mp_jtag_uart_ovf_1e7302d3.txt
	verilator --cc --exe --build -j 1 -Wall -Wno-DECLFILENAME --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp_jtag_uart_fifo_old \
		-o ../tb_mp_jtag_uart_fifo_old \
		-CFLAGS "-O2 -Wall -Wextra -Werror -DOLD_RTL_PORTS" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(ROOT)/build/sim/mp_jtag_debug_1e7302d3.v \
		$(ROOT)/sim/tb/tb_mp_jtag_uart_fifo.cpp
	$(ROOT)/build/sim/tb_mp_jtag_uart_fifo_old \
		--expect-repro-fail --dump-ovf $(ROOT)/build/sim/mp_jtag_uart_ovf_1e7302d3.txt
	rm -f $(ROOT)/build/sim/tb_mp_jtag_uart_fifo
	verilator --cc --exe --build -j 1 -Wall --top-module mp_jtag_debug \
		--Mdir $(ROOT)/build/sim/obj_mp_jtag_uart_fifo \
		-o ../tb_mp_jtag_uart_fifo \
		-CFLAGS "-O2 -Wall -Wextra -Werror" \
		$(LIB_RTL_DIR)/bus/am_sync.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(ROOT)/sim/tb/tb_mp_jtag_uart_fifo.cpp
	$(ROOT)/build/sim/tb_mp_jtag_uart_fifo \
		--check-ovf $(ROOT)/build/sim/mp_jtag_uart_ovf_1e7302d3.txt
	verilator --binary --timing -j 1 -O2 -Mdir $(ROOT)/build/sim/obj_mp_noeth_err_top \
		-DSYNTH_KINTEX_ULTRASCALE -DMP1_NO_PCIERP_PORTS -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
		-I$(ROOT)/include -I$(MPU_RTL_DIR)/include \
		--top-module mp_noeth_err_top_tb \
		$(ROOT)/sim/tb/mp_noeth_err_top_tb.v \
		$(CURDIR)/lib/moonphaser_clk.v $(CURDIR)/lib/moonphaser_mig.v \
		$(CURDIR)/lib/moonphaser_jtag_dbg.v $(CURDIR)/moonphaser_xcku5p_top.v \
		$(PERIPH_DIR)/sdio/mp_sdio_crc.v $(PERIPH_DIR)/sdio/mp_sdio.v \
		$(PERIPH_DIR)/uart/mp_uart16550.v $(PERIPH_DIR)/sysregs/mp_sysregs.v \
		$(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v $(PERIPH_DIR)/sysregs/mp_fan_pwm_out.v \
		$(PERIPH_DIR)/bootrom/mp_bootrom.v $(PERIPH_DIR)/bootrom/mp_ocm.v \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(PERIPH_DIR)/jtag/mp_jtag_ddr_mux.v $(ROOT)/rtl/soc/mp1/mpu/sukuna_top.v \
		$(shell find $(MPU_RTL_DIR) $(LIB_RTL_DIR) -name '*.v' | sort)
	$(ROOT)/build/sim/obj_mp_noeth_err_top/Vmp_noeth_err_top_tb

DDR_ALIAS_WIN_BASE ?= 0x840000000
DDR_ALIAS_TRUNC    ?= 1
DDR_ALIAS_MASK     ?= 0x3fe
DDR_ALIAS_SEEDS    ?= 10
DDR_ALIAS_ITERS    ?= 6000

test-ddr-alias:
	mkdir -p $(ROOT)/build/sim
	riscv64-linux-gnu-gcc -march=rv64g_zicbom -mabi=lp64d -O2 -ffreestanding -fno-builtin -Wall -Wextra -Werror \
		-nostdlib -nostartfiles -static -Wl,--build-id=none -Wl,--no-warn-rwx-segments \
		-Wl,-T$(ROOT)/rtl/soc/mp1/mpu/tb/sw/ddr_alias.ld \
		-o $(ROOT)/build/sim/ddr_alias_test.elf \
		$(ROOT)/rtl/soc/mp1/mpu/tb/sw/ddr_alias_crt0.S \
		$(ROOT)/rtl/soc/mp1/mpu/tb/sw/ddr_alias_test.c
	riscv64-linux-gnu-objcopy -O binary \
		$(ROOT)/build/sim/ddr_alias_test.elf \
		$(ROOT)/build/sim/ddr_alias_test.bin
	verilator --cc --exe --build -j 1 -O2 \
		-Wno-fatal -Wno-lint -Wno-PINMISSING \
		--x-assign 0 --x-initial 0 \
		-GTRUNC_HIGH_TO_UNMAPPED=$(DDR_ALIAS_TRUNC) \
		-I$(MPU_RTL_DIR)/include \
		--top-module mp_ddr_alias_sim_top \
		--Mdir $(ROOT)/build/sim/obj_mp_ddr_alias \
		-o ../tb_mp_ddr_alias \
		-CFLAGS "-O2 -Wall -Wextra -Werror" \
		$(ROOT)/sim/tb/mp_ddr_alias_sim_top.v \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v \
		$(PERIPH_DIR)/sysregs/mp_sysregs.v \
		$(ROOT)/rtl/soc/mp1/mpu/sukuna_top.v \
		$(shell find $(MPU_RTL_DIR) $(LIB_RTL_DIR) -name '*.v' | sort) \
		$(ROOT)/sim/tb/tb_mp_ddr_alias.cpp
	$(ROOT)/build/sim/tb_mp_ddr_alias \
		+bin=$(ROOT)/build/sim/ddr_alias_test.bin \
		+win_base=$(DDR_ALIAS_WIN_BASE) \
		+mask=$(DDR_ALIAS_MASK) \
		+seeds=$(DDR_ALIAS_SEEDS) \
		+iters=$(DDR_ALIAS_ITERS)

test-ddr-alias-top:
	$(MAKE) -C $(ROOT) include/atg_config.vh >/dev/null
	mkdir -p $(ROOT)/build/sim
	riscv64-linux-gnu-gcc -march=rv64g_zicbom -mabi=lp64d -O2 -ffreestanding -fno-builtin \
		-nostdlib -nostartfiles -static -Wl,--build-id=none -Wl,--no-warn-rwx-segments \
		-Wl,-T$(ROOT)/rtl/soc/mp1/mpu/tb/sw/ddr_alias.ld \
		-o $(ROOT)/build/sim/ddr_alias_top_test.elf \
		$(ROOT)/rtl/soc/mp1/mpu/tb/sw/ddr_alias_top_test.S
	riscv64-linux-gnu-objcopy -O binary \
		$(ROOT)/build/sim/ddr_alias_top_test.elf \
		$(ROOT)/build/sim/ddr_alias_top_test.bin
	python3 -c 'import struct,sys; d=open(sys.argv[1],"rb").read(); d+=b"\x00"*((4-len(d)%4)%4); open(sys.argv[2],"w").write("\n".join(f"{w:08x}" for (w,) in struct.iter_unpack("<I",d))+"\n")' \
		$(ROOT)/build/sim/ddr_alias_top_test.bin $(ROOT)/build/sim/ddr_alias_top_test.hex
	verilator --binary --timing -j 1 -O2 -Mdir $(ROOT)/build/sim/obj_mp_ddr_alias_top \
		-DSYNTH_KINTEX_ULTRASCALE -DMP1_NO_PCIERP_PORTS -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
		-I$(ROOT)/include -I$(MPU_RTL_DIR)/include \
		--top-module mp_ddr_alias_top_tb \
		$(ROOT)/sim/tb/tb_mp_ddr_alias_top.v \
		$(CURDIR)/lib/moonphaser_clk.v $(CURDIR)/lib/moonphaser_mig.v \
		$(CURDIR)/lib/moonphaser_jtag_dbg.v $(CURDIR)/moonphaser_xcku5p_top.v \
		$(PERIPH_DIR)/sdio/mp_sdio_crc.v $(PERIPH_DIR)/sdio/mp_sdio.v \
		$(PERIPH_DIR)/uart/mp_uart16550.v $(PERIPH_DIR)/sysregs/mp_sysregs.v \
		$(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v $(PERIPH_DIR)/sysregs/mp_fan_pwm_out.v \
		$(PERIPH_DIR)/bootrom/mp_bootrom.v $(PERIPH_DIR)/bootrom/mp_ocm.v \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(PERIPH_DIR)/jtag/mp_jtag_ddr_mux.v $(ROOT)/rtl/soc/mp1/mpu/sukuna_top.v \
		$(shell find $(MPU_RTL_DIR) $(LIB_RTL_DIR) -name '*.v' | sort)
	$(ROOT)/build/sim/obj_mp_ddr_alias_top/Vmp_ddr_alias_top_tb \
		+hex=$(ROOT)/build/sim/ddr_alias_top_test.hex

DISP_ONLY_MUT ?= none

test-disp-only:
	$(MAKE) -B -C $(ROOT) CFG=boards/soc-mp1-xcku5p/disp-only.mk include/atg_config.vh >/dev/null
	mkdir -p $(ROOT)/build/sim
	riscv64-linux-gnu-gcc -march=rv64g_zicbom -mabi=lp64d -O2 -ffreestanding -fno-builtin -Wall -Wextra -Werror \
		-nostdlib -nostartfiles -static -Wl,--build-id=none -Wl,--no-warn-rwx-segments \
		-I$(ROOT)/include -Wl,-T$(ROOT)/sim/tb/mp_disp_only.ld \
		-o $(ROOT)/build/sim/mp_disp_only_sw.elf \
		$(ROOT)/sim/tb/mp_disp_only_crt0.S \
		$(ROOT)/sim/tb/mp_disp_only_sw.c
	riscv64-linux-gnu-objcopy -O binary \
		$(ROOT)/build/sim/mp_disp_only_sw.elf \
		$(ROOT)/build/sim/mp_disp_only_sw.bin
	python3 -c 'import struct,sys; d=open(sys.argv[1],"rb").read(); d+=b"\x00"*((4-len(d)%4)%4); open(sys.argv[2],"w").write("\n".join(f"{w:08x}" for (w,) in struct.iter_unpack("<I",d))+"\n")' \
		$(ROOT)/build/sim/mp_disp_only_sw.bin $(ROOT)/build/sim/mp_disp_only_sw.hex
	verilator --binary --timing -j 4 -O2 -Mdir $(ROOT)/build/sim/obj_mp_disp_only_top \
		-DSYNTH_KINTEX_ULTRASCALE -DMP1_NO_PCIERP_PORTS -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
		-I$(ROOT)/include -I$(GPU_RTL_DIR)/rop -I$(MPU_RTL_DIR)/include \
		--top-module mp_disp_only_top_tb \
		$(ROOT)/sim/tb/mp_disp_only_top_tb.v \
		$(CURDIR)/lib/moonphaser_clk.v $(CURDIR)/lib/moonphaser_mig.v \
		$(CURDIR)/lib/moonphaser_jtag.v $(CURDIR)/lib/moonphaser_jtag_dbg.v \
		$(CURDIR)/moonphaser_xcku5p_top.v \
		$(PERIPH_DIR)/sdio/mp_sdio_crc.v $(PERIPH_DIR)/sdio/mp_sdio.v \
		$(PERIPH_DIR)/uart/mp_uart16550.v $(PERIPH_DIR)/sysregs/mp_sysregs.v \
		$(PERIPH_DIR)/sysregs/mp_ddr_err_rec.v $(PERIPH_DIR)/sysregs/mp_fan_pwm_out.v \
		$(PERIPH_DIR)/bootrom/mp_bootrom.v $(PERIPH_DIR)/bootrom/mp_ocm.v \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v $(PERIPH_DIR)/jtag/mp_jtag_debug.v \
		$(PERIPH_DIR)/jtag/mp_jtag_ddr_mux.v $(ROOT)/rtl/soc/mp1/mpu/sukuna_top.v \
		$(BSP_DIR)/generic/am_jtag_regs.v \
		$(shell find $(MPU_RTL_DIR) $(GPU_RTL_DIR) $(LIB_RTL_DIR) -name '*.v' | sort)
	$(ROOT)/build/sim/obj_mp_disp_only_top/Vmp_disp_only_top_tb \
		+hex=$(ROOT)/build/sim/mp_disp_only_sw.hex +mut=$(DISP_ONLY_MUT)

clean:
	$(MAKE) -C $(ROOT)/fw/mp1-bootrom clean
