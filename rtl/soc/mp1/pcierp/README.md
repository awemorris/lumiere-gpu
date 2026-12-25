# Moonphaser Lightweight PCIe Gen3 x4 Root Port (`rtl/soc/mp1/pcierp/`)

Lightweight, pure Verilog-2005 PCIe Gen3 x4 Root Port soft bridge designed for **Xilinx Kintex UltraScale+ (`xcku5p-ffvb676-2-i`)** targeting the `pcie4_uscale_plus` hard block's native **128-bit AXI4-Stream RQ/RC/CQ/CC** interfaces at **250 MHz (`4.000 ns`)**.

Designed as a compact alternative to Xilinx's `xdma` AXI Bridge in Root Port mode (~12,000–15,000 CLB LUTs) for Moonphaser SoC v1.

---

## Module Hierarchy

| File | Module | Role |
| --- | --- | --- |
| `mp_pcie_rp_core.v` | `mp_pcie_rp_core` | Top-level pure-RTL soft Root Port bridge (OOC synthesis target @ 250 MHz) |
| `mp_pcie_rp_csr.v` | `mp_pcie_rp_csr` | 32-bit AXI4-Lite RP Control/Status CSRs, MSI pending/mask/status (`irq_o[7:0]`), INTx status (`intx_o[3:0]`), error counters |
| `mp_pcie_rp_ecam.v` | `mp_pcie_rp_ecam` | 28-bit (256 MiB) ECAM AXI4-Lite bridge + local Bus 0 Dev 0 Fn 0 PCIe Type 1 Config Space + downstream `CfgRd0/1`/`CfgWr0/1` (Dev 0 only on `sec_bus`), rotating 6-bit Tags `0x00..0x1F`, CRS retry + CRS SV, RQ/RC timeout -> `0xFFFFFFFF` |
| `mp_pcie_rp_out_mmio.v` | `mp_pcie_rp_out_mmio` | AXI4 64/128-bit slave (36-bit addr) outbound 32-bit & 64-bit MMIO -> `MWr`/`MRd`, partial/sparse `WSTRB` handling, container-clamped unaligned reads, split-completion `CplD` reassembly & lifetime-tracked 6-bit Tags `0x20..0x3F` |
| `mp_pcie_rp_rq_arb.v` | `mp_pcie_rp_rq_arb` | 3-to-1 packet-aware round-robin AXI4-Stream arbiter (`ECAM` / `MMIO WR` / `MMIO RD` -> `s_axis_rq`) with Beat-0 cancel, mid-packet `discontinue`, and Beat-0 TX handshake reporting |
| `mp_pcie_rp_rc_demux.v` | `mp_pcie_rp_rc_demux` | 1-to-2 packet-aware AXI4-Stream demux (`m_axis_rc` -> `ECAM` for Tags `0x00..0x1F`, `MMIO` for Tags `0x20..0xFF`) |
| `mp_pcie_rp_inb_dma.v` | `mp_pcie_rp_inb_dma` | Inbound Completer Request engine (`m_axis_cq` -> 128-bit AXI4 Master DDR4 UMA + zero-bubble RCB/MPS-aligned `s_axis_cc` `CplD`/CA/UR `Cpl` + MSI doorbell & INTx catcher) |
| `mp_pcie_rp_xcku5p.v` | `mp_pcie_rp_xcku5p` | Board-level XCKU5P wrapper connecting `IBUFDS_GTE4`, `mp_pcie4_uscale_plus_rp` IP (including `cfg_link_training_enable=1` & `pcie4_cfg_control`), reset synchronizer, and `mp_pcie_rp_core` |
| `mp_pcie4_uscale_plus_rp_stub.v` | `mp_pcie4_uscale_plus_rp` | Lint-only Vivado IP port stub matching `pcie4_uscale_plus:1.3` |

---

## Moonphaser SoC v1 Address Map Alignment

| Region | Address Range | Interface | PCIe Translation |
| --- | --- | --- | --- |
| RP CSRs | Board-assigned 4 KiB | `s_csr_*` (AXI4-Lite 32b) | Local RP control/status/MSI/INTx |
| Outbound ECAM | `0x0_3000_0000 .. 0x0_3FFF_FFFF` (256 MiB) | `s_ecam_*` (AXI4-Lite 32b, 28b offset) | Bus 0 Dev 0 Fn 0 local Type 1; `sec_bus` -> `CfgRd0/Wr0`; `sec_bus < bus <= sub_bus` -> `CfgRd1/Wr1` |
| Outbound 32-bit MMIO | `0x0_4000_0000 .. 0x0_5FFF_FFFF` (512 MiB) | `s_mmio_*` (AXI4 64/128b, 36b addr) | 3DW `MRd`/`MWr` (`addr[63:32] == 0`) |
| Outbound 64-bit MMIO | `0x4_0000_0000 .. 0x7_FFFF_FFFF` (16 GiB) | `s_mmio_*` (AXI4 64/128b, 36b addr) | 4DW `MRd`/`MWr` (`addr[63:32] != 0`) |
| Inbound DDR4 UMA | `0x0_8000_0000 .. 0x0_BFFF_FFFF` (1 GiB, CSR programmable) | `m_axi_*` (AXI4 128b Master) | Endpoint `MWr`/`MRd` -> DDR4 AXI4 burst (`CplD` chunked <= 128 B MPS) |
| Inbound MSI Doorbell | `0x0_FEE0_0000` (default, CSR programmable) | Intercepted on `m_axis_cq` | `MWr` hits doorbell -> `msi_pending[payload[2:0]]` -> `irq_o[7:0]` (no DDR write) |

---

## RP Control CSR Register Map (`s_csr_*`)

| Offset | Name | Access | Reset | Description |
| --- | --- | --- | --- | --- |
| `0x000` | `RP_ID` | RO | `0x4D50_0100` | Controller ID (`"MP"`) and revision (`1.0`) |
| `0x004` | `RP_LINK_STATUS` | RO | Live | `[0]` `user_lnk_up`, `[6:1]` `cfg_ltssm_state`, `[9:8]` `cfg_current_speed`, `[14:12]` `cfg_negotiated_width`, `[17:16]` `cfg_max_payload`, `[22:20]` `cfg_max_read_req` |
| `0x008` | `RP_CTRL` | RW | `0x0000_000B` | `[0]` `msi_catch_en`, `[1]` `inb_dma_force_en` (set `0` in OS once BME is managed), `[2]` `mmio_err_slverr`, `[3]` `ecam_en`, `[8]` `cnt_clear` (W1P) |
| `0x00C` | `RP_BUS_NUM` | RO | `0x0000_0000` | Mirror of Type 1 Header `0x18`: `{8'd0, sub_bus, sec_bus, pri_bus}` |
| `0x010` | `RP_MSI_ADDR_LO` | RW | `0xFEE0_0000` | MSI doorbell base address `[31:0]` (`[1:0]` tied `2'b00`) |
| `0x014` | `RP_MSI_ADDR_HI` | RW | `0x0000_0000` | MSI doorbell base address `[63:32]` |
| `0x018` | `RP_MSI_ENABLE` | RW | `0x0000_0000` | `[7:0]` MSI vector enable mask |
| `0x01C` | `RP_MSI_PENDING` | RW1C | `0x0000_0000` | `[7:0]` MSI vector pending bits (write 1 to clear; HW set wins on same cycle) |
| `0x020` | `RP_MSI_STATUS` | RO | `0x0000_0000` | `[7:0]` `msi_pending & msi_enable` (drives `irq_o[7:0]`) |
| `0x024` | `RP_INTX_STATUS` | RO | `0x0000_0000` | `[3:0]` Live virtual-wire `INTA..D` status (auto-cleared on `!user_lnk_up`; drives `intx_o[3:0]`) |
| `0x028` | `RP_CPL_TIMEOUT` | RW | `0x0001_E848` | `[23:0]` Completion timeout in `user_clk` cycles (default `125,000` = 500 us @ 250 MHz, PCIe Range A; worst-case ECAM `36T + 2048` = 18.0 ms < 20 ms demux timeout) |
| `0x02C` | `RP_DMA_BASE_LO` | RW | `0x8000_0000` | Inbound DDR4 UMA window base `[31:0]` |
| `0x030` | `RP_DMA_BASE_HI` | RW | `0x0000_0000` | Inbound DDR4 UMA window base `[63:32]` |
| `0x034` | `RP_DMA_LIMIT_LO` | RW | `0xBFFF_FFFF` | Inbound DDR4 UMA window inclusive limit `[31:0]` |
| `0x038` | `RP_DMA_LIMIT_HI` | RW | `0x0000_0000` | Inbound DDR4 UMA window inclusive limit `[63:32]` |
| `0x040` | `RP_ERR_TIMEOUT_CNT` | RO | `0` | `[15:0]` Saturating completion timeout counter (ECAM + MMIO) |
| `0x044` | `RP_ERR_UR_CNT` | RO | `0` | `[15:0]` Saturating UR completion counter (ECAM + MMIO) |
| `0x048` | `RP_ERR_CA_CNT` | RO | `0` | `[15:0]` Saturating CA / RC error counter (ECAM + MMIO) |
| `0x04C` | `RP_ERR_INB_OOB_CNT` | RO | `0` | `[15:0]` Saturating inbound out-of-range / unsupported CQ counter |
| `0x050` | `RP_ERR_STATUS` | RW1C | `0` | `[0]` ECAM TO, `[1]` ECAM UR, `[2]` ECAM CA, `[3]` MMIO TO, `[4]` MMIO UR, `[5]` MMIO CA, `[6]` Inb WR OOB, `[7]` Inb RD OOB |

---

## Local Root Port Type 1 Configuration Header (`Bus 0, Dev 0, Fn 0`)

- `0x00`: Vendor ID `0x10EE`, Device ID `0x9134` (parameterizable)
- `0x04`: Command (RW: IO/Mem/BME/Parity/SERR/INTx-Dis) / Status (`0x0010`, CapList=1)
- `0x08`: Class Code `0x060400` (PCI-to-PCI Bridge / Root Port), Rev `0x01`
- `0x0C`: Cache Line Size (RW), Header Type `0x01` (Type 1)
- `0x18`: Primary / Secondary / Subordinate Bus Numbers (RW, per-byte `WSTRB`)
- `0x20`: Memory Base / Limit (RW `[15:4]`, `[31:20]`)
- `0x24`..`0x2C`: 64-bit Prefetchable Memory Base / Limit + Upper 32-bit Base / Limit (RW)
- `0x34`: Capabilities Pointer = `0x40`
- `0x3C`: Interrupt Line (RW), Interrupt Pin = `0x00` (RP itself generates no legacy INTx), Bridge Control (RW)
- `0x40`..`0x60`: PCI Express Capability Structure (`CapID=0x10`, Version 2, Root Port `4'b0100`, DevCap RBER=1 / MPS=128B, Gen3 x4 Link Cap with DLLLA Reporting Capable bit 20, live Link Status decoding PG213 `cfg_current_speed` `00/01/10 -> Gen1/2/3`, Root Control/Capabilities at `0x5C` with Root Capabilities bit 0 = CRS Software Visibility & Root Control bit 4 = CRS SV Enable, Root Status at `0x60`)

---

## Vivado `pcie4_uscale_plus` IP Settings (Root Port Gen3 x4 128-bit @ 250 MHz)

Generate `mp_pcie4_uscale_plus_rp` for `xcku5p-ffvb676-2-i` (Vivado 2026.1, `xilinx.com:ip:pcie4_uscale_plus:1.3`) with:

```tcl
create_ip -vlnv xilinx.com:ip:pcie4_uscale_plus:1.3 -module_name mp_pcie4_uscale_plus_rp -dir $out
set_property -dict [list \
    CONFIG.mode_selection                 {Advanced} \
    CONFIG.device_port_type               {Root_Port_of_PCI_Express_Root_Complex} \
    CONFIG.PL_LINK_CAP_MAX_LINK_WIDTH     {X4} \
    CONFIG.PL_LINK_CAP_MAX_LINK_SPEED     {8.0_GT/s} \
    CONFIG.axisten_if_width               {128_bit} \
    CONFIG.axisten_freq                   {250} \
    CONFIG.refclk_freq                    {100_MHz} \
    CONFIG.AXISTEN_IF_RQ_ALIGNMENT_MODE       {DWORD_Aligned} \
    CONFIG.AXISTEN_IF_RC_ALIGNMENT_MODE       {DWORD_Aligned} \
    CONFIG.AXISTEN_IF_CQ_ALIGNMENT_MODE       {DWORD_Aligned} \
    CONFIG.AXISTEN_IF_CC_ALIGNMENT_MODE       {DWORD_Aligned} \
    CONFIG.AXISTEN_IF_RC_STRADDLE             {false} \
    CONFIG.axisten_if_enable_client_tag       {true} \
    CONFIG.axisten_if_enable_rx_msg_intfc     {false} \
    CONFIG.axisten_if_enable_msg_route_override {true} \
    CONFIG.axisten_if_enable_msg_route        {00078} \
    CONFIG.sys_reset_polarity                 {ACTIVE_LOW} \
    CONFIG.pf0_max_payload_size               {128_bytes} \
    CONFIG.cfg_ctl_if                         {true} \
    CONFIG.cfg_mgmt_if                        {false} \
] [get_ips mp_pcie4_uscale_plus_rp]
```

### Key PG213 128-bit Interface Requirements Checked
- **DWORD-aligned, non-straddled 128-bit mode**:
  - `s_axis_rq_tuser[61:0]` (62-bit: `[3:0]` `first_be`, `[7:4]` `last_be`, `[11]` `discontinue`)
  - `m_axis_rc_tuser[74:0]` (75-bit: `[32]` `is_sof_0`, `[42]` `discontinue`)
  - `m_axis_cq_tuser[87:0]` (88-bit: `[3:0]` `first_be`, `[7:4]` `last_be`, `[40]` `sop`)
  - `s_axis_cc_tuser[32:0]` (33-bit: `[0]` `discontinue`)
- **Zero-bubble `s_axis_cc_tvalid` and `s_axis_rq_tvalid` (PG213 L9390-9394)**: both outbound `MWr` and inbound `CplD` store-and-forward the entire <= 128 B chunk before asserting `tvalid`, guaranteeing `tvalid` never deasserts mid-packet.
- **RCB-aligned inbound `CplD` splitting**: inbound `MRd` splits on natural 128 B boundaries (`min(rem_dw, 32 - addr[6:2])`), simultaneously satisfying both 64 B and 128 B RCB rules, 128 B MPS, and 4 KiB AXI boundaries.
- **`axisten_if_enable_client_tag = true` with 6-bit tag safety & lifetime tracking (PG213 L12147-12149)**: `mp_pcie_rp_core` partitions 6-bit tags into `0x00..0x1F` (ECAM) and `0x20..0x3F` (Outbound MMIO). A tag is marked in-use when Beat 0 handshakes on `s_axis_rq` and is never reused until the hard block returns `Request Completed` (`m_axis_rc_tdata[30]`) or error termination.
- **RQ stall timeout & cancellation**: RQ-issue states enforce `RP_CPL_TIMEOUT` and live `user_lnk_up`; unaccepted Beat-0 packets sitting in `mp_pcie_rp_rq_arb` are cancelled on timeout/link-down so stale requests never emit onto the link later.
- **Required `pcie4_cfg_control` tie-offs**: `mp_pcie_rp_xcku5p` explicitly drives `cfg_link_training_enable = 1'b1`, `cfg_config_space_enable = 1'b1`, and downstream ID/control ports (verified in-tree with `mp_pcie4_uscale_plus_rp_stub.v`).
- **`pcie_cq_np_req = 2'b01`**: driven continuously so Non-Posted inbound `MRd` requests flow without credit starvation.
- **`axisten_if_enable_msg_route = 18'h00078` (PG213 Table 59 bits `[6:3]`)**: routes `Assert/Deassert INTA..INTD` messages to `m_axis_cq` (`msg_code = 0x20..0x27`) when `axisten_if_enable_rx_msg_intfc = false`.

---

## XCKU5P OOC Synthesis & Routed Timing Results (`250 MHz` = `4.000 ns`)

Measured with **Vivado 2026.1 (SW Build 6511674)**, `VIVADO_STRATEGY=Default`, target **`xcku5p-ffvb676-2-i`**, OOC mode (`mp_pcie_rp_core`, `MMIO_DATA_W=128`, `clk = 250 MHz / 4.000 ns`), output in `build/vivado/ws035_pcie_rp_ooc/`:

| Metric | `mp_pcie_rp_core` (This RTL) | XCKU5P Util% | Reference: Vivado `xdma` RP |
| --- | ---: | ---: | ---: |
| **CLB LUTs** | **5,244** | **2.42%** | ~12,000–15,000 (~6–7%) |
| **CLB Registers (FFs)** | **4,300** | **0.99%** | ~14,000–18,000 |
| **CARRY8** | 82 | 0.30% | — |
| **MUXF7 / MUXF8** | 188 / 2 | 0.17% | — |
| **Block RAM (RAMB36)** | **0** | **0.00%** | 8–16+ |
| **URAM / DSP48E2** | **0 / 0** | **0.00%** | 0 / 0 |
| **Synth WNS @ 250 MHz** | **+1.743 ns** | — | — |
| **Place WNS @ 250 MHz** | **+0.731 ns** | — | — |
| **Route WNS / WHS @ 250 MHz** | **+0.559 ns / +0.042 ns** (~290 MHz) | — | — |
| **Critical Warnings / DRC / Latches** | **0 / 0 / 0** | — | — |

### Hierarchical Utilization Breakdown (`utilization_hier.rpt`)

| Instance | Module | CLB LUTs | CLB FFs | BRAM | DSP |
| --- | --- | ---: | ---: | ---: | ---: |
| `u_inb_dma` | `mp_pcie_rp_inb_dma` | 2,329 | 999 | 0 | 0 |
| `u_out_mmio` | `mp_pcie_rp_out_mmio` | 1,604 | 2,114 | 0 | 0 |
| `u_rc_demux` | `mp_pcie_rp_rc_demux` | 468 | 134 | 0 | 0 |
| `u_ecam` | `mp_pcie_rp_ecam` | 435 | 514 | 0 | 0 |
| `u_csr` | `mp_pcie_rp_csr` | 415 | 392 | 0 | 0 |
| `u_rq_arb` | `mp_pcie_rp_rq_arb` | 80 | 147 | 0 | 0 |
| **Total** | **`mp_pcie_rp_core`** | **5,244** | **4,300** | **0** | **0** |

> *Note on further LUT reduction headroom*: If future SoC area budgets require even smaller PCIe RP logic, converting `u_out_mmio`'s 8x128-bit `wr_buf_r` to `RAM32M` distributed RAM and simplifying the 8-DW circular lane-aligning queues in `u_inb_dma`/`u_out_mmio` (currently multi-port FF muxes) can trim another ~2,500–3,000 LUTs (down to ~2,200–2,700 LUTs ≈ 1.0–1.2% of XCKU5P).
