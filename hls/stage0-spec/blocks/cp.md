# Block Specification: `cp` — Command Processor (`atg_cp`)

- **Top Proc**: `atg_cp_top`
- **Active Config**: `GHCI_MINOR=0`, `HAS_CPU=1`, `HAS_DISP=1`, `HAS_BLT=1`, `HAS_JTAG=1`, `CAP_MMU=0`, `CAP_PROT=0`.

## 1. Responsibilities & Sub-Blocks
- `atg_cp_regs`: Host Control Registers (`0x000..0x1FF` BAR0). `0x200..0xFFF` reserved 0.
- `atg_cp_caps`: Capability table (`GHCI_VERSION = 0x00010000`, `CAP_DWORDS = 192`, `FMT_COUNT = 160`, `BLOCK_INFO = 1`). Reports `CAP_BLT=1`, `CAP_DISP=1`, `CAP_MMU=0`, `CAP_PROT=0`, `CAP_CLIP_POLY=0`, `CAP_VK13_PROFILE=0`.
- `atg_cp_state`: `STATE[0..767]` RAM; `0x000..0x1FF` broadcast to all units, `0x200..0x2FF` (`st_idx[9]=1`) routed to `atg_tu` only.
- `atg_cp_ctl`: Lifecycle FSM (`IDLE -> RUNNING -> HALTING -> HALTED / FAULTED / RESETTING`), Watchdog (`WDT_CYCLES`, pauses on bus stalls and `cpu` `wdt_hold`), `core_rst_n` pulse + `STATE` replay on `CTRL.RESET`, `sess_abort` on WDT expiry.
- `atg_cp_ring` / `atg_cp_seq`: Primary ring DMA (`c_req_nocache=1`) & packet sequencer (Class N/V/D/F). Routes Class V packets (`CMD_BIND_PIPELINE`, `CMD_BEGIN_RENDER_PASS`, `CMD_BLIT` scaled, etc.) to `atg_cpu`.
- `atg_cp_fence` / `atg_cp_irq`: 64-bit fence write (`c_req_nocache=1`) + `CMD_WAIT_FENCE` + `IRQ_STATUS`/`IRQ_ENABLE`. Enforces `CMD_FENCE` waits for earlier faults; max 1 fault record per session.
- `atg_cp_disp`: Display command handler (`0x50..0x57`), cancels queued flips on `disp_reset_wait`, disables event ring on DMA write error (`atg1.md` §5.12).
- `atg_cp_st_pipe`: Registered state/reset pipeline per unit.

## 2. Boundary Channels
- **Slave**: 32-bit RegBus from `am_axi_regs` / JTAG.
- **Sub-Bus**: `atg_cpu` control window (`PKT_*`, `UOP*`, `STATE_*`, `DMA_*`, `FW_STATUS`, `MBOX0..3`).
- **Kicks (`Class E`)**: `vf_kick`, `su_cs_kick`, `blt_kick`, `st_pipe` broadcast, `inv` / `occ_clear`.
- **Memory**: `AmbReq` / `AmbRsp` (Client 0, `HIGH_MASK[0]=1`, `QUIESCE_EXEMPT[0]=1`).
