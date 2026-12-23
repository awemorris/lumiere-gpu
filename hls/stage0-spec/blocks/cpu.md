# Block Specification: `cpu` — RV32IM Firmware Processor (`atg_cpu`)

- **Top Proc**: `atg_cpu_top`
- **Active Config**: `HAS_CPU=1` (unconditional with `CP=1`), `CPU_IMEM_WORDS=32768` (128 KiB), `CPU_DMEM_WORDS=16384` (64 KiB).

## 1. Responsibilities & Microarchitecture
- **RV32IM Core**: Executes CP firmware (`atg1-cp-kc705.imem.hex` / `dmem.b0..b3.hex` ROM-loaded on FPGA).
- **Memories (`hw_ram_block`, `latency=2` externalized)**:
  - `IMEM`: `0x0000_0000..0x0001_FFFF` (32K x 32b)
  - `DMEM`: `0x0002_0000..0x0002_FFFF` (16K x 32b, byte-column banks `b0..b3`)
- **Control Window (`0xF000_0000..0xF000_00FF`)**:
  - Interfaces with `atg_cp` for Class V packet pop, micro-op (`UOP`) issue to `cp_seq`, `STATE` writes, `DMA_GO`, `FW_STATUS`, `MBOX0..3`, and `wdt_hold` during valid SW transfers (`CMD_COPY_BUFFER`, `CMD_BLIT`, etc.).
- **DMA Engine**: Issues 64B AMB requests (`C_CPU`, Client 2) for `CMD_QUERY_CAPS`, `CMD_WRITE_MEM`, `CMD_WRITE_TIMESTAMP`, `CMD_COPY_BUFFER`, etc.

## 2. Externalized Macros & Channels
- `hw_mul` (`LAT >= 2`) / `hw_div` for RV32M `MUL`/`DIV`/`REM`.
- `hw_ram_block` (`latency=2`) for IMEM and DMEM.
- `AmbReq` / `AmbRsp` (Client 2).
