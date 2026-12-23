# Block Specification: `mc` — Memory Controller (`atg_mc`)

- **Top Proc**: `atg_mc_top`
- **Active Config**: `USE_NOC_FABRIC=0`, `NSU=1`, `HAS_L2=0`, `HAS_PROT=0`, `HAS_HW_WALKER=0`, `LINE_BYTES=64`, `DATA_W=512`, `PA_BITS=40`, `LOCAL_BASE=0x8000_0000`, `LOCAL_BYTES=0x4000_0000`.

## 1. Responsibilities & Sub-Blocks
- `atg_mc_ring`: Unidirectional registered token ring for non-root AMB clients (`0: CP`, `1: BLT`, `2: CPU`, `3: VF`, `4: TU`, `5: ROP`, `6: ATOM`, `7: SU D$`, `8: SU I$`).
- `ROOT_CLIENT` (`DC`): Dedicated root channel bypassing `atg_mc_ring`; `dc_urgent` holds non-DC/non-CP leaves, `dc_panic` suppresses non-DC grant at root.
- `atg_mc_asm` + `atg_mc_cnt`: Header/data assembly and in-flight tracking (`mc_idle`, `axi_idle`, `QUIESCE_EXEMPT` for `CP` and `DC`).
- `atg_mc_atom`: RMW atomic unit (`C_ATOM`, Client 6).
- `am_axi_master`: AXI4 master (`m_*`, 512-bit, `ID=0` for Local DDR4 `[0x8000_0000, 0xC000_0000)`, `ID=1` for Host `[0x0000_0000, 0x8000_0000)`).

## 2. Reset & Boundary Channels
- **Reset**: `rst_n` only (never `core_rst_n`); `mc_quiesce` + `mc_flush` from `atg_cp_ctl`.
- **Clients**: 9 ring clients + 1 `ROOT_CLIENT` (`DC`).
- **External**: `m_*` AXI4 master (`512b`, `64b` addr, `1b` ID).
