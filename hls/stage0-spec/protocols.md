# ATG1 (Lumiere GPU) — Inter-Block Protocols & Bit-Packing (`protocols.md`)

> **XLS Flattening Rule**: Structs are **MSB-first** (field 0 at MSB); Arrays are **LSB-first** (`arr[0]` at LSB).

---

## 1. Memory Interconnect: Lumiere AMBA Bus (`lumiere_amba_noc` / `atg_mc_ring`)

- **Bus Parameters (XCKU5P)**:
  - `LINE_BYTES = 64` (`LINE_SHIFT = 6`, `LINE_BITS = 512`)
  - `VA_BITS = 30` (`UNIT_LA_W = 24`), `PA_BITS = 40` (`LA_W = 34`)
  - `MAX_OUTSTANDING = 8` (per client; AXI4 master `OUTSTANDING_LOG2 = 2` = 4 per ID/dir)
- **Client Indexing (`atg_top` with `NSU=1, HAS_BLT=1, HAS_CPU=1, HAS_DISP=1, HAS_SA=0`)**:
  - `0`: `CP` (`HIGH_MASK[0] = 1`, `QUIESCE_EXEMPT[0] = 1`)
  - `1`: `BLT`
  - `2`: `CPU` (`C_CPU`)
  - `3`: `VF` (`C_VF`)
  - `4`: `TU` (`C_TU`)
  - `5`: `ROP` (`C_ROP`)
  - `6`: `ATOM` (`C_ATOM`, `RMW_MASK[6] = 1`)
  - `7`: `SU D$` (`C_SU_D`)
  - `8`: `SU I$/Const` (`C_SU_I`)
  - `ROOT_CLIENT`: `DC` (`C_DC`, dedicated root channel `s_*` bypassing `atg_mc_ring`, `QUIESCE_EXEMPT`)

### 1.1 `AmbReq` Struct (`Class E` `valid/ready` Channel)

| Field | Width | Bit Range (MSB-first) | Description |
| :--- | :--- | :--- | :--- |
| `write` | `u1` | `[614]` | `1` = Write, `0` = Read |
| `line` | `u34` | `[613:580]` | `PA[39:6]` (`LA_W = PA_BITS - LINE_SHIFT`; unit ports use `u24` `VA[29:6]` zero/sign-extended) |
| `be` | `u64` | `[579:516]` | Byte enables (`LINE_BYTES` bits) |
| `wdata` | `u512` | `[515:4]` -> wait: let's keep exact bit-widths! |
*(Exact DSLX struct packing below)*

```dslx
pub struct AmbReq {
  write:     u1,      // 1=write, 0=read
  line:      u34,     // PA[39:6] (64B line address)
  be:        u64,     // 64-byte write strobe
  wdata:     u512,    // 512-bit write payload
  tag:       u8,      // 8-bit transaction tag
  nocache:   u1,      // 1=bypass cache
}
```
Total `AmbReq` payload bits = `1 + 34 + 64 + 512 + 8 + 1 = 620` bits (`valid/ready` handshake).
*(Note: `chk`, `tbl`, `slot`, `session`, `exec_type`, `prot` are tied `0` in XCKU5P since `CAP_MMU=0, CAP_PROT=0`.)*

### 1.2 `AmbRsp` Struct (No-Backpressure `rsp_valid` 1-Cycle Pulse)

In RTL (`atg_mc`), `rsp_valid` is a **1-cycle pulse without `rsp_ready`**. Stage 2 (`xls-noc-wrap-gen.py`) wraps every `AmbRsp` DSLX `chan<AmbRsp>` with a `hw_fifo` + credit counter (`MAX_OUTSTANDING = 8`).

```dslx
pub struct AmbRsp {
  write:     u1,      // 1=write ack, 0=read data
  tag:       u8,      // Matching request tag
  rdata:     u512,    // 512-bit read data
  error:     u1,      // 1=AXI/aperture error
  nocache:   u1,      // Echoed nocache flag
}
```
Total `AmbRsp` payload bits = `1 + 8 + 512 + 1 + 1 = 523` bits.

---

## 2. External AXI4 Interfaces (`atg_top`)

### 2.1 Host Register Slave (`s_*`)
- AXI4 (`S_ID_W = 4`, `S_LEN_W = 8`, `ADDR_W = 17`, `DATA_W = 64`).
- `0x000..0x1FF`: GHCI Host Control Registers (BAR0). `0x200..0xFFF`: reserved (0).

### 2.2 Memory Master (`m_*`)
- AXI4 (`ID_W = 1`, `ADDR_W = 64`, `DATA_W = 512`, `STRB_W = 64`, `LEN_W = 8`).
- `m_awid` / `m_arid`: `0` for Local DDR4 `[0x8000_0000, 0xC000_0000)`, `1` for Host PCIe `[0x0000_0000, 0x8000_0000)`.
- Single-beat 512-bit INCR burst (`AxLEN = 0`, `AxSIZE = 6` = 64B).

---

## 3. Inter-Unit Streaming Channels (`Class E` `valid/ready`)

1. **`CP` -> Units (`StatePipe`)**: `{we: u1, idx: u10, wdata: u32, ctrl: u8, core_rst_n: u1}` registered per-unit via `atg_cp_st_pipe`.
2. **`CP` -> `VF` (`DrawKick`)**: `{index_count: u32, instance_count: u32, first_index: u32, vertex_offset: s32, first_instance: u32, indexed: u1, topology: u4}`.
3. **`CP` -> `SU` (`CsKick`)**: `{base_x: u32, base_y: u32, base_z: u32, count_x: u32, count_y: u32, count_z: u32, wg_size_x: u10, wg_size_y: u10, wg_size_z: u10, pc: u32}`.
4. **`CP` -> `BLT` (`BltKick`)**: `{op: u3, dst_addr: u32, src_addr: u32, dst_pitch: u16, src_pitch: u16, width: u16, height: u16, color: u128, fmt: u8}`.
5. **`VF` -> `SU` (Vertex Warp Load)**: `vl_req: {valid, warp_id, reg_idx, lane, data}` + `vl_go`.
6. **`VF` -> `RX` (`PrimCmd`)**: `{vtx0: u8, vtx1: u8, vtx2: u8, kind: u2, last: u1}` (gated by `pt_done[vtx[7:5]]`).
7. **`RX` -> `SU` (Fragment Warp Load)**: `fl_pw` + `fl_info[95:0]` (`{3'd0, prim_id[31:0], layer[11:0], front, seq[15:0], qbc[31:0]}`).
8. **`RX` -> `ROP` (`OrdAlloc`)**: `{seq: u16, draw_id: u8}`.
9. **`SU` -> `TU` -> `SU` (`TexReq` / `TexRsp`)**: `{warp: u2, mask: u32, set: u3, idx: u13, vs: u1, u: u32[4], v: u32[4], lod: u32[4], op: u4}` -> `{warp: u2, rgba: u128[4], fault: u1}`.
10. **`SU` -> `ROP` (`FragExport`)**: `{xy: u32, mask: u4, color: u128, depth: u32, aux: u167}`.
