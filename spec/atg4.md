Hardware Microarchitecture Specification for Lumiere GPU ATG4
=============================================================

> **Document Scope**: The structure of the Lumiere GPU ATG4: the complexes that the units are grouped into, the links between them, the memory hierarchy, and the configurations with several complexes. The host interface and the shader ISA are in `ghci-1.1.md`. ATG4 does not change them.
>
> **Relation to ATG3**: ATG3 ends at the tag `atg3-final`, and `atg3.md` describes it. ATG4 starts from that revision. Everything in `atg3.md` that this document does not replace also holds for ATG4: the configuration parameters, the MMU and the protection, the arithmetic and the rules of each unit, and the rules that span blocks (`atg3.md` §5.11).
>
> **State of the RTL**: §8 says which parts of this document the RTL has.

---

## §1 Structure

### 1.1 Complexes

| Name | Contents | Number |
| --- | --- | --- |
| **FPC**, Fixed Pipeline Complex | one `VF`, one `RX`, one `ROP`, and the post-transform buffer `PT` | one per cluster; none in a compute-only build |
| **STC**, Shader/Texture Complex | one `SU` and one `TU` | one or more per cluster |
| **STG**, Shader/Texture Group | two or more STCs and an L2 cache that they share | one per cluster with two or more STCs; none with one STC |
| **Cluster** | one FPC and its STG or its single STC | one or more |

`CP`, `CPU`, `BLT`, `DC`, `ATOM`, and `MC` exist once per GPU (`DC` once per display) and belong to no cluster.

### 1.2 One Cluster with One STC

This is the structure of the XCKU5P builds.

```
             CP / CPU  (STATE, kicks, busy, faults: to every complex)

  FPC  +----------------------------------------------------------+
       |  VF ---> RX front ---> RX back <-------------> ROP       |
       |              ^            ^                      ^       |
       |              +---- PT ----+                      |       |
       +--|-----------------^-----------|-----------------|----|--+
          | (1)             | (3)       | (2)             |(4) |
          v                 |           v                 |    |
  STC  +------------------------------------------+-------+    |
       |  SU <--------------------------------> TU|            |
       +-------------------|----------------------+            |
                           |                                   |
  NoC  =====================================================================
             |          |          |                 |
            BLT         DC        ATOM          MC (LLC) --- DRAM
```

### 1.3 Several Clusters

```
             CP / CPU  (draws go to the FPCs in turn)
                 |                                   |
  cluster 0   FPC 0  <==== primitive network ====>  FPC 1   cluster 1
              ^ | links (1)..(4)                    ^ |
              | v                                   | v
              STG 0: STC 0..n-1, L2                 STG 1: STC 0..n-1, L2
                 |                                   |
  memory NoC  =============================================
                 |        |        |         |
                BLT       DC      ATOM      MC (LLC) --- DRAM
```

- A vertex warp and a fragment warp run on the STCs of the cluster whose FPC started them. There is no link between an FPC and the STCs of another cluster.
- Two things cross clusters: the primitives (§5) and the memory traffic (§4).

---

## §2 FPC

### 2.1 Paths inside the FPC

| Path | Contents | Rule |
| --- | --- | --- |
| `VF` -> `RX` front | the three `PT` entries of a primitive, its number, its last-use flags | valid/ready. A primitive waits until the vertex warp of each of its entries has ended |
| `PT` -> `RX` | one 32-bit word per cycle | fixed latency of 3 cycles, no handshake |
| `RX` front -> `RX` back | a primitive that is left after clipping and culling | valid/ready (§2.3) |
| `RX` back <-> `ROP` | order numbers, early depth and stencil tests, quads without a shader | as in ATG3 |

These paths are direct. They need no register at a boundary, because both ends are in the FPC.

### 2.2 PT

- `PT` and its allocator belong to the FPC. `SU` only writes `PT`: it never reads it. A fragment program reads its inputs from the primitive table of its warp, which `RX` fills over link (2).
- `VF` takes a free block of 32 entries before it sends a vertex warp. A vertex warp that has started can therefore always finish its exports.
- `RX` returns an entry after its last use.

### 2.3 The Two Halves of RX

- The **front** reads the clip positions from `PT`, clips, transforms to the window, and drops primitives that are culled or cover nothing.
- The **back** does the setup, the scan, and the interpolation, and it assembles the fragment warps.
- The two halves meet at one valid/ready interface, in every build. With one FPC, the front passes the `PT` entries of the primitive, and the back reads the varyings from `PT`. With several FPCs, the primitive carries its varyings (§5).

### 2.4 Memory Port

The FPC has one port to the memory NoC. An arbiter gives it to `VF` and `ROP` in turn, so that neither can hold back the other for long. The tag of a request says which of the two gets the response. The port is registered on both sides.

---

## §3 Links between the FPC and the STCs

There are four links. They are independent: no link shares wires, a buffer, or an arbiter with another one.

| Link | From -> to | Contents | Before sending, the source holds |
| --- | --- | --- | --- |
| (1) | `VF` -> `SU` | vertex inputs, start of a vertex warp | a warp slot and a `PT` block |
| (2) | `RX` -> `SU` | fragment inputs, primitive table, start of a fragment warp | a warp slot |
| (3) | `SU` -> `PT` | exports of vertex warps, end of a vertex warp | (the block that `VF` took) |
| (4) | `SU` -> `ROP` | color, depth, coverage of fragment quads | room at the input of `ROP` |

- **Registers**: every link is registered at the boundary of each complex. The number of cycles on a link is not part of its contract.
- **Reservation**: a source sends only what the other end has room for, as in the table. A link therefore never waits for another link.
- **Link (3)** goes one way and has no response. The end of a vertex warp travels behind its last export on the same link, so `PT` is complete when the end arrives.
- **Width of link (4)**: it follows the quads per cycle that `ROP` takes, not the number of STCs. An FPC with a wider `ROP` splits the screen into tiles, gives each tile to one slice of `ROP`, and has one link (4) per slice. Quads of one tile stay in order.
- **With an STG**, the four links end at the STG, which hands the warps out to its STCs and merges links (3) and (4).

---

## §4 Memory Hierarchy

| Level | One STC in the cluster | STG |
| --- | --- | --- |
| L1 | caches of `SU` and `TU` | the same |
| L2 | in `MC`, the last-level cache (optional) | in the STG, shared by its STCs |
| L3 | none | in `MC`, the last-level cache (optional) |

- **Last-level cache (LLC)**: the cache in `MC` is the same block in both columns. Every unit sees it. It is write-back.
- **L2 of the STG**: it holds textures, instructions, and constants, and global memory that shaders read. It never holds a dirty line: a store goes through to the memory NoC and updates or drops the line.
- **Coherence**: `VF`, `ROP`, `BLT`, `CP`, and the host do not pass through the L2 of an STG. Where `ghci-1.1.md` makes a barrier invalidate the texture or shader caches, `CP` also invalidates the L2 of every STG.
- **STG port**: an STG has one port to the memory NoC, shared by its STCs through an arbiter.
- **ATOM**: atomic operations on global memory are requests on the memory NoC to the one `ATOM` unit, which keeps them atomic across all SUs. They pass the L2 of the STG by and drop the line there.

---

## §5 Several FPCs

### 5.1 Work Distribution

- **Geometry**: `CP` gives draws to the FPCs in turn, whatever their place on the screen. A large draw is split into runs of primitives, and the runs are given out in turn like draws. Below, "draw" also means such a run.
- **Pixels**: the screen is divided into tiles, and each tile belongs to one FPC. `RX` back and `ROP` of an FPC work only on their own tiles, so no pixel is touched by two FPCs.

### 5.2 Primitive Network

- `RX` front finds the tiles that a primitive covers and sends the primitive to `RX` back of each FPC that owns one of them: over a direct path to its own, over the primitive network to the others.
- The primitive network is separate from the memory NoC and has its own width. A primitive has a mask of destinations and is sent once.
- A primitive carries everything that `RX` back needs: the positions, the varyings in use, the layer, the viewport, and the primitive number. It has the same form on the direct path and on the network. The `PT` entries are free as soon as the primitive has been sent.

### 5.3 Order

- `RX` back has one FIFO per source FPC, its own included. It takes the draws in the order in which `CP` gave them out, each from the FIFO of the FPC that got it.
- At the end of a draw, `RX` front sends an end mark to every FPC, also to those that got no primitive of the draw.
- A source sends a primitive only when the FIFO at each destination has room for it. A later draw can therefore never block an earlier one on the network.

---

## §6 Compute-Only Builds

A build without graphics has no FPC, no primitive network, and no links (1) to (4). `CP` starts compute warps on the STCs directly.

---

## §7 Naming

- The RTL of ATG4 is in `rtl/gpu/atg4-<target>/`.
- The top module of a complex is `atg_fpc`, `atg_stc`, or `atg_stg`. A unit keeps its name and its directory (`atg_vf`, `atg_rx`, `atg_rop`, `atg_su`, `atg_tu`).
- The cache in `MC` is called LLC in module and parameter names, since its level depends on the configuration.

---

## §8 State of the RTL

| Part | State |
| --- | --- |
| STC (`atg_stc`): `SU` and `TU` in one complex | in the RTL (`atg3-ultrascale+`) |
| Registers at the boundaries of `CP` and `SU` | partly in the RTL |
| Depth and stencil cache in `ROP` (`atg_rop_dcache`) | in the RTL (`atg3-ultrascale+`) |
| Directory `rtl/gpu/atg4-ultrascale+/` | not yet |
| `PT` in the FPC; `atg_fpc` with one memory port | not yet |
| The two halves of `RX` with a valid/ready interface | not yet |
| Links (1) to (4) in the form of §3 | not yet |
| `ATOM` as a target on the memory NoC | not yet |
| STG and its L2 | not yet |
| Several clusters and the primitive network | not yet |
