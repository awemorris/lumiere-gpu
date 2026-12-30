Hardware Microarchitecture Specification for Lumiere GPU ATG4
=============================================================

> **Document Scope**: The structure of the Lumiere GPU ATG4: the complexes that the units are grouped into, the links between them, the memory hierarchy, and, as an outlook, configurations with several complexes. The host interface and the shader ISA are in `ghci-1.1.md`. ATG4 does not change them.
>
> **Relation to ATG3**: ATG3 ends at the tag `atg3-final`, and `atg3.md` describes it. ATG4 starts from that revision. Everything in `atg3.md` that this document does not replace also holds for ATG4: the configuration parameters, the MMU and the protection, the arithmetic and the rules of each unit, and the rules that span blocks (`atg3.md` §5.11).
>
> **State of this document**: §1 to §7 are the final form for builds with one FPC and one STC, which the XCKU5P builds are. §8 describes configurations with several STCs and several FPCs: the GPC and its use cases (§8.1, §8.8) are decided, the rest is **not final**, and no RTL is written from it. §9 says which parts the RTL has.

---

## §1 Structure

### 1.1 Complexes

| Name | Contents | Number |
| --- | --- | --- |
| **FPC**, Fixed Pipeline Complex | one `VF`, one `RX`, one `ROP`, and the post-transform buffer `PT` | one; none in a compute-only build |
| **STC**, Shader/Texture Complex | one `SU` and one `TU` | one |

`CP`, `CPU`, `BLT`, `DC`, and `MC` exist once per GPU (`DC` once per display) and belong to no complex. The unit for atomic operations (`ATOM`) is a part of `MC`.

### 1.2 One FPC with One STC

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
             |          |                     |
            BLT         DC            MC (ATOM, LLC) --- DRAM
```

### 1.3 Paths Not in the Figure

| Path | Contents |
| --- | --- |
| `VF` -> `PT` | takes a block of entries before a vertex warp |
| `RX` -> `PT` | returns an entry after its last use |
| `RX` -> `ROP` | quads of a draw without a fragment shader (`DRAW_RAW`) and early depth and stencil tests; inside the FPC |
| `CP` -> STC | compute kick, load of constants (`lc_kick`), descriptor binding |
| `CP` -> `PT`, STC | scrub of the buffers between sessions |
| `SU` -> `RX` back | triangles of a mesh shader, in builds with mesh shading (§3.3) |

---

## §2 FPC

### 2.1 Paths inside the FPC

| Path | Contents | Rule |
| --- | --- | --- |
| `VF` -> `RX` front | the three `PT` entries of a primitive, its number, its last-use flags | valid/ready. A primitive waits until the vertex warp of each of its entries has ended |
| `PT` -> `RX` | one 32-bit word per cycle | fixed latency of 3 cycles, no handshake |
| `RX` front -> `RX` back | a primitive that is left after clipping and culling | valid/ready, and the sharing of the `PT` read port (§2.3) |
| `RX` back <-> `ROP` | order numbers, early depth and stencil tests, quads without a shader | as in ATG3 |

These paths are direct. They need no register at a boundary, because both ends are in the FPC.

### 2.2 PT

- `PT` and its allocator belong to the FPC. `SU` only writes `PT`: it never reads it. A fragment program reads its inputs from the primitive table of its warp, which `RX` fills over link (2).
- `VF` takes a free block of 32 entries before it sends a vertex warp. A vertex warp that has started can therefore always finish its exports.
- `RX` back returns an entry after its last use.
- `PT` accepts no export while it is being scrubbed.

### 2.3 The Two Halves of RX

- The **front** reads the clip positions from `PT`, clips, transforms to the window, and drops primitives that are culled or cover nothing.
- The **back** does the setup, the scan, and the interpolation, and it assembles the fragment warps.
- A primitive goes from the front to the back over a valid/ready interface. It carries its positions, layer, viewport, primitive number, and `PT` entries. The varyings stay in `PT`.
- Both halves use the one read port of `PT`. The back has priority: the front issues no read in a cycle in which the back copies varyings. This is a second set of signals between the halves, and it exists only because `PT` is next to both of them.

### 2.4 Memory Port

The FPC has one port to the memory NoC, for `VF` and `ROP`.

- **Translation**: in a build with a hardware page walker, `VF` and `ROP` each keep their own MMU bridge and L1 TLB. The arbiter is behind them, on the side of physical addresses.
- **Arbitration**: round robin per request. A write is one request, its data included.
- **Source of a request**: bit 6 of the request tag says which of the two units sent it. The two units always leave this bit 0; the port sets it on a request of `ROP` and clears it on the response.
- **Side signals**: the class of access, the protection context, and the fault identity belong to the unit, not to the port. The port drives them with the request. A fault therefore still names `VF` or `ROP` (`ghci-1.1.md`, the `FAULT` registers).
- **Registers**: requests and responses are registered at the boundary.
- **Abort of a session**: a request that the port has accepted is completed. The port reports idle after the last response has arrived, and the unit that sent the request drops the data.

---

## §3 Links between the FPC and the STC

There are four links. They are independent: no link shares wires, a buffer, or an arbiter with another one.

| Link | From -> to | Contents | Before sending, the source holds | Flow control on the link |
| --- | --- | --- | --- | --- |
| (1) | `VF` -> `SU` | vertex inputs, start of a vertex warp | a warp slot and a `PT` block | none: one word per cycle |
| (2) | `RX` -> `SU` | fragment inputs, primitive table, start of a fragment warp | a warp slot | none: one word per cycle |
| (3) | `SU` -> `PT` | exports of vertex warps, end of a vertex warp | (the block that `VF` took) | valid/ready |
| (4) | `SU` -> `ROP` | color, depth, coverage of fragment quads | nothing | valid/ready |

### 3.1 Rules

- **Registers**: every link is registered at the boundary of each complex. The number of cycles on a link is not part of its contract.
- **Reservation**: the sources of links (1) and (2) send only after `SU` has granted a warp slot. A grant takes the slot at once, and `SU` gives no second grant to the same source before that warp has started. A register on the way therefore cannot cause a double grant.
- **Contents of a start**: the start of a warp is the last transfer for that warp. `SU` does not count the words that came before it, so a source may leave out words or send several lanes in one word.
- **Words that `SU` also keeps for `ROP`**: from the words of `r3`..`r6` of a fragment warp, `SU` takes the interpolated depth of each lane, the position of each quad (`r4`, `r5` of its lane 0), and the lanes' sample coverage for its exports. `RX` can leave out such a word only if it gives `SU` the value in another way, or if no export needs it.
- **Slots for fragment warps**: a vertex warp gets a slot only while more than `FRAG_RESERVE` slots are free, and a fragment warp has priority. Vertex warps can therefore never take all the slots, and the fragment warps that free the entries of `PT` always proceed. With 2 warps per `SU` and `FRAG_RESERVE` = 1, a vertex warp starts only while both slots are free.
- **Link (3)** goes one way: `SU` gets no data back. It has valid/ready, because `PT` stops accepting during a scrub. The end of a vertex warp travels behind its last export on the same link, so `PT` is complete when the end arrives. `RX` holds a primitive until the end of each of its warps has arrived.
- **Link (4)** carries one beat of `NPHYS` / 4 quads per cycle, which is what `ROP` takes. `SU` sends only the warp whose order number is the next one that `ROP` retires. A register or buffer on the link thus only ever holds beats that `ROP` can take, and the order cannot block it.

### 3.2 Abort of a Session

An abort empties links (1), (2), and (4) in the same cycle in which it resets the units at both ends. On link (3), what is still on the way is drained: `SU` reports idle only after the link is empty, and no block of `PT` is given out before that.

### 3.3 Mesh Shading

`SU` sends the triangles of a mesh shader to the setup of `RX` back over a path of its own, with valid/ready. This path is outside the four links. The XCKU5P builds have no mesh shading.

---

## §4 Memory Hierarchy

| Level | Contents |
| --- | --- |
| L1 | caches of `SU` and `TU` |
| L2 | in `MC`, the last-level cache (optional) |

- **Last-level cache (LLC)**: the cache in `MC`. Every unit sees it. It is write-back.
- **ATOM**: an atomic operation on global memory is a kind of memory request. `SU` sends it on the port of its data cache: it looks like a write whose data holds the operation and the operands. Address translation and protection check it as a write.
- `ATOM` is at the root of `MC`, in front of the LLC and behind the protection check. It takes the atomic requests out of the stream, reads the word, computes, writes the result, and returns the old value as the ordinary response of the request. It works on one operation at a time, which keeps atomic operations atomic across all SUs. Other requests pass it meanwhile.
- The NoC needs no path between two clients for this.

---

## §5 Compute-Only Builds

A build without graphics has no FPC and no links (1) to (4). `CP` starts compute warps on the STC directly.

---

## §6 Naming

- The RTL of ATG4 is in `rtl/gpu/atg4-<target>/`.
- The top module of a complex is `atg_fpc` or `atg_stc`. A unit keeps its name and its directory (`atg_vf`, `atg_rx`, `atg_rop`, `atg_su`, `atg_tu`).
- The halves of `RX` are `atg_rx_front` and `atg_rx_back`.
- The cache in `MC` is called LLC in new text. The parameters and modules keep the name `L2`.

---

## §7 Cost in Cycles

| Boundary | Added latency | Added cycles without other work |
| --- | --- | --- |
| link (1), (2) | 1 cycle each way for request, grant, and start | about 2 per warp |
| link (3) | 2 to 3 cycles until the end of a vertex warp is seen by `RX` | none while primitives are waiting |
| link (4) | 1 cycle for a beat, 1 cycle for the next order number | about 2 per fragment warp |
| memory port of the FPC | 1 cycle for a request, 1 for a response | none; the ring has two stations fewer |

---

## §8 Several STCs and Several GPCs (Not Final)

> Decided: the GPC as a module, its name, and the use cases in §8.8. Everything else in this section is open and records what a larger configuration has to solve.

### 8.1 Structure

| Name | Contents | Number |
| --- | --- | --- |
| **STG**, Shader/Texture Group | two or more STCs and an L2 cache that they share | one per GPC with two or more STCs |
| **GPC**, Graphics Processor Complex | one FPC and its STG (or its single STC), with the links (1) to (4) between them | two or more; a build with one FPC has no GPC level |

```
             CP / CPU  (draws go to the FPCs in turn)
                 |                                   |
  GPC 0       FPC 0  <==== primitive network ====>  FPC 1       GPC 1
              ^ | links (1)..(4)                    ^ |
              | v                                   | v
              STG 0: STC 0..n-1, L2                 STG 1: STC 0..n-1, L2
                 |                                   |
  memory NoC  =============================================
                 |        |              |
                BLT       DC       MC (ATOM, LLC) --- DRAM
```

- The GPC is a module of its own. The top module is `atg_gpc`.
- A vertex warp and a fragment warp run on the STCs of the GPC whose FPC started them. The four links never leave a GPC. Only primitives, memory traffic, and the control by `CP` cross its boundary.
- The four links end at the STG, which hands the warps out to its STCs and merges links (3) and (4).
- `FRAG_RESERVE` holds for the group: at least one STC keeps a slot for a fragment warp.

### 8.2 L2 of the STG

The L2 of an STG holds textures, instructions, constants, and global memory that shaders read. It never holds a dirty line. `VF`, `ROP`, `BLT`, `CP`, `ATOM`, the host, and the other STGs do not pass through it. `ghci-1.1.md` promises visibility without a barrier in several places (start of a draw, `fence 4`, `.acq`), so the L2 has to follow the L1 caches there. Two forms are open:

1. **A unit cache**: everything that invalidates an L1 cache also invalidates the L2 of the STG: the start of a draw, `fence 4`, `.acq`, a barrier, a session bind, unmap and close, `INVAL_L2`, and reset. `COHERENT` and host memory are never allocated. A fill is dropped if a store or an atomic operation hits its line meanwhile. This is simple, but the L2 is cold at each draw.
2. **Snooping**: `MC` sends the line address of every write from outside the STG to each STG. The L2 survives a draw, but the NoC needs a new direction of traffic.

Also open: whether the L2 is indexed by virtual or physical addresses, and the place of the MMU bridge.

### 8.3 Starting Warps

- Links (1) and (2) carry one 32-bit word per cycle with one STC. A full fragment warp takes some 220 to 320 cycles to fill, which one `RX` cannot do for several STCs with short shaders.
- Idea: make links (1) and (2) and the read port of `PT` `NPHYS` x 32 bits wide, and let the start of several warps overlap.

### 8.4 Order at ROP

- With one order number per warp for the whole screen, link (4) stays serial however wide `ROP` is.
- Idea: `RX` splits warps at the borders of the `ROP` slices. Each slice has its own order numbers and its own link (4), and `SU` sends the next warp of each slice.
- The memory port of the FPC may then need one port per slice.

### 8.5 Work Distribution

- **Geometry**: `CP` gives draws, or runs of a large draw, to the FPCs in turn. Under the present rules for `STATE`, a write waits until the graphics units are idle, so two draws with different state do not overlap. Parallel work comes from the runs of one draw and from the pixels. The `STATE` range of `VF` is then written per FPC. Overlapping draws would need a generation number of the state in every warp and primitive.
- **Runs**: only lists without primitive restart, and whole instances, are split. A run carries the base of its primitive number, its instance, and its first index.
- **Pixels**: the screen is a checkerboard of small tiles (for example 64 x 64), and each tile belongs to one FPC. No pixel is touched by two FPCs.
- **Planes**: the origin of a plane comes from the bounding box before it is cut to the tiles of an FPC, so that the result does not depend on the number of FPCs.
- **Queries**: the occlusion counters of all `ROP`s are added at the end of a query.

### 8.6 Primitive Network

- `RX` front finds the tiles that a primitive covers and sends the primitive to `RX` back of each FPC that owns one of them. The network is separate from the memory NoC. A primitive has a mask of destinations and is sent once.
- A primitive carries its varyings, because the `PT` of another FPC is out of reach. `RX` back then reads no `PT`: its contents differ from those in §2.3, and the front returns the `PT` entries.
- Clipping can make several triangles from one primitive. Sending the three vertices once and the triangles as references would shorten the FIFOs.

### 8.7 Order of Draws

- `CP` tells every `RX` back explicitly which FPC has the draw with number *n*. The end mark of a draw carries *n*.
- `RX` front sends the end mark to every FPC in every case: also for a draw without primitives, after a fetch error, and to an FPC that got no primitive.
- An abort of a session resets the numbers of all FPCs. Where all GPCs are on one die, this can happen in the same cycle. Across dies it cannot (§8.8).
- `RX` back has one FIFO per source FPC, its own included. A source sends a primitive only when the FIFO at each destination has room. A later draw can therefore never block an earlier one on the network.

### 8.8 Chiplets, Several Chips, and Several Boards

The GPC is the unit in which a GPU is divided over silicon. These use cases belong to the architecture:

| Use case | What holds the GPCs | Connection |
| --- | --- | --- |
| One die | all GPCs on the die | on the die |
| Chiplets | one chiplet holds one GPC or several | between the dies of a package |
| Several LSIs | each LSI holds one GPC or several | on a board |
| Several boards, FPGA or ASIC | each board holds one GPC or several | QSFP28, used as plain serial transceivers |

On QSFP28 only the transceivers are used. The link has its own framing; it is not Ethernet, and there is no MAC and no switch.

A GPC must work in all four cases without a change inside it. This gives the rules for its boundary:

- **Three kinds of traffic cross it**: the primitive network (§8.6), the memory requests and responses, and the control (`STATE`, kicks, busy, faults, order of draws, abort). No other signal may leave a GPC.
- **No fixed latency**: nothing at the boundary may depend on a number of cycles, and both sides may have clocks of their own.
- **Control as messages**: busy, kick, fault, and abort are messages, not levels that both sides see in the same cycle. An abort is a request that each GPC answers when it is empty. Messages carry the number of the session, so a late one from before an abort is recognized and dropped.
- **Credits**: a ready signal cannot stop a sender at a distance in time. Between dies the sender holds credits for the buffer of the receiver, and the buffer covers a round trip.
- **Separate flow control**: the three kinds may share the wires of a link, but not their credits. A stalled kind must not block another one.
- **Link layer**: it delivers in order and without loss. A link between boards needs a check code and a resend. A link that goes down is reported as a fault and must not hang the GPU.

The rate of a link sets what may cross it. QSFP28 has 4 lanes of 25 Gb/s in each direction: 12.5 GB/s before the cost of the coding, or about 31 bytes per cycle at 400 MHz.

Open:

- **Place of the memory**: whether each die or board has its own `MC` and DRAM, or all of them use one `MC`. Over QSFP28, color, depth, and textures should be in the memory next to the GPC that uses them; the tiles of §8.5 decide the place of color and depth. Textures would then be copied or fetched from a distance.
- **Coherence and `ATOM`** with several `MC`s: which `MC` owns an address, and how `fence` reaches all of them.
- **Address translation** in each die, and the invalidation of its TLBs.
- **Place of `CP`, `DC`, and the host interface**: in one of the dies, or in a die of their own.
- **Topology**: ring, mesh, or full connection, and the route of a primitive that has several destinations.
- **Form of the network on the die**: the same messages without the link layer.

---

## §9 State of the RTL

| Part | State |
| --- | --- |
| STC (`atg_stc`): `SU` and `TU` in one complex | in the RTL (`atg4-ultrascale+`) |
| Registers at the boundaries of `CP` and `SU` | partly in the RTL |
| Depth and stencil cache in `ROP` (`atg_rop_dcache`) | in the RTL (`atg4-ultrascale+`) |
| Directory `rtl/gpu/atg4-ultrascale+/` | in the RTL |
| `PT` in the FPC; `atg_fpc` with one memory port | not yet |
| `atg_rx_front` and `atg_rx_back` | not yet |
| Links (1) to (4) in the form of §3 | not yet |
| `ATOM` in `MC` | not yet |
| Everything in §8 | not planned |
