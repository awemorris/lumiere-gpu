Hardware Microarchitecture Specification for Lumiere GPU ATG4
=============================================================

> **Document Scope**: The structure of the Lumiere GPU ATG4: the complexes that the units are grouped into, the links between them, the memory hierarchy, and, as an outlook, configurations with several complexes. The host interface and the shader ISA are in `ghci-1.2.md`. ATG4 does not change them.
>
> **Relation to ATG3**: ATG3 ends at the tag `atg3-final`, and `atg3.md` describes it. ATG4 starts from that revision. Everything in `atg3.md` that this document does not replace also holds for ATG4: the configuration parameters, the MMU and the protection, the arithmetic and the rules of each unit, and the rules that span blocks (`atg3.md` §5.11).
>
> **State of this document**: §1 to §7 are the final form for builds with one FPC and one STC, which the XCKU5P builds are. §8 describes configurations with several STCs and several FPCs. §1.4 gives the types of configurations. It says for each point whether it is decided, provisional (the first RTL is written that way, and it may still change), or open. §9 says which parts the RTL has.

---

## §1 Structure

### 1.1 Complexes

| Name | Contents | Number |
| --- | --- | --- |
| **FPC**, Fixed Pipeline Complex | one `VF`, one `RX`, one `ROP`, and the post-transform buffer `PT` | one; none in a compute-only build |
| **STC**, Shader/Texture Complex | one `SU` and one `TU` | one |
| **CC**, Controller Complex | `CP`, the MMU, and `MC` | one |

`BLT`, `DC`, and the Top Level Fabric exist once per GPU (`DC` once per display) and belong to no complex. The CC holds the parts that manage memory and commands. Inside it, the messages of the address translation have wires of their own (§4.2). For memory traffic, `CP`, the MMU, and `MC` each keep their ports to the Top Level Fabric (§4.1). The unit for atomic operations (`ATOM`) and the first level of the TLB are parts of `MC`.

`CP` consists of the command ring, a RISC-V processor (RV32IM) that runs the firmware, and the sequencer. The firmware turns GHCI commands into micro-operations, and the sequencer carries them out. `CP` has two memory ports: one only for the processor, and one for the command ring, the fence unit, and the records of page flips. In a build with an MMU, it also takes messages about faults from the MMU, over wires inside the CC (§4.2). The sequencer has no port. It takes operations from the command ring and the processor and drives the units over wires.

### 1.2 One FPC with One STC

![ATG4 with one FPC and one STC](../docs/svg/atg4_one_fpc.svg)

(1) to (4) are the links between the FPC and the STC (§3). `CP` controls every unit over direct wires: it sends `STATE` and kicks, and it gets busy and the faults of the units back. The Top Level Fabric carries memory traffic. The table in the figure lists the messages of the address translation (§4.2).

### 1.3 Smaller Paths

The figure leaves these out or only hints at them:

| Path | Contents |
| --- | --- |
| `VF` -> `PT` | takes a block of entries before a vertex warp |
| `RX` -> `PT` | returns an entry after its last use |
| `RX` -> `ROP` | quads of a draw without a fragment shader (`DRAW_RAW`) and early depth and stencil tests; inside the FPC |
| `CP` -> STC | compute kick, load of constants (`lc_kick`), descriptor binding |
| `CP` -> `PT`, STC | scrub of the buffers between sessions |
| `SU` -> `RX` back | triangles of a mesh shader, in builds with mesh shading (§3.3) |

### 1.4 Configurations

ATG4 comes in three types. Each one adds a level to the one before it.

| Type | Structure | For an SoC or a chip | For an FPGA |
| --- | --- | --- | --- |
| **A** | `CP` + FPC + STC | very low-cost SoCs, of the class of the JH7110 | the Kintex class |
| **B** | `CP` + FPC + STG | SoCs of ordinary smartphones; low-cost integrated GPUs of PCs | the Virtex class |
| **C** | `CP` + GPCs | discrete GPUs; expensive PCs, of the class of the Apple M series | the top of the range, such as Alveo |

| | Type A | Type B | Type C |
| --- | --- | --- | --- |
| STCs | one | those of one STG | those of the STG of each GPC; two GPCs or more |
| L2 of the STG | no | yes | one per GPC |
| Control by `CP` | direct wires | direct wires | messages on the Top Level Fabric (G-CPT and R-CPT, §8.9) |
| Primitive network | no | no | yes (§8.6) |
| Between the units and `MC` | Top Level Fabric (§4.1) | Top Level Fabric (§4.1) | Top Level Fabric (§4.1), with the additions of §8.8 |
| Width of links (1) and (2) (§8.3) | 32 bits | `NPHYS` x 32 bits | `NPHYS` x 32 bits |
| Address translation (§4.2) | in the CC: in `MC`, with the MMU beside it | the same | the same |
| Memory ports of the FPC | two: `VF` and `ROP` | two: `VF` and `ROP` | one per GPC |

- An STG looks from outside like one STC. The FPC and the links (1) to (4) are therefore the same in Type A and Type B.
- §1 to §7 describe Type A, whose figure is in §1.2. §8 describes what Types B and C add.
- The builds are a fixed set of **layouts**: Type A; Type B with two or four STCs; Type C with two, four, or eight GPCs. The top module `atg_top` has one part for each layout, chosen by a macro, which places every instance by name: the complexes, the nodes of the Top Level Fabric and their connections, and the stops of the primitive network. A layout is written for its place on the die, so there is no module that only holds an array of GPCs.
- `CFG_HAS_STG` stands for an STG (Types B and C), and `CFG_HAS_GPC` for GPCs (Type C). Type A defines neither.

Type B, here with two STCs:

![ATG4 Type B](../docs/svg/atg4_type_b.svg)

The inside of an STC, whose structure is the same in all three types:

![Inside an STC](../docs/svg/atg4_stc_inside.svg)

---

## §2 FPC

![Inside the FPC](../docs/svg/atg4_fpc_inside.svg)

### 2.1 Paths inside the FPC

| Path | Contents | Rule |
| --- | --- | --- |
| `VF` -> `RX` front | the three `PT` entries of a primitive, its number, its last-use flags | valid/ready. A primitive waits until the vertex warp of each of its entries has ended |
| `PT` -> `RX` | one 32-bit word per cycle | fixed latency of 3 cycles, no handshake |
| `RX` front -> `RX` back | a primitive that is left after clipping | valid/ready, and the sharing of the `PT` read port (§2.3) |
| `RX` back <-> `ROP` | order numbers, early depth and stencil tests, quads without a shader | as in ATG3 |

These paths are direct. They need no register at a boundary, because both ends are in the FPC.

### 2.2 PT

- `PT` and its allocator belong to the FPC. `SU` only writes `PT`: it never reads it. A fragment program reads its inputs from the primitive table of its warp, which `RX` fills over link (2).
- `VF` takes a free block of 32 entries before it sends a vertex warp. A vertex warp that has started can therefore always finish its exports.
- `RX` back returns an entry after its last use.
- `PT` accepts no export while it is being scrubbed.

### 2.3 The Two Halves of RX

- The **front** reads the clip positions from `PT` and clips. A primitive outside the view volume ends here.
- The **back** does the setup, which includes the transformation to the window and drops primitives that are culled or cover nothing, the scan, and the interpolation, and it assembles the fragment warps.
- A primitive goes from the front to the back over a valid/ready interface. It carries its clipped positions, layer, viewport, primitive number, and `PT` entries. The varyings stay in `PT`.
- Both halves use the one read port of `PT`. The back has priority: the front issues no read in a cycle in which the back copies varyings. This is a second set of signals between the halves, and it exists only because `PT` is next to both of them.

### 2.4 Memory Ports

In Types A and B, the FPC has two ports to the Top Level Fabric, one of `VF` and one of `ROP`. Nothing joins them inside the FPC. In a build with an MMU, both send virtual addresses (§4.2).

In a GPC, `VF` and `ROP` share one port (`atg_fpc_port`, §8.1):

- **Arbitration**: round robin per request. A write is one request, its data included.
- **Source of a request**: bit 6 of the request tag says which of the two units sent it. The two units always leave this bit 0; the port sets it on a request of `ROP` and clears it on the response.
- **Side signals**: the class of access, the protection context, and the fault identity belong to the unit, not to the port. The port drives them with the request. A fault therefore still names `VF` or `ROP` (`ghci-1.2.md`, the `FAULT` registers).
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

- **Last-level cache (LLC)**: the cache in `MC`. Every unit sees it. It is write-back, and it is behind the address translation: a line is found by its physical address.
- **ATOM**: an atomic operation on global memory is a kind of memory request. `SU` sends it on the port of its data cache: it looks like a write whose data holds the operation and the operands. Address translation and protection check it as a write.
- `ATOM` is at the root of `MC`, in front of the LLC and behind the address translation and the protection check. It takes the atomic requests out of the stream, reads the word, computes, writes the result, and returns the old value as the ordinary response of the request. It works on one operation at a time, which keeps atomic operations atomic across all SUs. Other requests pass it meanwhile.
- The Top Level Fabric needs no path between two units for this.

### 4.1 Top Level Fabric

The **Top Level Fabric** connects the memory ports of all units to `MC`. All three types have it. Its modules stand in the top module beside the units, and `MC` is one node of it. In Type A it is one switch, `atg_top_fabric`. A larger layout connects several nodes, and `atg_top` places each of them (§1.4).

| Module | Work |
| --- | --- |
| Top Level Fabric | the way of a request to `MC` and of its response back, arbitration, quality of service, holding back new requests during a quiesce |
| `MC` | address translation with the L1 TLB (§4.2), protection check, `ATOM`, LLC, the AXI port |
| MMU | L2 TLB, page walker, root page tables, records of faults (§4.2) |

- **What a unit may rely on** is an AMB port and the quality of service below, and nothing about the inside of the switch. How the switch is built is a choice of each target: a crossbar, a tree, or a ring. The ring is a choice for FPGAs only, where a crossbar cannot be routed. No other part of the design may depend on it.
- **Quality of service**: the requests of `DC` are a class of their own and go first. The switch keeps them in a queue of their own up to the entry of `MC`, and `MC` says for each class whether it takes a request. A request of `DC` therefore never waits behind another one, also when a protection check holds that one at the entry of `MC`. This is a property of the switch: `DC` has an ordinary port, and no path around the fabric. Requests with a physical address are a class of their own for the same reason (§4.2).
- **Quiesce and reset**: during a quiesce the switch takes no new request, except those of `CP` and `DC`, and what the MMU and `MC` need to finish the requests that are already in `MC` (§4.2). A reset of the GPU empties the switch, except the class of `DC`: the display goes on.
- **Idle**: memory is idle when neither the switch nor `MC` nor the MMU has work. A request that waits for a translation is work of `MC`. Each reports its own part, and what passes from one to another is counted by at least one of them in every cycle.
- **Responses** have no ready signal. A unit sends a request only when it has room for the response.
- **Address translation** is at the entry of `MC`, in all types (§4.2). On the fabric, a request has a virtual or a physical address, and a bit says which.
- **Page tables**: the reads of the page walker are ordinary AMB reads with a physical address. The other messages of the translation stay inside the CC (§4.2).
- **Places of the ports**: the ports of `DC` and `BLT` are next to those of the CC. Where the switch is a tree or a ring, their traffic, which is large, then takes the shortest way to `MC` and does not use the part of the switch that the FPC, the STC, or the GPCs use. In a crossbar this only concerns the floorplan.
- **Writes seen by an STG** (Types B and C): the fabric also carries the virtual line addresses of writes from `MC` to every STG (§8.2).
- **In Type C** the units are `CP`, `BLT`, `DC`, and the GPCs. In addition to memory traffic, the fabric then carries the messages between `CP` and the GPCs, and between chiplets also primitives (§8). The rules above hold for the memory traffic of every type.
- **Identity**: the switch gives `MC` the number of the port with every request, for the translation, protection, faults, and the way back.

### 4.2 Address Translation

In a build with an MMU, the units send virtual addresses. The translation is at the entry of `MC`, and no unit, no complex, and no other port has a TLB. This is the same in all types. A build without an MMU has none of this section, and every address is physical.

| Part | Place | Contents |
| --- | --- | --- |
| L1 TLB | `MC` | the translations in use, for all units together |
| Miss queue | `MC` | the requests that wait for a translation |
| **MMU** (`atg_mmu`) | the CC, with a port to the Top Level Fabric for the walker | L2 TLB (256 entries), page walker, root page tables of the sessions, records of faults |
| Mailbox | `CP` | the last message about a fault, for the RISC-V processor |

**What a request carries** on the fabric, in addition to its address:

- **virtual or physical**: `VF`, `ROP`, `BLT`, and the caches `I$`, `D$`, and `T$` send virtual addresses. `CP` does the same for all memory that a command names by a GPU virtual address: state blocks, descriptor tables, indirect arguments, secondary command buffers, `CMD_WRITE_MEM`, the results of queries, and timestamps at a virtual address. `CP` sends physical addresses for the memory that `ghci-1.2.md` §6.0 defines by physical address (the command ring, fences, completion records) and for its own (firmware, page tables). `DC` and the page walker send only physical ones. `MC` does not translate those.
- the **session**, for a virtual address.
- whether it is an **instruction fetch**, which needs the right `EXEC`.

**Messages.** `CP`, the MMU, and `MC` are in one complex, the CC, and talk over wires of their own. Only the page walker reads memory over the Top Level Fabric, like any unit:

| | Message | From, to | Form |
| --- | --- | --- | --- |
| (a) | missing translation | `MC` to the MMU | wires, with a request and an answer; the answer has the physical page, the rights, and `COHERENT`, or says that there is a fault. `MC` reports a violation of the rights that it finds in the L1 TLB in the same way |
| (b) | page table | the walker to `MC` | AMB read with a physical address |
| (c) | root page table, TLB flush | the RISC-V processor to the MMU; the flush goes on from the MMU to `MC` | wires, from a write to a register of `CP`. The answer of a flush comes back to the processor when both levels of the TLB are empty |
| (d) | fault | the MMU to `CP` | wires to the mailbox, which interrupts the RISC-V processor; the mailbox answers |

**Rules**

- **A hit costs no slot**: `MC` translates one request per cycle as long as the translations are present.
- **A miss does not stop `MC`**: the request goes to the miss queue, and later requests to other pages pass it. The number of places is a parameter; only when all are taken does `MC` stop taking requests with virtual addresses.
- **One walk per page**: requests to a page whose translation is on the way wait together.
- **Order**: requests of one port to the same page go on in the order in which they came. A read therefore never passes an earlier write to its address. Requests to different pages have no order, and the tag says which request a response belongs to.
- **Physical addresses have a way of their own**: on the fabric up to the entry of `MC`, and inside `MC`, a request with a physical address never waits behind one with a virtual address. Otherwise a full miss queue would hold up the walker, which has to empty it. `DC` keeps its own class above both (§4.1).
- **The messages always get through**: the MMU has a place for every miss that `MC` can have on the way, and it takes messages (a) and (c) without waiting for memory. `MC` always takes the answers and the flush.
- **Fault**: a request without a valid translation or without the right never reaches the memory. The order of the steps is fixed: the MMU sends the message to the mailbox, waits for its answer, and only then answers `MC`; `MC` then answers the unit with an error. The unit is busy until that answer. When `CP` sees the unit idle, it has therefore already received the fault, however long either way is. The other requests go on.
- **The mailbox always takes a message**. It keeps the first fault: the unit, kind, address, session, stage of the shader, and whether it was a write. Later ones before the processor has read it only set a mark that there were more. A mailbox that could refuse a message would hold up the MMU, and with it the requests that the processor waits for.
- **`CP` does not walk page tables to reach memory.** Each of its two memory ports marks every request as virtual or physical. An access of the RISC-V processor with a virtual address that fails is answered with an error like that of any unit: it does not stop the processor, and the firmware reports the fault of the command. The mailbox takes the message without the processor, so that an access that the processor waits for cannot hold up its own answer.
- **Registered wires**: every message in the CC has a request and an answer, and nothing depends on a number of cycles. The wires are registered at the boundary of each unit.
- **Flush**: a TLB flush also drops a translation that is on the way. Its requests ask again. `CP` empties the L2 of every STG as well (§8.2), because that L2 is found by virtual address.
- **Caches in front of the translation**: `I$`, `D$`, `T$`, the L2 of an STG, and the depth and stencil cache of `ROP` hold virtual addresses. For the caches that never hold a dirty line, the rights were checked when the line was filled. The depth and stencil cache is write-back: the right to write is checked when a line is written back, and the fault comes only then. A fence is complete only after every line has been written back and answered, so such a fault comes before the fence. The cache is written back before another session is bound and before a mapping changes.

`MC` reports the faults that it finds behind the translation (protection check, bus error) to the same mailbox, with a message of its own and in the same order: first the answer of the mailbox, then the error to the unit.

*Open*: an `MC` that takes more than one request per cycle, for large layouts of Type C. It needs the L1 TLB once per entry.

---

## §5 Compute-Only Builds

A build without graphics has no FPC and no links (1) to (4). `CP` starts compute warps on the STC directly.

---

## §6 Naming

- The RTL of ATG4 is in `rtl/gpu/atg4-<target>/`.
- The top module of a complex is `atg_cc`, `atg_fpc`, `atg_stc`, `atg_stg`, or `atg_gpc`, each in a directory of its own: `cc/`, `fpc/`, `stc/`, `stg/`, `gpc/`. A unit keeps its name and its directory (`atg_vf`, `atg_rx`, `atg_rop`, `atg_su`, `atg_tu`).
- The Top Level Fabric is in `fabric/`, and the ring of the primitive network in `primring/`. `PT` is in `fpc/`, as `atg_pt`.
- The halves of `RX` are `atg_rx_front` and `atg_rx_back`.
- The cache in `MC` is called LLC in new text. The parameters and modules keep the name `L2`.

---

## §7 Cost in Cycles

| Boundary | Added latency | Added cycles without other work |
| --- | --- | --- |
| link (1), (2) | 1 cycle each way for request, grant, and start | about 2 per warp |
| link (3) | 2 to 3 cycles until the end of a vertex warp is seen by `RX` | none while primitives are waiting |
| link (4) | 1 cycle for a beat, 1 cycle for the next order number | about 2 per fragment warp |

---

## §8 Several STCs and Several GPCs

> **Decided**: the GPC as a module, its name, and the use cases in §8.8; the three types of §1.4; that Type A, which the builds for XCKU5P are, keeps the form of §1 to §7, with the same RTL; the structure in the figures of §8.1; that the `FPC` and the `STG` of a GPC each have one connection to the Top Level Fabric, and that a build may join the two in the GPC (§8.1); that several GPCs share the work over the primitive network; its two forms, on a die and between chiplets (§8.6), with reserved slots at the destination; that Type C controls its GPCs by messages, with a G-CPT in `CP` and an R-CPT in each GPC, and that the G-CPT has a connection of its own to the Top Level Fabric, beside the two memory ports of `CP` (§8.9); that the setup is in the front half of `RX` where primitives cross the primitive network (§8.6); that the only TLBs are in `MC` and in the MMU, and that the L2 of an STG is found by virtual address (§4.2, §8.2); up to four STCs per STG (§8.1).
>
> **Provisional**: the first RTL is written this way, for one die and without regard to timing: the STG (§8.1), the runs and the tiles (§8.5), the message, and the numbers of slots and buffers (§8.6), the order (§8.7), and the form of the control messages (§8.9).
>
> **Open**: everything else, in particular §8.3 and §8.4.

What Type B or C needs in a file that Type A uses as well is inside `` `ifdef CFG_HAS_STG `` or `` `ifdef CFG_HAS_GPC ``.

### 8.1 Structure

| Name | Contents | Number |
| --- | --- | --- |
| **STG**, Shader/Texture Group | several STCs and an L2 cache that they share | Type B: one; Type C: one per GPC |
| **GPC**, Graphics Processor Complex | one FPC and its STG, with the links (1) to (4) between them | Type C only: two or more |

Type C, here with two GPCs of two STCs each, on one die:

![ATG4 Type C](../docs/svg/atg4_two_gpcs.svg)

The same structure on one die and on chiplets, and the flow control of the primitives:

![Type C on one die and on chiplets](../docs/svg/atg4_several_gpcs.svg)

The inside of a GPC:

![Inside a GPC](../docs/svg/atg4_gpc_inside.svg)

- A GPC consists of an FPC, an STG, and the R-CPT, which turns the messages of `CP` into control wires and back (§8.9). It always has an STG, also with one STC.

- The GPC is a module of its own. The top module is `atg_gpc`.
- A vertex warp and a fragment warp run on the STCs of the GPC whose FPC started them. The four links never leave a GPC. Only primitives, memory traffic, and control messages cross its boundary.
- The four links end at the STG. Its STG Fabric (§8.10) hands the warps out to the STCs and merges links (3) and (4).
- `FRAG_RESERVE` holds for the group: at least one STC keeps a slot for a fragment warp. STC 0 keeps `FRAG_RESERVE` slots, and the other STCs none.
- An STG has up to four STCs, in every type of ATG4. A larger GPU has more GPCs, not larger ones.

  > **Note**: ATG5, the next generation, is expected to group STCs in a level of its own below the STG, and to divide the L2 into several banks, so that an STG can have more STCs. Neither is a part of ATG4.

- The workgroups of a dispatch go to the STCs that have room for them (§8.5).
- Link (3) of a group merges without losing a beat, and an abort does not empty it (§3.2).
- An STG has no mesh shading: there is no merge for the path of §3.3.

**Connections to the Top Level Fabric.** A GPC has two: one of the `FPC` (`VF` and `ROP`, joined by `atg_fpc_port`, §2.4) and one of the `STG` (data, instructions, and textures, joined behind the L2). Both forms below are allowed, and the configuration chooses:

| Form | Where it fits |
| --- | --- |
| two connections | one die. The traffic of `ROP` (many writes) and of the L2 (mostly reads) can enter a ring, mesh, or tree at different places. |
| one connection, through an arbiter of the GPC (`atg_noc_arb`) | a chiplet, a chip, or a board of its own, where all traffic of a GPC goes through one link |

- The arbiter stands directly under the GPC, next to the FPC and the STG, so that the traffic of the FPC does not pass the STG.
- It gives the connection in turns, holds requests in registers at its output, and adds the number of its port above the tag, which says where a response goes. Neither the FPC nor the STG knows about it. The number of its ports is a parameter: a router for the primitive network (§8.6) can be one more.
- A possible later form, not planned: the two connections are divided by address (for example even and odd lines) instead of by unit, so that each has half of all traffic.
- No build uses the arbiter yet. A build with one FPC and one STC, such as the one for XCKU5P, keeps separate ports for `VF`, `ROP`, and the three caches of the STC.
- A GPC has no part of the address translation. Its requests leave it with virtual addresses, and nothing else crosses the boundary for the translation (§4.2).
- The joined tag still names the unit in a fault: bit 6 at the FPC as in §2.4, and bits 6:5 at the STG (0 data, 1 instructions, 2 textures).

### 8.2 L2 of the STG

The L2 of an STG holds textures, instructions, constants, and global memory that shaders read. It never holds a dirty line: a store goes on to the memory. It keeps its contents across draws, dispatches, and barriers. When another unit writes a line, only that line is dropped.

**Virtual addresses.** The L2 is in front of the translation (§4.2), and a line is found by its virtual address. This is safe for these reasons:

- **Rights**: a line comes into the L2 only through `MC`, which has translated the address and checked the rights. A line has two marks: read as data, and fetched as an instruction. A request whose mark is missing goes to `MC` as if the line were absent, so that `MC` checks that right as well. An answer with an error is never kept.
- **One session at a time**: the lines have no number of a session. The L2 is emptied when a session is bound.
- **Change of a mapping**: `CP` empties the L2 together with every TLB flush, after the work that uses the mapping has ended.
- **Two addresses for one page**: a write at one address does not drop the line at the other. The driver gives memory that the GPU writes one virtual address in a session. If it needs two, it maps the page `COHERENT` at both, and the L2 never keeps such a line. Memory that nobody writes while it is mapped may have any number of addresses.
- **Writes of `CP`** to memory of a session have virtual addresses (§4.2). They drop their lines like the writes of any other unit, and nobody empties the L2 for them. Writes with a physical address (fences, completion records) do not reach the L2; for them `ghci-1.2.md` §11.5 asks the driver for `INVAL_L2`.

A build without an MMU has only physical addresses, and the L2 is found by them. `MC` then sends the address of every write, also of those of `CP`, and the last two points do not apply.

**Writes of others.** `MC` is the point where all writes meet. For each write or atomic operation with a virtual address that it accepts (`ROP`, `BLT`, `CP`, an STG), it sends the virtual line address to every STG, in the form in which it came. The L2 drops the line if it has it. No line of another session can be meant, because a session is bound only after all earlier work has ended.

- **Order**: the address travels from `MC` to the STG in order with the responses of the memory. A response that `MC` sends after it has accepted a write arrives after the address of that write. A write that waits for its translation has not been accepted yet. When a shader sees a flag that another unit has set, the lines that were written before the flag are therefore already gone. Nobody waits for an acknowledgement.
- **Idle**: an address that is still on its way counts as work of the memory. `CP` starts a command that depends on earlier writes, and writes a fence, only after it has arrived at every STG.
- **No stop**: the L2 takes one address per cycle and never refuses one. The tags have a second read port for this, so that the writes of `ROP` do not take cycles from the shaders. `MC` accepts a write only when there is room to send its address.
- `MC` need not leave out the STG that sent the write. For its own stores the L2 has dropped the line already.

| Event | What the L2 does |
| --- | --- |
| read, line present with the mark of its kind | answers |
| read, line absent or without that mark | asks the memory; keeps the line and sets the mark unless the answer is an error or not cacheable (`COHERENT`), or the fill is spoiled |
| store, atomic operation of its STCs | passes it to the memory and drops its line; the answer is the one of the memory |
| address of a write from `MC` | drops that line |
| start of a draw, `fence 4`, `.acq`, `CMD_BARRIER` with `INVAL_L1_DATA`, `INVAL_TEX`, or `INVAL_ICACHE` | nothing: these empty L1 caches only |
| `INVAL_L2`, session bind, TLB flush, reset, scrub | drops all lines in one cycle |

- **Spoiled fill**: a fill is answered but not kept when its line is written, or the L2 is emptied, between the request and the answer. A write counts when a store of the own STG passes the L2, and when an address comes from `MC`. A store of the own STG counts until its answer, so that a read sent meanwhile is spoiled as well. A read that comes after the write does not join the spoiled fill; it asks the memory again.
- **Order in `MC`**: a read that `MC` accepts after a write to the same line returns the data of that write.

**Writes that do not pass `MC`.** The host can write the memory without the GPU in two cases, and `ghci-1.2.md` §11.5 has the rule for both:

| Memory | Rule |
| --- | --- |
| host memory of a discrete GPU | the L2 of an STG never keeps such a line |
| shared memory of an SoC | a page mapped `COHERENT` is never kept. For others the driver issues `INVAL_L2` after the host has written |

The driver issues `INVAL_L2` only when the GPU reports an L2. An SoC with an STG therefore reports a size in `MEM_CACHE_CFG`, also when `MC` has no LLC.

### 8.3 Starting Warps

A full fragment warp has some 220 to 320 words. At one word per cycle, one `RX` could not feed several STCs with short shaders.

- Links (1) and (2) are `NPHYS` x 32 bits wide in Types B and C: one beat carries one register of `NPHYS` lanes. The width is a parameter, and Type A keeps one word per cycle. The lanes of the STG Fabric have the same width.
- The units at both ends keep up with the link: the read port of `PT`, the interpolation in `RX`, and the conversion in `VF` deliver `NPHYS` words per cycle, and the register file of `SU` takes them in one write.
- The words of the next warp may start while an earlier one still runs in its STC.

### 8.4 Order at ROP

- With one order number per warp for the whole screen, link (4) stays serial however wide `ROP` is.
- Idea: `RX` splits warps at the borders of the `ROP` slices. Each slice has its own order numbers and its own link (4), and `SU` sends the next warp of each slice.
- The memory port of the FPC may then need one port per slice.

### 8.5 Work Distribution

`CP` sends every draw to every GPC. Each GPC does a part of the geometry and a part of the pixels.

**Geometry.** A draw is divided into runs, and the runs go round the GPCs: the first run after a reset or an abort belongs to GPC 0, the next one to GPC 1, and so on, across draws. The `VF` of every GPC divides every draw in the same way and works only on its own runs. No unit hands them out, and the control messages stay the same for all GPCs.

*Provisional*, with *C* = 32 primitives:

| Draw | A run is |
| --- | --- |
| list without primitive restart, more than *C* primitives per instance | *C* primitives of one instance, or what is left of it |
| any other (strips, fans, primitive restart, short lists) | 1, 2, 4, ... or 128 whole instances, as many as stay within *C* primitives, but at least one instance |
| without a vertex shader (`DRAW_RAW`) | the whole draw |
| no indices or no instances | (no run) |

- A run changes only which indices `VF` walks. The primitive number starts at the first primitive of the run in its instance, and the attribute fetch still sees the first instance of the draw.
- Under the present rules for `STATE`, a write waits until the graphics units are idle, so two draws with different state do not overlap. Parallel work comes from the runs and from the pixels. Overlapping draws would need a generation number of the state in every warp and primitive.
- A strip, or a list with primitive restart, with many primitives in one instance is one run, and its geometry is not parallel.

**Pixels.** The screen is a checkerboard of tiles of 64 x 64 pixels, and each tile belongs to one GPC. No pixel is touched by two GPCs. With *u* and *v* the column and the row of a tile, the owner is *u*[0] ^ *v*[0] with 2 GPCs, and {*v*[0] ^ *u*[1], *u*[0] ^ *v*[1]} with 4. *Provisional*: {*v*[0] ^ *u*[2], *v*[1] ^ *u*[1], *u*[0] ^ *v*[2]} with 8.

**Planes.** The plane equations and their origin are made once for a primitive, before it is sent. The result does not depend on the number of GPCs.

**Queries.** The occlusion counters of all `ROP`s are added.

**Compute.** The workgroups of a dispatch go where there is room, not to an SU fixed by their number. Workgroups that take different times then leave no SU idle. This has two levels:

| Level | Who | What it hands out | To whom |
| --- | --- | --- | --- |
| between the GPCs (Type C) | the G-CPT in `CP` | a **chunk**: consecutive workgroups, as the first number and a count | a GPC with a free place for a chunk |
| inside an STG (Types B and C) | the distributor of the STG Fabric (§8.10) | one workgroup | an STC with room for it |

- Room for a workgroup means free warp slots for all its warps, and its share of the LDS. A workgroup is never divided between STCs. The distributor hands workgroups out in the order of their numbers: when none of the STCs has room for the next one, it waits, so that a large workgroup is not passed over for ever.
- A workgroup never takes the slots that `FRAG_RESERVE` keeps while graphics work is under way.
- In Type B there are no chunks: the kick of a dispatch gives the distributor all its workgroups.
- A chunk is a message to one GPC, unlike the other control messages, which go to all. Its size is a parameter, and chunks get smaller towards the end of a dispatch, so that the GPCs finish together. Consecutive workgroups often use the same data, which is then in one L2.
- *Provisional*: a GPC has places for two chunks, so that the next one is there when the first has been handed out. It returns a place over its status messages.
- A dispatch is busy from its kick until every chunk has been handed out and every workgroup has ended. A chunk that has not been handed out yet counts as work.
- An abort drops the chunks that are left, in `CP` and in the GPCs.
- The number of a workgroup says nothing about the SU on which it runs. No unit and no program may rely on it.
- Type A has one SU, which walks the workgroups by itself.

### 8.6 Primitive Network

`RX` works in two halves as in §2.3, but in a GPC the network is the only way from one to the other, also for the primitives that a GPC keeps for itself.

| Half | Work | Buffers |
| --- | --- | --- |
| **front** | the primitives of the runs of this GPC: clip, setup, cull, the tiles that the primitive covers, the message | a few whole messages, which wait to be sent |
| **back** | the pixels of the tiles of this GPC: scan, interpolation, fragment warps | the slots, for each source GPC |

- The setup is in the front, because the tiles follow from the bounding box in the window, which the setup computes. In Types A and B it is in the back (§2.3). It is one module in all types; only the place where it stands differs.
- The tiles come from the bounding box: exact for a box of up to 2 x 2 tiles, every GPC for a larger one. The back drops the quads of tiles that it does not own.
- A primitive carries its varyings, because the `PT` of another GPC is out of reach. The front alone reads `PT`, and it returns the entries when the message is written. The back reads the slot as in §2.3 it reads `PT`.

The network has two forms:

| Where the GPCs are | Form |
| --- | --- |
| on one die | wires of its own, separate from the Top Level Fabric: a ring for primitives and a narrow one for returned slots |
| on chiplets | a router in each GPC, at a port of its `atg_noc_arb` (§8.1). Primitives use the Top Level Fabric, like the memory traffic, and one primitive is split into several packets. |

The rules that make the two forms interchangeable:

- **One message**: the front sends one form of message and the back takes one, whatever the network. Only the port behind them differs (`atg_primring_stop`, or a router). The rest of the FPC does not know the difference.
- **Reserved slots**: every back keeps *N* slots, each for one whole primitive, for every source GPC, its own included. The source holds a counter per destination: *N* after reset, one less when it starts to send a message, and it waits at 0. It never asks before it sends. When the back no longer needs a primitive, it returns the slot; several returns may go together.
- **Consequence**: a destination can always take what arrives. The ring never stops, and on the Top Level Fabric a primitive never waits inside the fabric for `RX`: it can delay memory traffic but not stop it, and the two cannot wait for each other.
- **Buffers of the source** (the *M* spare slots in the figure): the front writes a message completely to one of *M* buffers, whatever its destinations. A buffer holds the message once, with a mask of the destinations that still need it. It goes to each of them as slots are free there, and the front goes on with the next primitive meanwhile. The order for one destination is kept; what goes to other destinations may overtake. The front stops only when all buffers are full.
- **Several destinations**: on a ring, the message is copied as it passes. On the Top Level Fabric, the router sends it once per destination; the fabric needs no multicast.
- **Return of slots, and abort**: they need no slot of their own, are always taken at once, and go before primitives and memory requests wherever they share a port.
- **Packet on the Top Level Fabric**: it carries the source, the number of the session, the number of the message, its position in the message, and a mark on the last one. Packets from one source to one destination stay in order.
- **Receiving side on the Top Level Fabric**: packets for `RX` come in on the response side of the arbiter, with the number of the router's port. This side has no ready signal, and the reserved slots make one unnecessary.

*N* and *M* have different purposes: *N* covers the way there and back and is needed for each source, *M* takes up an uneven load and is shared. A primitive is never drawn in a GPC that does not own the tile: only the `ROP` of the owner knows the depth, the color, and the order of its pixels.

*Provisional*: a message on the ring has beats of 256 bits.

| Beats | Contents |
| --- | --- |
| 0 to 3 | a header (end mark, vertex data or not, number of varying words), viewport, layer, primitive number, and the triangle after the setup: edges, bounding box, depth, and the planes |
| 3, 4 | the positions of the three vertices |
| 4 and on | the varyings, word by word: word 0 of the three vertices, then word 1 of the three, and so on; only the words that the pipeline uses |

The fields follow each other without gaps, so a beat can hold the end of one and the start of the next. With 16 varying words that is at most 11 beats, and with 64 at most 29. A triangle that reads no vertex data needs 4, and an end mark 1.

A stop of the ring puts a message of its own between those that pass: it starts one only when nothing is passing, and what arrives meanwhile waits in a buffer of at least one whole message. The ring therefore never has to stop, also when every GPC starts to send in the same cycle.

**Number of slots** (*provisional*: *N* = 8, *M* = 4; both are parameters). A source can send to one destination without a pause when

*N* x (cycles to send a primitive) >= cycles from sending a primitive to the return of its slot,

that is, the way there and back plus the time in which the back reads the primitive. The slots of one GPC take (number of GPCs) x *N* x (size of a message): with 4 GPCs, *N* = 8, and 16 varying words, about 14 KiB. *Open*: with many GPCs, a few slots per source and a pool that all sources share would need less.

**Why nothing waits for itself.** Take the oldest run that some back has not finished, and its source. Every back that has not finished it reads from the slots of this source, and everything older is finished. The buffers and slots hold nothing older than this run, and in the order for one destination its messages come first. They are read, their slots come back, and the source goes on, also when its front has stopped. This needs two things inside a GPC: the back can start fragment warps whatever the vertex warps do (`FRAG_RESERVE`, §8.1), and a vertex warp that has started ends without the network (its `PT` block is reserved before it starts).

### 8.7 Order of Draws

The pixels of a tile are drawn in the order of the runs, which is the order of the draws and their primitives.

- The front ends every run with an **end mark** to every GPC, in every case: also for a run that left no primitive, or after a fetch error. The mark is sent when the front has nothing of the run left. It uses a slot like a primitive, so it keeps its place behind the last primitive without a rule of its own. The cost is one slot per run and destination.
- The back reads the slots of one source up to its end mark, then those of the next source, in the same round as the runs (§8.5). It needs no number of the draw.
- The `VF` of every GPC counts all runs, also those of others. The back reads nothing of a run that its own GPC has not counted yet: the `STATE` of that run may still be on its way.
- **Busy**: the back is busy until it has read the end mark of every run that its GPC has counted, also while nothing of it has arrived. Primitives on the network are therefore never overlooked when `CP` waits for the graphics units.
- A later run can never block an earlier one on the network, because each source has slots of its own.
- **Abort**: while the level of the abort is 1, the front and the back empty their buffers and drop what arrives, the counters of slots go back to *N*, and the round of the runs starts again at GPC 0. `CP` ends the abort only when every GPC has seen it and is idle, and it starts no draw before every GPC has seen that end. Across dies, a slot or a primitive that arrives later carries the number of the old session and is dropped (§8.8).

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

- **Three kinds of traffic cross it**: the primitive network (§8.6), the memory requests and responses (one connection or two, §8.1), and the control (`STATE`, kicks, busy, faults, abort). No other signal may leave a GPC.
- **No fixed latency**: nothing at the boundary may depend on a number of cycles, and both sides may have clocks of their own.
- **Control as messages** (§8.9): busy, kick, fault, and abort are messages, not levels that both sides see in the same cycle. An abort is a request that each GPC answers when it is empty. Messages carry the number of the session, so a late one from before an abort is recognized and dropped.
- **Credits**: a ready signal cannot stop a sender at a distance in time. Between dies the sender holds credits for the buffer of the receiver, and the buffer covers a round trip.
- **Paths that ATG3 did not need**: `CP` and the GPCs send each other messages, and on chiplets the GPCs send each other primitives (§8.6). In Types A and B the Top Level Fabric knows only the paths to `MC`, so it needs these paths in addition in Type C.
- **Separate flow control**: the three kinds may share the wires of a link, and with one connection (§8.1) also the Top Level Fabric, but not their credits. A stalled kind must not block another one.
- **Link layer**: it delivers in order and without loss. A link between boards needs a check code and a resend. A link that goes down is reported as a fault and must not hang the GPU.

The rate of a link sets what may cross it. QSFP28 has 4 lanes of 25 Gb/s in each direction: 12.5 GB/s before the cost of the coding, or about 31 bytes per cycle at 400 MHz.

Open:

- **Place of the memory**: whether each die or board has its own `MC` and DRAM, or all of them use one `MC`. Over QSFP28, color, depth, and textures should be in the memory next to the GPC that uses them; the tiles of §8.5 decide the place of color and depth. Textures would then be copied or fetched from a distance.
- **Coherence and `ATOM`** with several `MC`s: which `MC` owns an address, and how `fence` reaches all of them.
- **Address translation** with several `MC`s: each one has its own L1 TLB, and a flush has to reach all of them. Whether they share one MMU depends on the place of the memory. An `MC` outside the CC has no wires to the MMU, so its messages (a) and (c) would have to cross the Top Level Fabric.
- **Place of `CP`, `DC`, and the host interface**: in one of the dies, or in a die of their own.
- **Topology** between dies: ring, mesh, or full connection, and the route of a primitive that has several destinations.

---

### 8.9 Control of the GPCs

In Type C, `CP` is a node of the Top Level Fabric like the others, and it controls the GPCs with messages. Two blocks translate between messages and control wires:

- **G-CPT** (Global CP Terminator, `atg_g_cpt`) is a part of `CP`. There is one.
- **R-CPT** (Remote CP Terminator, `atg_r_cpt`) is in each GPC.

Types A and B have neither. There `CP` keeps its wires to the units. The choice is made inside `CP`, with `CFG_HAS_GPC`: one set of control wires (`STATE`, kicks, invalidation, scrub, table binds, abort; busy, faults, occlusion counter) goes either to the units or to the G-CPT.

**Connections to the Top Level Fabric**

- `CP` keeps its two memory ports and the port of the mailbox (§1.1). The G-CPT has a narrow connection of its own for messages, like the R-CPT at the other end. Nothing is joined inside `CP`.
- On a die, the R-CPT has a narrow connection of its own beside those of the FPC and the STG. In the form with one connection (§8.1) it is one more port of the arbiter of the GPC.
- `BLT` stays beside `CP` and keeps its wires.

**Messages** (*provisional*)

| Message | Direction | Contents | Rule |
| --- | --- | --- | --- |
| control | to a GPC | all that `CP` does in one cycle: a `STATE` write, kicks, invalidation, scrub, table binds, the level of the abort and of the wait for `ROP` | in order, none lost; every message has a number |
| status | to `CP` | busy of each unit, scrub busy, the occlusion counter, the free places for chunks, the number of the last message whose effect is included | sent when a busy bit or the number changes; a newer one replaces an older one |
| chunk | to one GPC | the first workgroup and the number of workgroups (§8.5) | sent only when the GPC has a free place; stays behind the `STATE` writes and the kick of its dispatch |
| fault | to `CP` | the unit, kind, address, stage, write | sent once; the unit stays busy until the fault is on its way, and no later status passes it |

- The G-CPT sends each control message, except a chunk, to every GPC, one after the other. The fabric needs no multicast.
- For `CP`, a unit is busy from a message that can start work until every GPC has included that message in a status and is idle. A plain `STATE` write does not count, so that `CP` does not wait for a round trip between two writes. No side counts cycles. Busy is the OR of the GPCs, the occlusion counters are added, and faults come one at a time.
- **Faults of memory accesses** do not use the message in this table. They go from the MMU to the mailbox of `CP` (§4.2), and the GPC only gets the error. The GPC reports the unit busy until then, so its status says idle only after the fault is in the mailbox.
- **Stopping `CP`**: when the G-CPT has little room left, or 64 messages (*provisional*) have not been seen by every GPC yet, the sequencer gets no more input. What it still has under way has a place. Without a G-CPT this never happens.
- **Packets**: consecutive `STATE` writes may go in one packet, in their order. A kick, an invalidation, or a bind never passes a `STATE` write. The first RTL sends one message per packet.
- **Flow control**: both ends take every message in the cycle in which it comes, so control needs no slots. It has its own flow control all the same: behind primitives or memory requests it may be delayed, but these always drain, and an abort or a fault therefore always arrives.
- **Idle memory**: `CP` also waits until `MC` has answered everything. A request that is still on its way through the Top Level Fabric is not known to `MC`; the GPC that sent it reports busy until the answer.
- The replay of `STATE` after a reset pauses in the same way.
- *Open*: the number of the session in a message, and a wrong or lost message on a link between boards.

The first RTL may connect G-CPT and R-CPT directly, message port to message port, until the Top Level Fabric carries messages. The fabric comes between the two ends later without a change in either.

### 8.10 STG Fabric

![Inside an STG](../docs/svg/atg4_stg_inside.svg)

A signal gets about 1 mm far in a cycle at 1 GHz, and less at 2 GHz. A bus or a multiplexer across all STCs of an STG is therefore not possible. The **STG Fabric** is a small network that takes its place: a chain of nodes, in which data moves one node per cycle and no wire is longer than the distance between two neighbours.

- There is one **STG Fabric Node** for each STC and one for the L2. An STC, and the L2, is connected only to its own node.
- The chain has two ends, and nothing goes round. The FPC and the control are at one end, the L2 is at the other.
- A longer distance may get extra registers between two nodes. The number of cycles is not part of any contract.

| Lane | Direction | At a node |
| --- | --- | --- |
| link (1), vertex warps | away from the FPC | takes the words of the warps for its STC |
| link (2), fragment warps | away from the FPC | the same |
| link (3), vertex exports | towards the FPC | merges those of its STC |
| link (4), fragment exports | towards the FPC | merges those of its STC, in order |
| requests to the L2 | towards the L2 | merges those of the instruction, data, and texture caches of its STC |
| answers of the L2 | away from the L2 | takes those for its STC |
| control: `STATE`, kicks, workgroups, invalidation, abort | away from the FPC | copies it to its STC or to the L2; takes a workgroup for its STC |
| status: busy, faults, free warp slots | towards the FPC | merges it |

The node of the L2 has the pair of lanes for memory, and control and status. The warp lanes do not reach it.

**Rules**

- **Warp slots**: a **distributor** at the end of the FPC counts the free slots of every STC and chooses the STC of each warp and of each workgroup (§8.5). It sends nothing without a free slot. The lanes for warps therefore never stop and have no ready signal. The STCs return slots over the status lane. This replaces the request and the grant of §3.1 inside an STG.
- **Order of control and warps**: the control lane and the warp lanes have the same number of registers between two nodes. A `STATE` write or an invalidation that leaves before a warp also arrives before it, at every STC.
- **Order at the L2**: requests and control go to the L2 in the same direction. A request never overtakes an invalidation that its STC has already seen.
- **Vertex exports**: the lane uses valid/ready at every node. Exports of one STC stay in order. Traffic that passes a node goes before that of its own STC, so that a distant STC is not left behind.
- **Fragment exports**: they leave in the order in which `ROP` retires the warps, and no node lets a later warp pass an earlier one. An STC may learn that its warp is next as soon as the warp before it has started to leave, so that no gap opens for the way there and back.
- **Answers of the L2** have no ready signal: an STC takes every one.
- **Busy**: an STG is busy from the cycle in which a kick enters it until the last node has reported that nothing is left. `CP` does not need to know the length of the chain.
- **Abort**: the level of an abort stays until every node has reported empty. Lanes (1), (2), and (4) are emptied, and lane (3) is drained, as in §3.2.

The L2 is one bank and takes one request per cycle. A second bank may be added to ATG4 if four STCs need more than that: the lines are then divided into even and odd ones, and each bank has its own pair of lanes. The L2 and the pair of lanes therefore form one block that can be repeated, and nothing outside it depends on the number of banks. More banks, together with more STCs, belong to ATG5 (§8.1).

---

## §9 State of the RTL

| Part | State |
| --- | --- |
| STC (`atg_stc`): `SU` and `TU` in one complex | in the RTL (`atg4-ultrascale+`) |
| Registers at the boundaries of `CP` and `SU` | partly in the RTL |
| Depth and stencil cache in `ROP` (`atg_rop_dcache`) | in the RTL (`atg4-ultrascale+`) |
| Directory `rtl/gpu/atg4-ultrascale+/` | in the RTL |
| `PT` in the FPC (`atg_fpc`) | in the RTL (`atg4-ultrascale+`) |
| Vertex cache in `VF` (`atg_vf_vc`) | partly in the RTL: the module is there, but no result is stored in it and its hits are not used, so every vertex of a warp runs the shader |
| Separate memory ports of `VF` and `ROP` in Types A and B (§2.4) | in the RTL (`FPC_PORT == 0` in `atg_top`; `atg_fpc_port` joins them otherwise) |
| Top Level Fabric as a module of its own, `MC` as a node (`atg_top_fabric`, §4.1) | in the RTL (`atg4-ultrascale+`): `atg_top_fabric` holds the switch (`atg_mc_ring`, `atg_mc_tree`, `atg_mc_noc`), and `MC` is at its root. The class of `DC` has a channel of its own inside the switch, from its port to the entry of `MC` |
| Workgroup chunking across GPCs (§8.5) | in the RTL (`atg4-ultrascale+`): `atg_g_cpt` / `atg_r_cpt` / `atg_stg_dist` 2-deep chunking (`CHUNK_MAX=4` provisional fixed size; dynamic tail shrinking left as future refinement) |
| `atg_vf_fetch` >1 vertex/cycle (§8.5), `atg_noc_arb` integration, LDS 1-per-STC | open / deferred (not yet integrated in `atg4-ultrascale+`; `atg_noc_arb` exists standalone in `fabric/`, `atg_vf_fetch` remains 1-attr/pass) |
| `atg_rx_front` and `atg_rx_back` | in the RTL (`atg4-ultrascale+`) |
| Links (1) to (4) in the form of §3 | in the RTL (`atg4-ultrascale+`) |
| `ATOM` in `MC` (`atg_mc_atom_root`) | in the RTL, for builds with one STC |
| `CP` with its RISC-V processor inside (§1.1) | in the RTL (`atg4-ultrascale+`) |
| G-CPT and R-CPT (`atg_g_cpt`, `atg_r_cpt`, §8.9) | in the RTL (`atg4-ultrascale+`, `CFG_HAS_GPC`) |
| L2 of the STG (`atg_stg_l2`, `atg_stg_l2_txn`) | in the RTL (`atg4-ultrascale+`, `CFG_HAS_STG`/`CFG_HAS_GPC`) |
| Addresses of writes from `MC` to the STGs (§8.2) | in the RTL (`atg4-ultrascale+`, `CFG_HAS_STG`/`CFG_HAS_GPC`) |
| CC (`atg_cc`) | not yet |
| L1 TLB and miss queue in `MC`, the MMU with a port for its walker, the messages of §4.2, the mailbox in `CP` | in the RTL (`atg4-ultrascale+`): `atg_mc_tlb` in `atg_mc` (`HAS_MMU_L1`), `atg_mmu_node` as `C_MMU` on `atg_top_fabric` for page-table walk reads (b), `atg_mmu_bridge` removed, units emit VA with `c_req_virt = 1`; messages (a), (c), and (d) use dedicated sideband handshake wires inside CC (`atg_cp_mmu`) |
| Wide links (1) and (2) (§8.3) | in the RTL (`atg4-ultrascale+`, `CFG_HAS_STG`/`CFG_HAS_GPC`) |
| Workgroups to the STCs and GPCs with room (§8.5) | not yet: each `SU` takes the workgroups of its number |
| STG Fabric (§8.10) | in the RTL (`atg4-ultrascale+`, `CFG_HAS_STG`/`CFG_HAS_GPC`) |
| STG (`atg_stg`, `atg_stg_pt_mux`) | not yet |
| GPC (`atg_gpc`) | not yet |
| Layouts of Types B and C in `atg_top` (§1.4) | not yet |
| Runs (`atg_vf_run`, §8.5) and tiles (`atg_rx_tile`, `atg_rx_tile_mask`) | not yet |
| `RX` of a GPC (`atg_rx_gpc`, `atg_prim_send`, `atg_prim_slots`, §8.6) | not yet |
| Ring of the primitive network (`atg_primring_stop`) | not yet |
| One connection for a GPC (`atg_noc_arb`) | not yet |
| §8.4, the router, and a GPC on a die, chip, or board of its own | not yet |
