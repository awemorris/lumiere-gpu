Functional Models of the GPU (DSLX)
===================================

`hls/atg3/` holds functional models of the units of the ATG3 GPU. They are
written in DSLX, the language of [XLS](https://github.com/google/xls), from the
two specifications and from nothing else:

- [`spec/ghci-1.1.md`](../spec/ghci-1.1.md), the host interface and the shader
  instruction set
- [`spec/atg3.md`](../spec/atg3.md), the internal design

The models say what a unit does: which results it gives, in which order, and what
happens at the limits and after an error. They serve two purposes:

- **Checking the specification.** A rule that a model needs and that the
  specification does not give is missing there.
- **Checking the RTL.** The same input goes through the model and the RTL, and
  the results are compared.

**They are not the source of the RTL.** The Verilog in `rtl/` is written directly,
not generated.
The models do not describe clock cycles, pipeline stages, throughput or area, and
no hardware is generated from them.

When a model and the specification disagree, the specification is right.

| Directory | Contents |
| :--- | :--- |
| `atg3/common/` | Constants, records of the internal bus, format codes, number conversions |
| `atg3/vf/` | Vertex fetcher: index and attribute reads, format conversion, warps, primitives. `vf.x` is the top; its header describes the inputs and outputs |
| `atg3/fmt/` | Format table, pixel reads and writes, sRGB, depth and stencil, clear and blit conversions, and the capability words of the formats. The compressed formats are in the table; their decoding is not modeled |
| `atg3/rx/` | Rasterizer: state, clipping, setup, coverage, planes, the registers of the fragment warps, their primitive table, early test requests and freed post-transform entries. `rx.x` is the top; its header describes the inputs and outputs |

Checking the Models
-------------------

`hls/check.sh` typechecks every file with warnings as errors, runs the tests in
it, and converts it to XLS IR:

```
sh hls/check.sh                        # all files
sh hls/check.sh hls/atg3/vf/vf.x       # one file
```

It needs the XLS binaries and the DSLX standard library that comes with them, in
`~/tools/xls` or in the directory that `XLS_DIR` names. The models are checked
with XLS `v0.0.0-11549-g6b2aa64ce`. DSLX still changes between versions, so another
version may reject them.

Comparing with the RTL
----------------------

`sim/model/atg_vf_model.py` runs `atg3/vf/vf.x` on directed and random draws and
writes the input and the expected output of each to `sim/vec/vf_model.txt`. The
testbench `atg_vf_model` replays them on `atg_vf_fetch` and reports every
difference:

```
sh sim/run.sh atg_vf_model:ku
```

`sim/model/atg_fmt_model.py` does the same for `atg3/fmt/`. Its testbench,
`atg_fmt_model`, drives the converters of the vertex fetcher, the render backend
and the blitter, color writes through the render backend, and the format words of
the capability block. A few converters in `rtl/fmt/` are not part of the GPU; the
testbench shows their differences and does not fail on them.

```
sh sim/run.sh atg_fmt_model:ku
```

`sim/model/atg_rx_model.py` does the same for `atg3/rx/`. Its testbench,
`atg_rx_model`, drives `atg_rx` alone, with a post-transform buffer and an early
depth test of its own, in two builds of the rasterizer: one with 4 samples, the
polygon clipper and 16 viewports, and one without multisampling and without the
polygon clipper. It compares the warps, their primitive tables, the registers of
every lane, the early test requests and the freed entries.

```
sh sim/run.sh atg_rx_model:ku
```
