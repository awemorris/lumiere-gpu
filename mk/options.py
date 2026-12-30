#!/usr/bin/env python3
# ==============================================================================
# Lumiere GPU build options
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
# ==============================================================================
"""The table of the build options, and what reads and writes a configuration.

One entry of OPTIONS describes one option.  mk/menuconfig.py takes its menu and
its command line from the table, config.mk.template is generated from it
(`python3 mk/options.py --write-template`), and mk/check-options.py compares it
with the Makefile, the configurations, the specifications and the RTL.

Fields of an entry:

  key       the name in a configuration file
  section   one of SECTIONS
  label     the menu's text
  type      "bool", "choice", "int" or "derived"
  default   the value of a configuration that does not name the option
  follows   (source, value, then, else): the default follows another option;
            a tuple of sources is matched against their values joined with "-"
  choices   the values of a "choice"; those of an "int" are the menu's steps
  range     (lowest, highest) of an "int"
  kind      "user" (a function), "size", "build" (board or platform),
            "derived" (computed, shown only), "noeffect" (kept as it is, not
            offered) or "internal"
  cfg       the macro of include/atg_config.vh, or None
  form      how the header writes it: "flag1" (defined only when 1),
            "ifndef0" (1 or 0), "value", "nondefault" (only when it differs
            from the default), "selects" (1 when the value is `on`, else 0)
  on        the value at which a "selects" macro is 1
  also      other macros of the header that change with it
  probe     other settings under which the macro shows the value
  off       the value that needs nothing of other options
  needs     [(key, value, when)]: unless the option is `off` (or, with `when`,
            while it is one of `when`), `key` must be `value`
  param     the parameter of atg_top, or None
  cap       (capability word, bit, name), or None
  trees     the RTL trees that implement the value 1; [] none
  unimplemented
            values that no circuit implements yet; they are shown and cannot
            be chosen
  lock      why only the default can be chosen
  spec_only the name is in the specification alone, not in the build
"""

import os
import re
import sys

TEMPLATE_FILE = "config.mk.template"
CONFIG_FILE = "config.mk"
PRESET_DIR = "config"

RTL_TREES = ("atg4-ultrascale+", "atg3-asic", "atg3-xilinx7")

SECTIONS = [
    ("platform", "0. Platform & Top Architecture"),
    ("su", "1. Shader Unit (SU)"),
    ("rx", "2. Rasterizer (RX)"),
    ("tu", "3. Texture Unit (TU)"),
    ("rop", "4. Render Output (ROP), Formats & Blitter"),
    ("cp", "5. Command Processor, Memory & Display"),
    ("ghci", "6. GHCI 1.1 Features"),
]

CAP_WORDS = {
    "DEVICE_CAPS": 2,
    "EXT_CAP_FEATURE": 3,
    "EXT_CAP_FMT0": 4,
    "EXT_CAP_FEATURE2": 18,
}

BOOL_CHOICES = ["0", "1"]
POWERS = ["0", "1", "2", "4", "8", "16", "32", "64", "128"]

# Options of the GHCI 1.1 baseline that the minor version needs, and the
# condition of each (atg_top's GHCI_MINOR).
MINOR_KEYS = (
    "CONFIG_ENABLE_EDS",
    "CONFIG_ENABLE_DISPATCH_BASE",
    "CONFIG_ENABLE_TEXEL_BUFFER",
    "CONFIG_ENABLE_DS_RESOLVE",
    "CONFIG_ENABLE_OPT_STORAGE_IMAGE",
    "CONFIG_ENABLE_SEPARATE_DS_LAYOUTS",
)
MINOR_NEED = ("GHCI_MINOR", "1", None)

VK13 = "CONFIG_VK13_PROFILE"
PLATFORM = "CONFIG_TARGET_PLATFORM"


def option(key, section, label, help_text, **fields):
    entry = {
        "key": key, "section": section, "label": label, "help": help_text,
        "type": "bool", "default": "0", "follows": None, "choices": None,
        "range": None, "kind": "user", "cfg": None, "form": None, "also": [],
        "probe": {}, "off": "0", "needs": [], "param": None, "cap": None,
        "trees": None, "lock": None, "spec_only": False, "on": None,
        "unimplemented": [],
    }
    unknown = set(fields) - set(entry)
    if unknown:
        raise ValueError("%s: unknown fields %s" % (key, sorted(unknown)))
    entry.update(fields)
    if entry["type"] == "bool":
        entry["choices"] = BOOL_CHOICES
    return entry


def flag(key, section, label, help_text, cfg, form, param=None, **fields):
    return option(key, section, label, help_text, cfg=cfg, form=form,
                  param=param, **fields)


def choice(key, section, label, help_text, choices, default, **fields):
    fields.setdefault("off", default)
    return option(key, section, label, help_text, type="choice",
                  choices=choices, default=default, **fields)


def baseline(name, section, label, help_text, **fields):
    """A GHCI 1.1 option written as CONFIG_ENABLE_* with its value."""
    return flag("CONFIG_ENABLE_" + name, section, label, help_text,
                cfg="CFG_ENABLE_" + name, form="value",
                param="ENABLE_" + name, **fields)


OPTIONS = [
    # ---------------------------------------------------------- platform
    choice("TARGET_PRESET", "platform", "Board",
           "Board directory the FPGA builds use (BOARD).",
           ["xcku5p", "zcu106"], "xcku5p", kind="build"),
    choice(PLATFORM, "platform", "Target platform",
           "fpga: FPGA build (at most 2 shader units).  asic: ASIC build "
           "with the fat-tree fabric.",
           ["fpga", "asic"], "fpga", kind="build", cfg="CFG_TARGET_ASIC",
           form="ifndef0", off="fpga", also=["CFG_USE_NOC_FABRIC"],
           needs=[("CONFIG_USE_NOC_FABRIC", "1", ("asic",))]),
    flag("CONFIG_USE_NOC_FABRIC", "platform", "Fat-tree NoC fabric",
         "1: fat-tree NoC routers with repeaters.  0: flat crossbar.  More "
         "than 2 shader units always use the fabric.",
         "CFG_USE_NOC_FABRIC", "ifndef0", "USE_NOC_FABRIC", kind="size",
         follows=(PLATFORM, "asic", "1", "0")),
    choice("CONFIG_NSU", "platform", "Shader units",
           "Number of shader units; 0 for a display-only GPU.  An FPGA build "
           "takes up to 2.",
           POWERS, "1", kind="size", cfg="CFG_NSU", form="value", param="NSU",
           off="0",
           needs=[(PLATFORM, "asic", ("4", "8", "16", "32", "64", "128"))]),
    flag("CONFIG_HAS_STG", "platform", "Shader/Texture Group (Type B)",
         "Use atg_stg (1-4 STCs sharing STG Fabric and L2 cache).",
         "CFG_HAS_STG", "nondefault", default="0"),
    choice("CONFIG_NSTC", "platform", "STCs per STG",
           "Number of STCs in the STG (1, 2, or 4).",
           ["1", "2", "4"], "1", kind="size", cfg="CFG_NSTC", form="nondefault"),
    flag("CONFIG_HAS_GPC", "platform", "Graphics Processing Cluster (Type C)",
         "Use multiple GPCs connected via the primitive ring and CPT messages.",
         "CFG_HAS_GPC", "nondefault", default="0"),
    choice("CONFIG_NGPC", "platform", "Number of GPCs",
           "Number of GPCs in Type C (2, 4, or 8).",
           ["2", "4", "8"], "2", kind="size", cfg="CFG_NGPC", form="nondefault"),
    flag("CONFIG_HAS_VF", "platform", "Vertex fetcher (VF)",
         "Vertex fetch unit (0 for a compute-only GPU).",
         "CFG_HAS_VF", "value", "HAS_VF", default="1"),
    flag("CONFIG_HAS_RX", "platform", "Rasterizer (RX)",
         "Rasterizer (0 for a compute-only GPU).",
         "CFG_HAS_RX", "value", "HAS_RX", default="1"),
    flag("CONFIG_HAS_TU", "platform", "Texture unit (TU)",
         "Texture unit (0 for a compute-only GPU).",
         "CFG_HAS_TU", "value", "HAS_TU", default="1"),
    flag("CONFIG_HAS_ROP", "platform", "Render output (ROP)",
         "Color, depth and stencil output (0 for a compute-only GPU).",
         "CFG_HAS_ROP", "value", "HAS_ROP", default="1"),
    flag("CONFIG_HAS_DISP", "platform", "Display controller",
         "Display controller and its command processor engine.",
         "CFG_HAS_DISP", "value", "HAS_DISP", default="1",
         cap=("DEVICE_CAPS", 30, "DISP")),

    # ---------------------------------------------------------- shader unit
    choice("CONFIG_SU_NPHYS", "su", "Physical SIMD lanes",
           "Execution lanes of a shader unit; an instruction of a 32-thread "
           "warp takes 32 / lanes cycles.",
           ["4", "8", "16", "32"], "8", kind="size", cfg="CFG_SU_NPHYS",
           form="value", param="SU_NPHYS", also=["CFG_SU_GRP_W"]),
    choice("CONFIG_SU_NWARPS", "su", "Warp slots",
           "Warps resident in a shader unit.",
           ["2", "4", "8"], "4", kind="size", cfg="CFG_SU_NWARPS",
           form="value", param="SU_NWARPS"),
    choice("CONFIG_SU_NREGS", "su", "Registers per thread",
           "32-bit general registers of a thread.",
           ["32", "64"], "32", kind="size", cfg="CFG_SU_NREGS", form="value",
           param="SU_NREGS"),
    flag("CONFIG_SU_ENABLE_FP16", "su", "Packed FP16 arithmetic",
         "Packed FP16x2 instructions.", "CFG_ENABLE_FP16", "flag1",
         "SU_PACKED", default="1", cap=("DEVICE_CAPS", 6, "FP16")),
    flag("CONFIG_SU_ENABLE_SUBGROUP", "su", "Subgroup operations",
         "Shuffle, vote and ballot instructions.", "CFG_ENABLE_SUBGROUP",
         "flag1", "SU_SUBGROUP", default="1",
         cap=("EXT_CAP_FEATURE", 29, "SUBGROUP")),
    flag("CONFIG_SU_ENABLE_SFU", "su", "Special function unit",
         "Reciprocal, square root and transcendental functions.  GHCI needs "
         "it.", "CFG_ENABLE_SFU", "flag1", default="1"),
    choice("CONFIG_SU_LDS_KB", "su", "Local data share (KB)",
           "Workgroup shared memory of a shader unit.",
           ["0", "1", "2", "4", "16"], "4", kind="size", cfg="CFG_SU_LDS_KB",
           form="value", param="SU_LDS_BYTES"),
    flag("CONFIG_SU_ENABLE_MESH", "su", "Mesh shaders",
         "Task and mesh shader stages.", "CFG_ENABLE_MESH", "flag1",
         "HAS_MESH", cap=("DEVICE_CAPS", 28, "MESH_SHADER")),

    # ---------------------------------------------------------- rasterizer
    flag("CONFIG_RX_ENABLE_MSAA", "rx", "Multisampling (MSAA)",
         "Multisample rasterization.", "CFG_ENABLE_MSAA", "ifndef0",
         "RX_ENABLE_MSAA", default="1", also=["CFG_MSAA_SAMPLES"],
         cap=("DEVICE_CAPS", 31, "MSAA")),
    choice("CONFIG_RX_MSAA_SAMPLES", "rx", "MSAA samples",
           "Samples evaluated in parallel; only 4 reports multisampling.",
           ["1", "2", "4"], "4", kind="size", cfg="CFG_MSAA_SAMPLES",
           form="value", probe={"CONFIG_RX_ENABLE_MSAA": "1"},
           param="RX_MSAA_SAMPLES", off="1",
           needs=[("CONFIG_RX_ENABLE_MSAA", "1", None)]),
    flag("CONFIG_RX_ENABLE_EARLY_Z", "rx", "Hi-Z table",
         "Hierarchical depth table of the scan; the scan does not cull with "
         "it.", "CFG_ENABLE_EARLY_Z", "ifndef0", "RX_ENABLE_EARLY_Z",
         default="1", kind="noeffect",
         cap=("EXT_CAP_FEATURE", 12, "EARLY_Z")),
    flag("CONFIG_RX_COARSE_SCAN", "rx", "Coarse tile scan",
         "8x8 tile traversal before the fine scan.", "CFG_COARSE_SCAN",
         "ifndef0", "RX_COARSE_SCAN", default="1",
         cap=("EXT_CAP_FEATURE", 9, "COARSE_SCAN")),
    flag("CONFIG_RX_ENABLE_CPOLY", "rx", "Polygon clipper",
         "Clipping of triangles against the clip planes.",
         "CFG_RX_ENABLE_CPOLY", "ifndef0", "RX_ENABLE_CPOLY", default="1",
         cap=("EXT_CAP_FEATURE", 30, "CLIP_POLY")),
    flag("CONFIG_RX_ENABLE_POLYGON_MODE", "rx",
         "Line and point polygon modes",
         "LINE and POINT polygon modes (fillModeNonSolid).",
         "CFG_RX_ENABLE_POLYGON_MODE", "ifndef0", "RX_ENABLE_POLYGON_MODE",
         needs=[("CONFIG_HAS_RX", "1", None), MINOR_NEED], trees=[],
         cap=("EXT_CAP_FEATURE2", 25, "FILL_MODE_NON_SOLID")),

    # ---------------------------------------------------------- texture unit
    flag("CONFIG_TU_ENABLE_BC", "tu", "BC1-BC5 textures",
         "Block decompression of BC1 to BC5.", "CFG_ENABLE_BC", "ifndef0",
         "TU_ENABLE_BC", needs=[("CONFIG_TU_ENABLE_FFILT", "1", None)]),
    flag("CONFIG_TU_ENABLE_BC6H", "tu", "BC6H textures (incomplete)",
         "Block decompression of BC6H. The decoder is not complete: the "
         "values are wrong.", "CFG_ENABLE_BC6H", "ifndef0", "TU_ENABLE_BC6H",
         needs=[("CONFIG_TU_ENABLE_BC", "1", None)],
         cap=("EXT_CAP_FMT0", 5, "BC6H")),
    flag("CONFIG_TU_ENABLE_BC7", "tu", "BC7 textures (incomplete)",
         "Block decompression of BC7. The decoder is not complete: the "
         "values are wrong.", "CFG_ENABLE_BC7", "ifndef0", "TU_ENABLE_BC7",
         needs=[("CONFIG_TU_ENABLE_BC", "1", None)],
         cap=("EXT_CAP_FMT0", 6, "BC7")),
    flag("CONFIG_TU_ENABLE_ETC2", "tu", "ETC2 / EAC textures",
         "Block decompression of ETC2 and EAC.", "CFG_ENABLE_ETC2",
         "ifndef0", "HAS_ETC",
         needs=[("CONFIG_TU_ENABLE_FFILT", "1", None)],
         cap=("EXT_CAP_FMT0", 7, "ETC2")),
    flag("CONFIG_TU_ENABLE_ANISO", "tu", "Anisotropic filter",
         "Anisotropic filter unit; no request reaches it.",
         "CFG_ENABLE_ANISO", "ifndef0", "TU_ENABLE_ANISO", kind="noeffect"),
    flag("CONFIG_TU_ENABLE_SEAMLESS_CUBE", "tu", "Seamless cube maps",
         "Filtering across the face edges of cube maps.",
         "CFG_ENABLE_SEAMLESS_CUBE", "ifndef0", "TU_ENABLE_SEAMLESS_CUBE",
         needs=[("CONFIG_TU_ENABLE_3D_CUBE", "1", None)],
         cap=("EXT_CAP_FMT0", 21, "TEX_CUBE")),
    flag("CONFIG_TU_ENABLE_ARRAY", "tu", "Texture arrays",
         "1D and 2D array textures.", "CFG_ENABLE_ARRAY", "ifndef0",
         "HAS_TEX_ARRAY", cap=("EXT_CAP_FMT0", 19, "TEX_ARRAY")),
    flag("CONFIG_TU_ENABLE_TRILINEAR", "tu", "Trilinear filter",
         "Filtering between mip levels.", "CFG_ENABLE_TRILINEAR", "ifndef0",
         "HAS_TEX_TRILINEAR", default="1",
         needs=[("CONFIG_TU_ENABLE_MIPMAP", "1", None),
                ("CONFIG_TU_ENABLE_BILINEAR", "1", None)],
         cap=("EXT_CAP_FMT0", 22, "TEX_TRILINEAR")),
    flag("CONFIG_TU_ENABLE_BILINEAR", "tu", "Bilinear filter",
         "4-texel linear filtering; without it sampling is nearest.",
         "CFG_TU_ENABLE_BILINEAR", "ifndef0", "TU_BILINEAR", default="1",
         cap=("EXT_CAP_FMT0", 16, "TU_BILINEAR")),
    flag("CONFIG_TU_ENABLE_MIPMAP", "tu", "Mipmaps",
         "Mip level selection.", "CFG_TU_ENABLE_MIPMAP", "ifndef0",
         "HAS_TEX_MIPMAP"),
    flag("CONFIG_TU_ENABLE_3D_CUBE", "tu", "3D and cube textures",
         "Addressing of 3D textures and cube maps.", "CFG_ENABLE_3D_CUBE",
         "ifndef0", "HAS_TEX_3D_CUBE", cap=("EXT_CAP_FMT0", 20, "TEX_3D")),
    choice("CONFIG_TU_L1_BANKS", "tu", "Texture L1 banks",
           "Banks of the texture L1 cache.", ["1", "2", "4"], "4",
           kind="size", cfg="CFG_TU_L1_BANKS", form="value"),
    flag("CONFIG_TU_ENABLE_FFILT", "tu", "Floating-point filter",
         "FP32 filter path; BC, ETC2, ASTC and Y'CbCr need it.",
         "CFG_TU_ENABLE_FFILT", "ifndef0", "HAS_FFILT",
         cap=("DEVICE_CAPS", 25, "TEX_FFILT")),
    choice("CONFIG_TU_L1_CACHE_KB", "tu", "Texture L1 size (KB)",
           "Capacity of the texture L1 cache.", ["2", "4", "8", "16"], "8",
           kind="size", cfg="CFG_TU_L1_CACHE_KB", form="value",
           param="TU_L1_CACHE_KB"),

    # ---------------------------------------------------------- ROP, formats
    flag("CONFIG_FMT_ENABLE_SRGB", "rop", "sRGB formats",
         "sRGB conversion and sRGB color formats.", "CFG_FMT_ENABLE_SRGB",
         "flag1", "HAS_FMT_SRGB", default="1",
         cap=("EXT_CAP_FMT0", 9, "SRGB")),
    flag("CONFIG_FMT_ENABLE_RGB565", "rop", "16-bit color formats",
         "RGB565, RGBA4 and ARGB1555.", "CFG_FMT_ENABLE_RGB565", "ifndef0",
         "HAS_FMT_RGB565", default="1"),
    flag("CONFIG_FMT_ENABLE_DEPTH24_S8", "rop", "D24S8 depth/stencil",
         "D24_UNORM_S8_UINT and X8_D24_UNORM_PACK32.",
         "CFG_FMT_ENABLE_DEPTH24_S8", "ifndef0", "ROP_ENABLE_DEPTH24_S8",
         default="1"),
    flag("CONFIG_FMT_ENABLE_DEPTH32F", "rop", "D32F depth",
         "D32_SFLOAT.", "CFG_FMT_ENABLE_DEPTH32F", "ifndef0",
         "ROP_ENABLE_DEPTH32F"),
    flag("CONFIG_FMT_ENABLE_DEPTH16", "rop", "D16 depth", "D16_UNORM.",
         "CFG_FMT_ENABLE_DEPTH16", "ifndef0", "ROP_ENABLE_DEPTH16",
         default="1"),
    flag("CONFIG_FMT_ENABLE_DEPTH32F_S8", "rop", "D32F+S8 depth/stencil",
         "D32_SFLOAT_S8_UINT.", "CFG_FMT_ENABLE_DEPTH32F_S8", "ifndef0",
         "ROP_ENABLE_DEPTH32F_S8", trees=[],
         needs=[("CONFIG_FMT_ENABLE_DEPTH32F", "1", None),
                ("CONFIG_ROP_STENCIL", "1", None), MINOR_NEED]),
    flag("CONFIG_FMT_ENABLE_STENCIL8", "rop", "S8 stencil",
         "S8_UINT stencil alone.", "CFG_FMT_ENABLE_STENCIL8", "ifndef0",
         "ROP_ENABLE_STENCIL8", trees=[],
         needs=[("CONFIG_ROP_STENCIL", "1", None), MINOR_NEED]),
    flag("CONFIG_ROP_STENCIL", "rop", "Stencil test",
         "Stencil test and stencil writes.  The boards build with it; atg_top "
         "alone does not.", "CFG_ROP_STENCIL", "nondefault", "ROP_STENCIL",
         default="1", follows=(PLATFORM, "asic", "0", "1"),
         lock="the RTL does not read this option"),
    flag("CONFIG_ROP_ENABLE_FBLEND", "rop", "Float blending",
         "Floating-point blending.", "CFG_ROP_ENABLE_FBLEND", "ifndef0",
         "HAS_ROP_FBLEND", default="1",
         needs=[("CONFIG_ROP_ENABLE_PACK", "1", None)]),
    flag("CONFIG_ROP_ENABLE_PACK", "rop", "Integer and float packing",
         "Writing integer and float color formats.", "CFG_ROP_ENABLE_PACK",
         "ifndef0", "HAS_ROP_PACK", default="1",
         cap=("DEVICE_CAPS", 26, "ROP_PACK")),
    flag("CONFIG_ROP_DUAL_SOURCE", "rop", "Dual-source blending",
         "Blending with two color outputs.", "CFG_ROP_DUAL_SOURCE", "flag1",
         "ROP_DUAL_SOURCE", cap=("DEVICE_CAPS", 5, "DUAL_SOURCE")),
    flag("CONFIG_ROP_ENABLE_LOGICOP", "rop", "Logic operations",
         "The 16 logic operations.", "CFG_ROP_ENABLE_LOGICOP", "flag1",
         "ROP_ENABLE_LOGICOP", cap=("EXT_CAP_FEATURE", 11, "LOGIC_OP")),
    flag("CONFIG_HAS_BLT", "rop", "2D blitter",
         "Copy, fill, blit and resolve engine.", "CFG_HAS_BLT", "ifndef0",
         "HAS_BLT", default="1", cap=("DEVICE_CAPS", 29, "BLT")),
    flag("CONFIG_BLT_ENABLE_SCALE", "rop", "Scaled blits",
         "Scaled CMD_BLIT by the command processor's firmware.",
         "CFG_BLT_ENABLE_SCALE", "ifndef0", "BLT_SCALE", default="1",
         cap=("EXT_CAP_FEATURE", 31, "BLT_SCALE")),
    flag("CONFIG_BLT_ENABLE_BLEND", "rop", "Blitter blending",
         "Blend-over in the blitter.", "CFG_BLT_ENABLE_BLEND", "ifndef0",
         "BLT_BLEND", default="1", needs=[("CONFIG_HAS_BLT", "1", None)],
         cap=("EXT_CAP_FMT0", 17, "BLT_BLEND")),
    flag("CONFIG_BLT_ENABLE_TILE", "rop", "Blitter tiling",
         "4x4 tiled layout conversion in the blitter.",
         "CFG_BLT_ENABLE_TILE", "ifndef0", "BLT_TILE", default="1",
         needs=[("CONFIG_HAS_BLT", "1", None)],
         cap=("EXT_CAP_FMT0", 18, "BLT_TILE")),
    choice("CONFIG_ROP_MRT_COUNT", "rop", "Color attachments",
           "Color attachments written at once.",
           [str(n) for n in range(1, 9)], "1", kind="size",
           cfg="CFG_ROP_MRT_COUNT", form="value", param="MRT_COUNT"),

    # ---------------------------------------------------------- CP and memory
    choice("CONFIG_GPU_VA_BITS", "cp", "GPU virtual address bits",
           "Width of a GPU virtual address.", ["30", "32", "40"], "32",
           kind="size", cfg="CFG_GPU_VA_BITS", form="value", param="VA_BITS",
           also=["CFG_DWORD_ADDR_BITS", "CFG_LINE_ADDR_BITS",
                 "CFG_VPN_BITS"]),
    choice("CONFIG_HOST_PA_BITS", "cp", "Host physical address bits",
           "Width of a host physical address.", ["40", "48"], "40",
           kind="size", cfg="CFG_HOST_PA_BITS", form="value",
           param="PA_BITS", also=["CFG_PPN_BITS"]),
    flag("CONFIG_CP_AUTONOMOUS_MMU", "cp", "Page table walker (MMU)",
         "Hardware page table walker.", "CFG_CP_AUTONOMOUS_MMU", "ifndef0",
         "HAS_HW_WALKER", default="1", cap=("DEVICE_CAPS", 2, "MMU")),
    flag("CONFIG_CP_USE_RV32_CORE", "cp", "RV32 firmware core",
         "Processor that runs the command processor's firmware.  GHCI needs "
         "it.", "CFG_CP_USE_RV32_CORE", "ifndef0", "HAS_CPU", default="1"),
    flag("CONFIG_CP_ENABLE_INDIRECT_DRAW", "cp", "Indirect draw",
         "Draws and dispatches that read their parameters from memory.",
         "CFG_CP_ENABLE_INDIRECT_DRAW", "flag1", "HAS_INDIRECT_DRAW",
         needs=[("CONFIG_CP_USE_RV32_CORE", "1", None)],
         cap=("DEVICE_CAPS", 3, "INDIRECT_DRAW")),
    flag("CONFIG_CP_ENABLE_SECONDARY_RING", "cp", "Secondary command buffers",
         "CMD_EXECUTE_COMMANDS.", "CFG_CP_ENABLE_SECONDARY_RING", "flag1",
         "HAS_SECONDARY_RING",
         needs=[("CONFIG_CP_USE_RV32_CORE", "1", None)],
         cap=("DEVICE_CAPS", 4, "SECONDARY_RING")),
    flag("CONFIG_MC_ENABLE_PROT", "cp", "Session memory protection",
         "Range protection table of a system without an MMU and without local "
         "memory.", "CFG_MC_ENABLE_PROT", "ifndef0", "HAS_PROT",
         needs=[("CONFIG_CP_USE_RV32_CORE", "1", None),
                ("CONFIG_CP_AUTONOMOUS_MMU", "0", None)],
         cap=("DEVICE_CAPS", 24, "PROT")),
    choice("CONFIG_MC_L2_CACHE_KB", "cp", "Shared L2 size (KB)",
           "Capacity of the shared L2 cache; 0 leaves it out.",
           ["0", "4", "8", "16", "32", "64", "128", "256"], "64",
           kind="size", cfg="CFG_MC_L2_CACHE_KB", form="value",
           param="L2_SET_W"),
    choice("CONFIG_MC_L2_WAYS", "cp", "Shared L2 ways",
           "Associativity of the L2 cache.", ["4", "16"], "4", kind="size",
           cfg="CFG_MC_L2_WAYS", form="value", param="L2_WAYS"),
    choice("CONFIG_DC_NUM", "cp", "Display controllers",
           "Number of display controllers.",
           [str(n) for n in range(1, 8)], "1", kind="size", param="NUM_DC",
           unimplemented=[str(n) for n in range(2, 8)],
           needs=[("CONFIG_HAS_DISP", "1",
                   tuple(str(n) for n in range(2, 8)))]),
    choice("CONFIG_DC_MODE", "cp", "Display modes",
           "FIXED_*: one fixed mode.  FREE_*: the host sets a mode up to that "
           "size.  The board top sets it.",
           ["FIXED_640x480", "FIXED_1280x720", "FIXED_1920x1080",
            "FREE_1280x720", "FREE_1920x1080"], "FREE_1920x1080",
           kind="build", param="DC_FIXED_VGA",
           follows=((PLATFORM, "TARGET_PRESET"), "fpga-xcku5p",
                    "FIXED_640x480", "FREE_1920x1080"),
           unimplemented=["FIXED_1280x720", "FIXED_1920x1080",
                          "FREE_1280x720"],
           lock="the board top sets DC_FIXED_VGA"),
    choice("CONFIG_DC_CURSOR", "cp", "Hardware cursor",
           "Cursor plane of the display controller: NONE, 1BIT or ALPHA.",
           ["NONE", "1BIT", "ALPHA"], "NONE", cfg="CFG_DC_ENABLE_CURSOR",
           form="selects", on="ALPHA", param="DC_HAS_CURSOR",
           unimplemented=["1BIT"],
           needs=[("CONFIG_HAS_DISP", "1", None),
                  ("CONFIG_DC_MODE", "FREE_1920x1080", ("ALPHA",))]),
    option("CONFIG_DC_LANES", "cp", "Video underlay lane",
           "An NV12 linear video lane below the primary plane.",
           unimplemented=["1"], needs=[("CONFIG_HAS_DISP", "1", None)]),
    choice("CONFIG_DC_LANE_BLEND", "cp", "Video underlay blending",
           "NONE: video where the primary pixel is transparent.  ALPHA: blended "
           "by the primary alpha.",
           ["NONE", "ALPHA"], "NONE", unimplemented=["ALPHA"],
           needs=[("CONFIG_DC_LANES", "1", None)]),
    option("CONFIG_DC_LANE_STRETCH", "cp", "Video underlay scaling",
           "Scales the video lane to the size of its window.",
           unimplemented=["1"], needs=[("CONFIG_DC_LANES", "1", None)]),
    flag("CONFIG_BOARD_LOCAL_DRAM", "cp", "Board local memory",
         "Attaches the board's local DRAM as video memory.",
         "CFG_BOARD_LOCAL_DRAM", "flag1", kind="build"),

    # ---------------------------------------------------------- GHCI 1.1
    flag(VK13, "ghci", "Vulkan 1.3 profile",
         "Reports the Vulkan 1.3 profile; it also turns on the defaults of "
         "the options that follow it.", "CFG_VK13_PROFILE", "value",
         "VK13_PROFILE", cap=("EXT_CAP_FEATURE2", 0, "VK13_PROFILE"),
         also=["CFG_MAX_VIEWPORTS", "CFG_MAX_FB_LAYERS", "CFG_ENABLE_EDS",
               "CFG_ENABLE_DISPATCH_BASE", "CFG_ENABLE_TEXEL_BUFFER",
               "CFG_ENABLE_DS_RESOLVE", "CFG_ENABLE_OPT_STORAGE_IMAGE"]),
    choice("CONFIG_MAX_VIEWPORTS", "ghci", "Viewports",
           "Number of viewports.", [str(n) for n in range(1, 17)], "1",
           kind="size", cfg="CFG_MAX_VIEWPORTS", form="value",
           param="MAX_VIEWPORTS", follows=(VK13, "1", "16", "1")),
    option("CONFIG_MAX_FB_LAYERS", "ghci", "Framebuffer layers",
           "Number of framebuffer layers.", type="int", default="1", off="1",
           range=(1, 4096), choices=["1", "6", "64", "256", "1024", "4096"],
           kind="size", cfg="CFG_MAX_FB_LAYERS", form="value",
           param="MAX_FB_LAYERS", follows=(VK13, "1", "256", "1")),
    baseline("EDS", "ghci", "Extended dynamic state",
             "Extended dynamic state 1 and 2.", follows=(VK13, "1", "1", "0")),
    baseline("DISPATCH_BASE", "ghci", "Dispatch base",
             "CMD_DISPATCH_BASE.", follows=(VK13, "1", "1", "0")),
    baseline("TEXEL_BUFFER", "ghci", "Texel buffers",
             "Uniform texel buffers.", follows=(VK13, "1", "1", "0")),
    baseline("DS_RESOLVE", "ghci", "Depth/stencil resolve",
             "Resolve of multisample depth and stencil.",
             follows=(VK13, "1", "1", "0")),
    baseline("OPT_STORAGE_IMAGE", "ghci", "Optimal storage images",
             "Storage images in the optimal layout.",
             follows=(VK13, "1", "1", "0")),
    baseline("SYNC2", "ghci", "Synchronization2", "CMD_BARRIER2.",
             needs=[MINOR_NEED], cap=("EXT_CAP_FEATURE2", 1, "SYNC2")),
    baseline("DEPTH_BOUNDS", "ghci", "Depth bounds test",
             "Depth bounds test.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 2, "DEPTH_BOUNDS")),
    baseline("DYNAMIC_RENDERING", "ghci", "Dynamic rendering",
             "Dynamic rendering passes.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 3, "DYNAMIC_RENDERING")),
    baseline("MIRROR_CLAMP_TO_EDGE", "ghci", "Mirror clamp to edge",
             "The mirror-clamp-to-edge address mode.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 6, "MIRROR_CLAMP_TO_EDGE")),
    baseline("SEPARATE_DS_LAYOUTS", "ghci", "Separate depth/stencil layouts",
             "Separate layouts of the depth and stencil aspects.",
             cap=("EXT_CAP_FEATURE2", 7, "SEPARATE_DS_LAYOUTS")),
    baseline("NON_UNIFORM_TEX_IDX", "ghci", "Non-uniform texture index",
             "A texture descriptor index for each lane."),
    baseline("ZERO_INIT_WG_MEM", "ghci", "Zeroed workgroup memory",
             "Zeroes workgroup memory before a workgroup starts.",
             needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 19, "ZERO_INIT_WG_MEM")),
    baseline("STORAGE_8BIT", "ghci", "8-bit storage",
             "8-bit loads and stores.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 11, "STORAGE_8BIT")),
    baseline("STORAGE_16BIT", "ghci", "16-bit storage",
             "16-bit loads and stores.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 10, "STORAGE_16BIT")),
    baseline("SHADER_INT8", "ghci", "Shader int8",
             "Packed 8-bit integer operations.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 12, "SHADER_INT8")),
    baseline("INT64_ATOMIC", "ghci", "64-bit atomics",
             "64-bit integer atomics.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 13, "SHADER_INT64_ATOMIC")),
    baseline("INT_DOT_PRODUCT", "ghci", "Integer dot product",
             "4x8-bit and 2x16-bit dot products.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 14, "SHADER_INT_DOT_PRODUCT")),
    baseline("ASTC", "ghci", "ASTC LDR textures (incomplete)",
             "Block decompression of ASTC LDR. The decoder is not complete: "
             "the values are wrong.",
             needs=[("CONFIG_TU_ENABLE_FFILT", "1", None), MINOR_NEED],
             cap=("EXT_CAP_FMT0", 8, "ASTC")),
    baseline("ASTC_HDR", "ghci", "ASTC HDR textures (incomplete)",
             "Block decompression of ASTC HDR. The decoder is not complete: "
             "the values are wrong.",
             needs=[("CONFIG_ENABLE_ASTC", "1", None)],
             cap=("EXT_CAP_FEATURE2", 15, "ASTC_HDR")),
    baseline("SAMPLER_MINMAX", "ghci", "Min/max samplers",
             "Minimum and maximum filtering.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 16, "SAMPLER_MINMAX")),
    baseline("SAMPLER_YCBCR", "ghci", "Y'CbCr samplers",
             "Y'CbCr formats and their conversion.",
             needs=[("CONFIG_TU_ENABLE_FFILT", "1", None), MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 17, "SAMPLER_YCBCR")),
    baseline("INLINE_UNIFORM_BLOCK", "ghci", "Inline uniform blocks",
             "Uniform blocks loaded into constant memory.",
             needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 18, "INLINE_UNIFORM_BLOCK")),
    baseline("MULTIVIEW", "ghci", "Multiview",
             "Rendering to several views in one pass.", needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 20, "MULTIVIEW")),
    baseline("PROTECTED_MEMORY", "ghci", "Protected memory",
             "Protected sessions and pages.",
             needs=[("CONFIG_CP_AUTONOMOUS_MMU", "1", None), MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 21, "PROTECTED_MEMORY")),
    baseline("VULKAN_MEMORY_MODEL", "ghci", "Vulkan memory model",
             "Scopes and availability of the Vulkan memory model.",
             needs=[MINOR_NEED],
             cap=("EXT_CAP_FEATURE2", 22, "VULKAN_MEMORY_MODEL")),
    option("GHCI_MINOR", "ghci", "GHCI minor version",
           "1 when every option of the GHCI 1.1 baseline is on.",
           type="derived", kind="derived", param=None, spec_only=True),
    option("CONFIG_ENABLE_DISP_PROTECTED", "ghci",
           "Protected scanout", "Scanout of protected pages; fixed at 0.",
           kind="internal", param="ENABLE_DISP_PROTECTED", spec_only=True),
]

BY_KEY = {entry["key"]: entry for entry in OPTIONS}

# Names that another option replaced: (the new name, how the values map).  A
# configuration that has one is refused.
RENAMED = {
    "CONFIG_DC_ENABLE_CURSOR": ("CONFIG_DC_CURSOR", "1: ALPHA, 0: NONE"),
}

# Names the specification uses for an entry under another key.
SPEC_ALIASES = {"CONFIG_GHCI_MINOR": "GHCI_MINOR"}

# Names that were options and had no effect.  A configuration that still has
# one is read and the line ignored.
REMOVED = (
    "CONFIG_TU_ENABLE_FP_FILTER",
    "CONFIG_TU_ENABLE_MSHR",
    "CONFIG_FMT_ENABLE_FP16",
    "CONFIG_FMT_ENABLE_FP32",
    "CONFIG_ROP_FAST_CLEAR",
    "CONFIG_ENABLE_BDA",
    "CONFIG_ENABLE_DRAW_INDIRECT_COUNT",
    "CONFIG_ENABLE_TERMINATE_INVOCATION",
    "CONFIG_ENABLE_DEMOTE_HELPER",
    "CONFIG_ENABLE_SUBGROUP_SIZE_CONTROL",
    "CONFIG_VF_CACHE_LINES",
)

# Names of the build that start with CONFIG_ and are not options.
NOT_OPTIONS = (
    "CONFIG_FILE",
    "CONFIG_TEMPLATE",
    "CONFIG_MK_SRC",
    "CONFIG_MODE",
    "CONFIG_VOLTAGE",
    "CONFIG_VH",
)


def _known(check, note, **fields):
    entry = {"check": check, "note": note}
    entry.update(fields)
    return entry


# Differences between the sources that are there now.  mk/check-options.py
# passes them and fails when one is no longer found, so that it is removed here.
KNOWN = [
    # Values and combinations that the configurations of the tree have.
    _known("value", "atg_mc_l2 has 4 and 16 ways only",
           key="CONFIG_MC_L2_WAYS", value="2"),
    _known("value", "the ASIC configurations name a board the Makefile does "
           "not build", key="TARGET_PRESET", value="kc705"),
    _known("needs", "trilinear filtering without mipmaps reports no capability",
           key="CONFIG_TU_ENABLE_TRILINEAR", on="CONFIG_TU_ENABLE_MIPMAP"),
    _known("needs", "the protection table is unused with the page table walker",
           key="CONFIG_MC_ENABLE_PROT", on="CONFIG_CP_AUTONOMOUS_MMU"),
    # RTL.
    _known("reader", "no RTL reads the macro", key="CONFIG_ROP_STENCIL"),
    _known("rtl", "the XCKU5P board top fixes CPOLY, nearest and one-tap, so "
           "the configuration cannot select them", name="xcku5p-fixed"),
    _known("rtl", "the anisotropic unit gets no request", name="aniso-tied"),
    _known("rtl", "the scan never culls with the Hi-Z table", name="hiz-tied"),
    # Capability bits.
    _known("cap-missing", "the specification defines it; no tree and no C "
           "header names it", word=18, bit=27),
    _known("cap-missing", "the specification defines it; no tree and no C "
           "header names it", word=18, bit=28),
    _known("cap-missing", "the specification defines it; no tree and no C "
           "header names it", word=18, bit=29),
    _known("cap-missing", "the specification defines it; no tree and no C "
           "header names it", word=18, bit=30),
    # spec/atg3.md section 2: the display rows describe circuits that do not
    # exist yet.
    _known("spec-param", "the trees take DC_FIXED_VGA from the board and "
           "have no DC_MODE", key="CONFIG_DC_MODE"),
    _known("spec-default", "only the XCKU5P board sets a fixed mode",
           key="CONFIG_DC_MODE"),
    _known("spec-macro", "the trees read CFG_DC_ENABLE_CURSOR",
           key="CONFIG_DC_CURSOR"),
    _known("spec-param", "the trees have DC_HAS_CURSOR, not DC_CURSOR",
           key="CONFIG_DC_CURSOR"),
    _known("spec-default", "no tree has the 1BIT cursor",
           key="CONFIG_DC_CURSOR"),
    _known("spec-default", "no tree has the underlay lane",
           key="CONFIG_DC_LANES"),
]


class ConfigError(Exception):
    pass


# ------------------------------------------------------------------ values

def default_of(entry, values):
    """The value of an option that a configuration does not name."""
    if entry["follows"]:
        source, match, then, other = entry["follows"]
        sources = source if isinstance(source, tuple) else (source,)
        have = "-".join(values.get(name, "") for name in sources)
        return then if have == match else other
    return entry["default"]


def ghci_minor(values):
    ms4 = (values["CONFIG_RX_ENABLE_MSAA"] == "1"
           and values["CONFIG_RX_MSAA_SAMPLES"] == "4")
    for key in MINOR_KEYS:
        if values[key] != "1" and (key != "CONFIG_ENABLE_DS_RESOLVE" or ms4):
            return "0"
    return "1"


def effective(explicit):
    """Every option's value from the values a configuration names."""
    values = {}
    for entry in OPTIONS:
        key = entry["key"]
        if entry["type"] == "derived":
            continue
        values[key] = explicit.get(key, default_of(entry, values))
    values["GHCI_MINOR"] = ghci_minor(values)
    return values


def is_offered(entry):
    """Whether the menu and --set present the option."""
    return entry["kind"] in ("user", "size", "build", "derived")


def value_error(entry, value, values):
    """Why `value` is not one of the option's values, or None."""
    key = entry["key"]
    if entry["type"] == "int":
        low, high = entry["range"]
        if not re.fullmatch(r"[0-9]+", value) or not low <= int(value) <= high:
            return "%s = %s: the value is %d to %d" % (key, value, low, high)
    elif value not in entry["choices"]:
        return "%s = %s: the values are %s" % (key, value,
                                               ", ".join(entry["choices"]))
    if entry["trees"] is not None and not entry["trees"] and value != "0":
        return "%s = %s: no RTL tree implements it" % (key, value)
    if value in entry["unimplemented"]:
        return "%s = %s: there is no implementation yet" % (key, value)
    if entry["lock"] and value != default_of(entry, values):
        return "%s = %s: fixed at %s, %s" % (key, value,
                                             default_of(entry, values),
                                             entry["lock"])
    return None


def _needed_now(entry, value, when):
    if when is None:
        return value != entry["off"]
    return value in when


def _need_text(dep, want, values):
    text = "%s = %s (now %s)" % (dep, want, values[dep])
    if dep == "GHCI_MINOR":
        missing = [key for key in MINOR_KEYS if values[key] != "1"]
        text += ": set %s = 1" % ", ".join(missing)
    return text


def violations(values):
    """The (option, needed option, message) of every dependency not met."""
    found = []
    for entry in OPTIONS:
        if entry["type"] == "derived":
            continue
        key = entry["key"]
        for dep, want, when in entry["needs"]:
            if _needed_now(entry, values[key], when) and values[dep] != want:
                found.append((key, dep, "%s = %s needs %s" % (
                    key, values[key], _need_text(dep, want, values))))
    return found


def known_entries(check):
    return [entry for entry in KNOWN if entry["check"] == check]


def config_errors(values, used=None):
    """The errors of a complete set of values, the known ones left out.

    `used` collects the known entries that were met."""
    errors = []
    tolerated = {(e["key"], e["value"]): e for e in known_entries("value")}
    needs = {(e["key"], e["on"]): e for e in known_entries("needs")}
    for entry in OPTIONS:
        if entry["type"] == "derived":
            continue
        key = entry["key"]
        error = value_error(entry, values[key], values)
        if error is None:
            continue
        hit = tolerated.get((key, values[key]))
        if hit is None:
            errors.append(error)
        elif used is not None:
            used.append(hit)
    for key, dep, message in violations(values):
        hit = needs.get((key, dep))
        if hit is None:
            errors.append(message)
        elif used is not None:
            used.append(hit)
    return errors


def _apply(explicit, changes, before):
    """The explicit values after `changes`.  An option that cannot be chosen
    keeps following its default."""
    new = dict(explicit)
    new.update(changes)
    for entry in OPTIONS:
        key = entry["key"]
        if (entry["lock"] and key not in changes and key in new
                and new[key] == default_of(entry, before)):
            del new[key]
    return new


def change(explicit, changes):
    """Apply {key: value} to a configuration.

    Returns (new explicit values, errors).  A change is refused when a value
    cannot be chosen or when it breaks a dependency that held before, a known
    one included.  An error the configuration already has does not refuse it,
    so that the errors can be mended one by one; write_config checks all."""
    errors = []
    before = effective(explicit)
    wanted = {}
    for key, value in changes.items():
        entry = BY_KEY.get(key)
        if key in REMOVED:
            errors.append("%s: not an option (it had no effect)" % key)
        elif key in RENAMED:
            errors.append(renamed_text(key))
        elif entry is None:
            errors.append("%s: unknown option" % key)
        elif value == before.get(key):
            wanted[key] = value
        elif entry["type"] == "derived":
            errors.append("%s: computed from the other options" % key)
        elif not is_offered(entry):
            errors.append("%s: cannot be chosen (it has no effect)" % key)
        else:
            wanted[key] = value
    if errors:
        return explicit, errors
    new = _apply(explicit, wanted, before)
    after = effective(new)
    for key in changes:
        if after.get(key) != before.get(key):
            error = value_error(BY_KEY[key], after[key], after)
            if error:
                errors.append(error)
    old = {(key, dep) for key, dep, _ in violations(before)}
    errors += [message for key, dep, message in violations(after)
               if (key, dep) not in old]
    had = set(config_errors(before))
    errors += [e for e in config_errors(after)
               if e not in had and e not in errors]
    return (explicit, errors) if errors else (new, [])


def cascade(explicit, key, value):
    """Turning `key` off to `value` together with what then stops holding.

    Returns {key: value} of all the changes, the turned off options after
    `key`, or None when one of them cannot be turned off."""
    before = effective(explicit)
    old = {(k, d) for k, d, _ in violations(before)}
    changes = {key: value}
    while True:
        after = effective(_apply(explicit, changes, before))
        broken = [k for k, d, _ in violations(after)
                  if (k, d) not in old and k not in changes]
        if not broken:
            return changes
        for name in broken:
            entry = BY_KEY[name]
            if entry["lock"] or after[name] == entry["off"]:
                return None
            changes[name] = entry["off"]


# ------------------------------------------------------------------ files

_ASSIGN = re.compile(r"^([A-Za-z0-9_]+)\s*(\?=|::=|:=|=)\s*(.*)$")
_REFERENCE = re.compile(r"\$[({]([A-Za-z0-9_]+)[)}]")


def read_mk(path, root, assigned=None, seen=()):
    """Read a configuration file as make does: {name: value} in order.

    `?=` sets a name only when it has no value yet; the other assignments
    replace it; `include` is relative to the top directory."""
    assigned = {} if assigned is None else assigned
    if path in seen:
        raise ConfigError("%s includes itself" % path)
    try:
        with open(path, "r", encoding="utf-8") as stream:
            text = stream.read()
    except OSError as error:
        raise ConfigError("cannot read %s: %s" % (path, error.strerror))
    text = text.replace("\\\n", " ")
    for number, line in enumerate(text.split("\n"), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        words = line.split()
        if words[0] == "include":
            for name in words[1:]:
                target = name if os.path.isabs(name) else os.path.join(root,
                                                                       name)
                read_mk(target, root, assigned, seen + (path,))
            continue
        match = _ASSIGN.match(line)
        if not match:
            raise ConfigError("%s:%d: not an assignment: %s"
                              % (path, number, line))
        name, operator, value = match.groups()
        if operator != "?=" or name not in assigned:
            assigned[name] = value.strip()
    return assigned


def renamed_text(name):
    new, mapping = RENAMED[name]
    return "%s changed to %s (%s)" % (name, new, mapping)


def split_config(assigned):
    """(option values, other variables, unknown names, removed names)."""

    def expand(value, depth=0):
        if depth > len(assigned):
            raise ConfigError("a value refers to itself: %s" % value)
        return _REFERENCE.sub(
            lambda m: expand(assigned.get(m.group(1), ""), depth + 1), value)

    explicit, extra, unknown, removed = {}, {}, [], []
    for name, value in assigned.items():
        if name in RENAMED:
            raise ConfigError(renamed_text(name))
        entry = BY_KEY.get(name)
        if entry is not None and entry["type"] != "derived":
            explicit[name] = expand(value)
            if "$" in explicit[name]:
                raise ConfigError("%s: cannot read the value %s"
                                  % (name, value))
        elif name in REMOVED:
            removed.append(name)
        elif name.startswith("CONFIG_") or name in BY_KEY:
            unknown.append(name)
        else:
            extra[name] = value
    return explicit, extra, unknown, removed


def load(root, path=None):
    """The configuration of `path`; config.mk or else the defaults if None."""
    if path is None:
        path = os.path.join(root, CONFIG_FILE)
        if not os.path.exists(path):
            return {}, {}, [], []
    return split_config(read_mk(path, root))


def config_text(explicit, extra, title):
    """A configuration file naming every option, in the table's order."""
    values = effective(explicit)
    lines = ["# %s" % title,
             "# Written by mk/menuconfig.py; `make menuconfig` changes it.", ""]
    section = None
    titles = dict(SECTIONS)
    for entry in OPTIONS:
        if entry["type"] == "derived" or entry["spec_only"]:
            continue
        if entry["section"] != section:
            if section is not None:
                lines.append("")
            section = entry["section"]
            lines.append("# %s" % titles[section])
        lines.append("%-36s = %s" % (entry["key"], values[entry["key"]]))
    if extra:
        lines += ["", "# Other settings"]
        lines += ["%-36s = %s" % item for item in extra.items()]
    return "\n".join(lines) + "\n"


def write_config(path, explicit, extra, title):
    """Check the values and write them to `path`."""
    errors = config_errors(effective(explicit))
    if errors:
        raise ConfigError("\n".join(errors))
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(config_text(explicit, extra, title))


def _wrap(text, width):
    line = ""
    for word in text.split():
        if line and len(line) + 1 + len(word) > width:
            yield line
            line = word
        else:
            line = line + " " + word if line else word
    if line:
        yield line


def follow_expression(entry):
    """The default of `follows` as make writes it."""
    source, match, then, other = entry["follows"]
    sources = source if isinstance(source, tuple) else (source,)
    if (match, then, other) == ("1", "1", "0") and len(sources) == 1:
        return "$(%s)" % source
    have = "-".join("$(%s)" % name for name in sources)
    return "$(if $(filter %s,%s),%s,%s)" % (match, have, then, other)


def template_text():
    """config.mk.template."""
    bar = "# " + "=" * 78
    lines = [
        bar,
        "# Lumiere GPU Build Configuration Template",
        "# Copyright (C) 2026 Awe Morris",
        "# SPDX-License-Identifier: Zlib",
        bar,
        "# Generated from mk/options.py by "
        "`python3 mk/options.py --write-template`;",
        "# edit the table, not this file.",
        "#",
        "# Copy this file to `config.mk` and change it for your board and FPGA",
        "# budget, or use `make menuconfig`.  `include/atg_config.vh` is "
        "generated",
        "# from `config.mk`, or from the configuration named with `CFG=`; it "
        "is",
        "# never generated from this file.  A commented line shows a default "
        "that",
        "# follows another option.",
        bar,
    ]
    section = None
    titles = dict(SECTIONS)
    for entry in OPTIONS:
        if entry["type"] == "derived" or entry["spec_only"]:
            continue
        if entry["section"] != section:
            section = entry["section"]
            lines += ["", "# " + "-" * 78, "# %s" % titles[section],
                      "# " + "-" * 78]
        text = "%s: %s" % (entry["key"], entry["help"])
        if entry["type"] == "int":
            text += "  Values: %d to %d." % entry["range"]
        elif entry["type"] == "choice":
            text += "  Values: %s." % ", ".join(entry["choices"])
        elif entry["trees"] is not None and not entry["trees"]:
            text += "  No RTL tree implements 1."
        if entry["unimplemented"]:
            text += "  No implementation yet: %s." % ", ".join(
                entry["unimplemented"])
        lines.append("")
        wrapped = list(_wrap(text, 76))
        lines.append("# " + wrapped[0])
        lines += ["#   " + more for more in wrapped[1:]]
        if entry["follows"]:
            lines.append("# %-34s ?= %s" % (entry["key"],
                                            follow_expression(entry)))
        else:
            lines.append("%-36s ?= %s" % (entry["key"], entry["default"]))
    return "\n".join(lines) + "\n"


def main(argv):
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if argv != ["--write-template"]:
        print("usage: options.py --write-template", file=sys.stderr)
        return 2
    path = os.path.join(root, TEMPLATE_FILE)
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(template_text())
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
