# ==============================================================================
# Preset: atg3-gfx-vk10-fpga-xcku5p (XCKU5P FPGA, Flat Crossbar, NSU=1, Graphics)
# ==============================================================================

TARGET_PRESET                  = xcku5p
CONFIG_TARGET_PLATFORM         = fpga
CONFIG_USE_NOC_FABRIC          = 0
CONFIG_NSU                     = 1

# Functional Blocks (Minimal 3D graphics, the display and the BLT)
CONFIG_HAS_VF                  = 1
CONFIG_HAS_RX                  = 1
CONFIG_HAS_TU                  = 1
CONFIG_HAS_ROP                 = 1
CONFIG_HAS_DISP                = 1
CONFIG_HAS_BLT                 = 1

# 1. Shader Unit (SU)
CONFIG_SU_NPHYS                = 4
CONFIG_SU_NWARPS               = 2
CONFIG_SU_NREGS                = 32
CONFIG_SU_ENABLE_FP16          = 0
CONFIG_SU_ENABLE_SUBGROUP      = 0
# SFU=0 は debug 用（仕様外; GHCI は SFU 必須）
CONFIG_SU_ENABLE_SFU           = 1
CONFIG_SU_LDS_KB               = 1
CONFIG_SU_ENABLE_MESH          = 0

# 2. Rasterizer (RX)
CONFIG_RX_ENABLE_MSAA          = 0
CONFIG_RX_MSAA_SAMPLES         = 1
CONFIG_RX_ENABLE_EARLY_Z       = 0
CONFIG_RX_COARSE_SCAN          = 0
CONFIG_RX_ENABLE_CPOLY         = 0

# 3. Texture Unit (TU)
CONFIG_TU_ENABLE_BC            = 0
CONFIG_TU_ENABLE_BC6H          = 0
CONFIG_TU_ENABLE_BC7           = 0
CONFIG_TU_ENABLE_ETC2          = 0
CONFIG_TU_ENABLE_ANISO         = 0
CONFIG_TU_ENABLE_SEAMLESS_CUBE = 0
CONFIG_TU_ENABLE_ARRAY         = 0
CONFIG_TU_ENABLE_TRILINEAR     = 0
CONFIG_TU_ENABLE_BILINEAR      = 0
CONFIG_TU_ENABLE_MIPMAP        = 0
CONFIG_TU_ENABLE_3D_CUBE       = 0
CONFIG_TU_L1_BANKS             = 4
CONFIG_TU_ENABLE_FFILT         = 0
CONFIG_TU_L1_CACHE_KB          = 2

# 4. Render Output Backend (ROP) & Formats
CONFIG_FMT_ENABLE_SRGB         = 1
CONFIG_FMT_ENABLE_RGB565       = 0
CONFIG_FMT_ENABLE_DEPTH24_S8   = 1
CONFIG_FMT_ENABLE_DEPTH32F     = 0
CONFIG_FMT_ENABLE_DEPTH16      = 0
CONFIG_ROP_ENABLE_FBLEND       = 0
CONFIG_ROP_ENABLE_PACK         = 0
CONFIG_ROP_DUAL_SOURCE         = 0
CONFIG_ROP_ENABLE_LOGICOP      = 0
CONFIG_BLT_ENABLE_SCALE        = 0
CONFIG_BLT_ENABLE_BLEND        = 0
CONFIG_BLT_ENABLE_TILE         = 0
CONFIG_ROP_MRT_COUNT           = 1

# 5. Command Processor (CP) & Memory Hierarchy
CONFIG_GPU_VA_BITS             = 30
CONFIG_HOST_PA_BITS            = 40
CONFIG_CP_AUTONOMOUS_MMU       = 0
CONFIG_CP_USE_RV32_CORE        = 1
CONFIG_MC_ENABLE_PROT          = 0
CONFIG_MC_L2_CACHE_KB          = 0
CONFIG_MC_L2_WAYS              = 2
CONFIG_VF_CACHE_LINES          = 2
CONFIG_DC_NUM                  = 1
CONFIG_DC_MODE                 = FIXED_640x480
CONFIG_DC_CURSOR               = NONE
CONFIG_DC_LANES                = 0
CONFIG_DC_LANE_BLEND           = NONE
CONFIG_DC_LANE_STRETCH         = 0

# 6. Board
# CONFIG_BOARD_LOCAL_DRAM: 1 attaches the board's local DRAM (XCKU5P: DDR4 via
# the MIG) as local VRAM; 0 leaves it out (no local memory, host memory only).
CONFIG_BOARD_LOCAL_DRAM        = 1
