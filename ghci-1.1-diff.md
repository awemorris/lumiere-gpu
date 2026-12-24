# GHCI 1.0 (`ghci-v001.md`) -> GHCI 1.1 (`ghci-v003.md`) 仕様差分一覧（Vulkan 1.3 準拠対応）

本ドキュメントは [ghci-v001.md](ghci-v001.md)（GHCI 1.0）から [ghci-v003.md](ghci-v003.md)（GHCI 1.1、Vulkan 1.3 準拠）への仕様変更点・追加要件・互換性整理を記録する。

---

## 1. Vulkan 1.3 準拠に向けたギャップ分析サマリー

### 1.1 Vulkan 1.3 必須（Mandatory）要件のギャップ

| 項目 | GHCI 1.0 (`ghci-v001.md`) の現状 | GHCI 1.1 (`ghci-v003.md`) での変更方針 |
| :--- | :--- | :--- |
| **Extended Dynamic State 1 & 2** (`VK_EXT_extended_dynamic_state{,2}`) | `CMD_SET_DYNAMIC_STATE` (`0x26`, §7.3) が Depth Bias / Blend Constants / Stencil Mask・Ref / Line Width / Blend Attachment / Border Color のみ対応。Cull/FrontFace/Topology/Depth・Stencil Enable・Op/RasterizerDiscard/PrimitiveRestart は `GhciPipelineState` 固定、`depthBoundsTestEnable` なし、単一 Viewport/Scissor のみ。 | `CMD_SET_DYNAMIC_STATE` (`0x26`) を拡張し、Extended Dynamic State 1/2 全状態および複数 Viewport/Scissor・`depthBoundsTestEnable`・Vertex Buffer Stride 動的設定に対応。 |
| **`vkCmdDispatchBase` (1.1 Core)** | `CMD_DISPATCH` (`0x30`) は `group_count_x/y/z` のみ（ベースオフセットなし）。 | `CMD_DISPATCH_BASE`（または `CMD_DISPATCH` 拡張）を追加し、`base_group_x/y/z` をハードウェア/CP でサポート。 |
| **Subgroup Basic (`BASIC_BIT`, 1.1+)** | `subgroupSize = 32` 固定、`shfl`/`vote`/`ballot` は `CAP_SUBGROUP` (`EXT_CAP_FEATURE[29]`) ゲート。 | `SUBGROUP_BASIC` を GHCI 1.1 必須（最低要件）として明確化し、GSI1/CP の扱いを規定。 |
| **Format Feature Flags 2 & 必須フォーマット** | `CMD_QUERY_CAPS` Word `32+id` が 32-bit。必須フォーマット 0 個。`OPTIMAL.STORAGE_IMAGE` / `OPTIMAL.STORAGE_IMAGE_ATOMIC` / `UNIFORM_TEXEL_BUFFER` が常に 0。 | `FMT2`（64-bit `VkFormatFeatureFlags2` 相当）照会領域と Vulkan 1.3 必須フォーマット群、および `OPTIMAL.STORAGE_IMAGE` / `UNIFORM_TEXEL_BUFFER` サポートを定義。 |
| **RenderPass2 & Depth/Stencil Resolve** | `GhciRenderPassDesc` (192B) にカラー 0 用 `resolve` スロットのみ（D/S 専用スロットなし、`CMD_RESOLVE_IMAGE` `0x44` は D/S 対応）。 | `GhciRenderPassDesc` 拡張（または `CMD_BEGIN_RENDER_PASS2`）で Depth/Stencil Resolve 記述に対応。 |
| **Timeline Semaphores / Copy Commands 2 / Maintenance 1–3** | 64-bit `CMD_FENCE`/`CMD_WAIT_FENCE` で基本対応済み。`CAP_BLT == 1` が前提。`tess_state` に Domain Origin 明示ビットなし。 | `CAP_BLT == 1` を Vulkan 1.3 準拠プロファイル必須要件とし、`tess_state` の Domain Origin ビット等を補完。 |

### 1.2 Vulkan 1.3 オプション（Optional）要件の整理

- **Dynamic Rendering**: `CMD_BEGIN_RENDER_PASS` + `GhciRenderPassDesc` で概念対応済み。`layers > 1` 制約の緩和（§1.3 参照）。
- **Synchronization2**: `CMD_BARRIER` (`0x31`) の 32-bit ステージ/キャッシュマスクから 64-bit ステージ/アクセスマスク（`CMD_BARRIER2` 等）への拡張余地を定義。
- **Descriptor Indexing**: `.idx` 動的インデックスは対応済み。`CAP_NON_UNIFORM_TEX_IDX`（Word 26[20]）をオプション Feature Bit として有効化可能に整理。
- **Buffer Device Address / Shader Float16 / DrawIndirectCount / MirrorClampToEdge / SeparateDepthStencilLayouts / TerminateInvocation**: 既存機能・Feature Bit を Vulkan 1.3 プロパティ/フィーチャ対応表として明記。
- **GSI1 / HW オプション機能群**: 8/16-bit Storage・Int8・Int64 Atomic・Integer Dot Product・ASTC LDR/HDR・Sampler Minmax・Y'CbCr・Inline Uniform Block・ZeroInit Workgroup・Subgroup Size Control・Multiview・Protected Memory・Vulkan Memory Model の全 13 オプション機能群（Word 18`[10..23]` + Word 4`[8]` の 15 能力ビット）について、エンコーディング（能力ビット、コマンド/デスクリプタフィールド、`GhciFormat` ID、GSI1 ISA/ビルトイン、MMU/`PROT` 保護規則）および `0`（非対応）時のフォールバック/フォールト規則を完全規定。

### 1.3 Vulkan 1.0 → 1.3 での上限（Limits）変化とギャップ

| Limit / Property | Vulkan 1.3 Min-Max | `ghci-v001.md` (1.0) | GHCI 1.1 (`ghci-v003.md`) での方針 |
| :--- | :--- | :--- | :--- |
| `maxFramebufferLayers` | `>= 256` | `1` 固定（§8.4） | `layers` フィールドの 256 以上サポート（Layered Rendering） |
| `maxPerStageDescriptorStorageImages` | `>= 4` | `OPTIMAL = 0`（`LINEAR` のみ） | `OPTIMAL.STORAGE_IMAGE` 対応 |
| `maxColorAttachments` | `>= 4` | `MAX_MRT` (`1..8`) | Vulkan 1.3 プロファイルで `MAX_MRT >= 4` 必須 |
| `maxComputeSharedMemorySize` | `>= 16 KiB` | `CAP_LDS_SIZE_KB * 1024` | Vulkan 1.3 プロファイルで `CAP_LDS_SIZE_KB >= 16` 必須 |
| `maxPerSetDescriptors` (1.1) | `>= 1,024` | `8,192` | 適合（超過） |
| `maxBufferSize` (1.3 Maint4) | `>= 1 GiB` (`2^30`) | 最大 `4 GiB - 1` | 適合（`min(2^32 - 1, largest mappable range) >= 2^30`；`CAP_VK13_PROFILE` で `VA_BITS >= 32` 必須） |
| `maxTimelineSemaphoreValueDifference` (1.2) | `>= 2^31 - 1` | `2^63 - 1` | 適合（超過） |
| `maxMemoryAllocationSize` (1.1) / `subgroupSize` (1.1) | `>= 1 GiB` / `>= 1` | `1 GiB..1 TiB` / `32` | 適合 |

---

## 2. `ghci-v001.md` → `ghci-v003.md` 詳細変更ログ

本セクションは `ghci-v001.md`（GHCI 1.0、`0x00010000`）と `ghci-v003.md`（GHCI 1.1、`0x00010001`；`v003` はドキュメント番号のみ）間の全変更点をセクション別・バイナリオフセット/ビット単位で記録する。GHCI 1.1 は GHCI 1.0 に対するバイナリ上位互換であり、新規フラグ・拡張フィールドをすべて `0` とした場合に原則として GHCI 1.0 と同一の挙動を保証する（§16.1 に明記された厳格化例外：`dimension == 3 && ARRAY == 1`、`TILED == 1` の非 2B/4B・ブロック形式、`CMD_COPY_IMAGE` `tiled == 1` の非 2B/4B・ブロック形式、`CMD_BEGIN_RENDER_PASS` のゼロ/範囲外 `render_area`、アタッチメント/resolve 先 `row_pitch_bytes` 下限・アラインメント、§7.2 レンダーパススコープ違反、`CMD_DISPATCH` カウント `> 65535`、および `CMD_VM_MAP`/`CMD_VM_UNMAP` の 64-bit オーバーフロー・`phys + size_bytes > 2^PA_BITS`・`CMD_VM_UNMAP` 範囲検査の `INVALID_OP` 化、ならびに GHCI 1.0 ドライバが attach 不可とするフラット物理ディスクリート構成 `CAP_MMU == 0 && CAP_PROT == 0 && MEM_VRAM_SIZE != 0` を除く）。

### 2.1 ヘッダ・バージョン・ステータス（§1, §3.1, §14, §15.2, Appendix A）
- **仕様リビジョン & `GHCI_VERSION`（MMIO `0x004`）**:
  - `GHCI_VERSION` を `0x00010001`（major `1`, minor `1`）へ更新（GHCI 1.0 は `0x00010000`）。
  - PCIe Vendor-Specific Capability `0x09`（§15.2、`+0x08..+0x0B` `ghci_version`）を `0x00010001` に更新（汎用ドライバは `(ghci_version >> 16) == 1` で互換判定）。
  - §1.4 ステータス表に新規コマンド `0x2F` (`CMD_DISPATCH_BASE`)・`0x38` (`CMD_BARRIER2`)、256B `GhciRenderPassDescExt`、GSI1 `SUBGROUP_BASIC` 必須化、§16 Vulkan 1.3 コンプライアンスプロファイルを追加。
  - Appendix A 初期化手順に minor version 確認および `CMD_QUERY_CAPS` Block Format Version 2（`FMT2` テーブルサイズ計算）を反映。

### 2.2 Capability Block & `FMT2` 拡張（§3.2.2, §3.2.5, §4）
- **Word 1 (`GHCI_CAP_WORD_BLOCK_INFO`)**:
  - `[15:0]` Block format version を GHCI 1.1 では `2`（GHCI 1.0 は `1`）に拡張。
  - `[31:16]` `CAP_DWORDS`: バージョン 2（`FMT2_FIRST_REG != 0`）では `FMT2_FIRST_REG + 2 * FMT_COUNT`（標準 `FMT_COUNT = 160` のとき `FMT2_FIRST_REG = 192`、`CAP_DWORDS = 512` = 2048B；最大 `FMT_COUNT = 255` のときパディング Word `287 = 0`、`FMT2_FIRST_REG = 288`、`CAP_DWORDS = 798` = 3192B → 64B 切り上げ 3200B）。
- **Word 3 (`GHCI_CAP_WORD_EXT_CAP_FEATURE`)**:
  - `[19:16] MAX_MRT`: `CAP_VK13_PROFILE == 1` で `>= 4` を必須化。
  - `[27:20] CAP_LDS_SIZE_KB`: `CAP_VK13_PROFILE == 1` で `>= 16`（16 KiB）を必須化。
  - `[29] CAP_SUBGROUP`: オプション拡張サブグループ命令（`shfl`/`vote.*`/`ballot`）ゲートであることを明確化し、`SUBGROUP_BASIC` は GHCI 1.1 の `NUM_SU > 0` 全実装で必須と規定（§12.1, §12.2, §12.5）。
- **Word 4 (`GHCI_CAP_WORD_EXT_CAP_FMT0`)**:
  - `[8] CAP_ASTC`: ASTC LDR (`GhciFormat` `0xA0..0xBB`) ハードウェアデコーダ能力ビット（`0` 時は `FMT[0xA0..0xBB] == 0` かつ使用時 `INVALID_OP`）。
- **Word 15 (`GHCI_CAP_WORD_FMT_LIMITS`)**:
  - `[3:0]` `MAX_COLOR_ATTACHMENTS`（`1..8`、`CAP_VK13_PROFILE == 1` では `>= 4`）。
  - `[7:4]` `MAX_VIEWPORTS_M1`（新規、`MAX_VIEWPORTS = raw + 1`、`1..16`；GHCI 1.0 では `0` → `1` 互換）。
  - `[15:8]` Reserved (`0`)。
  - `[31:16]` `FMT2_FIRST_REG`（新規、64-bit `FMT2` テーブルの開始偶数 dword インデックス `32 + ((FMT_COUNT + 1) & ~1)`；GHCI 1.0 では `0`）。
- **Word 5 (`GHCI_CAP_WORD_RESIDENT_WARPS`)**: `[31:24]` `PC_BITS`（最大シェーダ長 `2^PC_BITS` 命令、`0` = 16-bit = 65,536 命令、全デバイスで `raw == 0 || >= 16` 必須）を追加。
- **Word 18 (`GHCI_CAP_WORD_EXT_CAP_FEATURE2`, 新規 — GHCI 1.0 では Reserved `0`)**:
  - `[0]` `CAP_VK13_PROFILE`（Vulkan 1.3 必須プロファイル準拠フラグ：`CAP_MSAA`, `CAP_ROP_PACK`, `CAP_TEX_FFILT`, `CAP_SRGB`, `CAP_FFILT_FP16`, `CAP_TU_BILINEAR`, `CAP_BLT_TILE`, `CAP_TEX_ARRAY/3D/CUBE/TRILINEAR`, `CAP_CLIP_POLY`, `CAP_SEPARATE_DS_LAYOUTS`, `CAP_MULTIVIEW`, 少なくとも 1 つの圧縮テクスチャ群 `CAP_BC == 0x7F || CAP_ETC2 != 0 || CAP_ASTC != 0` で `SAMPLED | FILTER_LINEAR` [BC 時は 3D `0x80..0x8F` 必須], `VA_BITS >= 32`, `RESIDENT_WARPS / NUM_SU >= 4`, `MAX_MIP_LEVELS >= 13` かつ `>= floor(log2(max(MAX_TEX_EXTENT, MAX_TEX_DEPTH_3D))) + 1`, `MAX_ARRAY_LAYERS_M1 >= 255`, `MAX_TEX_EXTENT >= 4096`, `MAX_TEX_DEPTH_3D >= 256`, `MAX_FB_LAYERS >= 256`, `MAX_MRT >= 4`, `CAP_LDS_SIZE_KB >= 16` 等を包含）
  - `[1]` `CAP_SYNC2`（`CMD_BARRIER2` `0x38` 対応）
  - `[2]` `CAP_DEPTH_BOUNDS`（`CMD_SET_DYNAMIC_STATE` `0x05` `depth_bounds_test_enable = 1` 対応）
  - `[3]` `CAP_DYNAMIC_RENDERING`（`rp_flags[1]`、`0` で `rp_flags[1] == 1` は `KICK_ABSENT`；実行セマンティクスは `rp_flags[1] == 0` と同一のためドライバで常時エミュレート可能）
  - `[4]` `CAP_BUFFER_DEVICE_ADDRESS`（`.a64` 64-bit アドレッシング、`NUM_SU > 0 && VA_BITS > 32`；`VA_BITS <= 32` 時は 32-bit 短縮形 `lw`/`sw` でコンパイラ対応）
  - `[5]` `CAP_DRAW_INDIRECT_COUNT`（`CMD_DRAW_INDIRECT` `0x29` 8-dw カウントバッファ形式；全 GHCI 1.1+ で `== CAP_INDIRECT_DRAW` 必須）
  - `[6]` `CAP_MIRROR_CLAMP_TO_EDGE`（サンプラ `address_mode == 4`；全 GHCI 1.1+ かつ `NUM_SU > 0` で `1` 必須）
  - `[7]` `CAP_SEPARATE_DS_LAYOUTS`（ROP のアスペクト別書込抑止・片側アスペクト同時サンプル保証；全 GHCI 1.1+ かつ `NUM_SU > 0` で `1` 必須）
  - `[8]` `CAP_SHADER_TERMINATE_INVOCATION`、`[9]` `CAP_SHADER_DEMOTE_HELPER`（`NUM_SU > 0` の GHCI 1.1 で `1` 必須）
  - **Active オプション（実装可能、`1` / `0` 両対応）**:
    - `[10]` `CAP_STORAGE_16BIT`（16-bit グローバル/LDS `lh`/`lhu`/`sh`/`ldsh`/`ldshu`/`stsh`）
    - `[11]` `CAP_STORAGE_8BIT`（8-bit グローバル/LDS `lb`/`lbu`/`sb`/`ldsb`/`ldsbu`/`stsb`）
    - `[12]` `CAP_SHADER_INT8`（`custom-2` `iadd4`..`umax4`/`icmp4`/`sext.b`/`zext.b`/`packb4`）
    - `[13]` `CAP_SHADER_INT64_ATOMIC`（`custom-0` `funct3 = 2..3` `fmt = 01` `atom64`/`atoms64`）
    - `[14]` `CAP_SHADER_INT_DOT_PRODUCT`（`custom-2` `funct3 = 3` `fmt = 01` `sdot4`..`sudot2` + `sat`）
    - `[15]` `CAP_ASTC_HDR`（ASTC HDR `0xC0..0xCD` `SFLOAT_BLK`、要 `CAP_ASTC == 1`）
    - `[16]` `CAP_SAMPLER_MINMAX`（`GhciSamplerDescriptor.flags[2:1]` `reduction_mode` + `FMT2[34]`/`[46]`）
    - `[17]` `CAP_SAMPLER_YCBCR`（`0xD0..0xD5` + `CMD_SET_DYNAMIC_STATE` `0x17` + `GhciYcbcrConversionDesc` + `FMT2[38..41]`/`[50..53]`）
    - `[18]` `CAP_INLINE_UNIFORM_BLOCK`（`CMD_LOAD_CONST` `flags[0]` 最大 64 dw / 256B + `GhciBufferDescriptor.flags[2]` `INLINE_CONST`）
    - `[19]` `CAP_ZERO_INIT_WORKGROUP_MEM`
    - `[20]` `CAP_MULTIVIEW`（`GhciRenderPassDescExt.view_mask` + GSI1 オペランド `126` `view_idx`）
    - `[21]` `CAP_PROTECTED_MEMORY`（`CMD_SESSION_OPEN` `flags[0]` + `CMD_VM_MAP` `flags[5]` + MMU/`PROT` 単方向隔離）
    - `[22]` `CAP_VULKAN_MEMORY_MODEL`（`fence` `imm[7:3]` + `.acq`/`.rel`/`.acq_rel`）
    - `[23]` `CAP_SUBGROUP_SIZE_CONTROL`（`NUM_SU > 0` の GHCI 1.1 で `1` 必須）
    - `[24]` `CAP_DISP_PROTECTED`（Display Controller の `PROTECTED` ページスキャンアウト許可；`CAP_DISP == 1 && CAP_PROTECTED_MEMORY == 1` が前提；`0` 時はフリップ取得時に `base` ページを検査し `PROTECTED` なら `CMD_FLIP` キャンセル + 単一 `DISP_ERROR(5)` イベント、その他スキャンアウト/カーソル読取時は黒出力 + `SCANOUT_READ(1)`）
  - `[31:25]` Reserved (`0`)。
- **Word 26 (`GHCI_CAP_WORD_DESC_LIMITS`)**:
  - `[20] CAP_NON_UNIFORM_TEX_IDX`: GHCI 1.1 オプション能力ビットとして有効化（`1` = `EXEC` レーン間で非均一な `.idx` 動的インデックスに対応）。
- **Word 31 (`GHCI_CAP_WORD_TEX_LIMITS_3D`)**:
  - `[27:16] MAX_FB_LAYERS_M1`（新規、`MAX_FB_LAYERS = raw + 1`、`1..4096`；GHCI 1.0 では `0` → `1` 互換；`CAP_VK13_PROFILE == 1` では `>= 255` すなわち 256 レイヤ以上必須かつ `<= MAX_ARRAY_LAYERS_M1`）。
  - `[31:28]` Reserved (`0`)。
- **32-bit `FMT[id]`（Words `32 .. 32 + FMT_COUNT - 1`）**:
  - `OPTIMAL.STORAGE_IMAGE` (`[8]`)、`OPTIMAL.STORAGE_IMAGE_ATOMIC` (`[5]`)、`BUFFER.UNIFORM_TEXEL_BUFFER` (`[18]`) を GHCI 1.1 で有効化（GHCI 1.0 の常時 `0` 制約を解除）。
  - **Storage Image リニア裏打ち & `LINEAR >= OPTIMAL` 規則**: レンダーパスアタッチメント・リゾルブ先・ストレージ画像・スキャンアウト元は常に `TILED == 0` リニアレイアウトであるため、全フォーマットについて無条件で `LINEAR >= OPTIMAL`（`FMT` および `FMT2`）を必須規定。
- **64-bit `FMT2[id]`（Words `FMT2_FIRST_REG .. FMT2_FIRST_REG + 2*FMT_COUNT - 1`, 新規）**:
  - 各フォーマット 2 dword（8B リトルエンディアン、`FMT2[id][31:0] == FMT[id]` を保証）。
  - `[43:32]` OPTIMAL 拡張（`[32]` `OPT_TRANSFER_SRC`, `[33]` `OPT_TRANSFER_DST`, `[34]` `OPT_SAMPLED_FILTER_MINMAX`, `[35]` `OPT_SAMPLED_DEPTH_COMPARE`, `[36]` `OPT_STORAGE_READ_WITHOUT_FORMAT`, `[37]` `OPT_STORAGE_WRITE_WITHOUT_FORMAT`, `[38..41]` Y'CbCr/Disjoint, `[43:42]` Reserved `0`）。
  - `[55:44]` LINEAR 拡張（`[43:32]` の 12-bit 左シフト版）。
  - `[59:56]` BUFFER 拡張（`[56]` `BUF_STORAGE_READ_WITHOUT_FORMAT`, `[57]` `BUF_STORAGE_WRITE_WITHOUT_FORMAT`, `[59:58]` Reserved `0`）。
  - `[63:60]` Reserved (`0`)。

### 2.3 コマンドセット・実行制御拡張（§3.3, §6.0, §7.1–§7.4, §10, §11.2, §11.5）
- **可変長パケット規則（§7.1）**: `0x24` (`CMD_SET_VIEWPORT`) と `0x25` (`CMD_SET_SCISSOR`) を可変長オペコード一覧へ追加。
- **既存コマンドの GHCI 1.1 記述更新**:
  - `CMD_QUERY_CAPS` (`0x15`): Block Format Version 2 の `CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT` 計算式を反映。
  - `CMD_BIND_PIPELINE` (`0x20`): `ACTIVE_COMPUTE_PSO` の利用対象を `CMD_DISPATCH*`（`CMD_DISPATCH`, `CMD_DISPATCH_BASE`, `CMD_DISPATCH_INDIRECT`）へ更新。
  - `CMD_BIND_DESCRIPTOR_TABLE` (`0x23`), `CMD_COPY_BUFFER` (`0x40`), §8.4, §11.5/§11.5.1: キャッシュ無効化・非同期コピー同期の参照先に `CMD_BARRIER2` (`0x38`) を追加。
  - `CMD_BEGIN_RENDER_PASS` (`0x2B`): 192B `GhciRenderPassDesc` / 256B `GhciRenderPassDescExt`（`rp_flags[0] == 1`）参照を明記。
  - `CMD_DISPATCH` (`0x30`): `CMD_DISPATCH_BASE` の `base_group_x/y/z = 0` 等価形式であることを明記。
- **`CMD_SET_VIEWPORT` (`0x24`, `1+6N` dw) & `CMD_SET_SCISSOR` (`0x25`, `1+4N` dw)**:
  - `header.flags` (`hdr[31:16]`、GHCI 1.0 では `0`) を拡張: `[3:0]` `first_viewport`/`first_scissor`、`[7:4]` `count_m1` (`count = 1..16`)、`[8]` `SET_COUNT` (`vkCmdSetViewportWithCount` / `vkCmdSetScissorWithCount`、`first == 0` 必須)、`[15:9]` Reserved `0`。
  - `flags == 0` で GHCI 1.0 固定長 7 dw / 5 dw パケットとビット単位で完全一致。`first + count > MAX_VIEWPORTS` で `INVALID_OP`、`dwords != 1 + (6 or 4)*count` で `BAD_REG`。
- **`CMD_SET_DYNAMIC_STATE` (`0x26`, 固定 6 dw = 24B)**:
  - GHCI 1.0 `state_id`（`0x01..0x04`, `0x07..0x0E`, `0x10`）を完全維持したまま、Extended Dynamic State 1 & 2 用 `state_id` を追加:
    - `0x05` `GHCI_DYNAMIC_STATE_DEPTH_BOUNDS`: `min_depth_bounds` / `max_depth_bounds` + マスク付き `depth_bounds_test_enable`（`enable = 1` は `CAP_DEPTH_BOUNDS` ガード、`0` は常時許可）および ROP 比較規則（`min <= z_stored <= max` 閉区間、`min > max` / NaN で全棄却、D/S アタッチメント未バインド時は無条件パス）。
    - `0x11` `GHCI_DYNAMIC_STATE_RASTER_EXT`: `update_mask[3:0]` + `values`（`PSO.raster_state` と同一ビット位置で `cull_mode[1:0]`, `front_face[2]`, `depth_bias_enable[5]`, `rasterizer_discard_enable[14]`）。
    - `0x12` `GHCI_DYNAMIC_STATE_PRIMITIVE_EXT`: `update_mask[1:0]` + `values`（`[2:0]` 非隣接 `topology`、`[3]` `primitive_restart_enable`、`[7:4]` GS 隣接トポロジ `adj_topology` [`6..9`、`CAP_GEOMETRY_SHADER` ガード・`[2:0] == 0` 必須；`adj_topology == 0` かつテッセレーション有効時は `gs_state.input_topology` を保持し `topology == 7` 必須]）。
    - `0x13` `GHCI_DYNAMIC_STATE_DEPTH_EXT`: `update_mask[2:0]` + `values`（`PSO.depth_stencil_state` と同一ビット位置で `depth_test_enable[0]`, `depth_write_enable[1]`, `depth_compare_op[4:2]`）。
    - `0x14` `GHCI_DYNAMIC_STATE_STENCIL_EXT`: `update_mask[2:0]` + `values`（`stencil_test_enable[5]`, Front Op `[17:6]`, Back Op `[29:18]`；`CMD_BIND_PIPELINE` 時の独立 Front/Back 保持規則を規定）。グラフィックス `CMD_BIND_PIPELINE` は `PSO.dw11` を全 8 ブレンドアタッチメント（`0..7`）へ書き込むことを明記。
    - `0x15` `GHCI_DYNAMIC_STATE_VERTEX_STRIDE`: 動的頂点バッファストライド更新（`binding[3:0]`, `stride_bytes 0..4095`）。
    - `0x16` `GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_COUNT`: アクティブ Viewport/Scissor カウント単独更新（`1..MAX_VIEWPORTS`）。
    - `0x17` `GHCI_DYNAMIC_STATE_YCBCR_TABLE`: 16 エントリ × 64B `GhciYcbcrConversionDesc` テーブル（64B アライン、要 `CAP_SAMPLER_YCBCR`）。
- **`CMD_LOAD_CONST` (`0x2D`)**: `header.flags[0]` (`INLINE_UNIFORM_BLOCK`、要 `CAP_INLINE_UNIFORM_BLOCK`）で最大 64 dw（256B）のインライン転送に対応。
- **`CMD_SESSION_OPEN` (`0x12`) & `CMD_VM_MAP` (`0x10`)**: `CMD_SESSION_OPEN.flags[0]`（`GHCI_SESSION_FLAG_PROTECTED`、要 `CAP_PROTECTED_MEMORY`）および `CMD_VM_MAP.flags[5]`（`GHCI_VM_FLAG_PROTECTED`）を追加し、MMU / `PROT` 単方向隔離（非保護アクセスによる保護ページ参照は `PERM_FAULT`/`PROT_FAULT`、保護セッションから非保護/ホスト可視ページへの書込/コピーは禁止）を規定。
- **`CMD_DRAW_INDIRECT` (`0x29`)**: 8-dw カウントバッファ形式（`header.flags[1] == 1`）を `EXT_CAP_FEATURE2[5]` (`CAP_DRAW_INDIRECT_COUNT`) と対応付け、未対応時のフォールト種別を `GHCI_FAULT_KIND_KICK_ABSENT` に統一（§7.2, §7.3, §16.3）。
- **`CMD_DISPATCH_BASE` (`0x2F`, 新規, 7 dw = 28B, ガード `NUM_SU > 0`)**:
  - `base_group_x/y/z`（dw1..3）および `group_count_x/y/z`（dw4..6）。
  - GSI1 `wgx/wgy/wgz` (`106..108`) に `base_group_* + g_*`、`nwgx/nwgy/nwgz` (`115..117`) に `group_count_*` を供給（Vulkan 仕様準拠）。デコード時に全 3 軸で 64-bit 符号なし `(uint64_t)base_group_k + (uint64_t)group_count_k <= 65535` を無条件検証（別軸 `group_count == 0` 時も検証）。
  - フォールト帰属規則（§3.3）、フォールト済みセッション NOP 破棄対象（§3.3, §10）、`MMU == OFF` 拒否一覧（§6.0, §11.2）へ追加。
- **`CMD_BARRIER` (`0x31`) & `CMD_BARRIER2` (`0x38`, 新規オプション, 10 dw = 40B, ガード `CAP_SYNC2`)**:
  - `CMD_BARRIER` `flags[7]` および `CMD_BARRIER2` `cache_flags[8]` に `GHCI_BARRIER_FLAG_INVAL_L2`（L2 書き戻し後破棄）を追加（`AUTO_CACHE_OPS` で `HOST_WRITE` から導出；ディスクリートホストメモリは L2 バイパス）。
  - 64-bit `src_stage_mask`（dw1..2）、`dst_stage_mask`（dw3..4）、`src_access_mask`（dw5..6）、`dst_access_mask`（dw7..8）、`cache_flags`（dw9: `[6:0]` 明示キャッシュ操作 + `[7]` `AUTO_CACHE_OPS` + `[8]` `INVAL_L2`）。
  - `GHCI_STAGE2_*`（`0 = NONE`, `[22:0]` + `[23] HOST`、`CMD_BARRIER` 対応表付き）、`GHCI_ACCESS2_*`（`0 = NONE`, `[18:0]`、`[18] INPUT_ATTACHMENT_READ` 追加）、および `AUTO_CACHE_OPS` の規範的キャッシュ操作導出表を定義。`CAP_SYNC2 == 0` では `KICK_ABSENT`、ドライバは `CMD_BARRIER` (`0x31`) へフォールバック。Primary-Ring フォールト帰属規則（§3.3）および `MMU == OFF` 拒否一覧（§6.0, §11.2）へ `0x38` を追加し、予約将来オペコード範囲を `0x39..0x3B` へ更新。
- **`CMD_COPY_BUFFER` (`0x40`)**: `src_va`, `dst_va`, `size_bytes` はバイト粒度とし、4 バイトアラインメント制約は `FILL_PATTERN`（`dst_va`, `size_bytes`）および `CMD_FILL_BUFFER` (`0x43`) のみに適用。
- **`CMD_COPY_IMAGE` (`0x41`)**: `dword 10` に `[11:10] aspect`（`0` all, `1` depth, `2` stencil；非 0 は `D24S8`/`D32S8` 限定で片側保持）および `[13:12] samples_log2`（`0` 1x, `1` 2x, `2` 4x；`width * 2^n` 要素コピー、`tiled == 0` 必須）を追加し、サイズ互換フォーマットを規定（`tiled == 1` は非ブロック 2B/4B 限定で違反時は `INVALID_OP`）。
- **セキュアなセッション切替・レンダーパス・フォールト規則・リセット・ディスプレイ（§5, §7.1–§7.3, §10, §11.2, §11.5–§11.6, §13.2–§13.3）**: デコード検査優先順位（コマンドパケット／デバイス読取構造体の全予約・MBZ フィールドを検証し沈黙無視禁止）、§7.3 の厳密なオペコード昇順配置（`0x10..0x57`）、レンダーパス/セカンダリバッファ許容表、`CMD_BIND_SESSION` の暗黙 RP クローズ（発信元クライアントセッションのみフォールト、Session 0 波及防止）+ 全先行作業ドレイン + ユニットキャッシュ無効化、フォールト済みセッションの規範的命令表（1 セッション 1 回まで報告）、フォールト対フェンス順序保証（`gpu-1.0` の非同期 HW フォールト非連動エラッタ、クライアントセッション毎の `CMD_WRITE_TIMESTAMP(flags[0]=1, BOTTOM)` + FW 実行 NOP パケット〔第 2 `CMD_WRITE_TIMESTAMP` 推奨〕 + `CMD_FENCE` 回避策、および 1 セッション複数レコード書込エラッタを含む）、ウォッチドッグ（実行中パケット単位カウント、待機時間含む、発生時バインド中セッション帰属；`gpu-1.0` のバスストール非一時停止エラッタ、ハングシェーダによるリング停止・レコード未書込エラッタ、およびドライバ側タイムアウト＋`CTRL.RESET` 要件；フォールト時実行対象コマンドの完了規則）、`CTRL.RESET` 前の `HOST_FLUSH` / `FLUSH_L2` 境界と `gpu-1.0` L2 フラッシュ非待機エラッタ（再起動後の `HOST_FLUSH` 完了規則）、アクセス種別による L2／ユニットキャッシュ常時バイパス規則（プライマリリング、`CMD_WAIT_FENCE`、スキャンアウト／カーソル、フェンス／完了／フォールトレコード、`PROT_TABLE`、およびディスクリート構成のホストメモリアクセス）、L2 バイパスアクセスと L2 キャッシュ済みアクセス間の一貫性規則（バイパス書込は L2 をスヌープ・更新しないため L2 キャッシュ対象メモリへのバイパス書込前の `FLUSH_L2`/`HOST_FLUSH` および後の Category-1 読取・書込前の `INVAL_L2`、L2 は投機先読みおよびバイパス割当を行わない保証、ならびにバイパス読取前の `FLUSH_L2`/`HOST_FLUSH` 必須；`CMD_FLIP` `done_epoch` は L2 コヒーレンス点までであり L2 キャッシュ済みスキャンアウトには `FLUSH_L2`/`HOST_FLUSH` が必須）、フラット物理モードでのローカル VRAM（`CAP_MMU == 0 && CAP_PROT == 0 && MEM_VRAM_SIZE != 0`）サポートおよび `CAP_PROT` の UMA 専用制約（`CAP_MMU == 0 && MEM_VRAM_SIZE == 0`）、`MEM_*` 範囲境界の 4 KiB アラインメント要件、PCIe バインディングにおける `MEM_HOST_LIMIT == 0` または `MEM_VRAM_BASE < MEM_HOST_LIMIT` の attach 失敗条件、`MEM_FW_VRAM` のドライバ書込・検証範囲限定および `CTRL.RESET`/FLR 回復保証、未ルーティング物理アドレスおよび上位ビット非エイリアス規定、全マッピング間での `COHERENT` 一致規則と `MEM_CACHE_CFG[15:0] != 0` による L2 有無判定、イベントリング DMA 書込エラー時のリング無効化（`ENABLE = 0`, `event_status[0] == 0`）、`BOOT_DISP` の EDID 優先モード／固定モード（`640x480@60`）フォールバックを規定。

### 2.4 メモリ上 PSO・デスクリプタ・RenderPass・フォーマット・上限（§8.2–§8.6）
- **`GhciPipelineState` (`0x00..0x7F`, §8.2)**:
  - `dw8` `flags[2:0] = 5` に `TRIANGLE_FAN` を割当。
  - `dw15` (`compute_lds_and_flags`) に `[18] fs_discard`（`kill` または被覆サンプルをクリアする `SAMPLE_MASK` 出力）の定義を明確化し、`[19] fs_side_effects` および `[20] fs_force_early_tests` を追加（`[31:21]` reserved `0`）。
  - `dw9` (`raster_state[13:6]`) および `0x04` (`LINE_WIDTH`) の `[1.0, 15.9375]` クランプに関する `gpu-1.0` 非クランプエラッタを追記。
- **`GhciPipelineStateExt`（256B, §8.2）**:
  - `0xB4` (`dw45`, 旧 `reserved[0]`) に `tess_state_ext` を追加: `[0] domain_origin`（`0 = UPPER_LEFT` [GHCI 1.0 デフォルト], `1 = LOWER_LEFT` [`VK_KHR_maintenance2`]）、`[31:1]` Reserved `0`（`dw38` `tess_state` の 32-bit 全領域を温存しつつ互換維持）。`0xB8..0xFF` は `reserved[18]`。
- **`GhciTextureDescriptor`（32B, §8.3）**:
  - `0x14` `slice_pitch_bytes`: 非 0 時は 64B アラインかつ算出値 `>=` を許容（`atg_tu.v` 準拠）。
  - `0x1A` `flags[6]` に `TEXEL_BUFFER`（1D 型付き `UNIFORM_TEXEL_BUFFER`、`{height, width}` が 32-bit `texel_count >= 1`、`base_address % max(element_bytes, 16) == 0` 等）および `flags[7]` に `ROW_ALIGN_64B`（全ミップレベル 64B 行アライン `roundup(w_l * ps, 64)` で 4B 16 テクセル / 2B 32 テクセル / 1B 64 テクセルをゼロコピー表示+サンプル両立；`gpu-1.0` 非対応）を追加。オールゼロ 32B テクスチャデスクリプタを GHCI 1.1 Null Descriptor として規定。
- **`GhciSamplerDescriptor`（16B, §8.3）**: `address_mode_* == 4` (`MirrorClampToEdge`) を `CAP_MIRROR_CLAMP_TO_EDGE`（Word 18`[6]`）と対応付け。`0x0F` `flags` に `[2:1] reduction_mode`（`1=MIN, 2=MAX`、要 `CAP_SAMPLER_MINMAX`）、`[3] ycbcr_enable`、`[7:4] ycbcr_conv_idx`（要 `CAP_SAMPLER_YCBCR`）を追加。
- **`GhciBufferDescriptor`（16B）& `GhciYcbcrConversionDesc`（64B, 新規）**: `GhciBufferDescriptor.flags[2]` に `INLINE_CONST`（`c[0..511]` ソフトウェア/コンパイラ ABI）を追加。64B `GhciYcbcrConversionDesc` テーブル（変換モデル・レンジ・クロマオフセット・フィルタ・Disjoint 平面 VA・事前スウィズル）を定義。
- **`GhciRenderPassDesc`（192B）& `GhciRenderPassDescExt`（256B, 新規, §8.4）**:
  - `ops` `StoreOp` に `2 = None`（`VK_ATTACHMENT_STORE_OP_NONE`；書込済画素は未定義、未書込画素は保持、複合 D/S はアスペクト単位バイト粒度）を追加し、`StoreOp == DontCare (1)` の結果およびカラー `ops[7:4]` reserved `0` を明記。`row_pitch_bytes >= roundup(width, 2) * S_a * ps` かつ `min(64, 2 * S_a * ps)` 倍数（`S_a` はアタッチメントで `samples`、resolve 先で `1`；`gpu-1.0` は resolve 先のみ `width * bytes` 検査）、`render_area` 制限規則（非 0 必須；Clear / DontCare / Resolve を制限、ラスタライズは非制限）および `StoreOp == Store` でのファストクリア実体化を規定。
  - `0xA7`（旧 `reserved0`）を `rp_flags` に変更: `[0] GHCI_RP_FLAG_HAS_EXT`（`1` で 256B `GhciRenderPassDescExt` を有効化）、`[1] GHCI_RP_FLAG_DYNAMIC_RENDERING`（`CAP_DYNAMIC_RENDERING == 0` で `1` は `KICK_ABSENT`）、`[7:2]` Reserved `0`。
  - `0xC0..0xCF`（16B）: `GhciDepthStencilResolveDesc depth_stencil_resolve`（`resolve_va`, `row_pitch_bytes`, `format`, `resolve_modes` [`[2:0]` depth, `[6:4]` stencil]）。`CAP_MSAA == 1` では `NONE (0)`, `SAMPLE_ZERO (1)`, `MIN (3)`, `MAX (4)` の全モードを必須サポート（`AVERAGE (2)` / `5..7` は `INVALID_OP`）。`resolve_va == 0` 時の他フィールド MBZ、`resolve_va != 0` 時の `format == depth_stencil.format`・単一アスペクト整合チェック・複合 `D24S8`/`D32S8` 片側 `NONE` 時の非解決アスペクト保持規則を規定。
  - `0xD0..0xEF`（32B）: `color_layer_stride_bytes[8]`、`0xF0` `ds_layer_stride_bytes`、`0xF4` `resolve_layer_stride_bytes`、`0xF8` `ds_resolve_layer_stride_bytes`（`layers > 1` 時は `rp_flags[0] == 1` かつバインド済みアタッチメントで非 0・64B アライン・`>= roundup(height * row_pitch_bytes, 64)` 必須、`layers * stride <= 2^32`）。
  - `0xFC..0xFF`（4B）: `view_mask`（`CAP_MULTIVIEW == 0` では `0` 必須・非 `0` は `KICK_ABSENT`、`CAP_MULTIVIEW == 1` では各セットビット `v < layers` のみクリア/描画/解決し `view_idx` を供給）。
  - **Layered Rendering**: `layers` の `1` 固定制約を解除し `1..MAX_FB_LAYERS`（`CAP_VK13_PROFILE` で `>= 256`）へ拡張。シェーダ `LAYER` (`0x005`) 出力のアドレス計算および `L >= layers` の安全破棄規則を規定。
- **フォーマット表 & 必須要件（§8.5.1, §8.5.2）**: メインフォーマット表の `Buffer / Scanout` 列に `UNIFORM_TEXEL` を反映し、`R32G32B32_*` の `OPTIMAL.STORAGE_IMAGE` 除外を追記。ASTC LDR/HDR（`0xA0..0xCD`, `bw × bh` ブロック）および Y'CbCr（`0xD0..0xD5`）の `GhciFormat` ID とリニアレイアウト規則を追加。`CAP_VK13_PROFILE == 1` 時の Vulkan 1.3 必須フォーマット一覧表（整数・FP32 フォーマットの `BLIT_DST` を含む）を追加し、ストレージ画像のリニア裏打ち（`TILED == 0`）と `FMT`/`FMT2` の `LINEAR >= OPTIMAL` を規範化。
- **ハードウェア上限表（§8.6）**: `Max framebuffer layers` (`>= 256`)、`Max framebuffer layer span` (`2^32` bytes)、`Max image size` (`2^32` bytes、`gpu-1.0` 未検査ラップエラッタ含む)、`Max texel buffer elements` (`>= 65,536`)、`Min texel buffer offset alignment` (`16`B)、`Max storage / buffer size` (`min(2^32 - 1, largest mappable range)`、`CAP_VK13_PROFILE` で `>= 2^30`)、`Max per-set descriptors` (`8,192`)、`Max per-stage storage images` (`>= 4`)、`Max viewports / scissors` (`1..16`)、`Max color attachments` (`>= 4`)、`Max compute shared memory` (`>= 16 KiB`)、`Max timeline semaphore value diff` (`2^63 - 1`) を明記。

### 2.5 GSI1 シェーダ ISA（§12）
- **`SUBGROUP_BASIC` 必須化（§12.1, §12.5）**: `NUM_SU > 0` 全実装で 32 レーンワープ、`lane` (`102`)、`exec.*`、`fence`、`qd*` を必須保証。`EXT_CAP_FEATURE[29]` (`CAP_SUBGROUP`) はオプションの `shfl`/`vote.*`/`ballot` のみをゲート。
- **`CMD_DISPATCH_BASE` 組み込みオペランド（§12.3）**: `wgx/wgy/wgz` (`106..108`) = `base_group_* + g_*`、`nwgx/nwgy/nwgz` (`115..117`) = `group_count_*` を明記。
- **非均一デスクリプタインデックス & Texel Buffer（§12.9）**: `CAP_NON_UNIFORM_TEX_IDX == 1`（Word 26`[20]`）時の `.idx` 非均一サポートと、`GhciTextureDescriptor.flags[6] TEXEL_BUFFER == 1` 時の詳細規則（`texf`/`texsz` のみ許可・`texl/texb/texg/texqlod` および非 0 `ConstOffset` は `INVALID_OP`、64-bit バイトオフセット計算、型付き OOB 戻り値 `(0.0f,0.0f,0.0f,1.0f)` / `(0u,0u,0u,1u)`、`texsz` `rs1 == 0`/`!= 0`・`.l`/`.d`/`.s` 動作）を規定。
- **フラグメント入力 `r6` & `LAYER`/`VIEWPORT_INDEX`（§12.10.3）**: `CAP_MSAA` 非搭載時は `r6` bit 0 のみ使用（被覆レーン `1`、ヘルパーレーン `0`、上位ビット `0`）を明記。フラグメントプログラムでの `lda` PT ワード `68` (`LAYER`)・`69` (`VIEWPORT_INDEX`) 読取を定義（`gpu-1.0` は `0` を返すエラッタ付き）。
- **Tessellation ABI（§12.10.4）& Multisampling Resolve（§12.11）**: `tess_state_ext[0]` (`domain_origin`)、`GhciRenderPassDescExt.depth_stencil_resolve`、`CMD_BARRIER2` を反映。
- **GHCI 1.1 オプション GSI1 ISA 拡張（§12.3, §12.5–§12.8）**:
  - **8/16-bit Storage**: `LOAD`/`STORE` `funct3 = 0,1,4,5`（`lb`/`lbu`/`lh`/`lhu`/`sb`/`sh` + `.a64`）および `lds`/`sts` `sub = 1..4`（`ldsb`/`ldsbu`/`ldsh`/`ldshu`/`stsb`/`stsh`）。
  - **Shader Int8**: `custom-2` `funct3 = 5` `f7 = 3..9`（`iadd4`..`umax4`）、`f3 = 6` `f7 = 4..9`（`icmp4.*`）、`f3 = 7` `f7 = 3..5`（`sext.b`/`zext.b`/`packb4`）。
  - **Int64 Atomics**: `custom-0` `funct3 = 2..3` `fmt = 01`（`atom64`/`atoms64`/`atom64.a64`）。
  - **Integer Dot Product**: `custom-2` `funct3 = 3` `fmt = 01`（`sdot4`/`udot4`/`sudot4`/`sdot2`/`udot2`/`sudot2` + `sat`）。
  - **Multiview**: オペランド `126` `view_idx`（`ViewIndex`）。
  - **Vulkan Memory Model**: `fence` `imm[7:3]`（scope / avail / vis / non-private）および `LOAD`/`STORE`/`atom`/`lds`/`sts` の `.acq`/`.rel`/`.acq_rel` 修飾子。

### 2.6 バージョン・Vulkan 1.3 コンプライアンスプロファイル・オプション機能対応表（§16）
- **§16.1**: GHCI 1.0 (`0x00010000`) ↔ GHCI 1.1 (`0x00010001`) の上位互換規則（例外に `render_area`・アタッチメント行ピッチ・`CMD_DISPATCH > 65535`・`CMD_VM_MAP`/`CMD_VM_UNMAP` オーバーフロー/範囲検査・GHCI 1.0 ドライバのフラット物理ディスクリート非対応を明記）、ドライバ前方互換規則、GHCI 1.1 ベースライン要件、1.1 ドライバによる 1.0 デバイス解釈規則（10 項目の必須回避策、minor 0 フラット物理ディスクリート構成の attach 許可、`Word 18` 読替、および `SUBGROUP_BASIC`・`slice_pitch_bytes >= computed`・no-op `CMD_END_RENDER_PASS`・バイト粒度 `CMD_COPY_BUFFER` の 1.0 利用可否を明記）、および無条件の互換不変条件（全 GHCI 1.1+ で `CAP_DRAW_INDIRECT_COUNT == CAP_INDIRECT_DRAW`、`CAP_BUFFER_DEVICE_ADDRESS == (NUM_SU > 0 && VA_BITS > 32)`、`NUM_SU > 0` で `CAP_MIRROR_CLAMP_TO_EDGE == 1` & `CAP_SEPARATE_DS_LAYOUTS == 1` 等）を明文化。
- **§16.2**: `CAP_VK13_PROFILE`（Word 18`[0]`）が保証する Vulkan 1.3 全必須要件・最小上限チェックリストおよびドライバ/コンパイラ提供必須機能一覧（`robustBufferAccess`, `robustImageAccess`, `dynamicRendering`, `synchronization2`, `bufferDeviceAddress`, `vulkanMemoryModel`, `inlineUniformBlock`, `shaderIntegerDotProduct`, `shaderZeroInitializeWorkgroupMemory`, `imagelessFramebuffer`, `hostQueryReset`, `computeFullSubgroups` 等）を定義。
- **§16.3**: *(Informative)* Vulkan 1.1–1.3 機能・拡張と GHCI 1.1 ハードウェア能力ビットの対応表（ハードウェアエンコーディング、0 時の挙動、ドライバ/コンパイラエミュレーション可否を明記）。
