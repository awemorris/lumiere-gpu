# Lumiere GPU (ATG1) RTL 構造ガイド（ソフトウェア・ドライバ開発者向け）

このドキュメントは、ソフトウェア・ドライバ・ファームウェア担当者が Lumiere GPU (ATG1) の RTL 構造、ホストとの接点（MMIO / DMA / コマンド処理 / 割り込み）、および各ハードウェアブロックの役割を素早く把握するためのリファレンスです。

> **関連する一次仕様・ヘッダ**
> - ホスト公開契約: [docs/ghci.md](ghci.md), [include/ghci_regs.h](../include/ghci_regs.h), [include/ghci_cmd.h](../include/ghci_cmd.h), [include/ghci_packets.h](../include/ghci_packets.h)
> - ATG1 内部定義 (CPFW ウィンドウ・内部ステート): [include/atg1_regs.h](../include/atg1_regs.h)
> - アドレッシング仕様: [docs/addressing_architecture.md](addressing_architecture.md)
> - シェーダ ISA: [include/gsi1_isa.h](../include/gsi1_isa.h)

---

## 1. リポジトリ構成マップ

| ディレクトリ / ファイル | 役割 | ソフト・ドライバ視点での見どころ |
|---|---|---|
| `include/` | C ヘッダ & Verilog ヘッダ | `ghci_regs.h`, `atg1_regs.h`, `ghci_cmd.h`, `atg_config.vh`（自動生成コンフィグ） |
| `config/` | ビルドプリセット (`.mk`) | どの機能が有効化されているかの設定（例: `gfx-fpga-test-minimal.mk`） |
| `boards/xcku5p/` | XCKU5P ボードトップ & XDC | PCIe / DDR4 / HDMI / クロック / メモリマップの配線 (`atg_xcku5p_top.v`) |
| `rtl/gpu/top/` | GPU IP コアトップ (`atg_top.v`) | ホスト AXI Slave、メモリ AXI Master、各ユニット結合、診断レジスタ |
| `rtl/gpu/cp/` | Command Processor & RV32 CPU | リングバッファ取得、パケット解析、ユニット制御、Display 制御、FW コア |
| `rtl/gpu/vf/` | Vertex Fetcher | 頂点バッファ読み込み |
| `rtl/gpu/rx/` | Rasterizer | セットアップ、粗スキャン/スキャン、重心補間 (`atg_rx_bary.v`) |
| `rtl/gpu/su/` | Shader Unit | ワープスケジューラ、FPU、I-Cache (`atg_su_icache.v`)、TEX 発行 (`atg_su_tex.v`) |
| `rtl/gpu/tu/` | Texture Unit | ディスクリプタテーブル参照 (`atg_tu.v`)、アドレス計算、フィルタ、L1 キャッシュ |
| `rtl/gpu/rop/` | Render Output Backend | ブレンド、深度/ステンシル、フォーマット変換、メモリ書き戻し |
| `rtl/gpu/dc/` | Display Controller | スキャンアウト DMA、タイミング生成 (`atg_dc_tgen.v`)、TMDS/HDMI 出力 |
| `rtl/gpu/mc/` | Memory Controller | クライアント調停、ローカル/ホスト振分、AXI4 マスタ変換 (`atg_mc.v`) |
| `rtl/library/` | 共通ライブラリ | AXI レジスタ終端 (`bus/am_axi_regs.v`)、算術 (`arith/`)、FP (`fp/`)、メモリ (`mem/`) |

---

## 2. XCKU5P 現在のビルド構成とメモリマップ

現在の最小構成 (`config/gfx-fpga-test-minimal.mk` + `boards/xcku5p/atg_xcku5p_top.v`) の主要パラメータは以下の通りです。

### 2.1 有効ブロック・主要パラメータ
- **GPU クロック (`gclk`)**: **300 MHz**（`atg_xcku5p_top.v` にて `GCLK_DIVIDE = 5.000`, `GCLK_HZ = 300,000,000`）
- **有効ユニット**: `VF=1`, `RX=1`, `TU=1`, `ROP=1`, `DISP=1` (`CONFIG_HAS_DISP=1`), `CPU=1` (RV32 CP ファームウェアコア)
- **無効ユニット**: `BLT=0`, `MMU=0` (`CONFIG_CP_AUTONOMOUS_MMU=0`), `PROT=0` (`CONFIG_MC_ENABLE_PROT=0`), `L2=0` (`CONFIG_MC_L2_CACHE_KB=0`), `USE_NOC_FABRIC=0`
- **Shader Unit (SU)**: `NSU=1`, `SU_NWARPS=2`, `SU_NPHYS=4`, `SU_NREGS=32`, `SU_LDS_KB=1`, `FP16=0`, `SUBGROUP=0`, `SFU=1`（SFU は GHCI 必須機能。`CONFIG_SU_ENABLE_SFU=0` は FPGA 収容確認向けの仕様外デバッグ用）
- **Rasterizer (RX)**: `MSAA=0` (1x), `EARLY_Z=0`, `COARSE_SCAN=0`, `CPOLY=1` (`CONFIG_RX_ENABLE_CPOLY=1`)
- **Display Controller (DC)**: `CONFIG_HAS_DISP=1` により有効（`DC_HAS_I2C=0`, `DC_HAS_CURSOR=0`）。HDMI0 は LVDS の直接 TMDS 出力
- **アドレス幅**: `GPU_VA_BITS=30`, `HOST_PA_BITS=40`

### 2.2 XCKU5P メモリマップ (`atg_xcku5p_top.v`)
現行の `config/gfx-fpga-test-minimal.mk` では `CONFIG_BOARD_LOCAL_DRAM = 0`（ローカル DDR4 / MIG 無効、ホストメモリ専用 UMA 構成）です。

- **ホスト側アドレス空間 (`< HOST_LIMIT`)**: `0x0000_0000` 〜 `0x7FFF_FFFF` (`HOST_LIMIT = 0x8000_0000`)
  - AXI ID `1` として PCIe DMA 経由でホストメモリへアクセス。すべての GPU バスアクセスはホスト側へ向かいます。
- **ローカル VRAM (`MEM_VRAM_SIZE = 0`)**: `LOCAL_BASE = 0x0000_0000`, `LOCAL_BYTES = 0x0000_0000`
  - DDR4 / MIG はインスタンス化されず、オンボードローカル VRAM は存在しません（`CONFIG_BOARD_LOCAL_DRAM = 1` に切り替えた場合のみ、`0x8000_0000` 〜 `0xBFFF_FFFF` に 1 GiB DDR4 が有効化されます）。
- **ホスト可視 VRAM ウィンドウ (PCIe BAR2)**: `WINDOW_BYTES = 0x0000_0000`
  - BAR2 へのホスト読み出しは `0` を返し、書き込みはドロップされます（`CONFIG_BOARD_LOCAL_DRAM = 1` 時のみ 64 MiB `0x0400_0000` が有効で、`GHCI_REG_MEM_WINDOW_CTRL` `0x130` bit 0 で開閉）。

---

## 3. ホスト ↔ GPU 制御パス (MMIO と CP)

### 3.1 MMIO 終端とレジスタマップ
ホストからの AXI Slave アクセス (`s_aw*`, `s_ar*`) は `atg_top.v` 内の [am_axi_regs.v](../rtl/library/bus/am_axi_regs.v) で終端され、CP 側のレジスタブロック ([atg_cp_regs.v](../rtl/gpu/cp/atg_cp_regs.v)) と接続されます。

| オフセット範囲 | 内容 | 定義元 |
|---|---|---|
| `0x000` 〜 `0x00C` | `MAGIC` (`"GHCI"` = `0x47484349`), `VERSION`, `BOOT_CAPS` | `include/ghci_regs.h` |
| `0x010` 〜 `0x020` | `STATUS`, `CTRL` (`RESET`/`RUN`/`HALT`/`WDT_EN`/`IRQ_GLOBAL`), `FAULT_INFO`, `FAULT_ADDR` | `include/ghci_regs.h` |
| `0x024` 〜 `0x034` | `RING_BASE_LO/HI`, `RING_SIZE`, `RING_WPTR` (Doorbell), `RING_RPTR` | `include/ghci_regs.h` |
| `0x038` 〜 `0x03C` | `IRQ_STATUS` (W1C), `IRQ_ENABLE` | `include/ghci_regs.h` |
| `0x048` 〜 `0x05C` | `WDT_CYCLES`, `SESSION_ACTIVE`, `FAULT_SESSION` | `include/ghci_regs.h` |
| `0x07C`, `0x088` | `ATG1_DBG_PIPE_FSM` (今の値)、`ATG1_DBG_PIPE_FSM_WDT` (watchdog の fault を取った時の値)。デバッグ用の一時的な word で GHCI の仕様ではない (§3.1.1) | `include/atg1_regs.h` |
| `0x100` 〜 `0x130` | MEM ウィンドウ情報 (`MEM_VRAM_BASE`, `MEM_VRAM_SIZE`, `MEM_HOST_LIMIT`, `MEM_WINDOW_SIZE`, `MEM_WINDOW_CTRL`) | `include/ghci_regs.h` |
| `0x140` 〜 `0x15C` | `BOOT_DISP_*` (`STATUS`, `FORMAT`, `WIDTH`, `HEIGHT`, `STRIDE`, `FB_OFFSET`) | `include/ghci_regs.h` |
| `0x170` 〜 `0x178` | `GHCI_CPFW_CTRL` (`LOAD`/`RUN`/`HALT`), `GHCI_CPFW_STATUS`, `GHCI_CPFW_VERSION` | `include/atg1_regs.h` |
| `0x1A0` 〜 `0x1BC` | `GHCI_CPFW_IBASE`, `IWORDS`, `DBASE`, `DWORDS`, `MBOX(0..3)` | `include/atg1_regs.h` |
| `0x1D0` 〜 `0x1DC` | PROT ウィンドウ (`CAP_PROT == 1` 時のみ有効、現構成では 0) | `include/ghci_regs.h` |

### 3.1.1 デバッグ用の word `ATG1_DBG_PIPE_FSM` (0x07C) と `ATG1_DBG_PIPE_FSM_WDT` (0x088)

**デバッグ専用の一時的な仕様であり、GHCI の仕様の一部ではない。** GHCI の上では `0x060` 〜 `0x0FF` は Reserved (reads 0) のままで、この 2 つはその範囲を借りている。後の revision で取り除くか別の場所に移すことがある。ドライバは値に依存した判断をしてはならず (log に出すだけ)、他の実装は 0 を読む。

- `0x07C` `ATG1_DBG_PIPE_FSM`: `atg_top` の `diag_pipe_fsm` の今の値 (読みは副作用なし、CP が走っていても停止・fault の後でも答える)。値は数 cycle 前の採取 (`atg_top` と CP の中の register を通す)。書きは無視される。
- `0x088` `ATG1_DBG_PIPE_FSM_WDT`: watchdog の fault を取った cycle の `0x07C` の値の写し。**`rst_n` (電源投入・MMCM の lock・cpu_reset) でだけ消え、`CTRL.RESET`・ドライバの再読み込みを越えて残る。** 値が意味を持つのは `FAULT_INFO` が watchdog の kind の時だけで、それ以外の fault の後は古い値のことがある。最初の watchdog の fault の後、fault の間は更新されないが、次の `CTRL.RESET` の後に再び fault すれば上書きされる。
- K7 (`SYNTH_KINTEX7`) の構成には実装がなく、どちらも 0 を読む。
- `0x07C`・`0x088` 以外の番地 (`0x078`・`0x080`・`0x084`・`0x08C` や別の page の同じ下位 bit) は従来どおり 0 を読む。

値の構成 (`{busy[7:0], blt[3:0], mc[3:0], su[3:0], rop[3:0], rx[3:0], vf[3:0]}`):

| bit | 名 | 1 の時の意味 |
|---|---|---|
| 31 | blt_busy | BLT が動いている (`HAS_BLT=0` では常に 0) |
| 30 | sa_busy | SA が動いている (SA の無い構成では 0) |
| 29 | su_busy | いずれかの SU か atomic が busy |
| 28 | tu_busy | TU が busy (fsm の field は無い) |
| 27 | rop_busy | order・ms・ds・wb の busy、ex_valid、dx_valid、occ のどれか (1 cycle 遅れの OR) |
| 26 | rx_busy | prim_pipe_valid、clip、setup、scan、frag のどれか |
| 25 | vf_busy | index、asm、fetch のどれか |
| 24 | !mc_unit_idle | MC に CP の port と DC 以外の client の要求が残る。CP の firmware (C_CPU) と client 1 の要求も含む |
| 23:20 | blt_fsm | `atg_blt_2d` の state[3:0] (burst・init の間は 15。BLT の無い構成では 0) |
| 19 | mc: !(m_idle_fsm && l2_idle) | MC の AXI master (aw・w・ar) か L2 が動く |
| 18 | mc: !axi_idle | AXI の未完了の取引 |
| 17 | mc: !chk_idle | 確認 (保護) の数えが残る |
| 16 | mc: !unit_idle | bit 24 と同じ信号 (C_CPU と client 1 の要求を含む) |
| 15 | su: scrub_busy | SU の内部 memory の掃除 |
| 14 | su: cbank_busy | 定数 bank |
| 13 | su: sb_busy | issue と scoreboard |
| 12 | su: sched_busy | warp の scheduler |
| 11 | rop: wb_busy | write-back (pixel lock の CAM を含む) |
| 10 | rop: ms_busy | multisample |
| 9 | rop: ds_busy | depth・stencil |
| 8 | rop: order_busy | quad を順に出す段 |
| 7:4 | rx: frag・scan・setup・clip の busy | 7 が frag、4 が clip |
| 3 | vf: prim_valid | VF から RX への primitive の valid (RX が受けない間 1) |
| 2:0 | vf: fetch・asm・index の busy | 2 が fetch、0 が index |

- SU の field は SU0 だけ (`NSU=1` の構成)。
- 描画中に 0 でない値が出ることが、配線が正しいことの証拠になる (watchdog の時の値が 0 でも、配線の誤りとは区別できない)。

### 3.2 Command Processor (`rtl/gpu/cp/`) の内部構造
ドライバが書き込んだリングバッファのコマンドは、以下のモジュール群で処理されます。

```
Host MMIO (am_axi_regs)
   │
   ├──► atg_cp_regs.v   : MMIO レジスタ本体・IRQ/ステータス保持
   ├──► atg_cp_ring.v   : RING_BASE/WPTR/RPTR に基づく DMA フェッチ (リング取得)
   ├──► atg_cp_indirect.v : 間接バッファ (IB) 呼び出し
   ├──► atg_cp_seq.v    : パケットデコード・ステートレジスタ配布・Draw キック
   │       └── atg_cp_seq_dec.v / atg_cp_seq_wait.v
   ├──► atg_cp_fence.v  : フェンス・イベント同期
   ├──► atg_cp_disp.v   : Display/Event Ring/I2C コマンド処理 (atg_dc 制御)
   ├──► atg_cp_caps.v   : CMD_QUERY_CAPS 応答ワード生成 (Word 0..31 + Format Caps)
   ├──► atg_cp_ctl.v    : GPU 全体制御 (RESET / HALT / QUIESCE / FAULT 集約)
   └──► atg_cpu.v       : RV32I+M ファームウェアコア (atg_cpu_core.v, atg_cpu_mem.v, atg_cpu_dma.v)
```

- **RV32 CP ファームウェアコア (`atg_cpu`)**:
  - `atg_xcku5p_top.v` では `CPU_IMEM_WORDS = 32768` (128 KiB), `CPU_DMEM_WORDS = 16384` (64 KiB) で構成。
  - デフォルトイメージ `atg1-cp-kc705.imem.hex` / `atg1-cp-kc705.dmem.hex` が初期ロードされるほか、`GHCI_CPFW_*` レジスタ経由でのロード・起動・停止・メールボックス通信 (`MBOX(0..3)`) が可能。

---

## 4. 3D パイプラインとデータフロー

`atg_cp_seq.v` から `atg_cp_st_pipe`（ステートレジスタ配布パイプライン）を介して各ユニットにステートが書き込まれ、`draw_kick` でパイプラインが起動します。

```
atg_vf (頂点フェッチ)
  └─► atg_rx (セットアップ・ラスタライズ・重心補間)
        └─► atg_su (Shader Unit: ワープ実行, FPU, TEX 命令発行)
              ├─► atg_tu (Texture Unit: ディスクリプタ解決, L1$, サンプリング) ──► atg_su へ返却
              └─► atg_rop (Render Output: 深度/ステンシル, ブレンド, フレームバッファ書込)
```

### ソフト・ドライバ視点で重要なハードウェア挙動
1. **Texture Unit (`rtl/gpu/tu/atg_tu.v`) のディスクリプタ検証**:
   - `desc_table_mode` 有効時、`tx_slot[15:13]` / `tx_samp_slot[15:13]` をセット番号、`[12:0]` をテーブル内インデックスとして `tex_tbl_va[cs][set]` / `samp_tbl_va[cs][set]` とサイズ (`tex_tbl_sz` / `samp_tbl_sz`) をチェックします。
   - ベース VA が 0 またはサイズ超過の場合は `DT_NULL` 状態に入り、フォルトを報告します。
2. **Capabilities の動的参照 (`atg_cp_caps.v`)**:
   - `gfx-fpga-test-minimal.mk` のようにビルド時オプションで多くの機能（MSAA, BC/ETC2, Mipmap, Bilinear, FP16 等）が OFF になり得ます。
   - ドライバは必ず `BOOT_CAPS` と `CMD_QUERY_CAPS` の結果を見て機能有無を判定してください。

---

## 5. Memory Controller (`rtl/gpu/mc/atg_mc.v`)

- 全ユニット（CP/CPU, VF, TU, ROP, DC, SU）からのメモリアクセスを調停します。
- 本プリセットでは `HAS_L2 = 0`, `HAS_PROT = 0`, `HAS_MMU_WALK = 0`, `USE_NOC_FABRIC = 0`（フラットクロスバ + リードリクエスト/ライトリクエスト分離スキッド）です。
- **物理アドレスが `>= 0x8000_0000` ならローカル DDR4（AXI ID 0）、`< 0x8000_0000` ならホスト側 PCIe DMA（AXI ID 1）として `atg_xcku5p_top.v` の `am_axi_split` が振り分けます。**

### 5.1 Page Table Walker なし (`MMU=0`)・メモリ保護なし (`PROT=0`) 時のベースアドレス設定と起動要件

現在の XCKU5P 構成（`HAS_HW_WALKER = 0`, `PROT = 0`）では、以下の通り **MMU / PROT 関連のベースアドレス初期化を行わなくても最初のコマンドを実行できます**。

1. **MMU / Page Table Walker なし (`MMU=0`)**:
   - VA→PA 変換が存在しないため、コマンド・ディスクリプタ・各ユニット（VF, TU, ROP, DC 等）には **GPU 物理アドレス（PA）をそのまま指定**します。
   - ホストメモリを直接 DMA 参照する場合は `0x8000_0000` 未満（`HOST_LIMIT` 未満）のホスト DMA アドレスを、ローカル DDR4 VRAM を使う場合は `0x8000_0000`〜`0xBFFF_FFFF` のアドレスを指定します。
2. **メモリ保護なし (`PROT=0`)**:
   - `atg_top.v` の `g_no_prot` ブロックにより `prot_tbase = 0`, `u_ok = 1'b1`, `f_chk = 1'b0` に固定されます。
   - `GHCI_REG_PROT_TABLE_LO` (`0x1D8`) 等の保護テーブル設定は不要（ハードウェア上無効）です。
3. **Aperture (`[aperture_base, aperture_limit)`) の初期値**:
   - `atg_cp_ctl.v` にて、リセット時に `ap_base <= APERTURE_BASE_INIT` (`32'd0`)、`ap_limit <= APERTURE_LIMIT_INIT` (`32'hFFFFFFFF` → 64-bit 拡張で `0xFFFF_FFFF_FFFF_FFFF`) へ自動初期化されます。
   - そのため、**アパーチャを設定しなくても全アドレス空間が最初からアクセス可能**です。
4. **ホスト可視 VRAM ウィンドウ (`GHCI_REG_MEM_WINDOW_CTRL`, `0x130`)**:
   - `ENABLE` (bit 0) は POR/FLR 時に `1` で初期化され、`CTRL.RESET` でも保持されるため、明示的に閉じない限り最初から有効です。
5. **最初のコマンド実行に必須な最小初期化**:
   - 上記の通り、ベースアドレス保護・変換の事前初期化は不要です。最初のコマンド実行に必要なのは、**コマンドリングの設定（`GHCI_REG_RING_BASE_LO/HI` `0x024/0x028`、`GHCI_REG_RING_SIZE` `0x02C`、`GHCI_REG_RING_WPTR` `0x030`）と、`GHCI_REG_CTRL` (`0x014`) の `RUN` ビット有効化のみ**です。
   - （補足: 3D 描画で `atg_tu` のディスクリプタテーブルモードを使う場合は、描画前にコマンドで `tex_tbl_va` / `samp_tbl_va` をバインドする必要があります。）

---

## 6. Display Controller (`rtl/gpu/dc/atg_dc.v`)

- `atg_dc.v` 内部でスキャンアウト DMA (`atg_dc_dma.v`)、ピクセル FIFO (`atg_dc_fifo.v`)、タイミング生成 (`atg_dc_tgen.v`)、TMDS エンコード (`atg_dc_tmds.v`) を行います。
- **制御経路**: ホストは CP コマンド経由（[atg_cp_disp.v](../rtl/gpu/cp/atg_cp_disp.v)）でモード設定・フリップ（`flip_valid` / `flip_base`）・イベントリング通知（`ev_wptr` / `ev_cap_mask` / `disp_irq`）を制御します。
- **XCKU5P での注意点**:
  - `DC_HAS_I2C = 0`, `DC_HAS_CURSOR = 0` でビルドされているため、I2C EDID 読み出しやハードウェアカーソルはハードウェア上無効です。
  - `BOOT_DISP_*` (`0x140..0x15C`) により、ブート直後のディスプレイ状態（`BOOT_DISP_FB_OFFSET` は `MEM_VRAM_BASE` からのオフセット）を参照できます。

---

## 7. RTL 詳細を追うときの最短ルート（Claude 向け）

1. **「この MMIO レジスタを書いたら何が起きる？」**
   - `include/ghci_regs.h` (または `atg1_regs.h`) でオフセット名を確認 → `rtl/gpu/cp/atg_cp_regs.v` で該当オフセットを `rg` 検索。
2. **「この CP パケットを送ったらどう処理される？」**
   - `include/ghci_cmd.h` でオペコード名を確認 → `rtl/gpu/cp/atg_cp_seq.v`（3D/汎用）または `rtl/gpu/cp/atg_cp_disp.v`（Display）を検索。
3. **「ユニットのステートレジスタの意味は？」**
   - `include/atg1_regs.h`（または `atg_cp_seq.v` 内の `GHCI_S_*`）を確認 → 対象ユニット（`vf/rx/su/tu/rop`）の `st_we` / `st_idx` 分岐を検索。
4. **「特定の機能がいまの FPGA イメージで有効か？」**
   - `include/atg_config.vh` と `boards/xcku5p/atg_xcku5p_top.v` のパラメータ渡しを確認（`include/atg_config.vh` が現在のビルド構成の一次ソース）。
