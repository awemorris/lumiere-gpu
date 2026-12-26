/*
 * Moonphaser SoC v1 BootROM Block-0 -> Block-64 Header Search Testbench
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * Executes the compiled BootROM (fw/mp1-bootrom/bootrom.hex) on the
 * actual Sukuna RV64G CPU RTL (sukuna_top, RESET_PC = 0x0001_0000) with
 * cycle-accurate AXI4 peripherals (BootROM, OCM, UART0, SysRegs, SDIO+SDHC,
 * sparse DDR4) across 11 test cases:
 *   1. Block 0 only (valid MPBT)
 *   2. Block 64 only (start_lba=64, num_sectors=32, load=0xBF000000, entry=0xBF000200)
 *   3. Both block 0 and block 64 valid (block 0 wins, distinct entry addresses)
 *   4. Neither valid WITHOUT GPT (LED 0xE7 + 1-line UART, no read > 64, nothing run)
 *   5. Neither valid WITH GPT (LED 0xE7 + 1-line UART, no read > 64, nothing run)
 *   6. Refused block 0 + valid block 64 (boots block 64)
 *   7. Refused block 0 + invalid block 64 (LED 0xE5 + 1-line UART, no read > 64, nothing run)
 *   8. Both bad (refused block 0 + refused block 64 -> LED 0xE5 + 1-line UART, no read > 64)
 *   9. GPT-only disk (LED 0xE7 + 1-line UART, no read > 64, nothing run)
 *  10. SD init retry: fails first 2 attempts, succeeds on 3rd attempt -> boots block 64
 *  11. SD init retry: fails all 3 attempts -> halts with LED 0xE4 + UART error
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "Vsukuna_top.h"
#include "verilated.h"

/* Memory map constants matching boards/soc-mp1-xcku5p/moonphaser_xcku5p_top.v */
static constexpr uint64_t BOOTROM_BASE = 0x00010000ull;
static constexpr uint64_t BOOTROM_SIZE = 0x00008000ull;
static constexpr uint64_t OCM_BASE     = 0x00020000ull;
static constexpr uint64_t OCM_SIZE     = 0x00008000ull;
static constexpr uint64_t UART0_BASE   = 0x10000000ull;
static constexpr uint64_t SYSREGS_BASE = 0x10010000ull;
static constexpr uint64_t SDIO_BASE    = 0x10020000ull;
static constexpr uint64_t DDR4_BASE    = 0x80000000ull;
static constexpr uint64_t DDR4_END     = 0xC0000000ull;

static constexpr uint32_t MPBT_MAGIC   = 0x5442504Du;

/* Load 8192 x 32-bit words from bootrom.hex */
static bool load_bootrom_hex(const std::string &path, std::vector<uint8_t> &rom)
{
    rom.assign(BOOTROM_SIZE, 0);
    FILE *f = std::fopen(path.c_str(), "r");
    if (!f) {
        std::fprintf(stderr, "ERROR: cannot open %s\n", path.c_str());
        return false;
    }
    char line[128];
    size_t idx = 0;
    while (std::fgets(line, sizeof(line), f) && idx < BOOTROM_SIZE / 4) {
        uint32_t w = 0;
        if (std::sscanf(line, "%x", &w) == 1) {
            rom[idx * 4 + 0] = (uint8_t)(w & 0xFFu);
            rom[idx * 4 + 1] = (uint8_t)((w >> 8) & 0xFFu);
            rom[idx * 4 + 2] = (uint8_t)((w >> 16) & 0xFFu);
            rom[idx * 4 + 3] = (uint8_t)((w >> 24) & 0xFFu);
            idx++;
        }
    }
    std::fclose(f);
    if (idx == 0) {
        std::fprintf(stderr, "ERROR: empty bootrom hex %s\n", path.c_str());
        return false;
    }
    return true;
}

/* Emit a self-verifying RV64I payload into a 512-byte sector */
static void write_rv64_payload(uint8_t *sec, uint32_t marker)
{
    std::memset(sec, 0, 512);
    uint32_t hi = (marker + 0x800u) >> 12;
    uint32_t lo = marker & 0xFFFu;
    /* t0=x5, t1=x6, t2=x7, t3=x28, a0=x10, a1=x11 */
    uint32_t code[11] = {
        /* +0:  auipc t3, 0           */ (28u << 7) | 0x17u,
        /* +4:  lui   t0, 0x10010     */ (0x10010u << 12) | (5u << 7) | 0x37u,
        /* +8:  lui   t1, hi(marker)  */ (hi << 12) | (6u << 7) | 0x37u,
        /* +12: addi  t1, t1, lo      */ (lo << 20) | (6u << 15) | (6u << 7) | 0x13u,
        /* +16: or    t2, a0, a1      */ (11u << 20) | (10u << 15) | (6u << 12) | (7u << 7) | 0x33u,
        /* +20: beq   t2, x0, +8      */ (7u << 15) | 0x00000463u,
        /* +24: addi  t1, x0, -1      */ (0xFFFu << 20) | (6u << 7) | 0x13u,
        /* +28: sw    t3, 0x2C(t0)    */ ((0x2Cu >> 5) << 25) | (28u << 20) | (5u << 15) | (2u << 12) | ((0x2Cu & 0x1Fu) << 7) | 0x23u,
        /* +32: sw    t1, 0x28(t0)    */ ((0x28u >> 5) << 25) | (6u << 20) | (5u << 15) | (2u << 12) | ((0x28u & 0x1Fu) << 7) | 0x23u,
        /* +36: wfi                   */ 0x10500073u,
        /* +40: jal   x0, -4          */ 0xFFDFF06Fu,
    };
    std::memcpy(sec, code, sizeof(code));
}

static void write_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void write_mpbt_header(uint8_t *sec, uint32_t start_lba, uint32_t num_sectors,
                              uint64_t load_addr, uint64_t entry_addr)
{
    std::memset(sec, 0, 512);
    write_le32(sec + 0,  MPBT_MAGIC);
    write_le32(sec + 4,  start_lba);
    write_le32(sec + 8,  num_sectors);
    write_le32(sec + 12, (uint32_t)(load_addr & 0xFFFFFFFFu));
    write_le32(sec + 16, (uint32_t)(load_addr >> 32));
    write_le32(sec + 20, (uint32_t)(entry_addr & 0xFFFFFFFFu));
    write_le32(sec + 24, (uint32_t)(entry_addr >> 32));
}

static void write_protective_mbr_and_gpt(std::map<uint32_t, std::vector<uint8_t>> &disk)
{
    /* LBA 0: Protective MBR with 0xEE GPT partition entry + 0xAA55 signature */
    std::vector<uint8_t> mbr(512, 0);
    mbr[446 + 4] = 0xEE;
    write_le32(&mbr[446 + 8], 1u);
    write_le32(&mbr[446 + 12], 0xFFFFFFFFu);
    mbr[510] = 0x55;
    mbr[511] = 0xAA;
    disk[0] = mbr;

    /* LBA 1: GPT header ("EFI PART") with 128 entries at LBA 2..33 */
    std::vector<uint8_t> gpt(512, 0);
    std::memcpy(gpt.data(), "EFI PART", 8);
    write_le32(&gpt[8],  0x00010000u); /* Revision 1.0 */
    write_le32(&gpt[12], 92u);         /* Header size */
    write_le32(&gpt[40], 34u);         /* First usable LBA */
    write_le32(&gpt[72], 2u);          /* Partition entry LBA */
    write_le32(&gpt[80], 128u);        /* Number of partition entries */
    write_le32(&gpt[84], 128u);        /* Size of partition entry */
    disk[1] = gpt;

    /* LBA 2: non-empty GPT partition entry */
    std::vector<uint8_t> pte(512, 0);
    write_le32(&pte[0], 0xC12A7328u);
    write_le32(&pte[32], 64u);
    write_le32(&pte[40], 2047u);
    disk[2] = pte;
}

struct SimResult {
    std::string uart_log;
    uint32_t led_ctrl = 0;
    bool led_halted = false;
    uint32_t scratch0 = 0;
    uint32_t scratch1 = 0;
    std::vector<uint32_t> read_lbas;
    uint32_t max_lba_read = 0;
    bool any_lba_read = false;
    uint64_t ddr_writes = 0;
    uint64_t ddr_reads = 0;
    uint32_t sd_sw_reset_count = 0;
    uint32_t sd_init_clks_pulses = 0;
    uint64_t cycles = 0;
    bool timed_out = false;
};

struct SdModel {
    const std::map<uint32_t, std::vector<uint8_t>> *disk = nullptr;
    uint32_t fail_cmd8_attempts = 0;
    uint32_t ctrl = 0;
    uint32_t clkdiv = 124;
    uint32_t arg = 0;
    uint32_t blksize = 512;
    uint32_t blkcnt = 1;
    uint32_t status = (1u << 10) | (1u << 12); /* TX_EMPTY | RX_EMPTY */
    uint32_t irq_stat = 0;
    uint32_t resp0 = 0;
    uint32_t timeout = 5000000u;
    std::vector<uint32_t> rx_fifo;
    size_t rx_idx = 0;
    bool app_cmd = false;
    uint32_t sw_reset_count = 0;
    uint32_t init_clks_pulses = 0;
    uint32_t cmd8_count = 0;
    std::vector<uint32_t> read_lbas;

    void write32(uint32_t off, uint32_t val) {
        switch (off) {
        case 0x00: /* CTRL */
            if (val & (1u << 2)) { /* SW_RST */
                sw_reset_count++;
                ctrl = 0;
                rx_fifo.clear();
                rx_idx = 0;
                app_cmd = false;
                status = (1u << 10) | (1u << 12);
                irq_stat = 0;
            } else {
                ctrl = val & 0x43u;
                if (val & (1u << 4)) { /* RX_CLR */
                    rx_fifo.clear();
                    rx_idx = 0;
                }
                if (val & (1u << 5)) { /* INIT_CLKS (80 clocks) */
                    init_clks_pulses++;
                }
            }
            update_fifo_status();
            break;
        case 0x04: clkdiv = val & 0xFFFFu; break;
        case 0x08: /* CMD */
            if (val & (1u << 15)) {
                exec_cmd(val & 0x3Fu);
            }
            break;
        case 0x0C: arg = val; break;
        case 0x10: blksize = val & 0xFFFu; break;
        case 0x14: blkcnt = val & 0xFFFFu; break;
        case 0x1C: irq_stat &= ~val; break;
        case 0x38: timeout = val; break;
        default: break;
        }
    }

    uint32_t read32(uint32_t off) {
        switch (off) {
        case 0x00: return ctrl;
        case 0x04: return clkdiv;
        case 0x10: return blksize;
        case 0x14: return blkcnt;
        case 0x18: update_fifo_status(); return status;
        case 0x1C: return irq_stat;
        case 0x24: return resp0;
        case 0x34: {
            uint32_t v = 0;
            if (rx_idx < rx_fifo.size()) {
                v = rx_fifo[rx_idx++];
            }
            update_fifo_status();
            return v;
        }
        case 0x38: return timeout;
        default: return 0;
        }
    }

    void update_fifo_status() {
        if (rx_idx >= rx_fifo.size())
            status |= (1u << 12); /* RX_EMPTY */
        else
            status &= ~(1u << 12);
    }

    void exec_cmd(uint32_t idx) {
        /* Clear error bits */
        status &= ~((1u << 5) | (1u << 6) | (1u << 7) | (1u << 8));
        resp0 = 0;

        if (app_cmd) {
            app_cmd = false;
            if (idx == 41u) {
                /* ACMD41: ready + SDHC (CCS=1) */
                resp0 = 0xC0FF8000u;
                return;
            }
            if (idx == 6u) {
                /* ACMD6: 4-bit bus width */
                resp0 = 0x00000900u;
                return;
            }
        }

        switch (idx) {
        case 0u: /* CMD0 */
            resp0 = 0;
            break;
        case 8u: /* CMD8 */
            cmd8_count++;
            if (cmd8_count <= fail_cmd8_attempts) {
                status |= (1u << 5); /* CMD_TIMEOUT */
                resp0 = 0;
            } else {
                resp0 = arg & 0xFFFu;
            }
            break;
        case 55u: /* CMD55 */
            app_cmd = true;
            resp0 = 0x00000120u;
            break;
        case 2u: /* CMD2 */
            resp0 = 0x12345678u;
            break;
        case 3u: /* CMD3 */
            resp0 = 0x12340000u; /* RCA = 0x1234 */
            break;
        case 7u: /* CMD7 */
            resp0 = 0x00000700u;
            break;
        case 17u: { /* CMD17: READ_SINGLE_BLOCK */
            uint32_t lba = arg;
            read_lbas.push_back(lba);
            rx_fifo.assign(128, 0);
            rx_idx = 0;
            if (disk) {
                auto it = disk->find(lba);
                if (it != disk->end() && it->second.size() >= 512) {
                    const uint8_t *p = it->second.data();
                    for (size_t i = 0; i < 128; i++) {
                        rx_fifo[i] = (uint32_t)p[i * 4 + 0]
                                   | ((uint32_t)p[i * 4 + 1] << 8)
                                   | ((uint32_t)p[i * 4 + 2] << 16)
                                   | ((uint32_t)p[i * 4 + 3] << 24);
                    }
                }
            }
            resp0 = 0x00000900u;
            update_fifo_status();
            break;
        }
        default:
            status |= (1u << 5); /* CMD_TIMEOUT */
            break;
        }
    }
};

static bool g_trace = false;

static SimResult run_bootrom_sim(const std::vector<uint8_t> &rom,
                                 const std::map<uint32_t, std::vector<uint8_t>> &disk,
                                 uint32_t fail_cmd8_attempts = 0,
                                 uint64_t max_cycles = 2000000ull)
{
    SimResult res;
    std::vector<uint8_t> ocm(OCM_SIZE, 0);
    std::map<uint64_t, uint8_t> ddr;
    SdModel sd;
    sd.disk = &disk;
    sd.fail_cmd8_attempts = fail_cmd8_attempts;

    uint32_t uart_lcr = 0;
    uint32_t uart_ier = 0;
    uint32_t uart_dll = 54;
    uint32_t uart_dlm = 0;
    uint32_t sys_led_ctrl = 0;
    uint32_t sys_scratch0 = 0;
    uint32_t sys_scratch1 = 0;

    auto read_byte = [&](uint64_t a) -> uint8_t {
        if (a >= BOOTROM_BASE && a < BOOTROM_BASE + BOOTROM_SIZE)
            return rom[a - BOOTROM_BASE];
        if (a >= OCM_BASE && a < OCM_BASE + OCM_SIZE)
            return ocm[a - OCM_BASE];
        if (a >= DDR4_BASE && a < DDR4_END) {
            auto it = ddr.find(a);
            return (it != ddr.end()) ? it->second : 0;
        }
        return 0;
    };

    auto read_mmio32 = [&](uint64_t a) -> uint32_t {
        uint32_t off = (uint32_t)(a & 0xFFFCull);
        if (a >= UART0_BASE && a < UART0_BASE + 0x1000ull) {
            switch (off) {
            case 0x00: return (uart_lcr & 0x80u) ? uart_dll : 0u;
            case 0x04: return (uart_lcr & 0x80u) ? uart_dlm : uart_ier;
            case 0x08: return 0x01u;
            case 0x0C: return uart_lcr;
            case 0x14: return 0x60u; /* THRE | TEMT */
            default: return 0;
            }
        }
        if (a >= SYSREGS_BASE && a < SYSREGS_BASE + 0x10000ull) {
            switch (off) {
            case 0x00: return 0x4D505331u; /* "MPS1" */
            case 0x04: return 0x00010000u;
            case 0x08: return 0x00000003u; /* DDR cal_done | mmcm_locked */
            case 0x0C: return sys_led_ctrl;
            case 0x1C: return 100000000u;  /* CLK_FREQ_PERIPH = 100 MHz */
            case 0x28: return sys_scratch0;
            case 0x2C: return sys_scratch1;
            default: return 0;
            }
        }
        if (a >= SDIO_BASE && a < SDIO_BASE + 0x10000ull) {
            return sd.read32(off);
        }
        return 0;
    };

    auto write_mmio32 = [&](uint64_t a, uint32_t v) {
        uint32_t off = (uint32_t)(a & 0xFFFCull);
        if (a >= UART0_BASE && a < UART0_BASE + 0x1000ull) {
            switch (off) {
            case 0x00:
                if (uart_lcr & 0x80u) uart_dll = v & 0xFFu;
                else res.uart_log.push_back((char)(v & 0xFFu));
                break;
            case 0x04:
                if (uart_lcr & 0x80u) uart_dlm = v & 0xFFu;
                else uart_ier = v & 0xFFu;
                break;
            case 0x0C: uart_lcr = v & 0xFFu; break;
            default: break;
            }
            return;
        }
        if (a >= SYSREGS_BASE && a < SYSREGS_BASE + 0x10000ull) {
            switch (off) {
            case 0x0C:
                sys_led_ctrl = v;
                res.led_ctrl = v;
                if (v & 0x100u) res.led_halted = true;
                break;
            case 0x28:
                sys_scratch0 = v;
                res.scratch0 = v;
                break;
            case 0x2C:
                sys_scratch1 = v;
                res.scratch1 = v;
                break;
            default: break;
            }
            return;
        }
        if (a >= SDIO_BASE && a < SDIO_BASE + 0x10000ull) {
            sd.write32(off, v);
        }
    };

    Vsukuna_top *u = new Vsukuna_top;
    bool arready = true, rvalid = false, rlast = false;
    bool awready = true, wready = false, bvalid = false;
    int rresp = 0, bresp = 0;
    uint64_t rbeat[2] = {0, 0};
    int rstate = 0, rlen = 0, rsize = 0, rbeatno = 0;
    uint64_t raddr = 0;
    uint32_t rid = 0;
    int wstate = 0, wsize = 0, wbeatno = 0;
    uint64_t waddr = 0;
    uint32_t wid = 0;

    u->clk_i = 0; u->rst_ni = 0; u->enable_i = 1; u->ext_irq_i = 0;
    u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_rlast = 0; u->m_axi_rresp = 0; u->m_axi_rid = 0;
    u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0; u->m_axi_bresp = 0; u->m_axi_bid = 0;
    for (int i = 0; i < 8; i++) {
        u->clk_i = 1; u->eval();
        u->clk_i = 0; u->eval();
    }
    u->rst_ni = 1;

    uint64_t drain_after = 0;
    bool stopping = false;

    while (res.cycles < max_cycles) {
        /* Drive current slave outputs before posedge */
        u->m_axi_arready  = arready;
        u->m_axi_rvalid   = rvalid;
        u->m_axi_rlast    = rlast;
        u->m_axi_rresp    = rresp;
        u->m_axi_rid      = rid;
        u->m_axi_rdata[0] = (uint32_t)(rbeat[0] & 0xFFFFFFFFull);
        u->m_axi_rdata[1] = (uint32_t)(rbeat[0] >> 32);
        u->m_axi_rdata[2] = (uint32_t)(rbeat[1] & 0xFFFFFFFFull);
        u->m_axi_rdata[3] = (uint32_t)(rbeat[1] >> 32);
        u->m_axi_awready  = awready;
        u->m_axi_wready   = wready;
        u->m_axi_bvalid   = bvalid;
        u->m_axi_bresp    = bresp;
        u->m_axi_bid      = wid;
        u->eval();

        bool ar_hs = u->m_axi_arvalid && arready;
        bool r_hs  = rvalid && u->m_axi_rready;
        bool aw_hs = u->m_axi_awvalid && awready;
        bool w_hs  = u->m_axi_wvalid && wready;
        bool b_hs  = bvalid && u->m_axi_bready;

        bool n_arready = arready, n_rvalid = rvalid, n_rlast = rlast;
        int n_rresp = rresp;
        uint64_t n_rbeat[2] = {rbeat[0], rbeat[1]};

        if (ar_hs) {
            raddr = u->m_axi_araddr;
            rid   = u->m_axi_arid;
            rlen  = u->m_axi_arlen;
            rsize = u->m_axi_arsize;
            if (g_trace && res.cycles < 200)
                std::fprintf(stderr, "[cyc %lu] AR addr=0x%lx len=%d size=%d id=%u\n",
                             (unsigned long)res.cycles, (unsigned long)raddr, rlen, rsize, rid);
            rbeatno = 0;
            rstate = 1;
            n_arready = false;
            if (raddr >= DDR4_BASE && raddr < DDR4_END)
                res.ddr_reads++;
        }
        if (r_hs) {
            n_rvalid = false;
            n_rlast = false;
            if (rbeatno > rlen) {
                rstate = 0;
                n_arready = true;
            }
        }
        if (rstate == 1 && !ar_hs && (!rvalid || r_hs) && rbeatno <= rlen) {
            uint64_t beat_addr = (rsize == 4) ? ((raddr & ~15ull) + 16ull * rbeatno) : raddr;
            uint64_t base16 = beat_addr & ~15ull;
            n_rresp = 0;
            if (beat_addr >= UART0_BASE && beat_addr < SDIO_BASE + 0x10000ull) {
                uint32_t v = read_mmio32(beat_addr);
                uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                uint32_t words[4] = {0, 0, 0, 0};
                words[lane] = v;
                n_rbeat[0] = (uint64_t)words[0] | ((uint64_t)words[1] << 32);
                n_rbeat[1] = (uint64_t)words[2] | ((uint64_t)words[3] << 32);
            } else if ((beat_addr >= BOOTROM_BASE && beat_addr < BOOTROM_BASE + BOOTROM_SIZE) ||
                       (beat_addr >= OCM_BASE && beat_addr < OCM_BASE + OCM_SIZE) ||
                       (beat_addr >= DDR4_BASE && beat_addr < DDR4_END)) {
                for (int k = 0; k < 2; k++) {
                    uint64_t v = 0;
                    for (int b = 0; b < 8; b++)
                        v |= (uint64_t)read_byte(base16 + 8 * k + b) << (8 * b);
                    n_rbeat[k] = v;
                }
            } else {
                n_rbeat[0] = 0;
                n_rbeat[1] = 0;
                n_rresp = 3; /* DECERR */
            }
            n_rvalid = true;
            n_rlast = (rbeatno == rlen);
            rbeatno++;
        }

        bool n_awready = awready, n_wready = wready, n_bvalid = bvalid;
        int n_bresp = bresp;
        if (aw_hs) {
            waddr = u->m_axi_awaddr;
            wid   = u->m_axi_awid;
            wsize = u->m_axi_awsize;
            if (g_trace && res.cycles < 200)
                std::fprintf(stderr, "[cyc %lu] AW addr=0x%lx len=%d size=%d id=%u\n",
                             (unsigned long)res.cycles, (unsigned long)waddr, (int)u->m_axi_awlen, wsize, wid);
            wbeatno = 0;
            n_awready = false;
            n_wready = true;
            wstate = 1;
        }
        if (w_hs) {
            uint64_t beat_addr = (wsize == 4) ? ((waddr & ~15ull) + 16ull * wbeatno) : waddr;
            uint64_t base16 = beat_addr & ~15ull;
            uint32_t wwords[4] = { u->m_axi_wdata[0], u->m_axi_wdata[1],
                                   u->m_axi_wdata[2], u->m_axi_wdata[3] };
            uint16_t strb = (uint16_t)u->m_axi_wstrb;
            n_bresp = 0;
            if (beat_addr >= UART0_BASE && beat_addr < SDIO_BASE + 0x10000ull) {
                uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                write_mmio32(beat_addr, wwords[lane]);
            } else if (beat_addr >= OCM_BASE && beat_addr < OCM_BASE + OCM_SIZE) {
                for (int b = 0; b < 16; b++) {
                    if (strb & (1u << b)) {
                        uint64_t pa = base16 + b;
                        if (pa >= OCM_BASE && pa < OCM_BASE + OCM_SIZE)
                            ocm[pa - OCM_BASE] = (uint8_t)((wwords[b / 4] >> (8 * (b % 4))) & 0xFFu);
                    }
                }
            } else if (beat_addr >= DDR4_BASE && beat_addr < DDR4_END) {
                res.ddr_writes++;
                for (int b = 0; b < 16; b++) {
                    if (strb & (1u << b)) {
                        uint64_t pa = base16 + b;
                        if (pa >= DDR4_BASE && pa < DDR4_END)
                            ddr[pa] = (uint8_t)((wwords[b / 4] >> (8 * (b % 4))) & 0xFFu);
                    }
                }
            } else if (beat_addr >= BOOTROM_BASE && beat_addr < BOOTROM_BASE + BOOTROM_SIZE) {
                n_bresp = 2; /* SLVERR: read-only ROM */
            } else {
                n_bresp = 3; /* DECERR */
            }
            wbeatno++;
            if (u->m_axi_wlast) {
                n_wready = false;
                n_bvalid = true;
                wstate = 2;
            }
        }
        if (b_hs) {
            n_bvalid = false;
            n_awready = true;
            wstate = 0;
        }

        /* Posedge: DUT samples inputs driven above */
        u->clk_i = 1; u->eval();

        arready = n_arready; rvalid = n_rvalid; rlast = n_rlast; rresp = n_rresp;
        rbeat[0] = n_rbeat[0]; rbeat[1] = n_rbeat[1];
        awready = n_awready; wready = n_wready; bvalid = n_bvalid; bresp = n_bresp;

        /* Negedge */
        u->clk_i = 0; u->eval();
        res.cycles++;

        if (!stopping && (res.led_halted || res.scratch0 != 0)) {
            stopping = true;
            drain_after = res.cycles + 400;
        }
        if (stopping && res.cycles >= drain_after)
            break;
    }

    if (!stopping) res.timed_out = true;
    res.read_lbas = sd.read_lbas;
    res.any_lba_read = !sd.read_lbas.empty();
    for (uint32_t lba : sd.read_lbas) {
        if (lba > res.max_lba_read) res.max_lba_read = lba;
    }
    res.sd_sw_reset_count = sd.sw_reset_count;
    res.sd_init_clks_pulses = sd.init_clks_pulses;

    delete u;
    return res;
}

static bool has_exact_lbas(const std::vector<uint32_t> &got, const std::vector<uint32_t> &want)
{
    return got == want;
}

static size_t count_err_lines(const std::string &uart)
{
    size_t cnt = 0;
    size_t pos = 0;
    while ((pos = uart.find("ERR 0x", pos)) != std::string::npos) {
        cnt++;
        pos += 6;
    }
    return cnt;
}

static void add_trap_sectors(std::map<uint32_t, std::vector<uint8_t>> &disk,
                             uint32_t first_lba, uint32_t last_lba)
{
    std::vector<uint8_t> trap(512, 0);
    write_rv64_payload(trap.data(), 0xBAD00001u);
    for (uint32_t lba = first_lba; lba <= last_lba; lba++) {
        if (disk.find(lba) == disk.end())
            disk[lba] = trap;
    }
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    std::string hex_path = "../bootrom.hex";
    for (int i = 1; i < argc; i++) {
        if (!std::strncmp(argv[i], "+hex=", 5))
            hex_path = argv[i] + 5;
        else if (!std::strcmp(argv[i], "+trace"))
            g_trace = true;
    }

    std::vector<uint8_t> rom;
    if (!load_bootrom_hex(hex_path, rom))
        return 2;

    int passed = 0;
    int failed = 0;

    auto report = [&](int id, const char *name, bool ok, const SimResult &r, const char *detail) {
        if (ok) {
            passed++;
            std::printf("[PASS] Test %2d: %-48s (cycles=%lu, reads=%zu, max_lba=%u, led=0x%03X, scratch0=0x%08X, scratch1=0x%08X) %s\n",
                        id, name, (unsigned long)r.cycles, r.read_lbas.size(),
                        r.max_lba_read, r.led_ctrl, r.scratch0, r.scratch1, detail);
        } else {
            failed++;
            std::printf("[FAIL] Test %2d: %-48s (cycles=%lu, timed_out=%d, reads=%zu, max_lba=%u, led=0x%03X, scratch0=0x%08X, scratch1=0x%08X) %s\n",
                        id, name, (unsigned long)r.cycles, (int)r.timed_out, r.read_lbas.size(),
                        r.max_lba_read, r.led_ctrl, r.scratch0, r.scratch1, detail);
            std::printf("  UART:\n%s\n", r.uart_log.c_str());
        }
    };

    /* Test 1: Block 0 only */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h0(512, 0), p1(512, 0);
        write_mpbt_header(h0.data(), 1u, 4u, 0x80000000ull, 0x80000000ull);
        write_rv64_payload(p1.data(), 0xB0070001u);
        disk[0] = h0;
        disk[1] = p1;
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && !r.led_halted
               && r.scratch0 == 0xB0070001u && r.scratch1 == 0x80000000u
               && has_exact_lbas(r.read_lbas, {0u, 1u, 2u, 3u, 4u})
               && r.uart_log.find("MPBT header found at LBA 0") != std::string::npos
               && r.uart_log.find("Booting 0x80000000") != std::string::npos;
        report(1, "block 0 only", ok, r, "");
    }

    /* Test 2: Block 64 only (existing test: start_lba=64, num_sectors=32, load=0xBF000000, entry=0xBF000200) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h64(512, 0), p65(512, 0);
        write_mpbt_header(h64.data(), 64u, 32u, 0xBF000000ull, 0xBF000200ull);
        write_rv64_payload(p65.data(), 0xB0070002u);
        disk[64] = h64;
        disk[65] = p65;
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && !r.led_halted
               && r.scratch0 == 0xB0070002u && r.scratch1 == 0xBF000200u
               && r.read_lbas.size() == 34u
               && r.read_lbas[0] == 0u && r.read_lbas[1] == 64u
               && r.read_lbas[2] == 64u && r.read_lbas[33] == 95u
               && r.uart_log.find("MPBT header found at LBA 64: LBA=0x00000040 sectors=0x00000020") != std::string::npos
               && r.uart_log.find("Booting 0xBF000200") != std::string::npos;
        report(2, "block 64 only (start_lba=64, 0xBF000200)", ok, r, "");
    }

    /* Test 3: Both block 0 and block 64 valid (block 0 wins, distinct entry addresses) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h0(512, 0), p2(512, 0), h64(512, 0), p65(512, 0);
        write_mpbt_header(h0.data(),  2u,  2u, 0x80010000ull, 0x80010000ull);
        write_rv64_payload(p2.data(),  0xB0070003u);
        write_mpbt_header(h64.data(), 65u, 2u, 0x80020000ull, 0x80020000ull);
        write_rv64_payload(p65.data(), 0xDEAD0064u);
        disk[0] = h0;
        disk[2] = p2;
        disk[64] = h64;
        disk[65] = p65;
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && !r.led_halted
               && r.scratch0 == 0xB0070003u && r.scratch1 == 0x80010000u
               && has_exact_lbas(r.read_lbas, {0u, 2u, 3u})
               && r.max_lba_read < 64u
               && r.uart_log.find("MPBT header found at LBA 0") != std::string::npos;
        report(3, "both block 0 & 64 valid (block 0 wins)", ok, r, "");
    }

    /* Test 4: Neither valid WITHOUT GPT */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        add_trap_sectors(disk, 1u, 63u);
        add_trap_sectors(disk, 65u, 128u);
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E7u
               && r.scratch0 == 0u && r.ddr_writes == 0u && r.ddr_reads == 0u
               && has_exact_lbas(r.read_lbas, {0u, 64u})
               && r.max_lba_read == 64u
               && count_err_lines(r.uart_log) == 1u
               && r.uart_log.find("ERR 0xE7: No valid MPBT header at LBA 0 or LBA 64!\r\n") != std::string::npos;
        report(4, "neither valid WITHOUT GPT (0xE7)", ok, r, "");
    }

    /* Test 5: Neither valid WITH GPT */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        write_protective_mbr_and_gpt(disk);
        add_trap_sectors(disk, 34u, 63u);
        add_trap_sectors(disk, 65u, 128u);
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E7u
               && r.scratch0 == 0u && r.ddr_writes == 0u && r.ddr_reads == 0u
               && has_exact_lbas(r.read_lbas, {0u, 64u})
               && r.max_lba_read == 64u
               && count_err_lines(r.uart_log) == 1u
               && r.uart_log.find("ERR 0xE7: No valid MPBT header at LBA 0 or LBA 64!\r\n") != std::string::npos;
        report(5, "neither valid WITH GPT (0xE7)", ok, r, "");
    }

    /* Test 6: Refused block 0 + valid block 64 (boots block 64) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h0(512, 0), h64(512, 0), p65(512, 0);
        write_mpbt_header(h0.data(),  1u,  4u, 0x70000000ull, 0x70000000ull); /* load_addr outside DDR4 */
        write_mpbt_header(h64.data(), 64u, 32u, 0xBF000000ull, 0xBF000200ull);
        write_rv64_payload(p65.data(), 0xB0070006u);
        disk[0] = h0;
        disk[64] = h64;
        disk[65] = p65;
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && !r.led_halted
               && r.scratch0 == 0xB0070006u && r.scratch1 == 0xBF000200u
               && count_err_lines(r.uart_log) == 0u
               && r.uart_log.find("MPBT header found at LBA 64") != std::string::npos
               && r.uart_log.find("Booting 0xBF000200") != std::string::npos;
        report(6, "refused block 0 + valid block 64 (boots blk 64)", ok, r, "");
    }

    /* Test 7: Broken/refused block 0 + invalid block 64 (0xE5 + 1-line UART) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h0(512, 0);
        write_mpbt_header(h0.data(), 1u, 0u, 0x80000000ull, 0x80000000ull); /* num_sectors == 0 -> refused */
        disk[0] = h0;
        add_trap_sectors(disk, 1u, 63u);
        add_trap_sectors(disk, 65u, 128u);
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E5u
               && r.scratch0 == 0u && r.ddr_writes == 0u && r.ddr_reads == 0u
               && has_exact_lbas(r.read_lbas, {0u, 64u})
               && r.max_lba_read == 64u
               && count_err_lines(r.uart_log) == 1u
               && r.uart_log.find("ERR 0xE5: Invalid MPBT header at LBA 0 and no valid MPBT at LBA 64!\r\n") != std::string::npos;
        report(7, "refused block 0 + invalid block 64 (0xE5)", ok, r, "");
    }

    /* Test 8: Both bad (refused block 0 + refused block 64 -> 0xE5, no read > 64, nothing run) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h0(512, 0), h64(512, 0);
        write_mpbt_header(h0.data(),  1u,  4u, 0x80000000ull, 0x80000002ull); /* unaligned entry -> refused */
        write_mpbt_header(h64.data(), 65u, 4u, 0xC0000000ull, 0xC0000000ull); /* load_addr >= DDR4_END -> refused */
        disk[0] = h0;
        disk[64] = h64;
        add_trap_sectors(disk, 1u, 63u);
        add_trap_sectors(disk, 65u, 128u);
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E5u
               && r.scratch0 == 0u && r.ddr_writes == 0u && r.ddr_reads == 0u
               && has_exact_lbas(r.read_lbas, {0u, 64u})
               && r.max_lba_read == 64u
               && count_err_lines(r.uart_log) == 1u
               && r.uart_log.find("ERR 0xE5: Invalid MPBT header at LBA 0 and no valid MPBT at LBA 64!\r\n") != std::string::npos;
        report(8, "both bad (refused blk 0 & 64 -> 0xE5)", ok, r, "");
    }

    /* Test 9: GPT-only disk (0xE7 + 1-line UART, no read > 64, nothing run) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        write_protective_mbr_and_gpt(disk);
        std::vector<uint8_t> fs_blk(512, 0x5Au);
        disk[64] = fs_blk;
        add_trap_sectors(disk, 65u, 128u);
        SimResult r = run_bootrom_sim(rom, disk);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E7u
               && r.scratch0 == 0u && r.ddr_writes == 0u && r.ddr_reads == 0u
               && has_exact_lbas(r.read_lbas, {0u, 64u})
               && r.max_lba_read == 64u
               && count_err_lines(r.uart_log) == 1u
               && r.uart_log.find("ERR 0xE7: No valid MPBT header at LBA 0 or LBA 64!\r\n") != std::string::npos;
        report(9, "GPT-only disk (0xE7)", ok, r, "");
    }

    /* Test 10: SD init retry succeeds on 3rd attempt (160 init clocks/attempt) */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        std::vector<uint8_t> h64(512, 0), p65(512, 0);
        write_mpbt_header(h64.data(), 64u, 32u, 0xBF000000ull, 0xBF000200ull);
        write_rv64_payload(p65.data(), 0xB007000Au);
        disk[64] = h64;
        disk[65] = p65;
        SimResult r = run_bootrom_sim(rom, disk, 2u);
        bool ok = !r.timed_out && !r.led_halted
               && r.scratch0 == 0xB007000Au && r.scratch1 == 0xBF000200u
               && r.sd_sw_reset_count == 3u
               && r.sd_init_clks_pulses == 6u;
        report(10, "SD init 3-retry recovery (succeeds on 3rd)", ok, r, "");
    }

    /* Test 11: SD init fails all 3 attempts -> halts with 0xE4 */
    {
        std::map<uint32_t, std::vector<uint8_t>> disk;
        SimResult r = run_bootrom_sim(rom, disk, 5u);
        bool ok = !r.timed_out && r.led_halted && r.led_ctrl == 0x1E4u
               && r.scratch0 == 0u && !r.any_lba_read
               && r.ddr_writes == 0u && r.ddr_reads == 0u
               && r.sd_sw_reset_count == 3u
               && r.sd_init_clks_pulses == 6u
               && r.uart_log.find("Init SDIO 4-bit... FAIL rc=0x") != std::string::npos;
        report(11, "SD init fails all 3 attempts (0xE4)", ok, r, "");
    }

    std::printf("\nSummary: %d/%d PASSED, %d FAILED\n", passed, passed + failed, failed);
    return (failed == 0) ? 0 : 1;
}
