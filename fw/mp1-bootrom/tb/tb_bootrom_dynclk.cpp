/*
 * Moonphaser SoC v1 BootROM Dynamic-Clock Real-RTL Verilator Testbench
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * Exercises compiled BootROM images on real sukuna_top + mp_uart16550 + mp_sdio
 * RTL across peripheral clock frequencies (50, 75, 100, 150, 200 MHz), fallback
 * values (0, 0xFFFFFFFF, 9,999,999, 1,000,000,001), and boundary values
 * (10,000,000 and 1,000,000,000 Hz), measuring:
 *   - Physical uart_tx_o bit period -> wire baud rate and % error vs 115200 bps
 *   - Physical sd_clk_o period during SD init -> wire init clock (<= 400 kHz)
 *   - Physical sd_clk_o period during SD data transfer -> wire transfer clock (<= 17 MHz)
 *   - Written UART DLL/DLM, SD_CLKDIV (init & xfer), and SD_TIMEOUT registers
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "Vbootrom_dynclk_harness.h"
#include "verilated.h"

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
    return idx > 0;
}

static void write_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void write_rv64_payload(uint8_t *sec, uint32_t marker)
{
    std::memset(sec, 0, 512);
    uint32_t hi = (marker + 0x800u) >> 12;
    uint32_t lo = marker & 0xFFFu;
    uint32_t code[11] = {
        (28u << 7) | 0x17u,
        (0x10010u << 12) | (5u << 7) | 0x37u,
        (hi << 12) | (6u << 7) | 0x37u,
        (lo << 20) | (6u << 15) | (6u << 7) | 0x13u,
        (11u << 20) | (10u << 15) | (6u << 12) | (7u << 7) | 0x33u,
        (7u << 15) | 0x00000463u,
        (0xFFFu << 20) | (6u << 7) | 0x13u,
        ((0x2Cu >> 5) << 25) | (28u << 20) | (5u << 15) | (2u << 12) | ((0x2Cu & 0x1Fu) << 7) | 0x23u,
        ((0x28u >> 5) << 25) | (6u << 20) | (5u << 15) | (2u << 12) | ((0x28u & 0x1Fu) << 7) | 0x23u,
        0x10500073u,
        0xFFDFF06Fu,
    };
    std::memcpy(sec, code, sizeof(code));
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

/* Wire-level SDHC card model driving sd_cmd_i and sd_dat_i[3:0] */
struct SdWireCard {
    const std::map<uint32_t, std::vector<uint8_t>> *disk = nullptr;
    bool prev_clk = false;
    bool app_cmd = false;

    /* CMD RX from host */
    bool rx_active = false;
    int rx_bits = 0;
    uint64_t rx_shift = 0;

    /* CMD TX response to host */
    int resp_delay = 0;
    std::vector<uint8_t> resp_bits;
    size_t resp_idx = 0;
    uint8_t cmd_out = 1;

    /* DAT TX 4-bit block to host */
    int dat_delay = 0;
    std::vector<uint8_t> dat_nibbles;
    size_t dat_idx = 0;
    uint8_t dat_out = 0xF;

    /* Phase tracking */
    bool in_xfer_phase = false;
    uint32_t cmd17_count = 0;

    static uint8_t crc7_step(uint8_t crc, uint8_t bit) {
        uint8_t inv = (bit & 1u) ^ ((crc >> 6) & 1u);
        return (uint8_t)(((crc << 1) & 0x7Fu) ^ (inv ? 0x09u : 0u));
    }

    static uint16_t crc16_step(uint16_t crc, uint8_t bit) {
        uint16_t inv = (uint16_t)((bit & 1u) ^ ((crc >> 15) & 1u));
        return (uint16_t)(((crc << 1) & 0xFFFFu) ^ (inv ? 0x1021u : 0u));
    }

    void push_resp48(uint8_t cmd_idx, uint32_t payload, bool use_crc7) {
        resp_bits.clear();
        resp_idx = 0;
        resp_delay = 2;
        uint8_t crc = 0;
        auto emit = [&](uint8_t b, bool do_crc) {
            resp_bits.push_back(b & 1u);
            if (do_crc) crc = crc7_step(crc, b & 1u);
        };
        emit(0, true); /* start */
        emit(0, true); /* card -> host */
        for (int i = 5; i >= 0; i--) emit((cmd_idx >> i) & 1u, true);
        for (int i = 31; i >= 0; i--) emit((payload >> i) & 1u, true);
        uint8_t c7 = use_crc7 ? crc : 0x7Fu;
        for (int i = 6; i >= 0; i--) emit((c7 >> i) & 1u, false);
        emit(1, false); /* end */
    }

    void push_resp136_cid() {
        resp_bits.clear();
        resp_idx = 0;
        resp_delay = 2;
        resp_bits.push_back(0); /* start */
        resp_bits.push_back(0); /* card -> host */
        for (int i = 0; i < 6; i++) resp_bits.push_back(1);
        uint8_t crc = 0;
        uint8_t cid[15] = {0x03, 0x53, 0x44, 0x4D, 0x50, 0x30, 0x31, 0x80,
                           0x12, 0x34, 0x56, 0x78, 0x01, 0x9A, 0x00};
        for (int b = 0; b < 15; b++) {
            for (int i = 7; i >= 0; i--) {
                uint8_t bit = (cid[b] >> i) & 1u;
                resp_bits.push_back(bit);
                crc = crc7_step(crc, bit);
            }
        }
        for (int i = 6; i >= 0; i--) resp_bits.push_back((crc >> i) & 1u);
        resp_bits.push_back(1);
    }

    void queue_read_block(uint32_t lba) {
        dat_nibbles.clear();
        dat_idx = 0;
        dat_delay = 4;
        std::vector<uint8_t> sec(512, 0);
        if (disk) {
            auto it = disk->find(lba);
            if (it != disk->end() && it->second.size() >= 512)
                sec = it->second;
        }
        dat_nibbles.push_back(0x0); /* start nibble */
        uint16_t crc[4] = {0, 0, 0, 0};
        for (int i = 0; i < 512; i++) {
            uint8_t hi = (sec[i] >> 4) & 0xFu;
            uint8_t lo = sec[i] & 0xFu;
            dat_nibbles.push_back(hi);
            for (int lane = 0; lane < 4; lane++)
                crc[lane] = crc16_step(crc[lane], (hi >> lane) & 1u);
            dat_nibbles.push_back(lo);
            for (int lane = 0; lane < 4; lane++)
                crc[lane] = crc16_step(crc[lane], (lo >> lane) & 1u);
        }
        for (int bit = 15; bit >= 0; bit--) {
            uint8_t nib = 0;
            for (int lane = 0; lane < 4; lane++)
                nib |= (uint8_t)(((crc[lane] >> bit) & 1u) << lane);
            dat_nibbles.push_back(nib);
        }
        dat_nibbles.push_back(0xF); /* end nibble */
    }

    void handle_cmd(uint8_t idx, uint32_t arg) {
        if (app_cmd) {
            app_cmd = false;
            if (idx == 41u) {
                push_resp48(0x3Fu, 0xC0FF8000u, false); /* R3: ready + SDHC */
                return;
            }
            if (idx == 6u) {
                push_resp48(6u, 0x00000900u, true);
                return;
            }
        }
        switch (idx) {
        case 0u:
            break;
        case 8u:
            push_resp48(8u, arg & 0xFFFu, true);
            break;
        case 55u:
            app_cmd = true;
            push_resp48(55u, 0x00000120u, true);
            break;
        case 2u:
            push_resp136_cid();
            break;
        case 3u:
            push_resp48(3u, 0x12340000u, true);
            break;
        case 7u:
            push_resp48(7u, 0x00000700u, true);
            break;
        case 17u:
            in_xfer_phase = true;
            cmd17_count++;
            push_resp48(17u, 0x00000900u, true);
            queue_read_block(arg);
            break;
        default:
            break;
        }
    }

    void step(bool sd_clk, bool sd_cmd_o, bool sd_cmd_oe) {
        bool rise = (!prev_clk && sd_clk);
        bool fall = (prev_clk && !sd_clk);
        prev_clk = sd_clk;

        if (rise) {
            /* Sample host command on rising edge */
            if (sd_cmd_oe) {
                if (!rx_active) {
                    if (!sd_cmd_o) { /* Start bit 0 */
                        rx_active = true;
                        rx_bits = 1;
                        rx_shift = 0;
                    }
                } else {
                    rx_shift = (rx_shift << 1) | (sd_cmd_o ? 1ull : 0ull);
                    rx_bits++;
                    if (rx_bits == 48) {
                        uint8_t idx = (uint8_t)((rx_shift >> 40) & 0x3Fu);
                        uint32_t arg = (uint32_t)((rx_shift >> 8) & 0xFFFFFFFFu);
                        rx_active = false;
                        rx_bits = 0;
                        handle_cmd(idx, arg);
                    }
                }
            } else {
                rx_active = false;
                rx_bits = 0;
            }
        }

        if (fall) {
            /* Update card outputs on falling edge so host samples cleanly on rising edge */
            if (resp_delay > 0) {
                resp_delay--;
                cmd_out = 1;
            } else if (resp_idx < resp_bits.size()) {
                cmd_out = resp_bits[resp_idx++];
            } else {
                cmd_out = 1;
            }

            if (dat_delay > 0) {
                dat_delay--;
                dat_out = 0xF;
            } else if (dat_idx < dat_nibbles.size()) {
                dat_out = dat_nibbles[dat_idx++];
            } else {
                dat_out = 0xF;
            }
        }
    }
};

struct DynClkResult {
    bool completed = false;
    bool timed_out = false;
    uint64_t cycles = 0;
    uint32_t scratch0 = 0;
    uint32_t scratch1 = 0;
    uint32_t led_ctrl = 0;

    /* Captured register writes */
    uint32_t uart_dll = 0;
    uint32_t uart_dlm = 0;
    bool saw_uart_dll = false;
    bool saw_uart_dlm = false;
    uint32_t sd_init_clkdiv = 0;
    uint32_t sd_xfer_clkdiv = 0;
    uint32_t sd_timeout = 0;
    int sd_clkdiv_writes = 0;

    /* Wire-measured periods in clk cycles */
    uint64_t uart_bit_cycles = 0;
    uint64_t sd_init_period_cycles = 0;
    uint64_t sd_xfer_period_cycles = 0;
};

static DynClkResult run_dynclk_sim(const std::vector<uint8_t> &rom,
                                   uint32_t sys_clk_freq_periph,
                                   bool stop_after_xfer_clk = false,
                                   uint64_t max_cycles = 12000000ull)
{
    DynClkResult res;

    /* Build a minimal 1-sector bootable disk at LBA 0 -> payload at LBA 1 */
    std::map<uint32_t, std::vector<uint8_t>> disk;
    std::vector<uint8_t> h0(512, 0), p1(512, 0);
    write_mpbt_header(h0.data(), 1u, 1u, 0x80000000ull, 0x80000000ull);
    write_rv64_payload(p1.data(), 0xD1C10001u);
    disk[0] = h0;
    disk[1] = p1;

    std::vector<uint8_t> ocm(OCM_SIZE, 0);
    std::map<uint64_t, uint8_t> ddr;
    SdWireCard sd_card;
    sd_card.disk = &disk;

    uint32_t sys_led_ctrl = 0;
    uint32_t sys_scratch0 = 0;
    uint32_t sys_scratch1 = 0;
    uint32_t uart_lcr_shadow = 0;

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

    Vbootrom_dynclk_harness *u = new Vbootrom_dynclk_harness;
    u->clk_i = 0;
    u->rst_ni = 0;
    u->enable_i = 1;
    u->uart_rx_i = 1;
    u->sd_cmd_i = 1;
    u->sd_dat_i = 0xF;

    u->m_axi_arready = 0; u->m_axi_rvalid = 0; u->m_axi_rlast = 0; u->m_axi_rresp = 0; u->m_axi_rid = 0;
    u->m_axi_awready = 0; u->m_axi_wready = 0; u->m_axi_bvalid = 0; u->m_axi_bresp = 0; u->m_axi_bid = 0;

    u->uart_awaddr = 0; u->uart_awvalid = 0; u->uart_wdata = 0; u->uart_wstrb = 0; u->uart_wvalid = 0;
    u->uart_bready = 0; u->uart_araddr = 0; u->uart_arvalid = 0; u->uart_rready = 0;

    u->sdio_awaddr = 0; u->sdio_awvalid = 0; u->sdio_wdata = 0; u->sdio_wstrb = 0; u->sdio_wvalid = 0;
    u->sdio_bready = 0; u->sdio_araddr = 0; u->sdio_arvalid = 0; u->sdio_rready = 0;

    for (int i = 0; i < 12; i++) {
        u->clk_i = 1; u->eval();
        u->clk_i = 0; u->eval();
    }
    u->rst_ni = 1;

    /* CPU AXI4 slave FSM */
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

    /* AXI4-Lite sub-transaction bridge for real UART & SDIO RTL */
    enum BridgeTarget { BR_NONE = 0, BR_UART = 1, BR_SDIO = 2 };
    int r_br = BR_NONE;
    bool r_br_ar_sent = false;
    int w_br = BR_NONE;
    bool w_br_aw_sent = false, w_br_w_sent = false;
    uint32_t w_br_addr = 0, w_br_data = 0;
    uint8_t w_br_strb = 0;

    /* Wire timing monitors */
    bool prev_uart_tx = true;
    uint64_t uart_last_edge = 0;
    int uart_edge_count = 0;

    bool prev_sd_clk = false;
    uint64_t sd_last_rise = 0;
    int xfer_clk_edges = 0;

    uint64_t drain_after = 0;
    bool stopping = false;

    while (res.cycles < max_cycles) {
        /* Drive CPU AXI4 slave signals */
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

        /* Drive AXI4-Lite slave signals for real UART & SDIO */
        u->uart_arvalid = (r_br == BR_UART && !r_br_ar_sent);
        u->uart_araddr  = (uint16_t)(raddr & 0xFFCu);
        u->uart_rready  = (r_br == BR_UART);

        u->sdio_arvalid = (r_br == BR_SDIO && !r_br_ar_sent);
        u->sdio_araddr  = (uint16_t)(raddr & 0xFFFCu);
        u->sdio_rready  = (r_br == BR_SDIO);

        u->uart_awvalid = (w_br == BR_UART && !w_br_aw_sent);
        u->uart_awaddr  = (uint16_t)(w_br_addr & 0xFFCu);
        u->uart_wvalid  = (w_br == BR_UART && !w_br_w_sent);
        u->uart_wdata   = w_br_data;
        u->uart_wstrb   = w_br_strb;
        u->uart_bready  = (w_br == BR_UART);

        u->sdio_awvalid = (w_br == BR_SDIO && !w_br_aw_sent);
        u->sdio_awaddr  = (uint16_t)(w_br_addr & 0xFFFCu);
        u->sdio_wvalid  = (w_br == BR_SDIO && !w_br_w_sent);
        u->sdio_wdata   = w_br_data;
        u->sdio_wstrb   = w_br_strb;
        u->sdio_bready  = (w_br == BR_SDIO);

        u->sd_cmd_i = sd_card.cmd_out;
        u->sd_dat_i = sd_card.dat_out;

        u->eval();

        /* Sample handshakes before posedge */
        bool ar_hs = u->m_axi_arvalid && arready;
        bool r_hs  = rvalid && u->m_axi_rready;
        bool aw_hs = u->m_axi_awvalid && awready;
        bool w_hs  = u->m_axi_wvalid && wready;
        bool b_hs  = bvalid && u->m_axi_bready;

        bool u_ar_hs = u->uart_arvalid && u->uart_arready;
        bool u_r_hs  = u->uart_rvalid  && u->uart_rready;
        bool s_ar_hs = u->sdio_arvalid && u->sdio_arready;
        bool s_r_hs  = u->sdio_rvalid  && u->sdio_rready;

        bool u_aw_hs = u->uart_awvalid && u->uart_awready;
        bool u_w_hs  = u->uart_wvalid  && u->uart_wready;
        bool u_b_hs  = u->uart_bvalid  && u->uart_bready;
        bool s_aw_hs = u->sdio_awvalid && u->sdio_awready;
        bool s_w_hs  = u->sdio_wvalid  && u->sdio_wready;
        bool s_b_hs  = u->sdio_bvalid  && u->sdio_bready;

        uint32_t u_rdata = u->uart_rdata;
        uint32_t s_rdata = u->sdio_rdata;

        bool n_arready = arready, n_rvalid = rvalid, n_rlast = rlast;
        int n_rresp = rresp;
        uint64_t n_rbeat[2] = {rbeat[0], rbeat[1]};

        if (ar_hs) {
            raddr = u->m_axi_araddr;
            rid   = u->m_axi_arid;
            rlen  = u->m_axi_arlen;
            rsize = u->m_axi_arsize;
            rbeatno = 0;
            rstate = 1;
            n_arready = false;
        }
        if (r_hs) {
            n_rvalid = false;
            n_rlast = false;
            if (rbeatno > rlen) {
                rstate = 0;
                n_arready = true;
            }
        }
        if (r_br != BR_NONE) {
            if ((r_br == BR_UART && u_ar_hs) || (r_br == BR_SDIO && s_ar_hs))
                r_br_ar_sent = true;
            if ((r_br == BR_UART && u_r_hs) || (r_br == BR_SDIO && s_r_hs)) {
                uint32_t v = (r_br == BR_UART) ? u_rdata : s_rdata;
                uint32_t lane = (uint32_t)((raddr >> 2) & 3u);
                uint32_t words[4] = {0, 0, 0, 0};
                words[lane] = v;
                n_rbeat[0] = (uint64_t)words[0] | ((uint64_t)words[1] << 32);
                n_rbeat[1] = (uint64_t)words[2] | ((uint64_t)words[3] << 32);
                n_rresp = 0;
                n_rvalid = true;
                n_rlast = (rbeatno == rlen);
                rbeatno++;
                r_br = BR_NONE;
                r_br_ar_sent = false;
            }
        } else if (rstate == 1 && !ar_hs && (!rvalid || r_hs) && rbeatno <= rlen) {
            uint64_t beat_addr = (rsize == 4) ? ((raddr & ~15ull) + 16ull * rbeatno) : raddr;
            uint64_t base16 = beat_addr & ~15ull;
            if (beat_addr >= UART0_BASE && beat_addr < UART0_BASE + 0x1000ull) {
                r_br = BR_UART;
                r_br_ar_sent = false;
            } else if (beat_addr >= SDIO_BASE && beat_addr < SDIO_BASE + 0x10000ull) {
                r_br = BR_SDIO;
                r_br_ar_sent = false;
            } else if (beat_addr >= SYSREGS_BASE && beat_addr < SYSREGS_BASE + 0x10000ull) {
                uint32_t off = (uint32_t)(beat_addr & 0xFFFCu);
                uint32_t v = 0;
                switch (off) {
                case 0x00: v = 0x4D505331u; break; /* "MPS1" */
                case 0x04: v = 0x00010000u; break;
                case 0x08: v = 0x00000003u; break; /* DDR cal_done | mmcm_locked */
                case 0x0C: v = sys_led_ctrl; break;
                case 0x1C: v = sys_clk_freq_periph; break;
                case 0x28: v = sys_scratch0; break;
                case 0x2C: v = sys_scratch1; break;
                default: v = 0; break;
                }
                uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                uint32_t words[4] = {0, 0, 0, 0};
                words[lane] = v;
                n_rbeat[0] = (uint64_t)words[0] | ((uint64_t)words[1] << 32);
                n_rbeat[1] = (uint64_t)words[2] | ((uint64_t)words[3] << 32);
                n_rresp = 0;
                n_rvalid = true;
                n_rlast = (rbeatno == rlen);
                rbeatno++;
            } else if ((beat_addr >= BOOTROM_BASE && beat_addr < BOOTROM_BASE + BOOTROM_SIZE) ||
                       (beat_addr >= OCM_BASE && beat_addr < OCM_BASE + OCM_SIZE) ||
                       (beat_addr >= DDR4_BASE && beat_addr < DDR4_END)) {
                for (int k = 0; k < 2; k++) {
                    uint64_t v = 0;
                    for (int b = 0; b < 8; b++)
                        v |= (uint64_t)read_byte(base16 + 8 * k + b) << (8 * b);
                    n_rbeat[k] = v;
                }
                n_rresp = 0;
                n_rvalid = true;
                n_rlast = (rbeatno == rlen);
                rbeatno++;
            } else {
                n_rbeat[0] = 0;
                n_rbeat[1] = 0;
                n_rresp = 3;
                n_rvalid = true;
                n_rlast = (rbeatno == rlen);
                rbeatno++;
            }
        }

        bool n_awready = awready, n_wready = wready, n_bvalid = bvalid;
        int n_bresp = bresp;
        if (aw_hs) {
            waddr = u->m_axi_awaddr;
            wid   = u->m_axi_awid;
            wsize = u->m_axi_awsize;
            wbeatno = 0;
            n_awready = false;
            n_wready = true;
            wstate = 1;
        }
        if (w_br != BR_NONE) {
            if ((w_br == BR_UART && u_aw_hs) || (w_br == BR_SDIO && s_aw_hs))
                w_br_aw_sent = true;
            if ((w_br == BR_UART && u_w_hs) || (w_br == BR_SDIO && s_w_hs))
                w_br_w_sent = true;
            if ((w_br == BR_UART && u_b_hs) || (w_br == BR_SDIO && s_b_hs)) {
                w_br = BR_NONE;
                w_br_aw_sent = false;
                w_br_w_sent = false;
                n_bresp = 0;
                n_bvalid = true;
                wstate = 2;
            }
        } else if (w_hs) {
            uint64_t beat_addr = (wsize == 4) ? ((waddr & ~15ull) + 16ull * wbeatno) : waddr;
            uint64_t base16 = beat_addr & ~15ull;
            uint32_t wwords[4] = { u->m_axi_wdata[0], u->m_axi_wdata[1],
                                   u->m_axi_wdata[2], u->m_axi_wdata[3] };
            uint16_t strb = (uint16_t)u->m_axi_wstrb;
            n_bresp = 0;

            if (beat_addr >= UART0_BASE && beat_addr < UART0_BASE + 0x1000ull) {
                uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                uint32_t off = (uint32_t)(beat_addr & 0xFFCu);
                uint32_t val = wwords[lane];
                if (off == 0x0Cu) uart_lcr_shadow = val & 0xFFu;
                if (off == 0x00u && (uart_lcr_shadow & 0x80u)) {
                    res.uart_dll = val & 0xFFu;
                    res.saw_uart_dll = true;
                }
                if (off == 0x04u && (uart_lcr_shadow & 0x80u)) {
                    res.uart_dlm = val & 0xFFu;
                    res.saw_uart_dlm = true;
                }
                w_br = BR_UART;
                w_br_aw_sent = false;
                w_br_w_sent = false;
                w_br_addr = off;
                w_br_data = val;
                w_br_strb = 0xFu;
                n_wready = false;
            } else if (beat_addr >= SDIO_BASE && beat_addr < SDIO_BASE + 0x10000ull) {
                uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                uint32_t off = (uint32_t)(beat_addr & 0xFFFCu);
                uint32_t val = wwords[lane];
                if (off == 0x04u) { /* SD_CLKDIV */
                    if (res.sd_clkdiv_writes == 0)
                        res.sd_init_clkdiv = val & 0xFFFFu;
                    else
                        res.sd_xfer_clkdiv = val & 0xFFFFu;
                    res.sd_clkdiv_writes++;
                }
                if (off == 0x38u) { /* SD_TIMEOUT */
                    res.sd_timeout = val;
                }
                w_br = BR_SDIO;
                w_br_aw_sent = false;
                w_br_w_sent = false;
                w_br_addr = off;
                w_br_data = val;
                w_br_strb = 0xFu;
                n_wready = false;
            } else {
                if (beat_addr >= SYSREGS_BASE && beat_addr < SYSREGS_BASE + 0x10000ull) {
                    uint32_t lane = (uint32_t)((beat_addr >> 2) & 3u);
                    uint32_t off = (uint32_t)(beat_addr & 0xFFFCu);
                    uint32_t val = wwords[lane];
                    if (off == 0x0Cu) { sys_led_ctrl = val; res.led_ctrl = val; }
                    if (off == 0x28u) { sys_scratch0 = val; res.scratch0 = val; }
                    if (off == 0x2Cu) { sys_scratch1 = val; res.scratch1 = val; }
                } else if (beat_addr >= OCM_BASE && beat_addr < OCM_BASE + OCM_SIZE) {
                    for (int b = 0; b < 16; b++) {
                        if (strb & (1u << b)) {
                            uint64_t pa = base16 + b;
                            if (pa >= OCM_BASE && pa < OCM_BASE + OCM_SIZE)
                                ocm[pa - OCM_BASE] = (uint8_t)((wwords[b / 4] >> (8 * (b % 4))) & 0xFFu);
                        }
                    }
                } else if (beat_addr >= DDR4_BASE && beat_addr < DDR4_END) {
                    for (int b = 0; b < 16; b++) {
                        if (strb & (1u << b)) {
                            uint64_t pa = base16 + b;
                            if (pa >= DDR4_BASE && pa < DDR4_END)
                                ddr[pa] = (uint8_t)((wwords[b / 4] >> (8 * (b % 4))) & 0xFFu);
                        }
                    }
                }
                wbeatno++;
                if (u->m_axi_wlast) {
                    n_wready = false;
                    n_bvalid = true;
                    wstate = 2;
                }
            }
        }
        if (b_hs) {
            n_bvalid = false;
            n_awready = true;
            wstate = 0;
        }

        /* Posedge */
        u->clk_i = 1;
        u->eval();

        arready = n_arready; rvalid = n_rvalid; rlast = n_rlast; rresp = n_rresp;
        rbeat[0] = n_rbeat[0]; rbeat[1] = n_rbeat[1];
        awready = n_awready; wready = n_wready; bvalid = n_bvalid; bresp = n_bresp;

        /* Observe physical wire outputs after posedge */
        bool cur_uart_tx = (u->uart_tx_o != 0);
        if (cur_uart_tx != prev_uart_tx) {
            if (uart_edge_count == 2 || uart_edge_count == 3) {
                /* First character is '\r' (0x0D = b0:1, b1:0, b2:1).
                   Edge 0 is idle->start(0), edge 1 is start->b0(1) (fractional phase),
                   edge 2 is b0->b1 and edge 3 is b1->b2: exact 16 * div_eff data bits. */
                uint64_t dt = res.cycles - uart_last_edge;
                if (dt > 0 && (res.uart_bit_cycles == 0 || dt < res.uart_bit_cycles))
                    res.uart_bit_cycles = dt;
            }
            uart_last_edge = res.cycles;
            uart_edge_count++;
            prev_uart_tx = cur_uart_tx;
        }

        bool cur_sd_clk = (u->sd_clk_o != 0);
        if (!prev_sd_clk && cur_sd_clk) {
            if (sd_last_rise > 0) {
                uint64_t dt = res.cycles - sd_last_rise;
                /* Ignore long idle gaps between commands */
                if (dt >= 2 && dt <= 10000) {
                    if (res.sd_clkdiv_writes <= 1) {
                        if (res.sd_init_period_cycles == 0 || dt < res.sd_init_period_cycles)
                            res.sd_init_period_cycles = dt;
                    } else {
                        if (res.sd_xfer_period_cycles == 0 || dt < res.sd_xfer_period_cycles)
                            res.sd_xfer_period_cycles = dt;
                        xfer_clk_edges++;
                    }
                }
            }
            sd_last_rise = res.cycles;
        }
        prev_sd_clk = cur_sd_clk;

        /* Step wire SDHC card model */
        sd_card.step(cur_sd_clk, u->sd_cmd_o != 0, u->sd_cmd_oe != 0);

        /* Negedge */
        u->clk_i = 0;
        u->eval();
        res.cycles++;

        if (stop_after_xfer_clk && xfer_clk_edges >= 16 && res.uart_bit_cycles > 0 &&
            res.sd_init_period_cycles > 0 && res.sd_xfer_period_cycles > 0) {
            res.completed = true;
            break;
        }

        if (!stopping && (res.scratch0 != 0 || (res.led_ctrl & 0x100u))) {
            stopping = true;
            drain_after = res.cycles + 200;
        }
        if (stopping && res.cycles >= drain_after) {
            res.completed = (res.scratch0 == 0xD1C10001u);
            break;
        }
    }

    if (!res.completed && !stopping)
        res.timed_out = true;

    delete u;
    return res;
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    std::string hex_after = "../bootrom.hex";
    std::string hex_before;
    for (int i = 1; i < argc; i++) {
        if (!std::strncmp(argv[i], "+hex=", 5))
            hex_after = argv[i] + 5;
        else if (!std::strncmp(argv[i], "+before=", 8))
            hex_before = argv[i] + 8;
    }

    std::vector<uint8_t> rom_after, rom_before;
    if (!load_bootrom_hex(hex_after, rom_after))
        return 2;
    if (!hex_before.empty() && !load_bootrom_hex(hex_before, rom_before))
        return 2;

    int passed = 0, failed = 0;

    auto check_wire_freq = [&](const char *label, const std::vector<uint8_t> &rom,
                               uint32_t hz, bool expect_pass) {
        DynClkResult r = run_dynclk_sim(rom, hz, false, 15000000ull);
        double uart_baud = (r.uart_bit_cycles > 0) ? ((double)hz / (double)r.uart_bit_cycles) : 0.0;
        double uart_err  = (uart_baud > 0.0) ? ((uart_baud - 115200.0) / 115200.0 * 100.0) : 999.0;
        double sd_init_khz = (r.sd_init_period_cycles > 0) ? ((double)hz / (double)r.sd_init_period_cycles / 1000.0) : 9999.0;
        double sd_xfer_mhz = (r.sd_xfer_period_cycles > 0) ? ((double)hz / (double)r.sd_xfer_period_cycles / 1e6) : 9999.0;

        bool spec_ok = r.completed && !r.timed_out
                    && std::fabs(uart_err) <= 1.0
                    && sd_init_khz > 0.0 && sd_init_khz <= 400.001
                    && sd_xfer_mhz > 0.0 && sd_xfer_mhz <= 17.001;
        bool test_ok = (spec_ok == expect_pass);
        if (test_ok) passed++; else failed++;

        std::printf("[%s] %-26s hz=%10u | UART div=%3u (DLL=0x%02X DLM=0x%02X) wire=%9.2f bps (%+6.2f%%) | "
                    "SD init_div=%4u wire=%6.2f kHz | xfer_div=%2u wire=%6.3f MHz | timeout=%7u | boot=%d cyc=%lu\n",
                    test_ok ? "PASS" : "FAIL", label, hz,
                    (r.uart_dlm << 8) | r.uart_dll, r.uart_dll, r.uart_dlm,
                    uart_baud, uart_err,
                    r.sd_init_clkdiv, sd_init_khz,
                    r.sd_xfer_clkdiv, sd_xfer_mhz,
                    r.sd_timeout, (int)r.completed, (unsigned long)r.cycles);
    };

    std::printf("=== 1. AFTER-FIX ROM: Real mp_sdio + mp_uart16550 RTL across 50/75/100/150/200 MHz ===\n");
    const uint32_t freqs[] = {50000000u, 75000000u, 100000000u, 150000000u, 200000000u};
    for (uint32_t hz : freqs) {
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "AFTER  %u MHz", hz / 1000000u);
        check_wire_freq(lbl, rom_after, hz, true);
    }

    if (!rom_before.empty()) {
        std::printf("\n=== 2. BEFORE-FIX ROM: Confirm FAIL at 150 & 200 MHz on real RTL ===\n");
        check_wire_freq("BEFORE 150 MHz (expect FAIL)", rom_before, 150000000u, false);
        check_wire_freq("BEFORE 200 MHz (expect FAIL)", rom_before, 200000000u, false);
    }

    std::printf("\n=== 3. Fallback & Boundary Tests (real RTL) ===\n");
    struct EdgeCase {
        const char *name;
        uint32_t reg_val;
        uint32_t exp_uart_div;
        uint32_t exp_init_div;
        uint32_t exp_xfer_div;
        uint32_t exp_timeout;
    };
    const EdgeCase edges[] = {
        {"Fallback 0 -> 100M",            0u,           54u,  124u,  2u, 3333333u},
        {"Fallback 0xFFFFFFFF -> 100M",   0xFFFFFFFFu,  54u,  124u,  2u, 3333333u},
        {"Fallback 9,999,999 -> 100M",    9999999u,     54u,  124u,  2u, 3333333u},
        {"Fallback 1,000,000,001 -> 100M",1000000001u,  54u,  124u,  2u, 3333333u},
        {"Boundary 10,000,000 (accept)",  10000000u,     5u,   12u,  0u, 1000000u},
        {"Boundary 1,000,000,000 (accept)",1000000000u, 543u, 1249u, 29u, 3333333u},
    };
    for (const auto &e : edges) {
        /* For 1 GHz, stop once transfer clock is measured on wire so sim stays fast */
        bool fast_stop = (e.reg_val == 1000000000u);
        DynClkResult r = run_dynclk_sim(rom_after, e.reg_val, fast_stop, 30000000ull);
        uint32_t got_uart_div = (r.uart_dlm << 8) | r.uart_dll;
        uint64_t exp_uart_bit = 16ull * e.exp_uart_div;
        /* mp_sdio clamps CLKDIV == 0 to effective divider 1 (clkdiv_eff). */
        uint64_t exp_init_eff = (e.exp_init_div == 0u) ? 1ull : e.exp_init_div;
        uint64_t exp_xfer_eff = (e.exp_xfer_div == 0u) ? 1ull : e.exp_xfer_div;
        uint64_t exp_init_per = 2ull * (exp_init_eff + 1ull);
        uint64_t exp_xfer_per = 2ull * (exp_xfer_eff + 1ull);
        bool ok = r.completed && !r.timed_out
               && r.saw_uart_dll && r.saw_uart_dlm
               && got_uart_div == e.exp_uart_div
               && r.sd_init_clkdiv == e.exp_init_div
               && r.sd_xfer_clkdiv == e.exp_xfer_div
               && r.sd_timeout == e.exp_timeout
               && r.uart_bit_cycles == exp_uart_bit
               && r.sd_init_period_cycles == exp_init_per
               && r.sd_xfer_period_cycles == exp_xfer_per;
        if (ok) passed++; else failed++;
        std::printf("[%s] %-32s reg=%10u | UART=%3u (DLL=0x%02X DLM=0x%02X, bit=%4lu cyc) | "
                    "init=%4u (per=%4lu) | xfer=%2u (per=%2lu) | timeout=%7u | cyc=%lu\n",
                    ok ? "PASS" : "FAIL", e.name, e.reg_val,
                    got_uart_div, r.uart_dll, r.uart_dlm, (unsigned long)r.uart_bit_cycles,
                    r.sd_init_clkdiv, (unsigned long)r.sd_init_period_cycles,
                    r.sd_xfer_clkdiv, (unsigned long)r.sd_xfer_period_cycles,
                    r.sd_timeout, (unsigned long)r.cycles);
    }

    std::printf("\nSummary: %d/%d PASSED, %d FAILED\n", passed, passed + failed, failed);
    return (failed == 0) ? 0 : 1;
}
