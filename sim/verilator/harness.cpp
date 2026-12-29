/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The Verilator system harness: atg_top in the KC705's shape (64-byte
 * lines, 512-bit AXI: a beat is VlWide<16>, sim/verilator/run.sh passes
 * the KC705's parameters with -G) with a DDR model on its master port and
 * a host on its register port that uses include/ghci_regs.h, as the
 * zedBSD driver will.
 * The scene: identification, the aperture, a FILL and a COPY checked
 * against a C++ reference, a word read back through DBG_ADDR/DATA, then a
 * FILL and a FENCE through the ring (include/ghci_packets.h) with the
 * fence's interrupt.  COMPUTE: the compute scene of sim/vec/cs_scene.txt
 * instead; RASTER, SHADE, TEX: the raster, shaded and textured scenes, the
 * colour buffer to a PNG (sim/verilator/run.sh); MSAA: the multisampling
 * scene (a case whose words differ named), the resolved image to a PNG;
 * CORE: the Vulkan 1.0 core scene (sim/vec/core_scene.txt), CAPS[30].
 * Prints "PASS verilator" on success.
 */

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>

#include "Vatg_top.h"
#include "verilated.h"

extern "C" {
#include "ghci_cmd.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"
}

namespace {

constexpr uint32_t MEM_BYTES = 1u << 20;
constexpr int BEAT_BYTES = 64;	/* DATA_W 512 */
constexpr int BEAT_WORDS = BEAT_BYTES / 4;
#if defined(MSAA) || defined(CORE)
constexpr long MAX_CYCLES = 40000000;
#else
constexpr long MAX_CYCLES = 20000000;
#endif

struct Burst {
	uint32_t addr;
	unsigned len;
	unsigned beat;
};

Vatg_top *top;
std::vector<uint8_t> mem(MEM_BYTES);
std::deque<Burst> ar_q, aw_q;
std::deque<int> b_q;
uint64_t cycles;
unsigned errors;

uint32_t peek32(uint32_t a)
{
	return mem[a] | mem[a + 1] << 8 | mem[a + 2] << 16 | (uint32_t)mem[a + 3] << 24;
}

void poke32(uint32_t a, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		mem[a + i] = (uint8_t)(v >> (8 * i));
}

constexpr uint32_t RING_BASE_ADDR = 0x60000;
uint32_t ring_wp = 0;

void ring_put(uint32_t v)
{
	poke32(RING_BASE_ADDR + 4 * ring_wp, v);
	ring_wp++;
}

/*
 * One clock: drive the memory's outputs from its state, see the
 * handshakes as they stand before the edge, make the edge, then update
 * the state.
 */
void tick()
{
	top->m_awready = 1;
	top->m_arready = 1;
	top->m_wready = !aw_q.empty();
	top->m_bvalid = !b_q.empty();
	top->m_bresp = 0;
	top->m_rvalid = !ar_q.empty();
	top->m_rresp = 0;
	top->m_rlast = 0;
	for (int k = 0; k < BEAT_WORDS; k++)
		top->m_rdata[k] = 0;
	if (!ar_q.empty()) {
		const Burst &r = ar_q.front();
		for (int k = 0; k < BEAT_WORDS; k++)
			top->m_rdata[k] = peek32((r.addr + r.beat * BEAT_BYTES + 4 * k) % MEM_BYTES);
		top->m_rlast = r.beat == r.len;
	}
	top->clk = 0;
	top->eval();

	bool aw = top->m_awvalid && top->m_awready;
	bool ar = top->m_arvalid && top->m_arready;
	bool w = top->m_wvalid && top->m_wready;
	bool b = top->m_bvalid && top->m_bready;
	bool r = top->m_rvalid && top->m_rready;
	Burst naw = {top->m_awaddr, top->m_awlen, 0};
	Burst nar = {top->m_araddr, top->m_arlen, 0};
	uint32_t wdata[BEAT_WORDS];
	for (int k = 0; k < BEAT_WORDS; k++)
		wdata[k] = top->m_wdata[k];
	uint64_t wstrb = top->m_wstrb;
	bool wlast = top->m_wlast;

	top->clk = 1;
	top->eval();
	cycles++;

	if (w) {
		Burst &cur = aw_q.front();
		for (int i = 0; i < BEAT_BYTES; i++)
			if (wstrb >> i & 1)
				mem[(cur.addr + cur.beat * BEAT_BYTES + i) % MEM_BYTES] =
				    (uint8_t)(wdata[i / 4] >> (8 * (i % 4)));
		if (wlast != (cur.beat == cur.len)) {
			std::printf("FAIL verilator: WLAST on beat %u of %u\n", cur.beat, cur.len);
			errors++;
		}
		if (cur.beat == cur.len) {
			aw_q.pop_front();
			b_q.push_back(0);
		} else {
			cur.beat++;
		}
	}
	if (aw)
		aw_q.push_back(naw);
	if (b)
		b_q.pop_front();
	if (r) {
		Burst &cur = ar_q.front();
		if (cur.beat == cur.len)
			ar_q.pop_front();
		else
			cur.beat++;
	}
	if (ar)
		ar_q.push_back(nar);
	if (cycles > MAX_CYCLES) {
		std::printf("FAIL verilator: timeout\n");
		std::exit(1);
	}
}

void host_write(uint32_t off, uint32_t value)
{
	top->s_awaddr = off;
	top->s_awid = 1;
	top->s_awvalid = 1;
	/* The ready signals are combinational from the slave's state: look at
	 * them before each edge. */
	while (true) {
		top->clk = 0;
		top->eval();
		bool ready = top->s_awready;
		tick();
		if (ready)
			break;
	}
	top->s_awvalid = 0;
	if (off & 4) {
		top->s_wdata = (uint64_t)value << 32;
		top->s_wstrb = 0xF0;
	} else {
		top->s_wdata = (uint64_t)value;
		top->s_wstrb = 0x0F;
	}
	top->s_wlast = 1;
	top->s_wvalid = 1;
	while (true) {
		top->clk = 0;
		top->eval();
		bool ready = top->s_wready;
		tick();
		if (ready)
			break;
	}
	top->s_wvalid = 0;
	top->s_bready = 1;
	while (true) {
		top->clk = 0;
		top->eval();
		bool valid = top->s_bvalid;
		tick();
		if (valid)
			break;
	}
	top->s_bready = 0;
}

uint32_t host_read(uint32_t off)
{
	top->s_araddr = off;
	top->s_arid = 2;
	top->s_arlen = 0;
	top->s_arvalid = 1;
	while (true) {
		top->clk = 0;
		top->eval();
		bool ready = top->s_arready;
		tick();
		if (ready)
			break;
	}
	top->s_arvalid = 0;
	top->s_rready = 1;
	uint64_t data;
	while (true) {
		top->clk = 0;
		top->eval();
		bool valid = top->s_rvalid;
		data = top->s_rdata;
		tick();
		if (valid)
			break;
	}
	top->s_rready = 0;
	return (off & 4) ? (uint32_t)(data >> 32) : (uint32_t)data;
}

void expect(const char *what, uint32_t got, uint32_t want)
{
	if (got != want) {
		std::printf("FAIL verilator: %s = %08x, expected %08x\n", what, got, want);
		errors++;
	}
}

void wait_clear(uint32_t bits)
{
	for (int i = 0; i < 100000; i++)
		if (!(host_read(GHCI_STATUS) & bits))
			return;
	std::printf("FAIL verilator: STATUS %08x stays\n", bits);
	errors++;
}

bool start_cpfw()
{
	if (!(host_read(GHCI_REG_BOOT_CAPS) & GHCI_BOOT_CAP_CPFW))
		return true;
	uint32_t status = host_read(GHCI_CPFW_STATUS);
	if (!(status & GHCI_CPFW_STATUS_READY) || (status & GHCI_CPFW_STATUS_FAULT)) {
		std::printf("FAIL verilator: CPFW_STATUS %08x before RUN\n", status);
		errors++;
		return false;
	}
	host_write(GHCI_CPFW_CTRL, GHCI_CPFW_CTRL_RUN);
	/* boot.S clears ~49 KiB .bss + main() zeroes object/heap/prot/mmu tables (~260k+ cycles). */
	for (int i = 0; i < 20000; i++) {
		for (int t = 0; t < 64; t++)
			tick();
		status = host_read(GHCI_CPFW_STATUS);
		if ((status & 0xFF09u) == 0x0201u)
			return true;
		if ((status & GHCI_CPFW_STATUS_FAULT) || GHCI_CPFW_STATUS_STATE(status) == 0xEEu)
			break;
	}
	std::printf("FAIL verilator: CPFW_STATUS %08x (cycles %llu): firmware did not start\n",
	    status, (unsigned long long)cycles);
	errors++;
	return false;
}

bool query_caps(uint32_t ring_base, uint32_t caps_buf, uint32_t fence_addr, uint32_t cap_words[192])
{
	for (int i = 0; i < 192; i++)
		poke32(caps_buf + i * 4, 0);
	poke32(fence_addr, 0);

	uint32_t wp = 0;
	/* CMD_QUERY_CAPS: opcode 0x15, dwords 5 */
	poke32(ring_base + 4 * wp++, 0x00000515u);
	poke32(ring_base + 4 * wp++, caps_buf);
	poke32(ring_base + 4 * wp++, 0u);
	poke32(ring_base + 4 * wp++, 768u);
	poke32(ring_base + 4 * wp++, 0u);
	/* CMD_FENCE: opcode 0x33, dwords 6 (flag bit 1 = MEM_WRITE) */
	poke32(ring_base + 4 * wp++, 0x00000633u);
	poke32(ring_base + 4 * wp++, fence_addr);
	poke32(ring_base + 4 * wp++, 0u);
	poke32(ring_base + 4 * wp++, 0xCAFE0001u);
	poke32(ring_base + 4 * wp++, 0u);
	poke32(ring_base + 4 * wp++, 2u);

	host_write(GHCI_RING_BASE, ring_base);
	host_write(GHCI_RING_SIZE, 0x1000);
	host_write(GHCI_CTRL, GHCI_CTRL_RUN);
	host_write(GHCI_RING_WPTR, wp);

	bool ok = false;
	uint32_t st = 0;
	for (int i = 0; i < 200000; i++) {
		tick();
		if (peek32(fence_addr) == 0xCAFE0001u) {
			ok = true;
			break;
		}
		if ((i & 255) == 255) {
			st = host_read(GHCI_STATUS);
			if (st & GHCI_STATUS_FAULTED)
				break;
		}
	}
	uint32_t fi = 0, fa = 0, rp = 0;
	if (!ok) {
		st = host_read(GHCI_STATUS);
		fi = host_read(GHCI_FAULT_INFO);
		fa = host_read(GHCI_FAULT_ADDR);
		rp = host_read(GHCI_RING_RPTR);
	}
	host_write(GHCI_CTRL, GHCI_CTRL_RESET);
	for (int i = 0; i < 100000 && (host_read(GHCI_CTRL) & GHCI_CTRL_RESET); i++)
		;
	if (!ok) {
		std::printf("FAIL verilator: CMD_QUERY_CAPS %s (STATUS %08x FAULT_INFO %08x FAULT_ADDR %08x RPTR %08x)\n",
		    (st & GHCI_STATUS_FAULTED) ? "FAULTED" : "timeout", st, fi, fa, rp);
		errors++;
		return false;
	}
	for (int i = 0; i < 192; i++)
		cap_words[i] = peek32(caps_buf + i * 4);
	return true;
}

void wait_fence(uint32_t addr, uint32_t seq)
{
	for (int i = 0; i < 2000000; i++) {
		tick();
		if (peek32(addr) == seq) {
			for (int j = 0; j < 2000 &&
			    (host_read(GHCI_RING_RPTR) != ring_wp ||
			    !(host_read(GHCI_STATUS) & GHCI_STATUS_RING_EMPTY)); j++)
				;
			return;
		}
		if ((i & 255) == 255) {
			uint32_t st = host_read(GHCI_STATUS);
			uint32_t irq = host_read(GHCI_IRQ_STATUS);
			if ((st & GHCI_STATUS_FAULTED) || (irq & GHCI_IRQ_FAULT)) {
				std::printf("FAIL verilator: FAULT during basic (STATUS %08x IRQ %08x FAULT_INFO %08x FAULT_ADDR %08x RPTR %08x)\n",
				    st, irq, host_read(GHCI_FAULT_INFO), host_read(GHCI_FAULT_ADDR), host_read(GHCI_RING_RPTR));
				errors++;
				return;
			}
		}
	}
	std::printf("FAIL verilator: fence timeout at 0x%05x (got %08x, want %08x, RPTR %08x)\n",
	    addr, peek32(addr), seq, host_read(GHCI_RING_RPTR));
	errors++;
}

void emit_mmu_setup()
{
	/* CMD_MMU_ENABLE (0x18, 6 dwords): init PT at 0x70000 (4 KiB) */
	ring_put(0x00000618u);
	ring_put(0u);
	ring_put(0x70000u);
	ring_put(0u);
	ring_put(0x1000u);
	ring_put(0u);
	/* CMD_SESSION_OPEN (0x12, 6 dwords): session 1, PT at 0x71000 (4 KiB) */
	ring_put(0x00000612u);
	ring_put(1u);
	ring_put(0u);
	ring_put(0x71000u);
	ring_put(0u);
	ring_put(0x1000u);
	/* CMD_BIND_SESSION (0x14, 2 dwords): bind session 1 */
	ring_put(0x00000214u);
	ring_put(1u);
	/* CMD_VM_MAP (0x10, 16 dwords): identity-map 0x10000..0x4FFFF RW */
	ring_put(0x00001010u);
	ring_put(1u);
	ring_put(3u); /* READ | WRITE */
	ring_put(0u);
	ring_put(0x10000u);
	ring_put(0u);
	ring_put(0x10000u);
	ring_put(0u);
	ring_put(0x40000u);
	ring_put(0u);
	ring_put(0x72000u);
	ring_put(0u);
	ring_put(0x2000u);
	ring_put(0u);
	ring_put(0x74000u);
	ring_put(0u);
}

void cmd_fill_buffer(uint32_t dst, uint32_t size_bytes, uint32_t pattern, std::vector<uint8_t> &ref)
{
	/* CMD_FILL_BUFFER (0x43, 5 dwords) */
	ring_put(0x00000543u);
	ring_put(dst);
	ring_put(0u);
	ring_put(size_bytes);
	ring_put(pattern);
	for (uint32_t off = 0; off < size_bytes; off += 4)
		for (int i = 0; i < 4; i++)
			ref[dst + off + i] = (uint8_t)(pattern >> (8 * i));
}

void cmd_copy_image(uint32_t src, uint32_t ss, uint32_t dst, uint32_t ds,
    unsigned sx, unsigned sy, unsigned dx, unsigned dy, unsigned w, unsigned h,
    std::vector<uint8_t> &ref)
{
	/* CMD_COPY_IMAGE (0x41, 11 dwords), linear BGRA8 (0x28) */
	ring_put(0x00000B41u);
	ring_put(src);
	ring_put(0u);
	ring_put(dst);
	ring_put(0u);
	ring_put(ss);
	ring_put(ds);
	ring_put(GHCI_XY(sx, sy));
	ring_put(GHCI_XY(dx, dy));
	ring_put(GHCI_XY(w, h));
	ring_put(GHCI_FMT_B8G8R8A8_UNORM);
	for (unsigned y = 0; y < h; y++)
		for (unsigned x = 0; x < w; x++) {
			uint32_t a = dst + (dy + y) * ds + (dx + x) * 4;
			uint32_t b = src + (sy + y) * ss + (sx + x) * 4;
			for (int i = 0; i < 4; i++)
				ref[a + i] = ref[b + i];
		}
}

void cmd_blit_rect(uint32_t src, uint32_t ss, uint32_t dst, uint32_t ds,
    unsigned sx, unsigned sy, unsigned dx, unsigned dy, unsigned w, unsigned h,
    std::vector<uint8_t> &ref)
{
	/* CMD_BLIT (0x42, 12 dwords), linear BGRA8 -> BGRA8 */
	ring_put(0x00000C42u);
	ring_put(src);
	ring_put(0u);
	ring_put(dst);
	ring_put(0u);
	ring_put(ss);
	ring_put(ds);
	ring_put(GHCI_XY(sx, sy));
	ring_put(GHCI_XY(sx + w, sy + h));
	ring_put(GHCI_XY(dx, dy));
	ring_put(GHCI_XY(dx + w, dy + h));
	ring_put(GHCI_FMT_B8G8R8A8_UNORM | (GHCI_FMT_B8G8R8A8_UNORM << 8));
	for (unsigned y = 0; y < h; y++)
		for (unsigned x = 0; x < w; x++) {
			uint32_t a = dst + (dy + y) * ds + (dx + x) * 4;
			uint32_t b = src + (sy + y) * ss + (sx + x) * 4;
			for (int i = 0; i < 4; i++)
				ref[a + i] = ref[b + i];
		}
}

void cmd_fence(uint32_t addr, uint32_t seq, uint32_t flags)
{
	/* CMD_FENCE (0x33, 6 dwords) */
	ring_put(0x00000633u);
	ring_put(addr);
	ring_put(0u);
	ring_put(seq);
	ring_put(0u);
	ring_put(flags);
}


#if defined(RASTER) || defined(SHADE) || defined(TEX) || defined(MSAA) || defined(CORE)
/* The ring of the scene (RING_SIZE: bytes), the RING_RPTR wait,
 * and the image written to the PNG. */
#if defined(CORE)
#define SCENE_NAME "core"
#define SCENE_RING 0xF0000u
#define SCENE_RING_LOG2 16
#define SCENE_WAIT 8000000
#define SCENE_APER_LIMIT 0x100000u
#define PNG_W 32u
#define PNG_H 24u
#define PNG_STRIDE 128u
#elif defined(MSAA)
#define SCENE_NAME "msaa"
#define SCENE_RING 0xF0000u
#define SCENE_RING_LOG2 16
#define SCENE_WAIT 4000000
#define SCENE_APER_LIMIT 0x100000u
#define PNG_W 32u
#define PNG_H 24u
#define PNG_STRIDE 128u
#elif defined(TEX)
#define SCENE_NAME "tex"
#elif defined(SHADE)
#define SCENE_NAME "shade"
#else
#define SCENE_NAME "raster"
#endif
#ifndef SCENE_APER_LIMIT
#define SCENE_APER_LIMIT 0x100000u
#endif
#ifndef SCENE_RING
#define SCENE_RING 0xF0000u
#define SCENE_RING_LOG2 16
#define SCENE_WAIT 1000000
#define PNG_W 64u
#define PNG_H 48u
#define PNG_STRIDE 256u
#endif
uint32_t crc_table[256];

uint32_t crc32(const uint8_t *p, size_t n, uint32_t c = 0xFFFFFFFFu)
{
	if (!crc_table[1])
		for (uint32_t i = 0; i < 256; i++) {
			uint32_t v = i;
			for (int k = 0; k < 8; k++)
				v = v & 1 ? 0xEDB88320u ^ (v >> 1) : v >> 1;
			crc_table[i] = v;
		}
	for (size_t i = 0; i < n; i++)
		c = crc_table[(c ^ p[i]) & 255] ^ (c >> 8);
	return c;
}

void put_be32(std::vector<uint8_t> &v, uint32_t x)
{
	for (int i = 3; i >= 0; i--)
		v.push_back((uint8_t)(x >> (8 * i)));
}

void png_chunk(FILE *f, const char *type, const std::vector<uint8_t> &data)
{
	std::vector<uint8_t> c;
	put_be32(c, (uint32_t)data.size());
	c.insert(c.end(), type, type + 4);
	c.insert(c.end(), data.begin(), data.end());
	uint32_t crc = crc32(c.data() + 4, c.size() - 4) ^ 0xFFFFFFFFu;
	put_be32(c, crc);
	fwrite(c.data(), 1, c.size(), f);
}

/* An RGBA PNG of the BGRA8 image at base (stored deflate blocks, no zlib). */
void write_png(const char *path, uint32_t base, unsigned w, unsigned h, unsigned stride)
{
	std::vector<uint8_t> raw;
	for (unsigned y = 0; y < h; y++) {
		raw.push_back(0);
		for (unsigned x = 0; x < w; x++) {
			uint32_t p = peek32(base + y * stride + x * 4);
			raw.push_back((uint8_t)(p >> 16));
			raw.push_back((uint8_t)(p >> 8));
			raw.push_back((uint8_t)p);
			raw.push_back(255);
		}
	}
	std::vector<uint8_t> z = {0x78, 0x01};
	uint32_t a = 1, b = 0;
	for (uint8_t c : raw) {
		a = (a + c) % 65521;
		b = (b + a) % 65521;
	}
	for (size_t off = 0; off < raw.size(); off += 65535) {
		size_t n = std::min<size_t>(65535, raw.size() - off);
		z.push_back(off + n == raw.size() ? 1 : 0);
		z.push_back((uint8_t)n);
		z.push_back((uint8_t)(n >> 8));
		z.push_back((uint8_t)~n);
		z.push_back((uint8_t)(~n >> 8));
		z.insert(z.end(), raw.begin() + off, raw.begin() + off + n);
	}
	put_be32(z, (b << 16) | a);
	FILE *f = std::fopen(path, "wb");
	if (!f)
		return;
	static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
	fwrite(sig, 1, 8, f);
	std::vector<uint8_t> ihdr;
	put_be32(ihdr, w);
	put_be32(ihdr, h);
	ihdr.insert(ihdr.end(), {8, 6, 0, 0, 0});
	png_chunk(f, "IHDR", ihdr);
	png_chunk(f, "IDAT", z);
	png_chunk(f, "IEND", {});
	std::fclose(f);
}

/* The scene of sim/vec/raster_scene.txt (reference generator rx-raster-scene; SHADE:
 * sim/vec/shade_scene.txt, rx-shade-scene; TEX: sim/vec/tex_scene.txt,
 * rx-tex-scene; MSAA: sim/vec/msaa_scene.txt, rx-msaa-scene)
 * through the ring; the colour and depth buffers against the model (a C
 * line starts a case, reported by name when its words differ); the colour
 * buffer at 0x20000 to build/verilator/raster.png (shade.png, tex.png;
 * msaa.png: the resolved image of the RESOLVE case; core.png: the
 * colour of its first case).  CORE: CAPS[30] and CAPS[9], and the FMT
 * capability's words of the F lines (F vkformat optimal linear buffer
 * limits). */
int scene_main()
{
	FILE *f = std::fopen("sim/vec/" SCENE_NAME "_scene.txt", "r");
	if (!f) {
		std::printf("FAIL verilator " SCENE_NAME ": no sim/vec/" SCENE_NAME "_scene.txt\n");
		return 1;
	}
	const uint32_t ring = SCENE_RING;
	uint32_t wp = 0, a, v, nr;
	uint32_t wait_addr = 0, wait_val = 0;
	bool wait_set = false;
	char k[4], name[64] = "";
	std::vector<uint32_t> ring_words;
	std::vector<std::pair<uint32_t, uint32_t>> exp;
	std::vector<std::pair<size_t, std::string>> cases;	/* (first E line, name) */
	std::vector<std::vector<uint32_t>> fmts;	/* F lines */
	if (std::fscanf(f, "%3s %u", k, &nr) != 2)
		return 1;
	while (std::fscanf(f, "%3s", k) == 1) {
		if (k[0] == 'I' && std::fscanf(f, "%x %x", &a, &v) == 2)
			poke32(a, v);
		else if (k[0] == 'R' && std::fscanf(f, "%x", &v) == 1)
			ring_words.push_back(v);
		else if (k[0] == 'W' && std::fscanf(f, "%x %x", &a, &v) == 2) {
			wait_addr = a;
			wait_val = v;
			wait_set = true;
		} else if (k[0] == 'E' && std::fscanf(f, "%x %x", &a, &v) == 2)
			exp.push_back({a, v});
		else if (k[0] == 'C' && std::fscanf(f, "%63s", name) == 1)
			cases.push_back({exp.size(), name});
		else if (k[0] == 'F') {
			std::vector<uint32_t> w(5);
			if (std::fscanf(f, "%x %x %x %x %x", &w[0], &w[1], &w[2], &w[3], &w[4]) == 5)
				fmts.push_back(w);
		}
	}
	std::fclose(f);
#if defined(TEX) || defined(MSAA) || defined(CORE)
	uint32_t cap_words[192] = {};
	query_caps(0xF4000u, 0xF5000u, 0xF6000u, cap_words);
#endif
#ifdef TEX
#if defined(CFG_TU_ENABLE_BILINEAR) && (CFG_TU_ENABLE_BILINEAR != 0)
	expect("EXT_CAP_FMT0[16] (bilinear)", (cap_words[GHCI_CAP_WORD_EXT_CAP_FMT0] >> 16) & 1, 1);
#else
	expect("EXT_CAP_FMT0[16] (bilinear)", (cap_words[GHCI_CAP_WORD_EXT_CAP_FMT0] >> 16) & 1, 0);
#endif
#if defined(CFG_TU_ENABLE_FFILT) && (CFG_TU_ENABLE_FFILT != 0)
	expect("DEVICE_CAPS[25] (texture filter)", (cap_words[GHCI_CAP_WORD_DEVICE_CAPS] >> 25) & 1, 1);
#else
	expect("DEVICE_CAPS[25] (texture filter)", (cap_words[GHCI_CAP_WORD_DEVICE_CAPS] >> 25) & 1, 0);
#endif
#endif
#if defined(MSAA) || defined(CORE)
	expect("DEVICE_CAPS[31] (4x multisampling)", (cap_words[GHCI_CAP_WORD_DEVICE_CAPS] >> 31) & 1, 1);
#endif
#ifdef CORE
#if defined(CFG_ROP_ENABLE_PACK) && (CFG_ROP_ENABLE_PACK != 0)
	expect("DEVICE_CAPS[26] (ROP_PACK)", (cap_words[GHCI_CAP_WORD_DEVICE_CAPS] >> 26) & 1, 1);
#else
	expect("DEVICE_CAPS[26] (ROP_PACK)", (cap_words[GHCI_CAP_WORD_DEVICE_CAPS] >> 26) & 1, 0);
#endif
#if defined(CFG_ENABLE_EARLY_Z) && (CFG_ENABLE_EARLY_Z != 0)
	expect("EXT_CAP_FEATURE[12] (early-z)", (cap_words[GHCI_CAP_WORD_EXT_CAP_FEATURE] >> 12) & 1, 1);
#else
	expect("EXT_CAP_FEATURE[12] (early-z)", (cap_words[GHCI_CAP_WORD_EXT_CAP_FEATURE] >> 12) & 1, 0);
#endif
	auto vk_to_ghci = [](uint32_t vk) -> uint32_t {
		switch (vk) {
		case 3:   return GHCI_FMT_B4G4R4A4_UNORM_P16;
		case 4:   return GHCI_FMT_R5G6B5_UNORM_P16;
		case 8:   return GHCI_FMT_A1R5G5B5_UNORM_P16;
		case 9:   return GHCI_FMT_R8_UNORM;
		case 10:  return GHCI_FMT_R8_SNORM;
		case 13:  return GHCI_FMT_R8_UINT;
		case 14:  return GHCI_FMT_R8_SINT;
		case 16:  return GHCI_FMT_R8G8_UNORM;
		case 17:  return GHCI_FMT_R8G8_SNORM;
		case 20:  return GHCI_FMT_R8G8_UINT;
		case 21:  return GHCI_FMT_R8G8_SINT;
		case 37:  return GHCI_FMT_R8G8B8A8_UNORM;
		case 38:  return GHCI_FMT_R8G8B8A8_SNORM;
		case 41:  return GHCI_FMT_R8G8B8A8_UINT;
		case 42:  return GHCI_FMT_R8G8B8A8_SINT;
		case 43:  return GHCI_FMT_R8G8B8A8_SRGB;
		case 44:  return GHCI_FMT_B8G8R8A8_UNORM;
		case 50:  return GHCI_FMT_B8G8R8A8_SRGB;
		case 64:  return GHCI_FMT_A2B10G10R10_UNORM_P32;
		case 68:  return GHCI_FMT_A2B10G10R10_UINT_P32;
		case 70:  return GHCI_FMT_R16_UNORM;
		case 71:  return GHCI_FMT_R16_SNORM;
		case 74:  return GHCI_FMT_R16_UINT;
		case 75:  return GHCI_FMT_R16_SINT;
		case 76:  return GHCI_FMT_R16_SFLOAT;
		case 77:  return GHCI_FMT_R16G16_UNORM;
		case 78:  return GHCI_FMT_R16G16_SNORM;
		case 81:  return GHCI_FMT_R16G16_UINT;
		case 82:  return GHCI_FMT_R16G16_SINT;
		case 83:  return GHCI_FMT_R16G16_SFLOAT;
		case 91:  return GHCI_FMT_R16G16B16A16_UNORM;
		case 92:  return GHCI_FMT_R16G16B16A16_SNORM;
		case 95:  return GHCI_FMT_R16G16B16A16_UINT;
		case 96:  return GHCI_FMT_R16G16B16A16_SINT;
		case 97:  return GHCI_FMT_R16G16B16A16_SFLOAT;
		case 98:  return GHCI_FMT_R32_UINT;
		case 99:  return GHCI_FMT_R32_SINT;
		case 100: return GHCI_FMT_R32_SFLOAT;
		case 101: return GHCI_FMT_R32G32_UINT;
		case 102: return GHCI_FMT_R32G32_SINT;
		case 103: return GHCI_FMT_R32G32_SFLOAT;
		case 104: return GHCI_FMT_R32G32B32_UINT;
		case 105: return GHCI_FMT_R32G32B32_SINT;
		case 106: return GHCI_FMT_R32G32B32_SFLOAT;
		case 107: return GHCI_FMT_R32G32B32A32_UINT;
		case 108: return GHCI_FMT_R32G32B32A32_SINT;
		case 109: return GHCI_FMT_R32G32B32A32_SFLOAT;
		case 122: return GHCI_FMT_B10G11R11_UFLOAT_P32;
		case 123: return GHCI_FMT_E5B9G9R9_UFLOAT_P32;
		case 124: return GHCI_FMT_D16_UNORM;
		case 125: return GHCI_FMT_X8D24_UNORM_P32;
		case 126: return GHCI_FMT_D32_SFLOAT;
		case 127: return GHCI_FMT_S8_UINT;
		case 129: return GHCI_FMT_D24_UNORM_S8_UINT;
		case 130: return GHCI_FMT_D32_SFLOAT_S8_UINT;
		default:  return GHCI_FMT_INVALID;
		}
	};
	for (auto &w : fmts) {
		uint32_t gf = vk_to_ghci(w[0]);
		if (gf < GHCI_CAPS_MAX_FMT_COUNT) {
			uint32_t packed = cap_words[GHCI_CAP_WORD_FMT_BASE + gf];
			uint32_t opt_got = packed & 0x1FFu;
			uint32_t lin_got = (packed >> 9) & 0x1FFu;
			uint32_t buf_got = (packed >> 18) & 0xFu;
			if (opt_got != (w[1] & 0x1FFu) || lin_got != (w[2] & 0x1FFu) || buf_got != ((w[3] >> 3) & 0xFu)) {
				std::printf("FAIL verilator core: FMT %u (gf %u) packed=%08x, model=%08x/%08x/%08x\n",
				    w[0], gf, packed, w[1], w[2], w[3]);
				errors++;
			}
		}
	}
#endif
	if (!start_cpfw())
		return 1;
	for (uint32_t w : ring_words)
		poke32(ring + 4 * wp++, w);
	host_write(GHCI_RING_BASE, ring);
	host_write(GHCI_RING_SIZE, 1u << SCENE_RING_LOG2);
	host_write(GHCI_CTRL, GHCI_CTRL_RUN | GHCI_CTRL_IRQ_GLOBAL);
	host_write(GHCI_RING_WPTR, wp);
	for (int i = 0; i < SCENE_WAIT; i++) {
		uint32_t st = host_read(GHCI_STATUS);
		if (host_read(GHCI_RING_RPTR) == wp && (st & GHCI_STATUS_RING_EMPTY) &&
		    (!wait_set || peek32(wait_addr) == wait_val))
			break;
		if (st & GHCI_STATUS_FAULTED) {
			std::printf("FAIL verilator " SCENE_NAME ": FAULTED, FAULT_INFO %08x FAULT_ADDR %08x RPTR %08x\n",
			    host_read(GHCI_FAULT_INFO), host_read(GHCI_FAULT_ADDR), host_read(GHCI_RING_RPTR));
			errors++;
			break;
		}
	}
	if (wait_set && peek32(wait_addr) != wait_val) {
		std::printf("FAIL verilator " SCENE_NAME ": mem %08x stays %08x, waiting for %08x\n",
		    wait_addr, peek32(wait_addr), wait_val);
		errors++;
	}
	expect("RING_RPTR", host_read(GHCI_RING_RPTR), wp);
	if (host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FAULT) {
		std::printf("FAIL verilator " SCENE_NAME ": IRQ_FAULT set (STATUS %08x FAULT_INFO %08x FAULT_ADDR %08x)\n",
		    host_read(GHCI_STATUS), host_read(GHCI_FAULT_INFO), host_read(GHCI_FAULT_ADDR));
		errors++;
	}
	unsigned bad = 0;
	for (auto &e : exp) {
		uint32_t got = peek32(e.first);
		if (got != e.second) {
			if (bad < 8) {
				if (e.first >= 0x20000u && e.first < 0x20000u + PNG_H * PNG_STRIDE) {
					uint32_t off = e.first - 0x20000u;
					std::printf("diff " SCENE_NAME " color (%u,%u) 0x%05x: got %08x, model %08x\n",
					    (off % PNG_STRIDE) / 4u, off / PNG_STRIDE, e.first, got, e.second);
				} else if (e.first >= 0x30000u && e.first < 0x30000u + PNG_H * PNG_STRIDE) {
					uint32_t off = e.first - 0x30000u;
					std::printf("diff " SCENE_NAME " depth (%u,%u) 0x%05x: got %08x, model %08x\n",
					    (off % PNG_STRIDE) / 4u, off / PNG_STRIDE, e.first, got, e.second);
				} else {
					std::printf("diff " SCENE_NAME " mem 0x%05x: got %08x, model %08x\n",
					    e.first, got, e.second);
				}
			}
			bad++;
		}
	}
	for (size_t c = 0; c < cases.size(); c++) {
		size_t end = c + 1 < cases.size() ? cases[c + 1].first : exp.size();
		unsigned cbad = 0;
		for (size_t i = cases[c].first; i < end; i++)
			if (peek32(exp[i].first) != exp[i].second)
				cbad++;
		if (cbad)
			std::printf("FAIL verilator " SCENE_NAME " %s: %u words differ\n",
			    cases[c].second.c_str(), cbad);
	}
	expect(SCENE_NAME " words differing from the model", bad, 0);
	write_png("build/verilator/" SCENE_NAME ".png", 0x20000, PNG_W, PNG_H, PNG_STRIDE);
	std::printf("verilator " SCENE_NAME ": %u ring words, %zu words checked, %llu cycles, "
	    "build/verilator/" SCENE_NAME ".png\n", wp, exp.size(), (unsigned long long)cycles);
	return errors ? 1 : 0;
}
#endif

#ifdef COMPUTE
/*
 * The compute scene of sim/vec/cs_scene.txt (reference generator cs-scene, the same as
 * sim/tb/atg_top_cs_tb.v): per segment the program binary and the data
 * image, the ring's SET_REG, INVALIDATE, LOAD_PROGRAM, LOAD_CONST, DISPATCH
 * and FENCE; after the fence the memory against the reference model gsi1model.  The
 * last segment ends in an ISA fault (FAULTED, FAULT_ADDR = the PC).
 */
int compute_main()
{
	FILE *f = std::fopen("sim/vec/cs_scene.txt", "r");
	if (!f) {
		std::printf("FAIL verilator compute: no sim/vec/cs_scene.txt\n");
		return 1;
	}
	const uint32_t ring = 0x5F000;
	uint32_t wp = 0, a, v, nr, fence = 0;
	unsigned bad = 0, checked = 0, segs = 0;
	bool session_fault = false;
	char k[4], name[32] = "";
	if (std::fscanf(f, "%3s %u", k, &nr) != 2)
		return 1;
	if (!start_cpfw()) {
		std::fclose(f);
		return 1;
	}
	host_write(GHCI_RING_BASE, ring);
	host_write(GHCI_RING_SIZE, 0x10000u);
	host_write(GHCI_CTRL, GHCI_CTRL_RUN | GHCI_CTRL_IRQ_GLOBAL);
	while (std::fscanf(f, "%3s", k) == 1) {
		if (k[0] == 'S' && std::fscanf(f, "%31s", name) == 1) {
			segs++;
		} else if (k[0] == 'I' && std::fscanf(f, "%x %x", &a, &v) == 2) {
			poke32(a, v);
		} else if (k[0] == 'R' && std::fscanf(f, "%x", &v) == 1) {
			poke32(ring + 4 * wp++, v);
		} else if (k[0] == 'F' && std::fscanf(f, "%x", &v) == 1) {
			host_write(GHCI_RING_WPTR, wp);
			bool faulted = false;
			for (int i = 0; i < 200000; i++) {
				if (host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FENCE)
					break;
				if (host_read(GHCI_STATUS) & GHCI_STATUS_FAULTED) {
					faulted = true;
					break;
				}
			}
			if (faulted) {
				std::printf("FAIL verilator compute %s: FAULTED, FAULT_INFO %08x FAULT_ADDR %08x RPTR %08x\n",
				    name, host_read(GHCI_FAULT_INFO), host_read(GHCI_FAULT_ADDR),
				    host_read(GHCI_RING_RPTR));
				errors++;
				break;
			}
			expect("STATUS (RUNNING)", (host_read(GHCI_STATUS) & GHCI_STATUS_RUNNING) != 0, 1);
			expect("RING_RPTR", host_read(GHCI_RING_RPTR), wp);
			expect("IRQ FENCE", host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FENCE, GHCI_IRQ_FENCE);
			host_write(GHCI_IRQ_STATUS, GHCI_IRQ_FENCE);
			fence = v;
		} else if (k[0] == 'X' && std::fscanf(f, "%x %x", &a, &v) == 2) {
			host_write(GHCI_RING_WPTR, wp);
			for (int i = 0; i < 200000; i++) {
				if ((host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FAULT) != 0 ||
				    (host_read(GHCI_STATUS) & GHCI_STATUS_FAULTED) != 0)
					break;
			}
			/* Under GHCI 1.0 session isolation (HAS_HW_WALKER=1, session 1), an SU ISA
			 * fault is non-fatal to the device: IRQ_FAULT, FAULT_ADDR, and FAULT_INFO
			 * latch while STATUS.FAULTED stays 0 and the trailing CMD_FENCE still runs. */
			session_fault = (host_read(GHCI_STATUS) & GHCI_STATUS_FAULTED) == 0;
			if (session_fault) {
				for (int i = 0; i < 20000 && host_read(GHCI_RING_RPTR) != wp; i++)
					;
				expect("STATUS (RUNNING on session fault)", (host_read(GHCI_STATUS) & GHCI_STATUS_RUNNING) != 0, 1);
			} else {
				expect("STATUS (FAULTED)", (host_read(GHCI_STATUS) & GHCI_STATUS_FAULTED) != 0, 1);
			}
			expect("FAULT_ADDR (the PC)", host_read(GHCI_FAULT_ADDR), a);
			/* Map legacy cs_scene.txt FAULT_INFO (0x00068000) to canonical GHCI 1.0 format */
			uint32_t exp_info = (v == 0x00068000u) ?
				((GHCI_FAULT_STAGE_CS << 16) | (GHCI_UNIT_SU << 4) | GHCI_FAULT_KIND_INVALID_OP) : v;
			expect("FAULT_INFO", host_read(GHCI_FAULT_INFO), exp_info);
			expect("IRQ FAULT", host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FAULT, GHCI_IRQ_FAULT);
		} else if (k[0] == 'E' && std::fscanf(f, "%x %x", &a, &v) == 2) {
			uint32_t want = (session_fault && a == 0x5ef00u && v == fence) ? (fence + 1u) : v;
			checked++;
			if (peek32(a) != want) {
				if (bad < 6)
					std::printf("FAIL verilator compute %s: mem %08x = %08x, model %08x\n",
					    name, a, peek32(a), want);
				bad++;
			}
		}
	}
	std::fclose(f);
	expect("compute words differing from the model", bad, 0);
	std::printf("verilator compute: %u segments, %u ring words, %u words checked, %llu cycles\n",
	    segs, wp, checked, (unsigned long long)cycles);
	return errors ? 1 : 0;
}
#endif
} // namespace

int main(int argc, char **argv)
{
	Verilated::commandArgs(argc, argv);
	top = new Vatg_top;

	srand(1);
	for (uint32_t a = 0x10000; a < 0x50000; a += 4)
		poke32(a, (uint32_t)rand() * 2654435761u);
	std::vector<uint8_t> ref = mem;

	top->rst_n = 0;
	top->mem_ready = 1;
	for (int i = 0; i < 5; i++)
		tick();
	top->rst_n = 1;
	tick();
#ifdef COMPUTE
	{
		int rc = compute_main();
		top->final();
		delete top;
		if (rc == 0)
			std::printf("PASS verilator compute\n");
		return rc;
	}
#endif
#if defined(RASTER) || defined(SHADE) || defined(TEX) || defined(MSAA) || defined(CORE)
	{
		int rc = scene_main();
		top->final();
		delete top;
		if (rc == 0)
			std::printf("PASS verilator " SCENE_NAME "\n");
		return rc;
	}
#endif

	expect("GHCI_MAGIC", host_read(GHCI_MAGIC), GHCI_MAGIC_VALUE);
	expect("GHCI_VERSION", host_read(GHCI_VERSION) >> 16, GHCI_VERSION_MAJOR);
	expect("GHCI_BOOT_CAPS.CP", host_read(GHCI_REG_BOOT_CAPS) & 1u, 1u);

	uint32_t cap_words[192] = {};
	query_caps(RING_BASE_ADDR, 0x62000u, 0x61000u, cap_words);
	expect("VENDOR_ID", cap_words[GHCI_CAP_WORD_VENDOR_ID], GHCI_FOURCC('A', 'M', 'A', 'T') & 0xFFFFu);
	expect("DEVICE_ID", cap_words[GHCI_CAP_WORD_DEVICE_ID], GHCI_FOURCC('A', 'T', 'G', '1') & 0xFFFFu);
	uint32_t caps = cap_words[GHCI_CAP_WORD_DEVICE_CAPS];
	expect("CAPS.BLT", caps & GHCI_CAP_BLT, GHCI_CAP_BLT);

	if (!start_cpfw()) {
		top->final();
		delete top;
		return 1;
	}

	host_write(GHCI_RING_BASE, RING_BASE_ADDR);
	host_write(GHCI_RING_SIZE, 0x1000);
	host_write(GHCI_IRQ_ENABLE, GHCI_IRQ_FENCE);
	host_write(GHCI_CTRL, GHCI_CTRL_RUN | GHCI_CTRL_IRQ_GLOBAL);

	emit_mmu_setup();
	cmd_fill_buffer(0x20000, 20 * 1024, 0x00FF8040u, ref);
	cmd_copy_image(0x20000, 1024, 0x40000, 512, 3, 1, 1, 2, 60, 25, ref);
	poke32(0x61000, 0);
	poke32(0x61004, 0);
	cmd_fence(0x61000, 1u, 2u /* MEM_WRITE */);
	host_write(GHCI_RING_WPTR, ring_wp);
	wait_fence(0x61000, 1u);

	unsigned bad = 0;
	for (uint32_t a = 0x10000; a < 0x50000; a++)
		if (mem[a] != ref[a]) {
			if (bad < 5)
				std::printf("diff at 0x%05x: got 0x%02x, ref 0x%02x\n", a, mem[a], ref[a]);
			bad++;
		}
	if (bad) {
		std::printf("FAIL verilator: %u bytes differ from the reference\n", bad);
		errors++;
	}

	/* Second batch: GHCI 1.0 CMD_BLIT (0x42) and CMD_FENCE (0x33) with IRQ. */
	const uint32_t fence = 0x61008;
	poke32(fence, 0);
	poke32(fence + 4, 0);
	cmd_blit_rect(0x40000, 512, 0x30000, 256, 1, 2, 3, 1, 10, 4, ref);
	cmd_fence(fence, 77u, 3u /* IRQ | MEM_WRITE */);
	host_write(GHCI_RING_WPTR, ring_wp);
	wait_fence(fence, 77u);
	expect("fence word", peek32(fence), 77);
	expect("RING_RPTR", host_read(GHCI_RING_RPTR), ring_wp);
	expect("IRQ FENCE", host_read(GHCI_IRQ_STATUS) & GHCI_IRQ_FENCE, GHCI_IRQ_FENCE);
	expect("irq line", top->irq, 1);
	bad = 0;
	for (uint32_t a = 0x30000; a < 0x31000; a++)
		if (mem[a] != ref[a])
			bad++;
	expect("ring BLIT bytes differing", bad, 0);

	std::printf("verilator: %llu cycles\n", (unsigned long long)cycles);
	top->final();
	delete top;
	if (errors)
		return 1;
	std::printf("PASS verilator\n");
	return 0;
}
