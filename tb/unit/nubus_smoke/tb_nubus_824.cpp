// Unit testbench for Apple Macintosh Display Card 8-24 (nubus_jmfb_824).
// Verifies 341-0868 DeclROM Byte Lane 3, Monitor Sense matrix, Endeavor probe,
// SizeVRAM, 1/2/4/8-bpp CLUT scanout, US Patent 5,162,788 24-bpp chunky-planar
// VRAM & gamma scanout, SWStatusReg VFP/VSync, and VBL slot_nmrq clear.

#include "Vnubus_jmfb_824.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <vector>

namespace {

constexpr uint32_t REG_JMFB_CSR    = 0x200000;
constexpr uint32_t REG_JMFB_LSR    = 0x200004;
constexpr uint32_t REG_JMFB_VBASE  = 0x200008;
constexpr uint32_t REG_JMFB_RWORDS = 0x20000C;

constexpr uint32_t REG_SW_HAL      = 0x20010C;
constexpr uint32_t REG_SW_HFP      = 0x200110;
constexpr uint32_t REG_SW_HSP      = 0x200114;
constexpr uint32_t REG_SW_HBP      = 0x200118;
constexpr uint32_t REG_SW_VAL      = 0x200124;
constexpr uint32_t REG_SW_VBP      = 0x200128;
constexpr uint32_t REG_SW_VSP      = 0x20012C;
constexpr uint32_t REG_SW_VFP      = 0x200130;
constexpr uint32_t REG_SW_ICREG    = 0x20013C;
constexpr uint32_t REG_SW_CLRVINT  = 0x200148;
constexpr uint32_t REG_SW_STAT_C0  = 0x2001C0;
constexpr uint32_t REG_SW_STAT_CC  = 0x2001CC;

constexpr uint32_t REG_CLUT_ADDR   = 0x200200;
constexpr uint32_t REG_CLUT_DATA   = 0x200204;
constexpr uint32_t REG_CLUT_PBCR   = 0x200208;

constexpr uint32_t REG_END_M       = 0x200300;
constexpr uint32_t REG_END_N       = 0x200304;
constexpr uint32_t REG_END_EXTCLK  = 0x200308;

struct TestBench {
	Vnubus_jmfb_824 dut;
	std::vector<uint64_t> vram;
	uint64_t tick_count = 0;

	// DDR3 Port 2 (vcpu) model state
	bool     vcpu_rd_pend = false;
	int      vcpu_rd_delay = 0;
	uint64_t vcpu_rd_val = 0;

	// DDR3 Port 0 (vscan) model state
	bool     vscan_active = false;
	uint32_t vscan_addr = 0;
	int      vscan_rem = 0;
	int      vscan_delay = 0;

	int passed = 0;
	int failed = 0;

	TestBench() : vram(131072, 0) {
		dut.clk_80 = 0;
		dut.clk_40 = 0;
		dut.clk_vid_100 = 0;
		dut.reset = 1;
		dut.cfg_monitor_sense = 0;
		dut.declrom_wr = 0;
		dut.declrom_addr = 0;
		dut.declrom_wdata = 0;
		dut.slot_req = 0;
		dut.slot_we = 0;
		dut.slot_addr = 0;
		dut.slot_be = 0xF;
		dut.slot_wdata = 0;
		dut.vcpu_ack = 0;
		dut.vcpu_rvalid = 0;
		dut.vcpu_rdata = 0;
		dut.vscan_rd_ack = 0;
		dut.vscan_rd_valid = 0;
		dut.vscan_rd_data = 0;
		dut.eval();
	}

	void check(bool cond, const char* msg) {
		if (cond) {
			++passed;
		} else {
			++failed;
			std::fprintf(stderr, "FAIL: %s\n", msg);
		}
	}

	void service_ddr3_posedge() {
		// Port 2: vcpu
		dut.vcpu_ack = 0;
		dut.vcpu_rvalid = 0;
		if (vcpu_rd_pend) {
			if (vcpu_rd_delay > 0) {
				--vcpu_rd_delay;
			} else {
				dut.vcpu_rvalid = 1;
				dut.vcpu_rdata = vcpu_rd_val;
				vcpu_rd_pend = false;
			}
		} else if (dut.vcpu_req) {
			dut.vcpu_ack = 1;
			uint32_t waddr = dut.vcpu_word_addr & 0x1FFFF;
			if (dut.vcpu_we) {
				uint64_t cur = vram[waddr];
				uint64_t wdata = dut.vcpu_wdata;
				uint8_t be = dut.vcpu_be;
				for (int b = 0; b < 8; ++b) {
					if (be & (1u << b)) {
						uint64_t mask = 0xFFULL << (b * 8);
						cur = (cur & ~mask) | (wdata & mask);
					}
				}
				vram[waddr] = cur;
			} else {
				vcpu_rd_pend = true;
				vcpu_rd_delay = 1;
				vcpu_rd_val = vram[waddr];
			}
		}

		// Port 0: vscan
		dut.vscan_rd_ack = 0;
		dut.vscan_rd_valid = 0;
		if (vscan_active) {
			if (vscan_delay > 0) {
				--vscan_delay;
			} else {
				dut.vscan_rd_valid = 1;
				dut.vscan_rd_data = vram[vscan_addr & 0x1FFFF];
				++vscan_addr;
				--vscan_rem;
				if (vscan_rem <= 0)
					vscan_active = false;
			}
		} else if (dut.vscan_rd_req) {
			dut.vscan_rd_ack = 1;
			vscan_addr = dut.vscan_word_addr & 0x1FFFF;
			vscan_rem = dut.vscan_burst_len;
			vscan_delay = 1;
			vscan_active = (vscan_rem > 0);
		}
	}

	// Base 800 MHz super-tick: clk_vid_100 (/8), clk_80 (/10), clk_40 (/20)
	void step_super() {
		++tick_count;
		bool prev_80 = dut.clk_80;
		if ((tick_count % 4) == 0)  dut.clk_vid_100 ^= 1;
		if ((tick_count % 5) == 0)  dut.clk_80      ^= 1;
		if ((tick_count % 10) == 0) dut.clk_40      ^= 1;

		if (!prev_80 && dut.clk_80)
			service_ddr3_posedge();

		dut.eval();
	}

	void step_clk40(int cycles = 1) {
		for (int i = 0; i < cycles; ++i) {
			do { step_super(); } while (!dut.clk_40);
			do { step_super(); } while (dut.clk_40);
		}
	}

	void reset_dut() {
		dut.reset = 1;
		step_clk40(8);
		dut.reset = 0;
		step_clk40(8);
	}

	void load_declrom(const std::vector<uint8_t>& rom16k) {
		for (size_t i = 0; i < rom16k.size() && i < 16384; ++i) {
			dut.declrom_wr = 1;
			dut.declrom_addr = static_cast<uint16_t>(i);
			dut.declrom_wdata = rom16k[i];
			step_clk40(1);
		}
		dut.declrom_wr = 0;
		step_clk40(2);
	}

	void slot_write(uint32_t addr, uint32_t data, uint8_t be = 0xF) {
		dut.slot_req = 1;
		dut.slot_we = 1;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;
		dut.slot_wdata = data;
		int guard = 0;
		do {
			step_clk40(1);
			if (++guard > 200) {
				std::fprintf(stderr, "TIMEOUT on slot_write 0x%06X\n", addr);
				++failed;
				break;
			}
		} while (!dut.slot_ack);
		dut.slot_req = 0;
		dut.slot_we = 0;
		step_clk40(1);
	}

	uint32_t slot_read(uint32_t addr, uint8_t be = 0xF) {
		dut.slot_req = 1;
		dut.slot_we = 0;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;
		dut.slot_wdata = 0;
		int guard = 0;
		uint32_t rdata = 0;
		do {
			step_clk40(1);
			rdata = dut.slot_rdata;
			if (++guard > 200) {
				std::fprintf(stderr, "TIMEOUT on slot_read 0x%06X\n", addr);
				++failed;
				break;
			}
		} while (!dut.slot_ack);
		dut.slot_req = 0;
		step_clk40(1);
		return rdata;
	}

	uint8_t vram_byte(uint32_t phys) const {
		uint64_t w = vram[(phys >> 3) & 0x1FFFF];
		int shift = (7 - (phys & 7)) * 8;
		return static_cast<uint8_t>((w >> shift) & 0xFF);
	}

	void set_clut_entry(uint8_t idx, uint8_t r, uint8_t g, uint8_t b) {
		slot_write(REG_CLUT_ADDR, idx);
		slot_write(REG_CLUT_DATA, r);
		slot_write(REG_CLUT_DATA, g);
		slot_write(REG_CLUT_DATA, b);
	}

	// Capture one full frame of active pixels (64x64) in clk_vid_100
	struct FrameCapture {
		int active_lines = 0;
		int active_pixels = 0;
		bool saw_vsync = false;
		bool saw_nmrq = false;
		uint8_t r[64][64];
		uint8_t g[64][64];
		uint8_t b[64][64];
	};

	FrameCapture capture_frame_64x64() {
		FrameCapture fc{};
		std::memset(fc.r, 0, sizeof(fc.r));
		std::memset(fc.g, 0, sizeof(fc.g));
		std::memset(fc.b, 0, sizeof(fc.b));

		// Wait for start of a fresh frame (vga_vs falling edge)
		bool prev_vs = dut.vga_vs;
		int guard = 0;
		while (true) {
			bool prev_vid = dut.clk_vid_100;
			step_super();
			if (!prev_vid && dut.clk_vid_100 && dut.ce_pixel) {
				if (prev_vs && !dut.vga_vs)
					break;
				prev_vs = dut.vga_vs;
				if (++guard > 200000) break;
			}
		}

		// Capture active pixels until next vsync rising edge
		int x = 0, y = 0;
		bool prev_de = false;
		bool in_frame = true;
		guard = 0;
		while (in_frame && guard < 200000) {
			bool prev_vid = dut.clk_vid_100;
			step_super();
			if (!prev_vid && dut.clk_vid_100 && dut.ce_pixel) {
				++guard;
				if (dut.slot_nmrq) fc.saw_nmrq = true;
				if (dut.vga_de) {
					if (y < 64 && x < 64) {
						fc.r[y][x] = dut.vga_r;
						fc.g[y][x] = dut.vga_g;
						fc.b[y][x] = dut.vga_b;
					}
					++x;
					++fc.active_pixels;
				} else if (prev_de) {
					++y;
					fc.active_lines = y;
					x = 0;
				}
				prev_de = dut.vga_de;
				if (dut.vga_vs) {
					fc.saw_vsync = true;
					in_frame = false;
				}
			}
		}
		return fc;
	}
};

} // namespace

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);

	const char* rom_path = nullptr;
	if (argc > 1 && argv[1][0] != '+')
		rom_path = argv[1];
	else
		rom_path = std::getenv("DECLROM_PATH");

	std::vector<uint8_t> rom16k(16384, 0x00);
	bool loaded_real_rom = false;
	if (rom_path && rom_path[0] != '\0') {
		std::ifstream ifs(rom_path, std::ios::binary);
		if (ifs) {
			std::vector<uint8_t> raw((std::istreambuf_iterator<char>(ifs)),
			                         std::istreambuf_iterator<char>());
			if (raw.size() == 32768) {
				std::memcpy(rom16k.data(), raw.data() + 16384, 16384);
				loaded_real_rom = true;
			} else if (raw.size() == 16384) {
				std::memcpy(rom16k.data(), raw.data(), 16384);
				loaded_real_rom = true;
			}
		}
	}
	if (!loaded_real_rom) {
		rom16k[0x3FFA] = 0x5A; rom16k[0x3FFB] = 0x93;
		rom16k[0x3FFC] = 0x2B; rom16k[0x3FFD] = 0xC7;
		rom16k[0x3FFE] = 0x00; rom16k[0x3FFF] = 0x78;
	}

	TestBench sim;
	sim.reset_dut();
	if (loaded_real_rom) {
		sim.load_declrom(rom16k);
	}

	// -------------------------------------------------------------------------
	// Test 1: Baked-in 341-0868 v1.2 DeclROM Format Block & Byte Lane 3 ($78)
	// -------------------------------------------------------------------------
	uint32_t bl = sim.slot_read(0xFFFFFC);
	sim.check(bl == 0x00000078, "DeclROM ByteLanes at +$FF_FFFC == 0x00000078");
	uint32_t bl_byte = sim.slot_read(0xFFFFFF, 0x1);
	sim.check(bl_byte == 0x00000078, "DeclROM ByteLanes byte read at +$FF_FFFF == 0x78");
	uint32_t tp0 = sim.slot_read(0xFFFFE8) & 0xFF;
	uint32_t tp1 = sim.slot_read(0xFFFFEC) & 0xFF;
	uint32_t tp2 = sim.slot_read(0xFFFFF0) & 0xFF;
	uint32_t tp3 = sim.slot_read(0xFFFFF4) & 0xFF;
	sim.check(tp0 == 0x5A && tp1 == 0x93 && tp2 == 0x2B && tp3 == 0xC7,
	          "DeclROM 341-0868 TestPattern 5A 93 2B C7 on Byte Lane 3");
	uint32_t len_hi = sim.slot_read(0xFFFFC8) & 0xFF;
	sim.check(len_hi == 0x40, "DeclROM 341-0868 length byte 0x40 (16 KB)");
	uint32_t crc0 = sim.slot_read(0xFFFFD0) & 0xFF;
	uint32_t crc1 = sim.slot_read(0xFFFFD4) & 0xFF;
	uint32_t crc2 = sim.slot_read(0xFFFFD8) & 0xFF;
	uint32_t crc3 = sim.slot_read(0xFFFFDC) & 0xFF;
	sim.check(crc0 == 0xD1 && crc1 == 0x62 && crc2 == 0x96 && crc3 == 0x64,
	          "Baked-in DeclROM 341-0868 CRC D1 62 96 64 on Byte Lane 3");
	uint32_t dir0 = sim.slot_read(0xFF0000) & 0xFF;
	sim.check(dir0 == 0x01, "Baked-in DeclROM sRsrcDir Board entry 0x01 at +$FF_0000");

	// -------------------------------------------------------------------------
	// Test 2: Direct & Extended Monitor Sense, Endeavor $55/$AA, SizeVRAM
	// -------------------------------------------------------------------------
	auto read_direct_sense = [&](uint8_t preset) -> uint8_t {
		sim.dut.cfg_monitor_sense = preset;
		sim.slot_write(REG_JMFB_CSR, 0x0000);
		return static_cast<uint8_t>((sim.slot_read(REG_JMFB_CSR) >> 9) & 0x7);
	};
	auto read_ext_sense = [&](uint8_t preset) -> uint8_t {
		sim.dut.cfg_monitor_sense = preset;
		sim.slot_write(REG_JMFB_CSR, 1u << 11); // drive A LOW
		uint8_t s1 = static_cast<uint8_t>((sim.slot_read(REG_JMFB_CSR) >> 9) & 0x7);
		uint8_t bc = s1 & 0x3;
		sim.slot_write(REG_JMFB_CSR, 1u << 10); // drive B LOW
		uint8_t s2 = static_cast<uint8_t>((sim.slot_read(REG_JMFB_CSR) >> 9) & 0x7);
		uint8_t ac = static_cast<uint8_t>(((s2 >> 1) & 0x2) | (s2 & 0x1));
		sim.slot_write(REG_JMFB_CSR, 1u << 9);  // drive C LOW
		uint8_t s3 = static_cast<uint8_t>((sim.slot_read(REG_JMFB_CSR) >> 9) & 0x7);
		uint8_t ab = (s3 >> 1) & 0x3;
		return static_cast<uint8_t>((bc << 4) | (ac << 2) | ab);
	};

	sim.check(read_direct_sense(0) == 0x6, "Monitor sense MON_13_640x480 direct == 110");
	sim.check(read_direct_sense(2) == 0x0, "Monitor sense MON_21_1152x870 direct == 000");
	sim.check(read_direct_sense(3) == 0x1, "Monitor sense MON_15_640x870BW direct == 001");
	sim.check(read_direct_sense(4) == 0x2, "Monitor sense MON_12_512x384 direct == 010");
	sim.check(read_direct_sense(5) == 0x3, "Monitor sense MON_21_1152x870B direct == 011");
	sim.check(read_direct_sense(6) == 0x4, "Monitor sense MON_NTSC_640x480 direct == 100");
	sim.check(read_direct_sense(1) == 0x7 && read_ext_sense(1) == 0x2D,
	          "Monitor sense MON_16_832x624 extended == $2D");
	sim.check(read_direct_sense(7) == 0x7 && read_ext_sense(7) == 0x00,
	          "Monitor sense MON_PAL_768x576 extended == $00");
	sim.dut.cfg_monitor_sense = 0;

	// Endeavor $55 / $AA probe
	sim.slot_write(REG_END_M, 0x55);
	sim.check(sim.slot_read(REG_END_M) == 0x55, "Endeavor M readback == 0x55");
	sim.slot_write(REG_END_M, 0xAA);
	sim.check(sim.slot_read(REG_END_M) == 0xAA, "Endeavor M readback == 0xAA");
	sim.slot_write(REG_END_N, 0x04);
	sim.check(sim.slot_read(REG_END_N) == 0x04, "Endeavor N readback == 0x04");
	sim.slot_write(REG_END_EXTCLK, 0x01);
	sim.check(sim.slot_read(REG_END_EXTCLK) == 0x01, "Endeavor ExtClkSel readback == 1");
	sim.slot_write(REG_END_EXTCLK, 0x00);

	// SizeVRAM probe at +$0F_4B00 (1 MB boundary) and unmapped +$10_0000
	sim.slot_write(REG_JMFB_CSR, 0x0000);
	sim.slot_write(0x0F4B00, 0xDEADBEEF);
	sim.check(sim.slot_read(0x0F4B00) == 0xDEADBEEF, "SizeVRAM +$0F_4B00 R/W == 0xDEADBEEF");
	sim.slot_write(0x100000, 0xCAFEBABE);
	sim.check(sim.slot_read(0x100000) == 0x00000000, "Linear +$10_0000 (>1 MB) reads 0");

	// -------------------------------------------------------------------------
	// Test 3: AC842 CLUT R/W + 1/2/4/8-bpp Linear Scanout + Monochrome Mode
	// -------------------------------------------------------------------------
	sim.set_clut_entry(0, 0x10, 0x20, 0x30);
	sim.set_clut_entry(1, 0x40, 0x50, 0x60);
	sim.set_clut_entry(2, 0x70, 0x80, 0x90);
	sim.set_clut_entry(3, 0xA0, 0xB0, 0xC0);
	sim.set_clut_entry(15, 0xF1, 0xE2, 0xD3);
	sim.set_clut_entry(0xA5, 0x12, 0x34, 0x56);

	sim.slot_write(REG_CLUT_ADDR, 0);
	uint32_t r0 = sim.slot_read(REG_CLUT_DATA);
	uint32_t g0 = sim.slot_read(REG_CLUT_DATA);
	uint32_t b0 = sim.slot_read(REG_CLUT_DATA);
	uint32_t a1 = sim.slot_read(REG_CLUT_ADDR);
	sim.check(r0 == 0x10 && g0 == 0x20 && b0 == 0x30 && a1 == 1,
	          "AC842 CLUT 3-cycle RGB readback & auto-increment");

	// Configure compact 64x64 progressive timing (mux=1 via conv_en=1, M=5, N=4 -> 100 MHz)
	bool init_vmode = sim.dut.new_vmode;
	sim.slot_write(REG_END_M, 5);
	sim.slot_write(REG_END_N, 4);
	sim.slot_write(REG_END_EXTCLK, 0);
	sim.slot_write(REG_JMFB_CSR, 0x8000); // VRSTB=1
	sim.slot_write(REG_SW_HAL, 62);       // (62+2)*1 = 64
	sim.slot_write(REG_SW_HFP, 6);        // 8
	sim.slot_write(REG_SW_HSP, 6);        // 8
	sim.slot_write(REG_SW_HBP, 14);       // 16 -> H_total = 96
	sim.slot_write(REG_SW_VAL, 128);      // 128 >> 1 = 64
	sim.slot_write(REG_SW_VBP, 8);        // 4
	sim.slot_write(REG_SW_VSP, 4);        // (4+1)>>1 = 2
	sim.slot_write(REG_SW_VFP, 4);        // (4+1)>>1 = 2 -> V_total = 72
	sim.slot_write(REG_SW_ICREG, 0x01);   // SRST=1, /ENVERTI=0 (VBL IRQ enabled)
	sim.slot_write(REG_JMFB_VBASE, 0);
	sim.slot_write(REG_JMFB_RWORDS, 16);  // 64 bytes/line

	// 8-bpp test: depth_sel=3, conv_en=1 -> PBCR=0x19
	sim.slot_write(REG_CLUT_PBCR, 0x19);
	sim.slot_write(0x000000, 0x00010FA5);
	sim.slot_write(0x000040, 0xA50F0100);
	sim.slot_write(REG_JMFB_CSR, 0x8040); // VRSTB=1, VIDGO=1, MODE24=0

	auto fc8 = sim.capture_frame_64x64();
	sim.check(sim.dut.new_vmode != init_vmode, "new_vmode toggled on 640x480 -> 64x64 switch");
	sim.check(fc8.active_lines == 64 && fc8.active_pixels == 64 * 64,
	          "8-bpp frame geometry == 64x64 active pixels");
	sim.check(fc8.r[0][0] == 0x10 && fc8.g[0][0] == 0x20 && fc8.b[0][0] == 0x30 &&
	          fc8.r[0][1] == 0x40 && fc8.g[0][1] == 0x50 && fc8.b[0][1] == 0x60 &&
	          fc8.r[0][2] == 0xF1 && fc8.g[0][2] == 0xE2 && fc8.b[0][2] == 0xD3 &&
	          fc8.r[0][3] == 0x12 && fc8.g[0][3] == 0x34 && fc8.b[0][3] == 0x56,
	          "8-bpp line 0 CLUT scanout matches");
	sim.check(fc8.r[1][0] == 0x12 && fc8.g[1][0] == 0x34 && fc8.b[1][0] == 0x56 &&
	          fc8.r[1][3] == 0x10 && fc8.g[1][3] == 0x20 && fc8.b[1][3] == 0x30,
	          "8-bpp line 1 CLUT scanout matches");

	// 4-bpp test: depth_sel=2 -> PBCR=0x11
	sim.slot_write(REG_CLUT_PBCR, 0x11);
	sim.slot_write(0x000000, 0xF1230000);
	auto fc4 = sim.capture_frame_64x64();
	sim.check(fc4.r[0][0] == 0xF1 && fc4.g[0][0] == 0xE2 && fc4.b[0][0] == 0xD3 &&
	          fc4.r[0][1] == 0x40 && fc4.g[0][1] == 0x50 && fc4.b[0][1] == 0x60 &&
	          fc4.r[0][2] == 0x70 && fc4.r[0][3] == 0xA0,
	          "4-bpp right-justified CLUT scanout matches");

	// 2-bpp test: depth_sel=1 -> PBCR=0x09, byte 0x1B = 00_01_10_11
	sim.slot_write(REG_CLUT_PBCR, 0x09);
	sim.slot_write(0x000000, 0x1B000000);
	auto fc2 = sim.capture_frame_64x64();
	sim.check(fc2.r[0][0] == 0x10 && fc2.r[0][1] == 0x40 &&
	          fc2.r[0][2] == 0x70 && fc2.r[0][3] == 0xA0,
	          "2-bpp right-justified CLUT scanout matches");

	// 1-bpp test + Monochrome sense (MON_15_640x870BW -> replicate Blue DAC)
	sim.dut.cfg_monitor_sense = 3;
	sim.slot_write(REG_CLUT_PBCR, 0x01);
	sim.slot_write(0x000000, 0xA0000000);
	auto fc1 = sim.capture_frame_64x64();
	sim.check(fc1.r[0][0] == 0x60 && fc1.g[0][0] == 0x60 && fc1.b[0][0] == 0x60 &&
	          fc1.r[0][1] == 0x30 && fc1.g[0][1] == 0x30 && fc1.b[0][1] == 0x30,
	          "1-bpp right-justified + monochrome Blue-replicated grayscale");
	sim.dut.cfg_monitor_sense = 0;

	// -------------------------------------------------------------------------
	// Test 4: 24-bpp Chunky-Planar (US Patent 5,162,788) R/W & Gamma Scanout
	// -------------------------------------------------------------------------
	sim.slot_write(REG_JMFB_CSR, 0x8044); // VRSTB=1, VIDGO=1, MODE24=1
	sim.slot_write(REG_JMFB_RWORDS, 24);  // 24 * 8 = 192 bytes/line (64 pixels * 3)
	sim.slot_write(REG_CLUT_PBCR, 0x03);  // direct24=1, conv_en=1

	const uint32_t pix24[8] = {
		0xFF112233, 0xAA445566, 0x55778899, 0xDEADBBCC,
		0x12010203, 0x34040506, 0x56070809, 0x780A0B0C
	};
	for (uint32_t i = 0; i < 8; ++i)
		sim.slot_write(i * 4, pix24[i]);

	bool phys_ok =
		sim.vram_byte(0) == 0x11 && sim.vram_byte(1) == 0x44 &&
		sim.vram_byte(2) == 0x77 && sim.vram_byte(3) == 0xAD &&
		sim.vram_byte(4) == 0x22 && sim.vram_byte(5) == 0x55 &&
		sim.vram_byte(6) == 0x88 && sim.vram_byte(7) == 0xBB &&
		sim.vram_byte(8) == 0x33 && sim.vram_byte(9) == 0x66 &&
		sim.vram_byte(10) == 0x99 && sim.vram_byte(11) == 0xCC &&
		sim.vram_byte(12) == 0x01 && sim.vram_byte(13) == 0x04 &&
		sim.vram_byte(16) == 0x02 && sim.vram_byte(20) == 0x03 &&
		sim.vram_byte(23) == 0x0C;
	sim.check(phys_ok, "24-bpp physical VRAM chunky-planar layout (k=0,1)");

	bool rd24_ok = true;
	for (uint32_t i = 0; i < 8; ++i) {
		uint32_t got = sim.slot_read(i * 4);
		uint32_t exp = pix24[i] & 0x00FFFFFF;
		if (got != exp) {
			std::fprintf(stderr, "24-bpp rd[%u] got 0x%08X exp 0x%08X\n", i, got, exp);
			rd24_ok = false;
		}
	}
	sim.check(rd24_ok, "24-bpp CPU readback matches & D31:24 == 0x00");

	sim.slot_write(0x000000, 0xFF999999, 0x8);
	sim.check(sim.slot_read(0x000000) == 0x00112233, "24-bpp pad byte write ignored");
	sim.slot_write(0x000000, 0x0000EE00, 0x2);
	sim.check(sim.slot_read(0x000000) == 0x0011EE33, "24-bpp single-channel Green write");
	sim.slot_write(0x000000, 0x00002200, 0x2);

	for (int i = 0; i < 256; ++i) {
		uint8_t gr = static_cast<uint8_t>(i ^ 0x55);
		uint8_t gg = static_cast<uint8_t>((i + 1) & 0xFF);
		uint8_t gb = static_cast<uint8_t>(255 - i);
		sim.set_clut_entry(static_cast<uint8_t>(i), gr, gg, gb);
	}

	auto fc24 = sim.capture_frame_64x64();
	bool gamma_ok = true;
	for (int i = 0; i < 8; ++i) {
		uint8_t r_in = static_cast<uint8_t>((pix24[i] >> 16) & 0xFF);
		uint8_t g_in = static_cast<uint8_t>((pix24[i] >> 8) & 0xFF);
		uint8_t b_in = static_cast<uint8_t>(pix24[i] & 0xFF);
		uint8_t exp_r = static_cast<uint8_t>(r_in ^ 0x55);
		uint8_t exp_g = static_cast<uint8_t>((g_in + 1) & 0xFF);
		uint8_t exp_b = static_cast<uint8_t>(255 - b_in);
		if (fc24.r[0][i] != exp_r || fc24.g[0][i] != exp_g || fc24.b[0][i] != exp_b) {
			std::fprintf(stderr, "24-bpp scanout px[%d] got (%02X,%02X,%02X) exp (%02X,%02X,%02X)\n",
			             i, fc24.r[0][i], fc24.g[0][i], fc24.b[0][i], exp_r, exp_g, exp_b);
			gamma_ok = false;
		}
	}
	sim.check(gamma_ok, "24-bpp chunky-planar scanout + independent RGB gamma LUTs");

	// -------------------------------------------------------------------------
	// Test 5: SWStatusReg (+$20_01C0 & +$20_01CC) VFP/VSync & VBL slot_nmrq
	// -------------------------------------------------------------------------
	sim.slot_write(REG_SW_CLRVINT, 0);
	sim.check(sim.dut.slot_nmrq == 0, "SWClrVInt clears slot_nmrq");

	bool saw_vfp_c0 = false, saw_vfp_cc = false;
	bool saw_vs_c0 = false, saw_vs_cc = false;
	bool saw_nmrq = false;
	for (int i = 0; i < 2000; ++i) {
		uint32_t st_c0 = sim.slot_read(REG_SW_STAT_C0);
		uint32_t st_cc = sim.slot_read(REG_SW_STAT_CC);
		if (st_c0 & 0x8) saw_vfp_c0 = true;
		if (st_cc & 0x8) saw_vfp_cc = true;
		if (st_c0 & 0x4) saw_vs_c0 = true;
		if (st_cc & 0x4) saw_vs_cc = true;
		if (sim.dut.slot_nmrq) saw_nmrq = true;
		if (saw_vfp_c0 && saw_vfp_cc && saw_vs_c0 && saw_vs_cc && saw_nmrq)
			break;
	}
	sim.check(saw_vfp_c0 && saw_vfp_cc, "SWStatusReg bit 3 (in_vfp) mirrored at +$1C0 and +$1CC");
	sim.check(saw_vs_c0 && saw_vs_cc, "SWStatusReg bit 2 (in_vsync) mirrored at +$1C0 and +$1CC");
	sim.check(saw_nmrq, "VBL interrupt asserts slot_nmrq");
	sim.slot_write(REG_SW_CLRVINT, 0);
	sim.check(sim.dut.slot_nmrq == 0, "SWClrVInt clears slot_nmrq after VBL");

	sim.slot_write(REG_JMFB_CSR, 0x0000);
	sim.check(sim.slot_read(REG_SW_HAL) == 0x0000, "VRSTB=0 clears Stopwatch HAL");

	std::printf("nubus_smoke: %d passed, %d failed\n", sim.passed, sim.failed);
	return (sim.failed == 0) ? 0 : 1;
}
