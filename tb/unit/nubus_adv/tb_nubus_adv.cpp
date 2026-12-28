#include "Viifx_biu30.h"
#include "Viifx_clocks.h"
#include "Vnubus_jmfb_824.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr uint32_t kVramBytes = 1024 * 1024;
constexpr uint32_t kDeclRomBytes = 16384;

// iifx_pkg::MON_* presets
constexpr uint8_t kMon13_640x480   = 0;
constexpr uint8_t kMon16_832x624   = 1;
constexpr uint8_t kMon21_1152x870  = 2;
constexpr uint8_t kMon15_640x870BW = 3;
constexpr uint8_t kMon12_512x384   = 4;
constexpr uint8_t kMon21_1152x870B = 5;
constexpr uint8_t kMonNtsc_640x480 = 6;
constexpr uint8_t kMonPal_768x576  = 7;

// JMFB / Stopwatch / AC842 register offsets (Slot $9 relative)
constexpr uint32_t kRegJmfbCsr     = 0x200000;
constexpr uint32_t kRegJmfbRowW    = 0x20000C;
constexpr uint32_t kRegSwHactive   = 0x20010C;
constexpr uint32_t kRegSwHfp       = 0x200110;
constexpr uint32_t kRegSwHsync     = 0x200114;
constexpr uint32_t kRegSwHbp       = 0x200118;
constexpr uint32_t kRegSwVactive   = 0x200124;
constexpr uint32_t kRegSwVbp       = 0x200128;
constexpr uint32_t kRegSwVsync     = 0x20012C;
constexpr uint32_t kRegSwVfp       = 0x200130;
constexpr uint32_t kRegSwIc        = 0x20013C;
constexpr uint32_t kRegSwClrVInt   = 0x200148;
constexpr uint32_t kRegSwStatus    = 0x2001CC;
constexpr uint32_t kRegAc842Addr   = 0x200200;
constexpr uint32_t kRegAc842Data   = 0x200204;
constexpr uint32_t kRegAc842Pbcr   = 0x200208;
constexpr uint32_t kRegEndvM       = 0x200300;
constexpr uint32_t kRegEndvN       = 0x200304;

struct TestHarness {
	Vnubus_jmfb_824 dut;
	uint8_t ddr3_vram[kVramBytes];
	uint64_t tick_count = 0;
	int failures = 0;

	// DDR3 Port 2 (vcpu) state
	bool vcpu_read_pending = false;
	uint32_t vcpu_read_word = 0;

	// DDR3 Port 0 (vscan) state
	bool vscan_active = false;
	uint32_t vscan_addr = 0;
	uint32_t vscan_rem = 0;

	TestHarness() {
		std::memset(ddr3_vram, 0, sizeof(ddr3_vram));
		dut.clk_80 = 0;
		dut.clk_40 = 0;
		dut.clk_vid_100 = 0;
		dut.reset = 1;
		dut.cfg_monitor_sense = kMon13_640x480;
		dut.declrom_wr = 0;
		dut.declrom_addr = 0;
		dut.declrom_wdata = 0;
		dut.slot_req = 0;
		dut.slot_we = 0;
		dut.slot_addr = 0;
		dut.slot_be = 0;
		dut.slot_wdata = 0;
		dut.vcpu_ack = 0;
		dut.vcpu_rvalid = 0;
		dut.vcpu_rdata = 0;
		dut.vscan_rd_ack = 0;
		dut.vscan_rd_valid = 0;
		dut.vscan_rd_data = 0;
	}

	void service_ddr3_on_clk80_posedge() {
		dut.vcpu_ack = 0;
		dut.vcpu_rvalid = 0;
		if (vcpu_read_pending) {
			uint64_t q = 0;
			uint32_t base = (vcpu_read_word * 8) & (kVramBytes - 1);
			for (int b = 0; b < 8; ++b) {
				q |= static_cast<uint64_t>(ddr3_vram[base + b]) << ((7 - b) * 8);
			}
			dut.vcpu_rvalid = 1;
			dut.vcpu_rdata = q;
			vcpu_read_pending = false;
		} else if (dut.vcpu_req) {
			dut.vcpu_ack = 1;
			uint32_t base = (dut.vcpu_word_addr * 8) & (kVramBytes - 1);
			if (dut.vcpu_we) {
				for (int b = 0; b < 8; ++b) {
					if ((dut.vcpu_be >> (7 - b)) & 1) {
						ddr3_vram[base + b] = static_cast<uint8_t>((dut.vcpu_wdata >> ((7 - b) * 8)) & 0xFF);
					}
				}
			} else {
				vcpu_read_pending = true;
				vcpu_read_word = dut.vcpu_word_addr;
			}
		}

		dut.vscan_rd_ack = 0;
		dut.vscan_rd_valid = 0;
		if (vscan_active) {
			uint64_t q = 0;
			uint32_t base = (vscan_addr * 8) & (kVramBytes - 1);
			for (int b = 0; b < 8; ++b) {
				q |= static_cast<uint64_t>(ddr3_vram[base + b]) << ((7 - b) * 8);
			}
			dut.vscan_rd_valid = 1;
			dut.vscan_rd_data = q;
			vscan_addr++;
			if (--vscan_rem == 0) {
				vscan_active = false;
			}
		} else if (dut.vscan_rd_req) {
			dut.vscan_rd_ack = 1;
			vscan_addr = dut.vscan_word_addr;
			vscan_rem = dut.vscan_burst_len ? dut.vscan_burst_len : 16;
			vscan_active = true;
		}
	}

	// Base tick at 800 MHz: clk_80=/10, clk_40=/20, clk_vid_100=/8
	void step_tick() {
		uint8_t prev_80 = dut.clk_80;
		if ((tick_count % 5) == 0) dut.clk_80 ^= 1;
		if ((tick_count % 10) == 0) dut.clk_40 ^= 1;
		if ((tick_count % 4) == 0) dut.clk_vid_100 ^= 1;

		if (!prev_80 && dut.clk_80) {
			service_ddr3_on_clk80_posedge();
		}
		dut.eval();
		tick_count++;
	}

	void step_clk40(int cycles) {
		for (int i = 0; i < cycles * 20; ++i) {
			step_tick();
		}
	}

	void reset_dut() {
		dut.reset = 1;
		step_clk40(10);
		dut.reset = 0;
		step_clk40(10);
	}

	bool nubus_write(uint32_t addr, uint32_t data, uint8_t be = 0xF, int *ack_cycles_out = nullptr) {
		dut.slot_req = 1;
		dut.slot_we = 1;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;
		dut.slot_wdata = data;

		for (int t = 1; t <= 200; ++t) {
			step_clk40(1);
			if (dut.slot_ack || dut.slot_berr) {
				if (ack_cycles_out) *ack_cycles_out = t;
				bool ok = dut.slot_ack && !dut.slot_berr;
				dut.slot_req = 0;
				dut.slot_we = 0;
				step_clk40(1);
				return ok;
			}
		}
		dut.slot_req = 0;
		dut.slot_we = 0;
		return false;
	}

	bool nubus_read(uint32_t addr, uint32_t &data, uint8_t be = 0xF, int *ack_cycles_out = nullptr) {
		dut.slot_req = 1;
		dut.slot_we = 0;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;

		for (int t = 1; t <= 200; ++t) {
			step_clk40(1);
			if (dut.slot_ack || dut.slot_berr) {
				if (ack_cycles_out) *ack_cycles_out = t;
				bool ok = dut.slot_ack && !dut.slot_berr;
				data = dut.slot_rdata;
				dut.slot_req = 0;
				step_clk40(1);
				return ok;
			}
		}
		dut.slot_req = 0;
		return false;
	}

	void check(bool cond, const char *msg) {
		if (!cond) {
			std::printf("FAIL: %s\n", msg);
			failures++;
		}
	}
};

void test_declrom(TestHarness &tb) {
	std::printf("[1/4] DeclROM Byte Lane 3 + mirror test...\n");
	for (uint32_t i = 0; i < kDeclRomBytes; ++i) {
		uint8_t val = static_cast<uint8_t>(((i * 0x5D) ^ (i >> 8) ^ 0xA5) & 0xFF);
		tb.dut.declrom_wr = 1;
		tb.dut.declrom_addr = i & 0x3FFF;
		tb.dut.declrom_wdata = val;
		tb.step_clk40(1);
	}
	tb.dut.declrom_wr = 0;
	tb.step_clk40(2);

	for (uint32_t i = 0; i < kDeclRomBytes; i += 257) {
		uint8_t exp = static_cast<uint8_t>(((i * 0x5D) ^ (i >> 8) ^ 0xA5) & 0xFF);
		uint32_t rdata_hi = 0;
		bool ok_hi = tb.nubus_read(0xFF0000 + (i << 2), rdata_hi, 0x1);
		tb.check(ok_hi && ((rdata_hi & 0xFF) == exp), "DeclROM $FF_xxxx Byte Lane 3 mismatch");
	}
}

void test_monitor_sense(TestHarness &tb) {
	std::printf("[2/4] Monitor sense 8 presets + extended open-collector test...\n");
	struct Preset {
		uint8_t cfg;
		uint8_t raw_sense;
		bool ext;
		uint8_t ext_code;
	};
	const Preset presets[] = {
		{kMon13_640x480,   0b110, false, 0x00},
		{kMon21_1152x870,  0b000, false, 0x00},
		{kMon15_640x870BW, 0b001, false, 0x00},
		{kMon12_512x384,   0b010, false, 0x00},
		{kMon21_1152x870B, 0b011, false, 0x00},
		{kMonNtsc_640x480, 0b100, false, 0x00},
		{kMon16_832x624,   0b111, true,  0x2D},
		{kMonPal_768x576,  0b111, true,  0x00},
	};

	for (const auto &p : presets) {
		tb.dut.cfg_monitor_sense = p.cfg;
		tb.step_clk40(2);
		uint32_t csr = 0;
		bool ok = tb.nubus_read(kRegJmfbCsr, csr);
		tb.check(ok, "JMFBCSR read failed");
		tb.nubus_write(kRegJmfbCsr, 0x0000);
		tb.nubus_read(kRegJmfbCsr, csr);
		uint8_t raw = static_cast<uint8_t>((csr >> 9) & 0x7);
		tb.check(raw == p.raw_sense, "Direct monitor sense mismatch");

		if (p.ext) {
			uint8_t bc = 0, ac = 0, ab = 0;
			tb.nubus_write(kRegJmfbCsr, (1u << 11));
			tb.nubus_read(kRegJmfbCsr, csr);
			bc = static_cast<uint8_t>((csr >> 9) & 0x3);

			tb.nubus_write(kRegJmfbCsr, (1u << 10));
			tb.nubus_read(kRegJmfbCsr, csr);
			ac = static_cast<uint8_t>((((csr >> 11) & 0x1) << 1) | ((csr >> 9) & 0x1));

			tb.nubus_write(kRegJmfbCsr, (1u << 9));
			tb.nubus_read(kRegJmfbCsr, csr);
			ab = static_cast<uint8_t>((csr >> 10) & 0x3);

			tb.nubus_write(kRegJmfbCsr, 0x0000);
			uint8_t ext = static_cast<uint8_t>((bc << 4) | (ac << 2) | ab);
			tb.check(ext == p.ext_code, "Extended monitor sense {bc,ac,ab} mismatch");
		}
	}
}

void test_chunky_planar_24bpp(TestHarness &tb) {
	std::printf("[3/4] 24-bpp Chunky-Planar (US Patent 5,162,788) torture test...\n");
	tb.check(tb.nubus_write(kRegJmfbCsr, 0x04), "Enable JMFBCSR[2]=1");

	const uint32_t pixels[4] = {0xAA112233u, 0xBB445566u, 0xCC778899u, 0xDDAABBCCu};
	for (uint32_t i = 0; i < 4; ++i) {
		tb.check(tb.nubus_write(0x000A00 + i * 4, pixels[i], 0xF), "24-bpp pixel write");
	}

	const uint8_t exp_vram[12] = {
		0x11, 0x44, 0x77, 0xAA,
		0x22, 0x55, 0x88, 0xBB,
		0x33, 0x66, 0x99, 0xCC
	};
	for (uint32_t i = 0; i < 12; ++i) {
		tb.check(tb.ddr3_vram[1920 + i] == exp_vram[i], "DDR3 Chunky-Planar layout mismatch");
	}

	for (uint32_t i = 0; i < 4; ++i) {
		uint32_t rdata = 0;
		tb.check(tb.nubus_read(0x000A00 + i * 4, rdata, 0xF), "24-bpp pixel readback");
		tb.check(rdata == (pixels[i] & 0x00FFFFFFu), "24-bpp readback upper byte not 0x00");
	}

	// Sub-pixel byte-enable writes: Red only (4'b0100), Blue only (4'b0001), Pad ignored (4'b1000)
	tb.check(tb.nubus_write(0x000A00, 0x00EE0000u, 0x4), "Red-only sub-pixel write");
	tb.check(tb.nubus_write(0x000A00, 0x00000055u, 0x1), "Blue-only sub-pixel write");
	tb.check(tb.nubus_write(0x000A00, 0xFF000000u, 0x8), "Pad-only sub-pixel write");

	uint32_t rdata = 0;
	int wr24_cyc = 0, rd24_cyc = 0;
	tb.check(tb.nubus_write(0x000A04, 0xBB445566u, 0xF, &wr24_cyc), "24-bpp timed write");
	tb.check(tb.nubus_read(0x000A00, rdata, 0xF, &rd24_cyc), "Sub-pixel readback");
	tb.check(rdata == 0x00EE2255u, "Sub-pixel R/B/Pad mask mismatch");
	// Verify synchronous 1:2 clk_40 <-> clk_80 VRAM bridge removed ~8-clk_40 async toggle lag
	int wr8_cyc = 0, rd8_cyc = 0;
	tb.check(tb.nubus_write(kRegJmfbCsr, 0x00), "Switch to 8-bpp for timing check");
	tb.check(tb.nubus_write(0x000100, 0x12345678u, 0xF, &wr8_cyc), "8-bpp timed write");
	tb.check(tb.nubus_read(0x000100, rdata, 0xF, &rd8_cyc) && rdata == 0x12345678u, "8-bpp timed read");
	std::printf("    JMFB slot_req->slot_ack clk_40 cycles: 8bpp_wr=%d 8bpp_rd=%d 24bpp_wr=%d 24bpp_rd=%d\n",
	            wr8_cyc, rd8_cyc, wr24_cyc, rd24_cyc);
	tb.check(wr8_cyc <= 3 && rd8_cyc <= 4, "Synchronous 1:2 VRAM bridge 8-bpp latency too high");
	tb.check(wr24_cyc <= 4, "Synchronous 1:2 VRAM bridge 24-bpp write > 4 clk_40 cycles");
	tb.check(rd24_cyc <= 5, "Synchronous 1:2 VRAM bridge 24-bpp 2-word read > 5 clk_40 cycles");
}

void test_scanout_and_vbl(TestHarness &tb) {
	std::printf("[4/4] AC842 CLUT + Stopwatch 64x16 scanout & VBL ISR test...\n");
	// Program AC842 CLUT entry 1 = (0x12, 0x34, 0x56)
	tb.check(tb.nubus_write(kRegAc842Addr, 0x01), "AC842 addr=1");
	tb.check(tb.nubus_write(kRegAc842Data, 0x12), "AC842 R");
	tb.check(tb.nubus_write(kRegAc842Data, 0x34), "AC842 G");
	tb.check(tb.nubus_write(kRegAc842Data, 0x56), "AC842 B");

	// Release VRSTB first so Stopwatch registers aren't held in reset!
	tb.check(tb.nubus_write(kRegJmfbCsr, 0xA002), "Release VRSTB + PIXSEL1");
	tb.check(tb.nubus_write(kRegEndvM, 5), "Endeavor M=5");
	tb.check(tb.nubus_write(kRegEndvN, 4), "Endeavor N=4 (100 MHz)");
	tb.check(tb.nubus_write(kRegAc842Pbcr, 0x98), "AC842 8-bpp 1:1");
	tb.check(tb.nubus_write(kRegJmfbRowW, 16), "RowWords=16 (64B)");

	// Program fast 64x16 Stopwatch timings (HAL=62 -> 64px, VAL=32 -> 16 lines)
	tb.check(tb.nubus_write(kRegSwHfp, 4), "SW HFP");
	tb.check(tb.nubus_write(kRegSwHsync, 4), "SW HSYNC");
	tb.check(tb.nubus_write(kRegSwHbp, 4), "SW HBP");
	tb.check(tb.nubus_write(kRegSwHactive, 62), "SW HACTIVE");
	tb.check(tb.nubus_write(kRegSwVfp, 4), "SW VFP");
	tb.check(tb.nubus_write(kRegSwVsync, 4), "SW VSYNC");
	tb.check(tb.nubus_write(kRegSwVbp, 4), "SW VBP");
	tb.check(tb.nubus_write(kRegSwVactive, 128), "SW VACTIVE (64 lines)");

	tb.ddr3_vram[0] = 0x01;
	// Enable VBL interrupt (SWICReg = $05) & VIDGO ($A0CA)
	tb.check(tb.nubus_write(kRegSwIc, 0x05), "SWICReg = $05");
	tb.check(tb.nubus_write(kRegJmfbCsr, 0xA0CA), "8-bpp VRSTB|PIXSEL1|SMCLK|VIDGO|REFEN");

	bool saw_pixel = false;
	bool saw_vfp = false;
	bool saw_vsync = false;
	bool saw_nmrq = false;
	uint64_t vid_clks_between_vbl = 0;
	uint64_t ce_clks_between_vbl  = 0;
	bool counting_vbl_frame       = false;
	bool measured_vbl_frame       = false;
	uint8_t prev_nmrq             = 0;

	for (int cyc = 0; cyc < 40000; ++cyc) {
		for (int sub = 0; sub < 20; ++sub) {
			uint8_t prev_vid = tb.dut.clk_vid_100;
			tb.step_tick();
			if (!prev_vid && tb.dut.clk_vid_100) {
				if (counting_vbl_frame) {
					++vid_clks_between_vbl;
					if (tb.dut.ce_pixel) ++ce_clks_between_vbl;
				}
				if (tb.dut.ce_pixel && tb.dut.vga_de && !saw_pixel) {
					if (tb.dut.vga_r == 0x12 && tb.dut.vga_g == 0x34 && tb.dut.vga_b == 0x56) {
						saw_pixel = true;
					}
				}
			}
		}
		if (tb.dut.slot_nmrq && !prev_nmrq) {
			if (!counting_vbl_frame && !measured_vbl_frame) {
				counting_vbl_frame = true;
			} else if (counting_vbl_frame) {
				counting_vbl_frame = false;
				measured_vbl_frame = true;
			}
		}
		prev_nmrq = tb.dut.slot_nmrq;
		if (tb.dut.slot_nmrq) {
			saw_nmrq = true;
			uint32_t st = 0;
			tb.nubus_read(kRegSwStatus, st);
			if ((st >> 3) & 1) saw_vfp = true;
			if ((st >> 2) & 1) saw_vsync = true;
			if (!measured_vbl_frame || (saw_pixel && saw_vfp && saw_vsync)) {
				tb.nubus_write(kRegSwClrVInt, 0x01);
				tb.step_clk40(2);
				tb.check(!tb.dut.slot_nmrq, "slot_nmrq did not clear on SWClrVInt write 1");
				prev_nmrq = tb.dut.slot_nmrq;
				if (saw_pixel && saw_vfp && saw_vsync && measured_vbl_frame) {
					break;
				}
			}
		}
	}

	// H_tot = (62+2) + (4+2) + (4+2) + max(4+2, 16) = 64 + 6 + 6 + 16 = 92 px
	// V_tot = (128>>1) + ((4+1)>>1) + ((4+1)>>1) + (4>>1) = 64 + 2 + 2 + 2 = 70 lines
	// At Endeavor M=5, N=4 (100.0 MHz, 1:1 ce_pixel), 1 VBL period = 92 * 70 = 6,440 clk_vid_100 clocks.
	std::printf("    100 MHz (M=5,N=4) VBL period: vid_clks=%llu ce_clks=%llu\n",
	            static_cast<unsigned long long>(vid_clks_between_vbl),
	            static_cast<unsigned long long>(ce_clks_between_vbl));
	tb.check(measured_vbl_frame, "Second VBL interrupt not observed for 100 MHz period check");
	tb.check(ce_clks_between_vbl == vid_clks_between_vbl && vid_clks_between_vbl > 0,
	         "100 MHz Endeavor mode (1152x870) must assert ce_pixel 1:1 on every clk_vid_100 cycle");
	tb.check(vid_clks_between_vbl >= 6350 && vid_clks_between_vbl <= 6530,
	         "100 MHz VBL period does not match full-rate 1:1 raster (was half-rate?)");
	tb.check(saw_pixel, "8-bpp AC842 CLUT pixel not observed");
	tb.check(saw_nmrq, "slot_nmrq never asserted");
	tb.check(saw_vfp, "SWStatusReg in_vfp (bit 3) not observed");
	tb.check(saw_vsync, "SWStatusReg in_vsync (bit 2) not observed");

	// Verify reset/soft-power-off immediately blanks RGB, VBL IRQ, and DDR3 vscan
	// while keeping clean 640x480@60Hz (25 MHz 1/4 ce_pixel) black sync running for ascal & OSD.
	uint8_t vmode_before_rst = tb.dut.new_vmode;
	tb.dut.reset = 1;
	tb.step_clk40(16);

	bool rst_rgb_nonzero = false;
	bool rst_nmrq_high   = false;
	bool rst_vscan_high  = false;
	bool rst_prev_vs     = tb.dut.vga_vs != 0;
	bool rst_prev_de     = false;
	int  rst_frame_state = 0; // 0=wait VS fall, 1=count active frame until next VS rise, 2=done
	uint64_t rst_vid_clks   = 0;
	uint64_t rst_ce_clks    = 0;
	uint32_t rst_act_pixels = 0;
	uint32_t rst_act_lines  = 0;

	for (int cyc = 0; cyc < 1500000 && rst_frame_state < 2; ++cyc) {
		for (int sub = 0; sub < 20; ++sub) {
			uint8_t prev_vid = tb.dut.clk_vid_100;
			tb.step_tick();
			if (tb.dut.vga_r != 0 || tb.dut.vga_g != 0 || tb.dut.vga_b != 0)
				rst_rgb_nonzero = true;
			if (tb.dut.slot_nmrq)
				rst_nmrq_high = true;
			if (tb.dut.vscan_rd_req)
				rst_vscan_high = true;

			if (!prev_vid && tb.dut.clk_vid_100) {
				if (rst_frame_state == 1) {
					++rst_vid_clks;
					if (tb.dut.ce_pixel) ++rst_ce_clks;
				}
				if (tb.dut.ce_pixel) {
					bool vs = tb.dut.vga_vs != 0;
					bool de = tb.dut.vga_de != 0;
					if (rst_frame_state == 0) {
						if (rst_prev_vs && !vs) {
							rst_frame_state = 1;
							rst_prev_de = false;
						}
					} else if (rst_frame_state == 1) {
						if (de) {
							++rst_act_pixels;
						} else if (rst_prev_de) {
							++rst_act_lines;
						}
						rst_prev_de = de;
						if (!rst_prev_vs && vs) {
							rst_frame_state = 2;
						}
					}
					rst_prev_vs = vs;
				}
			}
		}
	}

	tb.check(!rst_rgb_nonzero, "vga_r/g/b must stay 0x00 during reset / power-off blanking");
	tb.check(!rst_nmrq_high, "slot_nmrq must stay 0 during reset / power-off");
	tb.check(!rst_vscan_high, "vscan_rd_req must stay 0 during reset / power-off");
	tb.check(rst_frame_state == 2, "640x480@60Hz black sync did not complete a frame during reset");
	tb.check(rst_act_lines == 480 && rst_act_pixels == 640u * 480u,
	         "Reset/power-off black fallback raster geometry != 640x480");
	tb.check(rst_vid_clks == rst_ce_clks * 4,
	         "Reset/power-off black fallback raster must run at 25 MHz (1/4 clk_vid_100)");
	tb.check(tb.dut.new_vmode != vmode_before_rst,
	         "new_vmode did not toggle when switching to 640x480 black fallback on reset");
	tb.reset_dut();
}

// Integrated BIU30 + iifx_clocks (ce_10m) + JMFB 8-24 Slot $9 harness
struct BiuJmfbHarness {
	Viifx_clocks    clks{"clks"};
	Viifx_biu30     biu{"biu"};
	Vnubus_jmfb_824 jmfb{"jmfb"};
	uint8_t         ddr3_vram[kVramBytes];
	bool            vcpu_read_pending = false;
	uint32_t        vcpu_read_word    = 0;
	bool            inject_slot9_berr = false;
	int             failures          = 0;

	BiuJmfbHarness() {
		std::memset(ddr3_vram, 0, sizeof(ddr3_vram));
		clks.clk_40 = 0;
		clks.reset  = 1;

		biu.clk_40         = 0;
		biu.reset          = 1;
		biu.ce_10m         = 0;
		biu.cfg_nubus_fast = 0;
		biu.reg_cs         = 0;
		biu.reg_as_n       = 1;
		biu.reg_ds_n       = 1;
		biu.reg_rw         = 1;
		biu.reg_din_d25_24 = 0;
		biu.cpu_nubus_sel  = 0;
		biu.cpu_addr       = 0;
		biu.cpu_siz        = 0;
		biu.cpu_rw         = 1;
		biu.cpu_as_n       = 1;
		biu.cpu_ds_n       = 1;
		biu.cpu_wdata      = 0;
		biu.slot9_rdata    = 0;
		biu.slot9_ack      = 0;
		biu.slot9_berr     = 0;

		jmfb.clk_80            = 0;
		jmfb.clk_40            = 0;
		jmfb.clk_vid_100       = 0;
		jmfb.reset             = 1;
		jmfb.cfg_monitor_sense = kMon13_640x480;
		jmfb.declrom_wr        = 0;
		jmfb.declrom_addr      = 0;
		jmfb.declrom_wdata     = 0;
		jmfb.slot_req          = 0;
		jmfb.slot_we           = 0;
		jmfb.slot_addr         = 0;
		jmfb.slot_be           = 0;
		jmfb.slot_wdata        = 0;
		jmfb.vcpu_ack          = 0;
		jmfb.vcpu_rvalid       = 0;
		jmfb.vcpu_rdata        = 0;
		jmfb.vscan_rd_ack      = 0;
		jmfb.vscan_rd_valid    = 0;
		jmfb.vscan_rd_data     = 0;
		wire_comb();
	}

	void check(bool cond, const char *msg) {
		if (!cond) {
			std::printf("FAIL: %s\n", msg);
			++failures;
		}
	}

	void wire_comb() {
		clks.eval();
		biu.ce_10m      = (clks.ce >> 14) & 1;
		biu.slot9_rdata = jmfb.slot_rdata;
		biu.slot9_ack   = inject_slot9_berr ? 0 : jmfb.slot_ack;
		biu.slot9_berr  = inject_slot9_berr ? biu.slot9_req : jmfb.slot_berr;
		biu.eval();

		jmfb.slot_req   = inject_slot9_berr ? 0 : biu.slot9_req;
		jmfb.slot_we    = biu.slot9_we;
		jmfb.slot_addr  = biu.slot9_addr;
		jmfb.slot_be    = biu.slot9_be;
		jmfb.slot_wdata = biu.slot9_wdata;
		jmfb.eval();

		biu.slot9_rdata = jmfb.slot_rdata;
		biu.slot9_ack   = inject_slot9_berr ? 0 : jmfb.slot_ack;
		biu.slot9_berr  = inject_slot9_berr ? biu.slot9_req : jmfb.slot_berr;
		biu.eval();
	}

	void service_ddr3_clk80() {
		jmfb.vcpu_ack    = 0;
		jmfb.vcpu_rvalid = 0;
		if (vcpu_read_pending) {
			uint64_t q    = 0;
			uint32_t base = (vcpu_read_word * 8u) & (kVramBytes - 1u);
			for (int b = 0; b < 8; ++b) {
				q |= static_cast<uint64_t>(ddr3_vram[base + b]) << ((7 - b) * 8);
			}
			jmfb.vcpu_rvalid  = 1;
			jmfb.vcpu_rdata   = q;
			vcpu_read_pending = false;
		} else if (jmfb.vcpu_req) {
			jmfb.vcpu_ack = 1;
			uint32_t base = (jmfb.vcpu_word_addr * 8u) & (kVramBytes - 1u);
			if (jmfb.vcpu_we) {
				for (int b = 0; b < 8; ++b) {
					if ((jmfb.vcpu_be >> (7 - b)) & 1) {
						ddr3_vram[base + b] =
							static_cast<uint8_t>((jmfb.vcpu_wdata >> ((7 - b) * 8)) & 0xFF);
					}
				}
			} else {
				vcpu_read_pending = true;
				vcpu_read_word    = jmfb.vcpu_word_addr;
			}
		}
	}

	// Half-cycle S0/S2/S4: posedge clk_80 + posedge clk_40
	void half_pos40() {
		wire_comb();
		service_ddr3_clk80();
		clks.clk_40 = 1;
		biu.clk_40  = 1;
		jmfb.clk_40 = 1;
		jmfb.clk_80 = 1;
		clks.eval();
		biu.eval();
		jmfb.eval();
		wire_comb();

		jmfb.clk_80 = 0;
		jmfb.eval();
		wire_comb();
	}

	// Half-cycle S1/S3/S5: posedge clk_80 + negedge clk_40
	void half_neg40() {
		wire_comb();
		service_ddr3_clk80();
		clks.clk_40 = 0;
		biu.clk_40  = 0;
		jmfb.clk_40 = 0;
		jmfb.clk_80 = 1;
		clks.eval();
		biu.eval();
		jmfb.eval();
		wire_comb();

		jmfb.clk_80 = 0;
		jmfb.eval();
		wire_comb();
	}

	void step_clk40(int n = 1) {
		for (int i = 0; i < n; ++i) {
			half_pos40();
			half_neg40();
		}
	}

	void reset() {
		clks.reset = 1;
		biu.reset  = 1;
		jmfb.reset = 1;
		step_clk40(8);
		clks.reset = 0;
		biu.reset  = 0;
		jmfb.reset = 0;
		step_clk40(4);
	}

	// Cycle-exact MC68030 asynchronous /DSACK write bus cycle (S0->S1 /AS, S2->S3 /DS)
	// Returns total clk_40 cycles consumed by the 68030 bus cycle (S0 through S5).
	bool cpu_nubus_write(uint32_t addr, uint8_t siz, uint32_t wdata, int &bclks_out,
	                     bool early_ds_s1 = false) {
		// S0 (clk_40 high): drive A, SIZ, R/W=0
		biu.cpu_addr      = addr;
		biu.cpu_siz       = siz & 3;
		biu.cpu_rw        = 0;
		biu.cpu_wdata     = wdata;
		biu.cpu_nubus_sel = 0;
		biu.cpu_as_n      = 1;
		biu.cpu_ds_n      = 1;
		half_pos40();

		// S1 (clk_40 low): assert /AS (and /DS if early_ds_s1, else /DS waits for S2->S3)
		biu.cpu_nubus_sel = 1;
		biu.cpu_as_n      = 0;
		biu.cpu_ds_n      = early_ds_s1 ? 0 : 1;
		wire_comb();
		bool dsack_sampled = (!biu.cpu_dsack0_n && !biu.cpu_dsack1_n);
		bool berr_sampled  = !biu.cpu_berr_n;
		half_neg40();

		int bclks = 1;
		bool ok   = false;
		for (int w = 0; w < 128; ++w) {
			// S2 / S4 (clk_40 high): if /DSACK or /BERR was sampled on prior falling edge, enter S4->S5
			half_pos40();
			++bclks;
			if (dsack_sampled || berr_sampled) {
				ok = dsack_sampled && !berr_sampled;
				// S5 (clk_40 low): negate /AS and /DS at end of S5
				half_neg40();
				biu.cpu_nubus_sel = 0;
				biu.cpu_as_n      = 1;
				biu.cpu_ds_n      = 1;
				biu.cpu_rw        = 1;
				biu.cpu_addr      = 0;
				biu.cpu_wdata     = 0;
				wire_comb();
				bclks_out = bclks;
				return ok;
			}
			// S2->S3 / Sw_odd (clk_40 low): assert /DS on S2->S3 falling edge & sample /DSACK
			biu.cpu_ds_n = 0;
			wire_comb();
			dsack_sampled = (!biu.cpu_dsack0_n && !biu.cpu_dsack1_n);
			berr_sampled  = !biu.cpu_berr_n;
			half_neg40();
		}
		biu.cpu_nubus_sel = 0;
		biu.cpu_as_n      = 1;
		biu.cpu_ds_n      = 1;
		biu.cpu_rw        = 1;
		wire_comb();
		bclks_out = bclks;
		return false;
	}

	// Cycle-exact MC68030 asynchronous /DSACK read bus cycle (S0->S1 /AS & /DS)
	bool cpu_nubus_read(uint32_t addr, uint8_t siz, uint32_t &rdata_out, int &bclks_out) {
		biu.cpu_addr      = addr;
		biu.cpu_siz       = siz & 3;
		biu.cpu_rw        = 1;
		biu.cpu_nubus_sel = 0;
		biu.cpu_as_n      = 1;
		biu.cpu_ds_n      = 1;
		half_pos40();

		// S1: assert /AS and /DS
		biu.cpu_nubus_sel = 1;
		biu.cpu_as_n      = 0;
		biu.cpu_ds_n      = 0;
		wire_comb();
		bool dsack_sampled = (!biu.cpu_dsack0_n && !biu.cpu_dsack1_n);
		bool berr_sampled  = !biu.cpu_berr_n;
		half_neg40();

		int bclks = 1;
		for (int w = 0; w < 128; ++w) {
			half_pos40();
			++bclks;
			if (dsack_sampled || berr_sampled) {
				rdata_out = biu.cpu_rdata;
				bool ok   = dsack_sampled && !berr_sampled;
				half_neg40();
				biu.cpu_nubus_sel = 0;
				biu.cpu_as_n      = 1;
				biu.cpu_ds_n      = 1;
				wire_comb();
				bclks_out = bclks;
				return ok;
			}
			dsack_sampled = (!biu.cpu_dsack0_n && !biu.cpu_dsack1_n);
			berr_sampled  = !biu.cpu_berr_n;
			half_neg40();
		}
		biu.cpu_nubus_sel = 0;
		biu.cpu_as_n      = 1;
		biu.cpu_ds_n      = 1;
		wire_comb();
		bclks_out = bclks;
		return false;
	}

	// Synchronous /STERM read of BIU30 status register ($50F1_8000, D25:24 = last_tm)
	uint8_t cpu_read_biu_status(int &bclks_out) {
		biu.reg_cs   = 0;
		biu.reg_as_n = 1;
		biu.reg_ds_n = 1;
		biu.reg_rw   = 1;
		half_pos40();

		biu.reg_cs   = 1;
		biu.reg_as_n = 0;
		biu.reg_ds_n = 0;
		wire_comb();
		half_neg40();

		int bclks  = 1;
		uint8_t tm = 0;
		for (int w = 0; w < 80; ++w) {
			bool pre_sterm = !biu.reg_sterm_n;
			tm             = biu.reg_dout_d25_24 & 3;
			half_pos40();
			++bclks;
			half_neg40();
			if (pre_sterm) break;
		}
		biu.reg_cs   = 0;
		biu.reg_as_n = 1;
		biu.reg_ds_n = 1;
		wire_comb();
		bclks_out = bclks;
		return tm;
	}
};

void test_biu30_posted_write_and_pacing(TestHarness &tb) {
	std::printf("[5/6] BIU30 1-LW posted Slot $9 write latency & Authentic/Fast 10 MHz NuBus pacing test...\n");
	BiuJmfbHarness h;
	h.reset();

	// A. Authentic mode (cfg_nubus_fast = 0): 1st posted write = 5 clk_40 (4 with S1 /DS),
	//    back-to-back VRAM writes = 36 clk_40 (9 NuBus clocks = 0.9 us, 4.44 MB/s),
	//    VRAM read = 48+ clk_40 (12 NuBus clocks = 1.2 us, 3.33 MB/s).
	h.biu.cfg_nubus_fast = 0;
	int cyc_auth_s2 = 0;
	bool ok_a1 = h.cpu_nubus_write(0xF9000000u, 0, 0x11223344u, cyc_auth_s2, false);
	h.check(ok_a1 && cyc_auth_s2 == 5, "Authentic 1st posted Slot $9 write (S2->S3 /DS) != 5 clk_40 cycles");

	h.step_clk40(52);
	int cyc_auth_s1 = 0;
	bool ok_a1_s1 = h.cpu_nubus_write(0xF9000004u, 0, 0x55667788u, cyc_auth_s1, true);
	h.check(ok_a1_s1 && cyc_auth_s1 == 4, "Authentic 1st posted Slot $9 write (S1 /DS) != 4 clk_40 cycles");
	h.step_clk40(52);

	int auth_b2b[4] = {0, 0, 0, 0};
	for (int i = 0; i < 4; ++i) {
		bool ok = h.cpu_nubus_write(0xF9000100u + i * 4u, 0, 0xB0000000u | i, auth_b2b[i], false);
		h.check(ok, "Authentic back-to-back posted Slot $9 write failed");
	}
	uint32_t auth_rd_val = 0;
	int auth_rd_cyc = 0;
	h.step_clk40(52);
	bool ok_ard = h.cpu_nubus_read(0xF9000100u, 0, auth_rd_val, auth_rd_cyc);
	std::printf("    Authentic BIU30+JMFB clk_40: 1st(S1)=%d 1st(S2)=%d b2b=[%d,%d,%d,%d] vram_rd=%d\n",
	            cyc_auth_s1, cyc_auth_s2, auth_b2b[0], auth_b2b[1], auth_b2b[2], auth_b2b[3], auth_rd_cyc);
	h.check(auth_b2b[0] == 5, "Authentic 1st write in back-to-back burst != 5 clk_40 cycles");
	h.check(auth_b2b[1] == 36 && auth_b2b[2] == 36 && auth_b2b[3] == 36,
	        "Authentic back-to-back VRAM writes not paced to 36 clk_40 cycles (9x ce_10m)");
	h.check(ok_ard && auth_rd_val == 0xB0000000u && auth_rd_cyc >= 48 && auth_rd_cyc <= 51,
	        "Authentic VRAM read not paced to ~48 clk_40 cycles (12x ce_10m)");

	// B. Fast mode (cfg_nubus_fast = 1): 1st posted write = 4 clk_40 (3 with S1 /DS),
	//    back-to-back writes = 8 clk_40 (2 NuBus clocks).
	h.biu.cfg_nubus_fast = 1;
	h.step_clk40(52);
	int cyc_first_s2 = 0;
	bool ok1 = h.cpu_nubus_write(0xF9000000u, 0, 0x11223344u, cyc_first_s2, false);
	h.check(ok1 && cyc_first_s2 == 4, "Fast 1st posted Slot $9 write (S2->S3 /DS) != 4 clk_40 cycles");

	h.step_clk40(10); // let background posted write finish completely
	int cyc_first_s1 = 0;
	bool ok1_s1 = h.cpu_nubus_write(0xF9000004u, 0, 0x55667788u, cyc_first_s1, true);
	h.check(ok1_s1 && cyc_first_s1 == 3, "Fast 1st posted Slot $9 write (S1 /DS) != 3 clk_40 cycles");
	h.step_clk40(10);

	int b2b_cyc[4] = {0, 0, 0, 0};
	for (int i = 0; i < 4; ++i) {
		bool ok = h.cpu_nubus_write(0xF9000100u + i * 4u, 0, 0xA0000000u | i, b2b_cyc[i], false);
		h.check(ok, "Fast back-to-back posted Slot $9 write failed");
	}
	std::printf("    Fast BIU30+JMFB MC68030 bus clk_40 cycles: 1st_wr(S1_DS)=%d 1st_wr(S2_DS)=%d b2b=[%d,%d,%d,%d]\n",
	            cyc_first_s1, cyc_first_s2, b2b_cyc[0], b2b_cyc[1], b2b_cyc[2], b2b_cyc[3]);
	h.check(b2b_cyc[0] == 4, "Fast 1st write in back-to-back burst != 4 clk_40 cycles");
	h.check(b2b_cyc[1] == 8 && b2b_cyc[2] == 8 && b2b_cyc[3] == 8,
	        "Fast back-to-back posted Slot $9 writes not paced to 8 clk_40 cycles (2x ce_10m)");

	// Local BIU30 status read ($50F1_8000) immediately after an Authentic posted write must wait
	// until the in-flight posted write finishes and reflect accurate last_tm!
	h.biu.cfg_nubus_fast = 0;
	h.step_clk40(52);
	int wr_c = 0, st_c = 0;
	h.check(h.cpu_nubus_write(0xF9000200u, 0, 0xCAFEBABEu, wr_c, false) && wr_c == 5,
	        "Posted write before status check");
	uint8_t tm_ok = h.cpu_read_biu_status(st_c);
	h.check(tm_ok == 0 && st_c > 10,
	        "BIU30 reg_cs status read did not wait for in-flight posted write");

	// Injected slave BERR on posted write: CPU write still posts immediately, then status read
	// waits for background completion and reports last_tm == 2'b10!
	h.step_clk40(8);
	h.inject_slot9_berr = true;
	h.check(h.cpu_nubus_write(0xF9000204u, 0, 0xBAD0BEEFu, wr_c, false) && wr_c == 5,
	        "Posted write with background BERR should still release CPU in 5 clk_40");
	uint8_t tm_berr = h.cpu_read_biu_status(st_c);
	h.inject_slot9_berr = false;
	h.check(tm_berr == 2 && st_c > 2,
	        "BIU30 reg_cs status read after posted-write BERR did not return last_tm=2'b10");

	// Slot $0 immediate /BERR (last_tm = 2'b01) and empty-slot 4x ce_10m timeout /BERR (last_tm = 2'b10)
	uint32_t dummy = 0;
	int err_c = 0;
	bool s0_ok = h.cpu_nubus_read(0xF0000000u, 0, dummy, err_c);
	int tm_c = 0;
	h.check(!s0_ok && err_c <= 3 && h.cpu_read_biu_status(tm_c) == 1,
	        "Slot $0 immediate /BERR or last_tm=2'b01 broken");

	bool empty_ok = h.cpu_nubus_read(0xFA000000u, 0, dummy, err_c);
	h.check(!empty_ok && err_c >= 14 && h.cpu_read_biu_status(tm_c) == 2,
	        "Empty NuBus slot 4x ce_10m timeout /BERR or last_tm=2'b10 broken");

	tb.failures += h.failures;
}

void test_biu30_raw_coherency_8bpp_and_24bpp(TestHarness &tb) {
	std::printf("[6/6] BIU30 + JMFB strict read-after-posted-write coherency (8-bpp & 24-bpp)...\n");
	BiuJmfbHarness h;
	h.reset();

	int cyc = 0;
	uint32_t rd = 0;

	// 1. 8-bpp Linear VRAM mode (JMFBCSR[2] = 0): immediate read after posted write + sub-word lanes
	h.check(h.cpu_nubus_write(0xF9000000u + kRegJmfbCsr, 0, 0x00000000u, cyc), "Set 8-bpp mode");
	h.step_clk40(24);
	for (uint32_t i = 0; i < 8; ++i) {
		uint32_t addr = 0xF9001000u + i * 4u;
		uint32_t val  = 0x13579BDFu ^ (i * 0x11111111u);
		h.check(h.cpu_nubus_write(addr, 0, val, cyc) && cyc == 5, "8-bpp posted write");
		// Issue read on the VERY NEXT clk_40 cycle while posted write is still in flight!
		h.check(h.cpu_nubus_read(addr, 0, rd, cyc) && rd == val,
		        "8-bpp immediate read-after-posted-write mismatch");
	}
	// Sub-word byte (siz=1) and word (siz=2) posted writes followed immediately by longword readback
	h.check(h.cpu_nubus_write(0xF9001000u, 0, 0x11223344u, cyc), "8-bpp base long write");
	h.check(h.cpu_nubus_write(0xF9001001u, 1, 0x99999999u, cyc), "8-bpp byte +1 posted write");
	h.check(h.cpu_nubus_write(0xF9001002u, 2, 0xAABBAABBu, cyc), "8-bpp word +2 posted write");
	h.check(h.cpu_nubus_read(0xF9001000u, 0, rd, cyc) && rd == 0x1199AABBu,
	        "8-bpp sub-word posted writes + immediate readback mismatch");

	// 2. 24-bpp Chunky-Planar VRAM mode (JMFBCSR[2] = 1): immediate read after posted write
	h.check(h.cpu_nubus_write(0xF9000000u + kRegJmfbCsr, 0, 0x00000004u, cyc), "Set 24-bpp mode");
	const uint32_t px24[8] = {
		0xFF102030u, 0xAA405060u, 0x55708090u, 0xCC112233u,
		0x99445566u, 0x77778899u, 0x33AABBCCu, 0x11DDEEFFu
	};
	for (uint32_t i = 0; i < 8; ++i) {
		uint32_t addr = 0xF9000A00u + i * 4u;
		h.check(h.cpu_nubus_write(addr, 0, px24[i], cyc), "24-bpp posted write");
		// Immediate read-after-posted-write across 2-word chunky-planar DDR3 transactions!
		h.check(h.cpu_nubus_read(addr, 0, rd, cyc) && rd == (px24[i] & 0x00FFFFFFu),
		        "24-bpp immediate read-after-posted-write mismatch");
	}
	// Sub-pixel byte posted writes (Red +1, Blue +3, Pad +0 ignored) + immediate readback
	h.check(h.cpu_nubus_write(0xF9000A01u, 1, 0xEEEEEEEEu, cyc), "24-bpp Red byte posted write");
	h.check(h.cpu_nubus_write(0xF9000A03u, 1, 0x55555555u, cyc), "24-bpp Blue byte posted write");
	h.check(h.cpu_nubus_write(0xF9000A00u, 1, 0xFFFFFFFFu, cyc), "24-bpp Pad byte posted write");
	h.check(h.cpu_nubus_read(0xF9000A00u, 0, rd, cyc) && rd == 0x00EE2055u,
	        "24-bpp sub-pixel posted write + immediate readback mismatch");

	tb.failures += h.failures;
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	TestHarness tb;
	tb.reset_dut();

	test_declrom(tb);
	test_monitor_sense(tb);
	test_chunky_planar_24bpp(tb);
	test_scanout_and_vbl(tb);
	test_biu30_posted_write_and_pacing(tb);
	test_biu30_raw_coherency_8bpp_and_24bpp(tb);

	if (tb.failures == 0) {
		std::printf("PASS: all nubus_jmfb_824 adversarial tests passed\n");
		return 0;
	}
	std::printf("FAIL: %d checks failed\n", tb.failures);
	return 1;
}
