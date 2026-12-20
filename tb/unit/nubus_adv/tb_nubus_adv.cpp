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

	bool nubus_write(uint32_t addr, uint32_t data, uint8_t be = 0xF) {
		dut.slot_req = 1;
		dut.slot_we = 1;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;
		dut.slot_wdata = data;

		for (int t = 0; t < 200; ++t) {
			step_clk40(1);
			if (dut.slot_ack || dut.slot_berr) {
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

	bool nubus_read(uint32_t addr, uint32_t &data, uint8_t be = 0xF) {
		dut.slot_req = 1;
		dut.slot_we = 0;
		dut.slot_addr = addr & 0xFFFFFF;
		dut.slot_be = be & 0xF;

		for (int t = 0; t < 200; ++t) {
			step_clk40(1);
			if (dut.slot_ack || dut.slot_berr) {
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
	tb.check(tb.nubus_read(0x000A00, rdata, 0xF), "Sub-pixel readback");
	tb.check(rdata == 0x00EE2255u, "Sub-pixel R/B/Pad mask mismatch");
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

	for (int cyc = 0; cyc < 40000; ++cyc) {
		for (int sub = 0; sub < 20; ++sub) {
			uint8_t prev_vid = tb.dut.clk_vid_100;
			tb.step_tick();
			if (!prev_vid && tb.dut.clk_vid_100 && tb.dut.ce_pixel && tb.dut.vga_de && !saw_pixel) {
				if (tb.dut.vga_r == 0x12 && tb.dut.vga_g == 0x34 && tb.dut.vga_b == 0x56) {
					saw_pixel = true;
				}
			}
		}
		if (tb.dut.slot_nmrq) {
			saw_nmrq = true;
			uint32_t st = 0;
			tb.nubus_read(kRegSwStatus, st);
			if ((st >> 3) & 1) saw_vfp = true;
			if ((st >> 2) & 1) saw_vsync = true;
			if (saw_pixel && saw_vfp && saw_vsync) {
				tb.nubus_write(kRegSwClrVInt, 0x01);
				tb.step_clk40(2);
				tb.check(!tb.dut.slot_nmrq, "slot_nmrq did not clear on SWClrVInt write 1");
				break;
			}
		}
	}

	tb.check(saw_pixel, "8-bpp AC842 CLUT pixel not observed");
	tb.check(saw_nmrq, "slot_nmrq never asserted");
	tb.check(saw_vfp, "SWStatusReg in_vfp (bit 3) not observed");
	tb.check(saw_vsync, "SWStatusReg in_vsync (bit 2) not observed");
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

	if (tb.failures == 0) {
		std::printf("PASS: all nubus_jmfb_824 adversarial tests passed\n");
		return 0;
	}
	std::printf("FAIL: %d checks failed\n", tb.failures);
	return 1;
}
