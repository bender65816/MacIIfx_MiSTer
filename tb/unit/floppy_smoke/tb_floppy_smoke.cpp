// Unit testbench for iifx_floppy_subsys (SWIM 343S0061-A + Dual Sony FDHD SuperDrives).
// Verifies IWM<->ISM switching, FDHD sense matrix, 1.44MB MFM R/W + CCITT-16 CRC + DAT1BYTE,
// 800K GCR 6-and-2 R/W + Sony 3-byte checksum, and DiskCopy 4.2 (.dc42) 84-byte header R/W.

#include "Viifx_floppy_subsys.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static const uint8_t GCR_ENC[64] = {
	0x96, 0x97, 0x9A, 0x9B, 0x9D, 0x9E, 0x9F, 0xA6,
	0xA7, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB2, 0xB3,
	0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC,
	0xBD, 0xBE, 0xBF, 0xCB, 0xCD, 0xCE, 0xCF, 0xD3,
	0xD6, 0xD7, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE,
	0xDF, 0xE5, 0xE6, 0xE7, 0xE9, 0xEA, 0xEB, 0xEC,
	0xED, 0xEE, 0xEF, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6,
	0xF7, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF
};

static int gcr_dec_byte(uint8_t b) {
	for (int i = 0; i < 64; i++) {
		if (GCR_ENC[i] == b) return i;
	}
	return -1;
}

static uint16_t crc16_ccitt(uint16_t crc, uint8_t d) {
	crc ^= uint16_t(d) << 8;
	for (int i = 0; i < 8; i++) {
		if (crc & 0x8000) crc = uint16_t((crc << 1) ^ 0x1021);
		else              crc = uint16_t(crc << 1);
	}
	return crc;
}

struct SimEnv {
	Viifx_floppy_subsys dut;
	std::vector<uint64_t> ddr3; // 4 MB = 524288 x 64-bit words
	std::vector<uint8_t> sd_img[2];
	uint64_t ticks_40 = 0;
	uint32_t ce_acc   = 0;

	// Simulated DDR3 read pipeline
	bool     ddr_rd_pend = false;
	uint64_t ddr_rd_val  = 0;

	// Simulated hps_io WIDE=1 SD responder
	bool     sd_active   = false;
	bool     sd_is_wr    = false;
	int      sd_drv      = 0;
	uint32_t sd_base_lba = 0;
	uint32_t sd_blks     = 0;
	uint32_t sd_word_pos = 0;
	uint32_t sd_wr_count[2] = {0, 0};
	uint32_t max_blk_cnt = 0;

	SimEnv() : ddr3(524288, 0) {}

	void eval_ddr_clk80_posedge() {
		dut.flp_ddr_ack    = 0;
		dut.flp_ddr_rvalid = 0;
		if (ddr_rd_pend) {
			dut.flp_ddr_rvalid = 1;
			dut.flp_ddr_rdata  = ddr_rd_val;
			ddr_rd_pend        = false;
		} else if (dut.flp_ddr_req) {
			uint32_t addr = dut.flp_ddr_word_addr & 0x7FFFF;
			dut.flp_ddr_ack = 1;
			if (dut.flp_ddr_we) {
				uint64_t cur = ddr3[addr];
				uint64_t wd  = dut.flp_ddr_wdata;
				uint8_t  be  = dut.flp_ddr_be;
				for (int b = 0; b < 8; b++) {
					if (be & (1 << b)) {
						uint64_t mask = 0xFFULL << (b * 8);
						cur = (cur & ~mask) | (wd & mask);
					}
				}
				ddr3[addr] = cur;
			} else {
				ddr_rd_val  = ddr3[addr];
				ddr_rd_pend = true;
			}
		}
	}

	void step_sd_clk40() {
		dut.sd_buff_wr = 0;
		if (!sd_active) {
			dut.sd_ack = 0;
			for (int d = 0; d < 2; d++) {
				bool rd = (dut.sd_rd >> d) & 1;
				bool wr = (dut.sd_wr >> d) & 1;
				if (rd || wr) {
					uint32_t cnt = (d == 0) ? dut.sd_blk_cnt_0 : dut.sd_blk_cnt_1;
					if (cnt > max_blk_cnt) max_blk_cnt = cnt;
					if (cnt > 7) {
						std::fprintf(stderr, "FAIL: sd_blk_cnt_%d = %u > 7!\n", d, cnt);
						std::exit(1);
					}
					sd_active   = true;
					sd_is_wr    = wr;
					sd_drv      = d;
					sd_base_lba = (d == 0) ? dut.sd_lba_0 : dut.sd_lba_1;
					sd_blks     = cnt + 1;
					sd_word_pos = 0;
					dut.sd_ack  = uint8_t(1u << d);
					break;
				}
			}
		} else {
			uint32_t total_words = sd_blks * 256;
			if (!sd_is_wr) {
				if (sd_word_pos < total_words) {
					uint32_t byte_off = sd_base_lba * 512 + sd_word_pos * 2;
					uint8_t lo = (byte_off < sd_img[sd_drv].size()) ? sd_img[sd_drv][byte_off] : 0;
					uint8_t hi = (byte_off + 1 < sd_img[sd_drv].size()) ? sd_img[sd_drv][byte_off + 1] : 0;
					dut.sd_buff_addr = uint16_t(sd_word_pos);
					dut.sd_buff_dout = uint16_t(lo) | (uint16_t(hi) << 8);
					dut.sd_buff_wr   = 1;
					sd_word_pos++;
				} else {
					dut.sd_ack = 0;
					sd_active  = false;
				}
			} else {
				// Read back sd_buff_din_d with 1-cycle M10K latency
				if (sd_word_pos == 0) {
					dut.sd_buff_addr = 0;
					sd_word_pos = 1;
				} else if (sd_word_pos <= total_words) {
					uint16_t w = (sd_drv == 0) ? dut.sd_buff_din_0 : dut.sd_buff_din_1;
					uint32_t idx = sd_word_pos - 1;
					uint32_t byte_off = sd_base_lba * 512 + idx * 2;
					if (byte_off < sd_img[sd_drv].size())     sd_img[sd_drv][byte_off]     = uint8_t(w & 0xFF);
					if (byte_off + 1 < sd_img[sd_drv].size()) sd_img[sd_drv][byte_off + 1] = uint8_t(w >> 8);
					if (sd_word_pos < total_words) {
						dut.sd_buff_addr = uint16_t(sd_word_pos);
						sd_word_pos++;
					} else {
						sd_wr_count[sd_drv]++;
						dut.sd_ack = 0;
						sd_active  = false;
					}
				}
			}
		}
	}

	// Advance one clk_40 cycle (= two clk_80 cycles)
	void tick() {
		// Exact 15.6672 MHz clock enable (1224 / 3125 of 40 MHz)
		ce_acc += 1224;
		if (ce_acc >= 3125) {
			ce_acc -= 3125;
			dut.ce_15m6 = 1;
		} else {
			dut.ce_15m6 = 0;
		}

		// Rising edge of clk_40 & clk_80 (edge 0)
		dut.clk_40 = 1;
		dut.clk_80 = 1;
		dut.eval();
		eval_ddr_clk80_posedge();
		step_sd_clk40();

		dut.clk_80 = 0;
		dut.eval();

		// Rising edge of clk_80 (edge 1, mid clk_40)
		dut.clk_40 = 0;
		dut.clk_80 = 1;
		dut.eval();
		eval_ddr_clk80_posedge();

		dut.clk_80 = 0;
		dut.eval();
		ticks_40++;
	}

	void reset_dut(bool cold = true) {
		dut.reset        = 1;
		dut.cold_reset   = cold ? 1 : 0;
		dut.periph_cs    = 0;
		dut.periph_rd    = 0;
		dut.periph_wr    = 0;
		dut.periph_addr  = 0;
		dut.periph_wdata = 0;
		dut.img_mounted  = 0;
		dut.img_readonly = 0;
		dut.img_size     = 0;
		dut.sd_ack       = 0;
		dut.sd_buff_addr = 0;
		dut.sd_buff_dout = 0;
		dut.sd_buff_wr   = 0;
		dut.flp_ddr_ack  = 0;
		dut.flp_ddr_rvalid = 0;
		dut.flp_ddr_rdata  = 0;
		for (int i = 0; i < 10; i++) tick();
		dut.reset      = 0;
		dut.cold_reset = 0;
		for (int i = 0; i < 4; i++) tick();
	}

	void bus_write(uint8_t addr, uint8_t val) {
		dut.periph_cs    = 1;
		dut.periph_wr    = 1;
		dut.periph_rd    = 0;
		dut.periph_addr  = addr & 0xF;
		dut.periph_wdata = val;
		tick();
		dut.periph_cs    = 0;
		dut.periph_wr    = 0;
		dut.eval();
	}

	uint8_t bus_read(uint8_t addr) {
		dut.periph_cs   = 1;
		dut.periph_rd   = 1;
		dut.periph_wr   = 0;
		dut.periph_addr = addr & 0xF;
		dut.eval();
		uint8_t v = dut.periph_rdata;
		tick();
		dut.periph_cs   = 0;
		dut.periph_rd   = 0;
		dut.eval();
		return v;
	}

	void switch_iwm_to_ism() {
		bus_read(0xD);        // q6H
		bus_read(0xF);        // q7H
		bus_read(0x8);        // motorOff -> {L7,L6,MotorOn} = 110
		bus_write(0xF, 0x57); // bit6 = 1
		bus_write(0xF, 0x17); // bit6 = 0
		bus_write(0xF, 0x57); // bit6 = 1
		bus_write(0xF, 0x57); // bit6 = 1 -> ISM mode!
	}

	// Read Sony FDHD sense line for {HDSEL, CA2, CA1, CA0} in ISM mode
	bool read_sense(uint8_t sel4) {
		if (sel4 & 8) bus_write(0x7, 0x20); // wOnes HDSEL
		else          bus_write(0x6, 0x20); // wZeroes HDSEL
		bus_write(0x4, uint8_t(0xF0 | (sel4 & 0x7))); // wPhase: LSTRB=0, CA2..0
		uint8_t hs = bus_read(0xF);         // rHandshake
		return (hs & 0x08) != 0;
	}

	// Issue Sony FDHD LSTRB command {HDSEL, CA2, CA1, CA0} in ISM mode
	void lstrb_cmd(uint8_t sel4) {
		if (sel4 & 8) bus_write(0x7, 0x20);
		else          bus_write(0x6, 0x20);
		bus_write(0x4, uint8_t(0xF0 | (sel4 & 0x7)));        // LSTRB = 0
		bus_write(0x4, uint8_t(0xF8 | (sel4 & 0x7)));        // LSTRB = 1 (rising edge)
		bus_write(0x4, uint8_t(0xF0 | (sel4 & 0x7)));        // LSTRB = 0
	}

	void mount_image(int drv, const std::vector<uint8_t>& img, bool ro = false) {
		sd_img[drv]      = img;
		dut.img_size     = img.size();
		dut.img_readonly = ro ? 1 : 0;
		dut.img_mounted  = uint8_t(1u << drv);
		tick();
		dut.img_mounted  = 0;
	}

	// Wait until /DiskInPlace == 0 for drv (must be selected in ISM mode)
	bool wait_mounted(int drv, int max_ticks = 2000000) {
		bus_write(0x6, 0x06); // clear both drives
		bus_write(0x7, (drv == 0) ? 0x02 : 0x04);
		for (int i = 0; i < max_ticks; i++) {
			if (!read_sense(0x8)) return true; // /DiskInPlace (1000) == 0
			for (int k = 0; k < 64; k++) tick();
		}
		return false;
	}

	// Poll ISM read byte (returns data, sets is_mark & crc_nz from rHandshake BEFORE popping)
	bool read_ism_byte(uint8_t& out_byte, bool& is_mark, bool& crc_nz, bool force_rdata = false, int timeout = 200000) {
		for (int i = 0; i < timeout; i++) {
			bool d1_pin = (dut.swim_dat1byte != 0);
			uint8_t hs = bus_read(0xF);
			bool d1 = (hs & 0x80) != 0;
			if (d1 != d1_pin) {
				std::fprintf(stderr, "FAIL: swim_dat1byte (%d) != rHandshake[7] (%d)\n",
				             int(d1_pin), int(d1));
				std::exit(1);
			}
			if (d1) {
				is_mark = (hs & 0x01) != 0;
				crc_nz  = (hs & 0x02) != 0;
				if (is_mark && !force_rdata)
					out_byte = bus_read(0x9); // rMark
				else
					out_byte = bus_read(0x8); // rData
				return true;
			}
			tick();
		}
		return false;
	}

	// Write ISM byte/mark/crc waiting for swim_dat1byte (FIFO free slot)
	void write_ism_item(uint8_t reg, uint8_t val, int timeout = 200000) {
		for (int i = 0; i < timeout; i++) {
			bool d1_pin = (dut.swim_dat1byte != 0);
			uint8_t hs = bus_read(0xF);
			bool d1 = (hs & 0x80) != 0;
			if (d1 != d1_pin) {
				std::fprintf(stderr, "FAIL: write swim_dat1byte mismatch\n");
				std::exit(1);
			}
			if (d1) {
				bus_write(reg, val);
				return;
			}
			tick();
		}
		std::fprintf(stderr, "FAIL: timeout waiting for write FIFO slot\n");
		std::exit(1);
	}
};

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do { \
	if (cond) { g_pass++; } \
	else { g_fail++; std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); } \
} while (0)

// Independent Apple 3.5" Sony 6-and-2 GCR encoder (12 zero tag bytes + 512 data bytes -> 703 GCR bytes)
static std::vector<uint8_t> encode_gcr_sector_data(const uint8_t data[512]) {
	uint8_t raw[524];
	std::memset(raw, 0, 12);
	std::memcpy(raw + 12, data, 512);

	std::vector<uint8_t> out;
	out.reserve(703);

	uint8_t c1 = 0, c2 = 0, c3 = 0;
	for (int g = 0; g < 175; g++) {
		uint8_t c3_msb = (c3 >> 7) & 1;
		c3 = uint8_t((c3 << 1) | c3_msb);

		uint8_t a  = raw[g * 3 + 0];
		uint8_t ea = a ^ c3;
		uint16_t s1 = uint16_t(c1) + a + c3_msb;
		c1 = uint8_t(s1 & 0xFF);
		uint8_t carry1 = uint8_t(s1 >> 8);

		uint8_t b  = raw[g * 3 + 1];
		uint8_t eb = b ^ c1;
		uint16_t s2 = uint16_t(c2) + b + carry1;
		c2 = uint8_t(s2 & 0xFF);
		uint8_t carry2 = uint8_t(s2 >> 8);

		if (g < 174) {
			uint8_t c  = raw[g * 3 + 2];
			uint8_t ec = c ^ c2;
			c3 = uint8_t((uint16_t(c3) + c + carry2) & 0xFF);

			uint8_t top = uint8_t(((ea & 0xC0) >> 2) | ((eb & 0xC0) >> 4) | ((ec & 0xC0) >> 6));
			out.push_back(GCR_ENC[top & 0x3F]);
			out.push_back(GCR_ENC[ea & 0x3F]);
			out.push_back(GCR_ENC[eb & 0x3F]);
			out.push_back(GCR_ENC[ec & 0x3F]);
		} else {
			uint8_t top = uint8_t(((ea & 0xC0) >> 2) | ((eb & 0xC0) >> 4));
			out.push_back(GCR_ENC[top & 0x3F]);
			out.push_back(GCR_ENC[ea & 0x3F]);
			out.push_back(GCR_ENC[eb & 0x3F]);
		}
	}

	uint8_t ctop = uint8_t(((c1 & 0xC0) >> 2) | ((c2 & 0xC0) >> 4) | ((c3 & 0xC0) >> 6));
	out.push_back(GCR_ENC[ctop & 0x3F]);
	out.push_back(GCR_ENC[c1 & 0x3F]);
	out.push_back(GCR_ENC[c2 & 0x3F]);
	out.push_back(GCR_ENC[c3 & 0x3F]);
	return out;
}

// Independent Apple 3.5" Sony 6-and-2 GCR decoder + 3-byte checksum verifier
static bool decode_gcr_sector_data(const std::vector<uint8_t>& nibs, uint8_t out_data[512]) {
	if (nibs.size() != 703) return false;
	uint8_t raw[524];
	uint8_t c1 = 0, c2 = 0, c3 = 0;
	size_t pos = 0;

	for (int g = 0; g < 175; g++) {
		int top = gcr_dec_byte(nibs[pos++]);
		int la  = gcr_dec_byte(nibs[pos++]);
		int lb  = gcr_dec_byte(nibs[pos++]);
		if (top < 0 || la < 0 || lb < 0) return false;

		uint8_t c3_msb = (c3 >> 7) & 1;
		c3 = uint8_t((c3 << 1) | c3_msb);

		uint8_t ea = uint8_t(((top & 0x30) << 2) | la);
		uint8_t a  = ea ^ c3;
		uint16_t s1 = uint16_t(c1) + a + c3_msb;
		c1 = uint8_t(s1 & 0xFF);
		uint8_t carry1 = uint8_t(s1 >> 8);
		raw[g * 3 + 0] = a;

		uint8_t eb = uint8_t(((top & 0x0C) << 4) | lb);
		uint8_t b  = eb ^ c1;
		uint16_t s2 = uint16_t(c2) + b + carry1;
		c2 = uint8_t(s2 & 0xFF);
		uint8_t carry2 = uint8_t(s2 >> 8);
		raw[g * 3 + 1] = b;

		if (g < 174) {
			int lc = gcr_dec_byte(nibs[pos++]);
			if (lc < 0) return false;
			uint8_t ec = uint8_t(((top & 0x03) << 6) | lc);
			uint8_t c  = ec ^ c2;
			c3 = uint8_t((uint16_t(c3) + c + carry2) & 0xFF);
			raw[g * 3 + 2] = c;
		}
	}

	int ctop = gcr_dec_byte(nibs[pos++]);
	int lc1  = gcr_dec_byte(nibs[pos++]);
	int lc2  = gcr_dec_byte(nibs[pos++]);
	int lc3  = gcr_dec_byte(nibs[pos++]);
	if (ctop < 0 || lc1 < 0 || lc2 < 0 || lc3 < 0) return false;

	uint8_t rc1 = uint8_t(((ctop & 0x30) << 2) | lc1);
	uint8_t rc2 = uint8_t(((ctop & 0x0C) << 4) | lc2);
	uint8_t rc3 = uint8_t(((ctop & 0x03) << 6) | lc3);

	if (rc1 != c1 || rc2 != c2 || rc3 != c3) return false;
	std::memcpy(out_data, raw + 12, 512);
	return true;
}

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);
	SimEnv sim;
	sim.reset_dut();

	// =========================================================================
	// TEST 1: IWM -> ISM ($57,$17,$57,$57), Parameter RAM + wZeroes reset, ISM -> IWM
	// =========================================================================
	{
		// Power-up in IWM mode: read status (q7=0, q6=1) on single Cycle-0 access
		sim.bus_read(0xE); // q7L
		uint8_t iwm_st = sim.bus_read(0xD); // q6H returns status immediately on Cycle 0
		CHECK((iwm_st & 0x20) == 0, "Power-up IWM mode has MotorOn == 0 on Cycle 0");

		// Verify asynchronous IWM latch readback (.Sony LDA ca2H; LDA ca1H; LDA ca0H; BMI NoDrive)
		sim.bus_read(0xA); // selDrv1
		sim.bus_read(0x9); // mtrOn
		sim.bus_read(0x4); // ca2L
		sim.bus_read(0x2); // ca1L
		sim.bus_read(0x0); // ca0L
		uint8_t s_ds  = sim.bus_read(0x5); // ca2H -> 0100 RdData0 (0)
		s_ds          = sim.bus_read(0x3); // ca1H -> 0110 DoubleSided (1 -> bit7=1)
		uint8_t s_ins = sim.bus_read(0x1); // ca0H -> 0111 /DriveInstalled (0 -> bit7=0 on Cycle 0!)
		CHECK((s_ds & 0x80) != 0,  "IWM Cycle-0 DoubleSided (0110) bit 7 == 1");
		CHECK((s_ins & 0x80) == 0, "IWM Cycle-0 /DriveInstalled (0111) bit 7 == 0");
		sim.bus_read(0x8); // mtrOff
		sim.bus_read(0x4); // ca2L
		sim.bus_read(0x2); // ca1L
		sim.bus_read(0x0); // ca0L

		// Switch IWM -> ISM
		sim.switch_iwm_to_ism();
		uint8_t ism_st = sim.bus_read(0xE); // rStatus
		CHECK(ism_st == 0x40, "ISM rStatus == 0x40 after $57,$17,$57,$57 switch");
		CHECK(sim.bus_read(0xC) == 0xF0, "ISM rPhase reset == 0xF0");

		// Parameter RAM 16-byte auto-increment + wZeroes ptr reset
		for (int i = 0; i < 16; i++)
			sim.bus_write(0x3, uint8_t(0xA0 + i));
		sim.bus_write(0x6, 0x00); // wZeroes resets param_ptr to 0
		bool param_ok = true;
		for (int i = 0; i < 16; i++) {
			if (sim.bus_read(0xB) != uint8_t(0xA0 + i)) param_ok = false;
		}
		CHECK(param_ok, "16-byte Parameter RAM write/read auto-increment & wZeroes reset");

		// Switch ISM -> IWM via wZeroes bit 6
		sim.bus_write(0x6, 0x40);
		sim.bus_read(0xE);
		sim.bus_read(0xD);
		CHECK((sim.bus_read(0xD) & 0x20) == 0, "ISM -> IWM switch via wZeroes[6]");

		// Re-enter ISM mode
		sim.switch_iwm_to_ism();
		CHECK((sim.bus_read(0xE) & 0x40) == 0x40, "Re-enter ISM mode");
	}

	// =========================================================================
	// TEST 2: Sony FDHD Sense Matrix (MFMDrive, DoubleSided, /DriveInstalled, Step, /TK0, MFMModeOn, Eject)
	// =========================================================================
	{
		sim.bus_write(0x7, 0x02); // Select Drive 0 (/ENBL1)
		CHECK(sim.read_sense(0x5) == true,  "FDHD MFMDrive (0101) == 1");
		CHECK(sim.read_sense(0x6) == true,  "FDHD DoubleSided (0110) == 1");
		CHECK(sim.read_sense(0x7) == false, "FDHD /DriveInstalled (0111) == 0");
		CHECK(sim.read_sense(0x8) == true,  "FDHD /DiskInPlace (1000) == 1 when empty");
		CHECK(sim.read_sense(0xA) == false, "FDHD /TK0 (1010) == 0 at cylinder 0");

		// Step in (+1): Dir=0 (0000), Step (0001)
		sim.lstrb_cmd(0x0); // Dir = 0 (in)
		sim.lstrb_cmd(0x1); // Step
		CHECK(sim.read_sense(0x1) == false, "FDHD /StepBusy (0001) == 0 during step");
		for (int i = 0; i < 300; i++) sim.tick();
		CHECK(sim.read_sense(0x1) == true,  "FDHD /StepBusy (0001) == 1 after step");
		CHECK(sim.read_sense(0xA) == true,  "FDHD /TK0 (1010) == 1 at cylinder 1");

		// Step out (-1): Dir=1 (0100), Step (0001)
		sim.lstrb_cmd(0x4); // Dir = 1 (out)
		sim.lstrb_cmd(0x1); // Step
		for (int i = 0; i < 300; i++) sim.tick();
		CHECK(sim.read_sense(0xA) == false, "FDHD /TK0 (1010) == 0 back at cylinder 0");

		// MFM/GCR mode toggle via LSTRB (HDSEL=1, CA1:0=01)
		sim.lstrb_cmd(0x9); // CA2=0 -> MFMModeOn=1
		CHECK(sim.read_sense(0xD) == true,  "FDHD MFMModeOn (1101) == 1");
		sim.lstrb_cmd(0xD); // CA2=1 -> MFMModeOn=0
		CHECK(sim.read_sense(0xD) == false, "FDHD MFMModeOn (1101) == 0");
	}

	// =========================================================================
	// TEST 3: 1.44 MB MFM Raw Image Mount, Read (Mark $A1, DAT1BYTE, CCITT-16 CRC),
	//         MarkInData Error, Write ($A1x3,$FB + 512B + wCRC), Persistence & Readback
	// =========================================================================
	{
		std::vector<uint8_t> mfm_img(1474560, 0x00);
		for (int i = 0; i < 512; i++) {
			mfm_img[i] = uint8_t((i * 7 + 0x35) & 0xFF);
			mfm_img[512 + i] = uint8_t((i * 13 + 0xA1) & 0xFF);
		}
		sim.mount_image(0, mfm_img, false);
		CHECK(sim.read_sense(0x8) == true, "1.44M /DiskInPlace (1000) == 1 while loading");
		CHECK(sim.wait_mounted(0), "1.44M image finished loading into DDR3");
		CHECK(sim.read_sense(0xF) == false, "1.44M 1MegMedia (1111) == 0 (HD media)");
		CHECK(sim.max_blk_cnt <= 7, "sd_blk_cnt <= 7 respected during 1.44M mount");

		// Configure SWIM ISM MFM HD Read on Drive 0, Cyl 0, Head 0
		sim.bus_write(0x5, 0x01); // wSetup: GCRMode=0, ClockDiv2=0, HeadSelEnable=1
		sim.bus_write(0x6, 0x3F); // wZeroes: clear flags
		sim.bus_write(0x7, 0x83); // MotorOn | Drive1En | ClearFIFO
		sim.bus_write(0x6, 0x01); // release ClearFIFO
		sim.lstrb_cmd(0x2);       // Sony motor ON
		sim.bus_write(0x7, 0x08); // ACTION = 1 (Read mode)

		// Find IDAM: 3x Mark $A1 + $FE
		int marks = 0;
		bool found_idam = false;
		uint8_t b = 0;
		bool is_mark = false, crc_nz = true;
		for (int tries = 0; tries < 2000; tries++) {
			CHECK(sim.read_ism_byte(b, is_mark, crc_nz), "Read ISM MFM byte");
			if (is_mark && b == 0xA1) {
				marks++;
			} else if (marks == 3 && !is_mark && b == 0xFE) {
				found_idam = true;
				break;
			} else {
				marks = 0;
			}
		}
		CHECK(found_idam, "MFM IDAM (3x Mark $A1 + $FE) detected");

		uint8_t id_c = 0, id_h = 0, id_r = 0, id_n = 0, crc_h = 0, crc_l = 0;
		sim.read_ism_byte(id_c,  is_mark, crc_nz);
		sim.read_ism_byte(id_h,  is_mark, crc_nz);
		sim.read_ism_byte(id_r,  is_mark, crc_nz);
		sim.read_ism_byte(id_n,  is_mark, crc_nz);
		sim.read_ism_byte(crc_h, is_mark, crc_nz);
		sim.read_ism_byte(crc_l, is_mark, crc_nz);
		CHECK(id_c == 0 && id_h == 0 && id_r == 1 && id_n == 2, "MFM IDAM C=0,H=0,R=1,N=2");
		CHECK(crc_nz == false, "MFM IDAM CCITT-16 CRCNotZero == 0 at 2nd CRC byte");

		// Test MarkInData error on 1st DAM Mark $A1 read via rData ($8)
		bool found_dam = false;
		marks = 0;
		for (int tries = 0; tries < 200; tries++) {
			bool force_rd = (marks == 0); // intentionally read 1st Mark $A1 via rData
			sim.read_ism_byte(b, is_mark, crc_nz, force_rd);
			if (is_mark && b == 0xA1) {
				if (marks == 0) {
					uint8_t err = sim.bus_read(0xA); // rError
					CHECK((err & 0x02) != 0, "MarkInData error set when reading Mark via rData");
					CHECK(sim.bus_read(0xA) == 0x00, "rError read-clears to 0");
				}
				marks++;
			} else if (marks == 3 && !is_mark && b == 0xFB) {
				found_dam = true;
				break;
			} else {
				marks = 0;
			}
		}
		CHECK(found_dam, "MFM DAM (3x Mark $A1 + $FB) detected");

		bool data_ok = true;
		uint16_t ref_crc = 0xFFFF;
		ref_crc = crc16_ccitt(ref_crc, 0xA1);
		ref_crc = crc16_ccitt(ref_crc, 0xA1);
		ref_crc = crc16_ccitt(ref_crc, 0xA1);
		ref_crc = crc16_ccitt(ref_crc, 0xFB);
		for (int i = 0; i < 512; i++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			ref_crc = crc16_ccitt(ref_crc, b);
			if (b != mfm_img[i]) data_ok = false;
		}
		sim.read_ism_byte(crc_h, is_mark, crc_nz);
		sim.read_ism_byte(crc_l, is_mark, crc_nz);
		CHECK(data_ok, "1.44M MFM Sector 1 all 512 bytes match mounted image");
		CHECK(crc_h == uint8_t(ref_crc >> 8) && crc_l == uint8_t(ref_crc & 0xFF), "MFM DAM CRC bytes match CCITT-16");
		CHECK(crc_nz == false, "MFM DAM CCITT-16 CRCNotZero == 0 at 2nd CRC byte");

		// Switch to Write mode and overwrite Sector 1 (last_id_sec == 1)
		uint8_t new_sec[512];
		for (int i = 0; i < 512; i++) new_sec[i] = uint8_t((i ^ 0x5A) + 3);

		uint32_t prev_wr = sim.sd_wr_count[0];
		sim.bus_write(0x6, 0x08); // ACTION = 0
		sim.bus_write(0x7, 0x11); // WriteMode | ClearFIFO
		sim.bus_write(0x6, 0x01); // release ClearFIFO
		sim.bus_write(0x7, 0x08); // ACTION = 1

		sim.write_ism_item(0x1, 0xA1); // wMark $A1
		sim.write_ism_item(0x1, 0xA1); // wMark $A1
		sim.write_ism_item(0x1, 0xA1); // wMark $A1
		sim.write_ism_item(0x0, 0xFB); // wData $FB
		for (int i = 0; i < 512; i++)
			sim.write_ism_item(0x0, new_sec[i]);
		sim.write_ism_item(0x2, 0x00); // wCRC (queues 2-byte CCITT-16 CRC)

		// Wait for write flush to SD
		for (int i = 0; i < 100000 && sim.sd_wr_count[0] == prev_wr; i++) sim.tick();
		CHECK(sim.sd_wr_count[0] == prev_wr + 1, "MFM sector write triggered sd_wr[0]");
		CHECK(std::memcmp(sim.sd_img[0].data(), new_sec, 512) == 0, "MFM sector write persisted exact 512B to SD image");

		// Stop write, eject test on Drive 0
		sim.bus_write(0x6, 0x18); // clear WriteMode & ACTION
		sim.lstrb_cmd(0x7);       // Eject (HDSEL=0, CA2=1, CA1:0=11)
		CHECK(sim.read_sense(0x8) == true, "FDHD Eject sets /DiskInPlace (1000) == 1");
	}

	// =========================================================================
	// TEST 4: 800K GCR Image on Drive 1, Cyl 17 Head 1 (Zone 1 = 11 spt),
	//         Read (Apple 6-and-2 Decode + Sony 3-byte Checksum), Write & Readback
	// =========================================================================
	{
		// Linear sector for 800K Cyl 17, Head 1, Sector 0:
		// Zone 1 base = 384, offset = ((17-16)*2 + 1) * 11 = 3 * 11 = 33 -> lsec = 417
		const uint32_t target_lsec = 384 + 33;
		std::vector<uint8_t> gcr_img(819200, 0x00);
		for (int i = 0; i < 512; i++)
			gcr_img[target_lsec * 512 + i] = uint8_t((i * 11 + 0x19) & 0xFF);

		sim.mount_image(1, gcr_img, false);
		CHECK(sim.wait_mounted(1), "800K GCR image finished loading on Drive 1");
		CHECK(sim.read_sense(0xF) == true, "800K GCR 1MegMedia (1111) == 1 (DD media)");

		// Step Drive 1 to Cylinder 17
		sim.lstrb_cmd(0x0); // Dir = 0 (in)
		for (int s = 0; s < 17; s++) {
			sim.lstrb_cmd(0x1);
			for (int k = 0; k < 280; k++) sim.tick();
		}

		// Configure SWIM ISM GCR mode (wSetup = 0x05: GCRMode=1, HeadSelEnable=1), Drive 1, Head 1
		sim.bus_write(0x5, 0x05);
		sim.bus_write(0x6, 0x3F);
		sim.bus_write(0x7, 0xA5); // MotorOn | HDSEL=1 | Drive2En | ClearFIFO
		sim.bus_write(0x6, 0x01); // release ClearFIFO
		sim.lstrb_cmd(0x2);       // Sony motor ON (note: lstrb_cmd(0x2) clears HDSEL, restore HDSEL=1 after!)
		sim.bus_write(0x7, 0x28); // HDSEL=1 | ACTION=1

		// Find GCR Address Field ($D5, $AA, $96) for sector 0
		uint8_t b = 0;
		bool is_mark = false, crc_nz = false;
		uint8_t hist[3] = {0, 0, 0};
		int rd_trk = -1, rd_sec = -1, rd_side = -1, rd_fmt = -1, rd_chk = -1;
		for (int tries = 0; tries < 4000; tries++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = b;
			if (hist[0] == 0xD5 && hist[1] == 0xAA && hist[2] == 0x96) {
				uint8_t t_b, s_b, h_b, f_b, c_b;
				sim.read_ism_byte(t_b, is_mark, crc_nz);
				sim.read_ism_byte(s_b, is_mark, crc_nz);
				sim.read_ism_byte(h_b, is_mark, crc_nz);
				sim.read_ism_byte(f_b, is_mark, crc_nz);
				sim.read_ism_byte(c_b, is_mark, crc_nz);
				rd_trk  = gcr_dec_byte(t_b);
				rd_sec  = gcr_dec_byte(s_b);
				rd_side = gcr_dec_byte(h_b);
				rd_fmt  = gcr_dec_byte(f_b);
				rd_chk  = gcr_dec_byte(c_b);
				if (rd_sec == 0) break;
			}
		}
		CHECK(rd_trk == 17 && rd_sec == 0 && rd_side == 0x20 && rd_fmt == 0x22,
		      "800K GCR Address Field decodes Cyl=17, Sec=0, Side=1, Format=$22");
		CHECK((rd_trk ^ rd_sec ^ rd_side ^ rd_fmt) == rd_chk, "800K GCR Address Field checksum valid");

		// Find GCR Data Field ($D5, $AA, $AD)
		bool found_gcr_data = false;
		hist[0] = hist[1] = hist[2] = 0;
		for (int tries = 0; tries < 200; tries++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = b;
			if (hist[0] == 0xD5 && hist[1] == 0xAA && hist[2] == 0xAD) {
				found_gcr_data = true;
				break;
			}
		}
		CHECK(found_gcr_data, "800K GCR Data Field ($D5,$AA,$AD) detected");

		uint8_t dsec_b = 0;
		sim.read_ism_byte(dsec_b, is_mark, crc_nz);
		CHECK(gcr_dec_byte(dsec_b) == 0, "800K GCR Data Field sector nibble == 0");

		std::vector<uint8_t> nibs(703);
		for (int i = 0; i < 703; i++)
			sim.read_ism_byte(nibs[i], is_mark, crc_nz);

		uint8_t decoded[512];
		bool gcr_chk_ok = decode_gcr_sector_data(nibs, decoded);
		CHECK(gcr_chk_ok, "800K GCR 6-and-2 decode & Sony 3-byte checksum valid");
		CHECK(std::memcmp(decoded, gcr_img.data() + target_lsec * 512, 512) == 0,
		      "800K GCR decoded 512B matches Cyl 17 Head 1 Sector 0");

		// Write new 512B payload encoded as Apple 6-and-2 GCR to Cyl 17 Head 1 Sector 0
		uint8_t new_gcr_sec[512];
		for (int i = 0; i < 512; i++) new_gcr_sec[i] = uint8_t((0xE0 - i * 3) & 0xFF);
		std::vector<uint8_t> enc_nibs = encode_gcr_sector_data(new_gcr_sec);

		uint32_t prev_wr1 = sim.sd_wr_count[1];
		sim.bus_write(0x6, 0x08); // ACTION = 0
		sim.bus_write(0x7, 0x11); // WriteMode | ClearFIFO
		sim.bus_write(0x6, 0x01); // release ClearFIFO
		sim.bus_write(0x7, 0x28); // HDSEL=1 | ACTION=1

		sim.write_ism_item(0x0, 0xFF);
		sim.write_ism_item(0x0, 0xD5);
		sim.write_ism_item(0x0, 0xAA);
		sim.write_ism_item(0x0, 0xAD);
		sim.write_ism_item(0x0, GCR_ENC[0]); // sector 0
		for (uint8_t nb : enc_nibs)
			sim.write_ism_item(0x0, nb);
		sim.write_ism_item(0x0, 0xDE);
		sim.write_ism_item(0x0, 0xAA);
		sim.write_ism_item(0x0, 0xFF);

		for (int i = 0; i < 100000 && sim.sd_wr_count[1] == prev_wr1; i++) sim.tick();
		CHECK(sim.sd_wr_count[1] == prev_wr1 + 1, "800K GCR sector write triggered sd_wr[1]");
		CHECK(std::memcmp(sim.sd_img[1].data() + target_lsec * 512, new_gcr_sec, 512) == 0,
		      "800K GCR write persisted exact 512B to Zone 1 LBA 417");
		sim.bus_write(0x6, 0x18);
	}

	// =========================================================================
	// TEST 5: DiskCopy 4.2 (.dc42) 84-byte Header Auto-Detection, Read & 2-LBA Write
	// =========================================================================
	{
		const uint32_t data_sz = 1474560;
		std::vector<uint8_t> dc42(data_sz + 84, 0x00);
		// Build valid DiskCopy 4.2 header
		dc42[0] = 4; dc42[1] = 'T'; dc42[2] = 'E'; dc42[3] = 'S'; dc42[4] = 'T';
		dc42[64] = uint8_t((data_sz >> 24) & 0xFF);
		dc42[65] = uint8_t((data_sz >> 16) & 0xFF);
		dc42[66] = uint8_t((data_sz >> 8)  & 0xFF);
		dc42[67] = uint8_t( data_sz        & 0xFF);
		dc42[82] = 0x01; // magic 0x0100
		dc42[83] = 0x00;

		// Fill Sector 0 (bytes 84..595) and Sector 1 (bytes 596..1107)
		for (int i = 0; i < 512; i++) {
			dc42[84 + i]       = uint8_t((i * 5 + 0x42) & 0xFF);
			dc42[84 + 512 + i] = uint8_t((i * 9 + 0x77) & 0xFF);
		}
		std::vector<uint8_t> hdr_orig(dc42.begin(), dc42.begin() + 84);
		std::vector<uint8_t> sec1_orig(dc42.begin() + 84 + 512, dc42.begin() + 84 + 1024);

		sim.mount_image(0, dc42, false);
		CHECK(sim.wait_mounted(0), ".dc42 1.44M image finished loading on Drive 0");
		CHECK(sim.read_sense(0xF) == false, ".dc42 1.44M detected as HD media (1MegMedia == 0)");

		// Soft reset (68030 RESET / OSD Reset) resets SWIM to IWM mode without ejecting mounted media
		sim.reset_dut(false);
		sim.switch_iwm_to_ism();
		sim.bus_write(0x7, 0x02); // Select Drive 0
		CHECK(sim.read_sense(0x8) == false, "Soft reset preserves mounted floppy (/DiskInPlace == 0)");
		CHECK(sim.read_sense(0xF) == false, "Soft reset preserves HD media sense (1MegMedia == 0)");

		// Configure SWIM ISM MFM Read on Drive 0, Cyl 0, Head 0
		sim.bus_write(0x5, 0x01);
		sim.bus_write(0x6, 0x3F);
		sim.bus_write(0x7, 0x83); // MotorOn | Drive1En | ClearFIFO
		sim.bus_write(0x6, 0x01);
		sim.lstrb_cmd(0x2);       // Motor ON
		sim.bus_write(0x7, 0x08); // ACTION = 1

		// Seek Sector 1 IDAM then DAM
		uint8_t b = 0;
		bool is_mark = false, crc_nz = true;
		int marks = 0;
		bool got_sec1 = false;
		for (int tries = 0; tries < 20000; tries++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			if (is_mark && b == 0xA1) {
				marks++;
			} else if (marks == 3 && !is_mark && b == 0xFE) {
				uint8_t c, h, r, n, ch, cl;
				sim.read_ism_byte(c, is_mark, crc_nz);
				sim.read_ism_byte(h, is_mark, crc_nz);
				sim.read_ism_byte(r, is_mark, crc_nz);
				sim.read_ism_byte(n, is_mark, crc_nz);
				sim.read_ism_byte(ch, is_mark, crc_nz);
				sim.read_ism_byte(cl, is_mark, crc_nz);
				if (c == 0 && h == 0 && r == 1) {
					got_sec1 = true;
					break;
				}
				marks = 0;
			} else {
				marks = 0;
			}
		}
		CHECK(got_sec1, ".dc42 MFM Sector 1 IDAM found");

		// Read DAM
		marks = 0;
		bool found_dam = false;
		for (int tries = 0; tries < 200; tries++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			if (is_mark && b == 0xA1) marks++;
			else if (marks == 3 && !is_mark && b == 0xFB) { found_dam = true; break; }
			else marks = 0;
		}
		CHECK(found_dam, ".dc42 MFM Sector 1 DAM found");

		bool dc42_rd_ok = true;
		for (int i = 0; i < 512; i++) {
			sim.read_ism_byte(b, is_mark, crc_nz);
			if (b != dc42[84 + i]) dc42_rd_ok = false;
		}
		uint8_t ch, cl;
		sim.read_ism_byte(ch, is_mark, crc_nz);
		sim.read_ism_byte(cl, is_mark, crc_nz);
		CHECK(dc42_rd_ok && !crc_nz, ".dc42 MFM Sector 1 read matches +84 offset & CRCNotZero == 0");

		// Write new 512B to .dc42 Sector 1 (straddles SD LBA 0 and LBA 1!)
		uint8_t new_dc42_sec[512];
		for (int i = 0; i < 512; i++) new_dc42_sec[i] = uint8_t((0xCC ^ i) & 0xFF);

		uint32_t prev_wr0 = sim.sd_wr_count[0];
		sim.bus_write(0x6, 0x08);
		sim.bus_write(0x7, 0x11);
		sim.bus_write(0x6, 0x01);
		sim.bus_write(0x7, 0x08);

		sim.write_ism_item(0x1, 0xA1);
		sim.write_ism_item(0x1, 0xA1);
		sim.write_ism_item(0x1, 0xA1);
		sim.write_ism_item(0x0, 0xFB);
		for (int i = 0; i < 512; i++)
			sim.write_ism_item(0x0, new_dc42_sec[i]);
		sim.write_ism_item(0x2, 0x00);

		for (int i = 0; i < 100000 && sim.sd_wr_count[0] == prev_wr0; i++) sim.tick();
		CHECK(sim.sd_wr_count[0] == prev_wr0 + 1, ".dc42 sector write triggered sd_wr[0]");
		CHECK(std::memcmp(sim.sd_img[0].data(), hdr_orig.data(), 84) == 0,
		      ".dc42 84-byte header preserved intact after write");
		CHECK(std::memcmp(sim.sd_img[0].data() + 84, new_dc42_sec, 512) == 0,
		      ".dc42 sector 0 payload persisted at +84 offset");
		CHECK(std::memcmp(sim.sd_img[0].data() + 84 + 512, sec1_orig.data(), 512) == 0,
		      ".dc42 adjacent sector 1 preserved intact after 2-LBA write");
	}

	std::printf("SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
	return (g_fail == 0) ? 0 : 1;
}
