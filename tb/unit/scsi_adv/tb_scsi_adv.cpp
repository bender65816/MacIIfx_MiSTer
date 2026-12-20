#include "Vtb_top.h"
#include "verilated.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr uint32_t kRegCDR   = 0x000;
constexpr uint32_t kRegICR   = 0x010;
constexpr uint32_t kRegMR    = 0x020;
constexpr uint32_t kRegTCR   = 0x030;
constexpr uint32_t kRegCSR   = 0x040;
constexpr uint32_t kRegBSR   = 0x050;
constexpr uint32_t kRegIDR   = 0x060;
constexpr uint32_t kRegRPIR  = 0x070;

constexpr uint32_t kRegDCTRL = 0x080;
constexpr uint32_t kRegDCNT  = 0x0C0;
constexpr uint32_t kRegDADDR = 0x100;
constexpr uint32_t kRegDTIME = 0x140;
constexpr uint32_t kRegDSTAT = 0x180;

// 68030 SIZ[1:0] encodings
constexpr uint8_t kSizLong = 0;
constexpr uint8_t kSizByte = 1;
constexpr uint8_t kSizWord = 2;

// sDCTRL bits (344S0064-C HardwarePrivateEqu.a:399-426)
constexpr uint32_t kDctrlDMAEN  = (1u << 0);
constexpr uint32_t kDctrlINTREN = (1u << 1);
constexpr uint32_t kDctrlTIMEEN = (1u << 2);
constexpr uint32_t kDctrlHSKEN  = (1u << 3);
constexpr uint32_t kDctrlSCSIP  = (1u << 6);
constexpr uint32_t kDctrlTIMEP  = (1u << 7);
constexpr uint32_t kDctrlARBID  = (1u << 9);  // iARBID[2:0] at bits [11:9]
constexpr uint32_t kDctrlARBIDEN= (1u << 12);
constexpr uint32_t kDctrlWONARB = (1u << 13);

// NCR 53C80 sMR bits
constexpr uint8_t kMrARB = (1u << 0);
constexpr uint8_t kMrDMA = (1u << 1);

// NCR 53C80 sICR bits
constexpr uint8_t kIcrDBUS = (1u << 0);
constexpr uint8_t kIcrATN  = (1u << 1);
constexpr uint8_t kIcrSEL  = (1u << 2);
constexpr uint8_t kIcrBSY  = (1u << 3);
constexpr uint8_t kIcrACK  = (1u << 4);
constexpr uint8_t kIcrRST  = (1u << 7);

// NCR 53C80 sBSR bits
constexpr uint8_t kBsrPMATCH = (1u << 3);
constexpr uint8_t kBsrDRQ    = (1u << 6);

struct BusResult {
	uint32_t data;
	bool dsack0;
	bool dsack1;
	bool berr;
	bool timed_out;
};

struct TestBench {
	Vtb_top dut;
	uint64_t cycle = 0;
	int failures = 0;

	// 1 MB big-endian DMA RAM
	std::vector<uint8_t> ram;

	// 4 virtual SCSI disks (512-byte sectors)
	std::array<std::vector<uint8_t>, 4> disks;
	int sd_active_drive = -1;
	bool sd_addr_phase = false;
	bool sd_is_write = false;
	uint32_t sd_cur_lba = 0;
	uint32_t sd_rem_blks = 0;
	uint32_t sd_word_idx = 0;

	TestBench() : ram(1024 * 1024, 0) {
		for (auto& d : disks) {
			d.resize(256 * 512, 0);
		}
		dut.clk_40 = 0;
		dut.reset = 1;
		dut.ce_20m = 0;
		dut.ce_10m = 0;
		dut.scsi_cs = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		dut.cpu_rw = 1;
		dut.cpu_siz = kSizLong;
		dut.cpu_addr = 0;
		dut.cpu_wdata = 0;
		dut.dma_rdata = 0;
		dut.dma_ack = 0;
		dut.dma_berr = 0;
		dut.img_mounted = 0;
		dut.img_readonly = 0;
		dut.img_size = 256 * 512;
		dut.sd_ack = 0;
		dut.sd_buff_addr = 0;
		dut.sd_buff_dout = 0;
		dut.sd_buff_wr = 0;
	}

	void check(bool cond, const char* msg) {
		if (!cond) {
			std::printf("FAIL [cycle %llu]: %s\n",
				static_cast<unsigned long long>(cycle), msg);
			++failures;
		}
	}

	void step_dma_ram() {
		dut.dma_ack = 0;
		dut.dma_berr = 0;
		if (dut.dma_req) {
			uint32_t addr = dut.dma_addr & ~3u;
			if (addr + 4 <= ram.size()) {
				if (dut.dma_we) {
					uint32_t w = dut.dma_wdata;
					uint8_t be = dut.dma_be;
					if (be & 0x8) ram[addr + 0] = static_cast<uint8_t>(w >> 24);
					if (be & 0x4) ram[addr + 1] = static_cast<uint8_t>(w >> 16);
					if (be & 0x2) ram[addr + 2] = static_cast<uint8_t>(w >> 8);
					if (be & 0x1) ram[addr + 3] = static_cast<uint8_t>(w & 0xFF);
				} else {
					dut.dma_rdata = (static_cast<uint32_t>(ram[addr + 0]) << 24) |
					                (static_cast<uint32_t>(ram[addr + 1]) << 16) |
					                (static_cast<uint32_t>(ram[addr + 2]) << 8)  |
					                 static_cast<uint32_t>(ram[addr + 3]);
				}
				dut.dma_ack = 1;
			} else {
				dut.dma_berr = 1;
			}
		}
	}

	void step_sd_io() {
		dut.sd_ack = 0;
		dut.sd_buff_wr = 0;

		if (sd_active_drive < 0) {
			for (int i = 0; i < 4; ++i) {
				bool rd = (dut.sd_rd >> i) & 1;
				bool wr = (dut.sd_wr >> i) & 1;
				if (rd || wr) {
					sd_active_drive = i;
					sd_is_write = wr;
					uint32_t lba = 0;
					uint32_t cnt = 0;
					switch (i) {
						case 0: lba = dut.sd_lba_0; cnt = dut.sd_blk_cnt_0; break;
						case 1: lba = dut.sd_lba_1; cnt = dut.sd_blk_cnt_1; break;
						case 2: lba = dut.sd_lba_2; cnt = dut.sd_blk_cnt_2; break;
						case 3: lba = dut.sd_lba_3; cnt = dut.sd_blk_cnt_3; break;
					}
					sd_cur_lba = lba;
					sd_rem_blks = cnt + 1;
					sd_word_idx = 0;
					sd_addr_phase = true;
					break;
				}
			}
		}

		if (sd_active_drive >= 0) {
			dut.sd_ack = static_cast<uint8_t>(1u << sd_active_drive);
			dut.sd_buff_addr = static_cast<uint16_t>(sd_word_idx);
			if (sd_addr_phase) {
				sd_addr_phase = false;
				return;
			}
			sd_addr_phase = true;
			uint32_t byte_off = (sd_cur_lba * 512u) + (sd_word_idx * 2u);
			auto& disk = disks[sd_active_drive];

			if (sd_is_write) {
				uint16_t din = 0;
				switch (sd_active_drive) {
					case 0: din = dut.sd_buff_din_0; break;
					case 1: din = dut.sd_buff_din_1; break;
					case 2: din = dut.sd_buff_din_2; break;
					case 3: din = dut.sd_buff_din_3; break;
				}
				if (byte_off + 1 < disk.size()) {
					disk[byte_off + 0] = static_cast<uint8_t>(din & 0xFF);
					disk[byte_off + 1] = static_cast<uint8_t>(din >> 8);
				}
			} else {
				uint16_t dout = 0;
				if (byte_off + 1 < disk.size()) {
					dout = static_cast<uint16_t>(disk[byte_off + 0]) |
					      (static_cast<uint16_t>(disk[byte_off + 1]) << 8);
				}
				dut.sd_buff_dout = dout;
				dut.sd_buff_wr = 1;
			}

			++sd_word_idx;
			if (sd_word_idx >= 256) {
				sd_word_idx = 0;
				++sd_cur_lba;
				--sd_rem_blks;
				if (sd_rem_blks == 0) {
					sd_active_drive = -1;
				}
			}
		}
	}

	void tick(int n = 1) {
		for (int i = 0; i < n; ++i) {
			dut.ce_20m = (cycle % 2 == 0) ? 1 : 0;
			dut.ce_10m = (cycle % 4 == 0) ? 1 : 0;

			step_dma_ram();
			step_sd_io();

			dut.clk_40 = 1;
			dut.eval();
			dut.clk_40 = 0;
			dut.eval();
			++cycle;
		}
	}

	void reset_dut() {
		dut.reset = 1;
		tick(8);
		dut.reset = 0;
		tick(4);
	}

	BusResult cpu_cycle(uint32_t addr, uint8_t siz, bool rw, uint32_t wdata, int max_wait = 64) {
		BusResult res{};
		dut.scsi_cs = 1;
		dut.cpu_as_n = 0;
		dut.cpu_ds_n = 0;
		dut.cpu_rw = rw ? 1 : 0;
		dut.cpu_siz = siz;
		dut.cpu_addr = static_cast<uint16_t>(addr & 0x7FFF);
		dut.cpu_wdata = wdata;

		bool done = false;
		for (int w = 0; w < max_wait; ++w) {
			tick(1);
			bool d0 = (dut.scsi_dsack0_n == 0);
			bool d1 = (dut.scsi_dsack1_n == 0);
			bool berr = (dut.scsi_berr_n == 0);
			if (d0 || d1 || berr) {
				res.data = dut.scsi_rdata;
				res.dsack0 = d0;
				res.dsack1 = d1;
				res.berr = berr;
				done = true;
				break;
			}
		}
		if (!done) {
			res.timed_out = true;
		}

		dut.scsi_cs = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		dut.cpu_rw = 1;
		tick(1);
		return res;
	}

	BusResult read8(uint32_t addr) {
		return cpu_cycle(addr, kSizByte, true, 0);
	}

	BusResult write8(uint32_t addr, uint8_t val) {
		return cpu_cycle(addr, kSizByte, false, static_cast<uint32_t>(val) << 24);
	}

	BusResult read32(uint32_t addr) {
		return cpu_cycle(addr, kSizLong, true, 0);
	}

	BusResult write32(uint32_t addr, uint32_t val) {
		return cpu_cycle(addr, kSizLong, false, val);
	}

	void mount_targets(uint8_t mask) {
		dut.img_mounted = mask;
		tick(4);
		dut.img_mounted = 0;
		tick(4);
	}

	bool select_target(uint8_t target_id) {
		write8(kRegICR, 0x00);
		write8(kRegMR, kMrARB);
		tick(16);
		write8(kRegCDR, static_cast<uint8_t>(0x80u | (1u << target_id)));
		write8(kRegICR, kIcrSEL | kIcrDBUS);
		tick(8);
		write8(kRegMR, 0x00);

		for (int i = 0; i < 64; ++i) {
			auto csr = read8(kRegCSR);
			uint8_t val = static_cast<uint8_t>(csr.data >> 24);
			if (val & 0x40) { // BSY asserted
				write8(kRegICR, 0x00);
				return true;
			}
			tick(2);
		}
		write8(kRegICR, 0x00);
		return false;
	}

	void send_cdb(const std::vector<uint8_t>& cdb) {
		write8(kRegTCR, 0x02); // COMMAND phase (C/D=1, I/O=0, MSG=0)
		for (uint8_t b : cdb) {
			write8(kRegCDR, b);
			write8(kRegICR, kIcrDBUS | kIcrACK);
			tick(4);
			write8(kRegICR, kIcrDBUS);
			tick(4);
		}
		write8(kRegICR, 0x00);
	}

	uint8_t read_status_and_msg() {
		write8(kRegTCR, 0x03); // STATUS phase (C/D=1, I/O=1, MSG=0)
		uint8_t st = static_cast<uint8_t>(read8(kRegCDR).data >> 24);
		write8(kRegICR, kIcrACK);
		tick(4);
		write8(kRegICR, 0x00);

		write8(kRegTCR, 0x07); // MESSAGE IN phase (C/D=1, I/O=1, MSG=1)
		(void)read8(kRegCDR);
		write8(kRegICR, kIcrACK);
		tick(4);
		write8(kRegICR, 0x00);
		return st;
	}
};

void test_bus_sizing(TestBench& tb) {
	tb.reset_dut();
	for (uint32_t off = 0x00; off <= 0x70; off += 0x10) {
		auto r = tb.read8(off);
		tb.check(!r.timed_out && r.dsack0 && !r.dsack1 && !r.berr,
		         "8-bit NCR53C80 register must return DSACK0 only");
	}
	for (uint32_t off = 0x80; off <= 0x180; off += 0x40) {
		auto r = tb.read32(off);
		tb.check(!r.timed_out && r.dsack0 && r.dsack1 && !r.berr,
		         "32-bit GDU register must return DSACK0+DSACK1");
	}
}

void test_arb_and_watchdog(TestBench& tb) {
	tb.reset_dut();

	// sDCTRL auto-arbitration: bARBIDEN=1, iARBID=7 + sMR.iARB=1 -> bWONARB==1
	tb.write32(kRegDCTRL, kDctrlARBIDEN | (7u << 9));
	tb.write8(kRegMR, kMrARB);
	tb.tick(32);
	uint32_t dctrl = tb.read32(kRegDCTRL).data;
	tb.check((dctrl & kDctrlWONARB) != 0, "sDCTRL.bWONARB should assert after auto-arbitration");

	// sDTIME 10 MHz watchdog expiry -> bTIMEP + scsi_irq, cleared by writing sDTIME
	tb.write32(kRegDTIME, 10);
	tb.write32(kRegDCTRL, kDctrlTIMEEN | kDctrlINTREN);
	tb.tick(100);
	dctrl = tb.read32(kRegDCTRL).data;
	tb.check((dctrl & kDctrlTIMEP) != 0, "sDTIME expiry should set bTIMEP");
	tb.check(tb.dut.scsi_irq == 1, "bTIMEP with bTIMEEN & bINTREN should assert scsi_irq");

	tb.write32(kRegDTIME, 0xFFFF);
	tb.tick(4);
	dctrl = tb.read32(kRegDCTRL).data;
	tb.check((dctrl & kDctrlTIMEP) == 0, "Writing sDTIME should clear bTIMEP");
	tb.check(tb.dut.scsi_irq == 0, "Clearing bTIMEP should deassert scsi_irq");

	// /BERR when slave bHSKEN=1 pDMA cycle stalls past sDTIME
	tb.write8(kRegMR, kMrDMA);
	tb.write8(kRegRPIR, 0x00); // start initiator Rx pDMA with no target REQ
	tb.write32(kRegDTIME, 8);
	tb.write32(kRegDCTRL, kDctrlHSKEN | kDctrlTIMEEN);
	auto stalled = tb.cpu_cycle(kRegIDR, kSizByte, true, 0, 128);
	tb.write8(kRegMR, 0x00);
	tb.check(stalled.berr, "Stalled bHSKEN=1 pDMA cycle past sDTIME must assert /BERR");
}

void test_scsi_targets_and_dma(TestBench& tb) {
	tb.reset_dut();

	// Unmounted target selection timeout
	tb.check(!tb.select_target(0), "Unmounted target 0 should time out without BSY");

	// Mount HDDs 0..2 and AppleCD 300 at ID 3
	tb.mount_targets(0x0F);

	// Unit Attention (06) -> REQUEST SENSE -> TEST UNIT READY (00)
	if (tb.select_target(0)) {
		tb.send_cdb({0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
		uint8_t st = tb.read_status_and_msg();
		tb.check(st == 0x02, "First command after mount should return CHECK CONDITION (0x02)");
	} else {
		tb.check(false, "Mounted target 0 failed selection");
	}

	if (tb.select_target(0)) {
		tb.send_cdb({0x03, 0x00, 0x00, 0x00, 18, 0x00});
		tb.write8(kRegTCR, 0x01); // DATA IN
		uint8_t sense[18]{};
		for (int i = 0; i < 18; ++i) {
			sense[i] = static_cast<uint8_t>(tb.read8(kRegCDR).data >> 24);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.check((sense[2] & 0x0F) == 0x06, "REQUEST SENSE key should be UNIT ATTENTION (0x06)");
		tb.read_status_and_msg();
	}

	if (tb.select_target(0)) {
		tb.send_cdb({0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
		uint8_t st = tb.read_status_and_msg();
		tb.check(st == 0x00, "TEST UNIT READY after REQUEST SENSE should return GOOD (0x00)");
	}

	// AppleCD 300 (ID 3) INQUIRY, MODE SENSE(6) page $30, READ CAPACITY(10), READ TOC($43)
	if (tb.select_target(3)) {
		tb.send_cdb({0x12, 0x00, 0x00, 0x00, 36, 0x00});
		tb.write8(kRegTCR, 0x01);
		uint8_t inq[36]{};
		for (int i = 0; i < 36; ++i) {
			inq[i] = static_cast<uint8_t>(tb.read8(kRegCDR).data >> 24);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.check(inq[0] == 0x05, "ID 3 INQUIRY peripheral device type must be 0x05 (CD-ROM)");
		tb.check(std::memcmp(&inq[8], "SONY    ", 8) == 0, "ID 3 INQUIRY vendor must be SONY");
		tb.check(std::memcmp(&inq[16], "CD-ROM CDU-8003A", 16) == 0, "ID 3 INQUIRY product mismatch");
		tb.read_status_and_msg();
	} else {
		tb.check(false, "Mounted target 3 (AppleCD 300) failed selection");
	}

	// Clear post-mount Unit Attention on Target 3 before MODE SENSE(6)
	if (tb.select_target(3)) {
		tb.send_cdb({0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
		tb.read_status_and_msg();
	}
	if (tb.select_target(3)) {
		tb.send_cdb({0x03, 0x00, 0x00, 0x00, 18, 0x00});
		tb.write8(kRegTCR, 0x01);
		for (int i = 0; i < 18; ++i) {
			(void)tb.read8(kRegCDR);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.read_status_and_msg();
	}
	if (tb.select_target(3)) {
		tb.send_cdb({0x1A, 0x00, 0x30, 0x00, 36, 0x00});
		tb.write8(kRegTCR, 0x01);
		uint8_t ms[36]{};
		for (int i = 0; i < 36; ++i) {
			ms[i] = static_cast<uint8_t>(tb.read8(kRegCDR).data >> 24);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.check(std::memcmp(&ms[14], "APPLE COMPUTER, INC", 19) == 0,
		         "MODE SENSE(6) page $30 must contain APPLE COMPUTER, INC");
		tb.read_status_and_msg();
	}

	if (tb.select_target(3)) {
		tb.send_cdb({0x25, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
		tb.write8(kRegTCR, 0x01);
		for (int i = 0; i < 8; ++i) {
			(void)tb.read8(kRegCDR);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.check(tb.read_status_and_msg() == 0x00, "READ CAPACITY(10) should return GOOD");
	}

	if (tb.select_target(3)) {
		tb.send_cdb({0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 20, 0x00});
		tb.write8(kRegTCR, 0x01);
		for (int i = 0; i < 20; ++i) {
			(void)tb.read8(kRegCDR);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.check(tb.read_status_and_msg() == 0x00, "READ TOC($43) should return GOOD");
	}

	// Clear Unit Attention on Target 1 first (per ANSI SCSI-2 post-mount UA)
	if (tb.select_target(1)) {
		tb.send_cdb({0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
		tb.read_status_and_msg();
	}
	if (tb.select_target(1)) {
		tb.send_cdb({0x03, 0x00, 0x00, 0x00, 18, 0x00});
		tb.write8(kRegTCR, 0x01);
		for (int i = 0; i < 18; ++i) {
			(void)tb.read8(kRegCDR);
			tb.write8(kRegICR, kIcrACK);
			tb.tick(4);
			tb.write8(kRegICR, 0x00);
		}
		tb.read_status_and_msg();
	}

	// Unaligned 32-bit Bus-Master DMA WRITE(10) + READ(10): sDADDR=0x00010001, sDCNT=1024
	for (uint32_t i = 0; i < 1024; ++i) {
		tb.ram[0x00010001u + i] = static_cast<uint8_t>((i * 7 + 0xA5) & 0xFF);
	}
	if (tb.select_target(1)) {
		tb.send_cdb({0x2A, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x02, 0x00});
		tb.write32(kRegDADDR, 0x00010001u);
		tb.write32(kRegDCNT, 1024);
		tb.write8(kRegTCR, 0x00); // DATA OUT
		tb.write32(kRegDCTRL, kDctrlDMAEN | kDctrlINTREN);
		tb.write8(kRegMR, kMrDMA | 0x08); // iDMA | iIEOP
		tb.write8(kRegBSR, 0x00); // sDMA start
		tb.tick(12000);
		uint32_t dctrl = tb.read32(kRegDCTRL).data;
		tb.check((dctrl & kDctrlSCSIP) != 0 && tb.dut.scsi_irq == 1,
		         "Bus-Master DMA WRITE(10) should assert bSCSIP and scsi_irq on EOP");
		(void)tb.read8(kRegRPIR);
		for (uint32_t i = 0; i < 1024; ++i) {
			if (tb.disks[1][4 * 512 + i] != tb.ram[0x00010001u + i]) {
				tb.check(false, "Disk 1 image mismatch after unaligned Bus-Master DMA WRITE(10)");
				break;
			}
		}
		tb.read_status_and_msg();
	}

	// Unaligned 32-bit Bus-Master DMA READ(10): sDADDR=0x00020003, sDCNT=512
	if (tb.select_target(1)) {
		tb.send_cdb({0x28, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x01, 0x00});
		tb.write32(kRegDADDR, 0x00020003u);
		tb.write32(kRegDCNT, 512);
		tb.write8(kRegTCR, 0x01); // DATA IN
		tb.write32(kRegDCTRL, kDctrlDMAEN | kDctrlINTREN);
		tb.write8(kRegMR, kMrDMA | 0x08); // iDMA | iIEOP
		tb.write8(kRegRPIR, 0x00); // sIDMA start
		tb.tick(12000);
		for (uint32_t i = 0; i < 512; ++i) {
			if (tb.ram[0x00020003u + i] != tb.disks[1][4 * 512 + i]) {
				tb.check(false, "RAM mismatch after unaligned Bus-Master DMA READ(10)");
				break;
			}
		}
		(void)tb.read8(kRegRPIR);
		tb.read_status_and_msg();
	}

	// Phase-mismatch early termination: READ(6) 1 block while sDCNT=1024
	if (tb.select_target(1)) {
		tb.send_cdb({0x08, 0x00, 0x00, 0x04, 0x01, 0x00});
		tb.write32(kRegDADDR, 0x00030000u);
		tb.write32(kRegDCNT, 1024);
		tb.write32(kRegDCTRL, kDctrlDMAEN | kDctrlINTREN);
		tb.write8(kRegMR, kMrDMA);
		tb.write8(kRegRPIR, 0x00);
		tb.tick(12000);
		uint32_t dctrl = tb.read32(kRegDCTRL).data;
		tb.check((dctrl & kDctrlSCSIP) != 0 && tb.dut.scsi_irq == 1,
		         "Early STATUS phase mismatch must assert bSCSIP IRQ");
		tb.read_status_and_msg();
	}
}

} // namespace

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);
	TestBench tb;

	test_bus_sizing(tb);
	test_arb_and_watchdog(tb);
	test_scsi_targets_and_dma(tb);

	std::printf("tb_scsi_adv: %d failure(s)\n", tb.failures);
	return tb.failures ? 1 : 0;
}
