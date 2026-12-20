// Verilator unit testbench for Apple 344S0064-C SCSI DMA ASIC and SCSI-2 targets.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vtb_scsi_top.h"
#include "verilated.h"

// NCR 53C80 register offsets in primary window ($50F0_8000)
static constexpr uint16_t R_CDR    = 0x000;
static constexpr uint16_t R_ODR    = 0x000;
static constexpr uint16_t R_ICR    = 0x010;
static constexpr uint16_t R_MR     = 0x020;
static constexpr uint16_t R_TCR    = 0x030;
static constexpr uint16_t R_CSR    = 0x040;
static constexpr uint16_t R_BSR    = 0x050;
static constexpr uint16_t R_DMATX  = 0x050;
static constexpr uint16_t R_IDR    = 0x060;
static constexpr uint16_t R_RESET  = 0x070;
static constexpr uint16_t R_IDMARX = 0x070;

// GDU 32-bit DMA register offsets
static constexpr uint16_t R_DCTRL  = 0x080;
static constexpr uint16_t R_DCNT   = 0x0C0;
static constexpr uint16_t R_DADDR  = 0x100;
static constexpr uint16_t R_DTIME  = 0x140;
static constexpr uint16_t R_TEST   = 0x180;

// sDCTRL bits
static constexpr uint32_t DCTRL_DMAEN   = (1u << 0);
static constexpr uint32_t DCTRL_INTREN  = (1u << 1);
static constexpr uint32_t DCTRL_TIMEEN  = (1u << 2);
static constexpr uint32_t DCTRL_HSKEN   = (1u << 3);
static constexpr uint32_t DCTRL_RESET   = (1u << 4);
static constexpr uint32_t DCTRL_TIMEP   = (1u << 7);
static constexpr uint32_t DCTRL_ARBID(uint32_t id) { return (id & 7u) << 9; }
static constexpr uint32_t DCTRL_ARBIDEN = (1u << 12);
static constexpr uint32_t DCTRL_WONARB  = (1u << 13);

struct ScsiTestHarness {
	Vtb_scsi_top dut;
	uint64_t cycle = 0;

	// Mock 64 KB big-endian main RAM for 32-bit FMC DMA
	std::vector<uint8_t> ram;

	// Mock hps_io backing stores (4 drives)
	std::vector<uint8_t> disk[4];

	// Mock hps_io SD block transfer state
	bool     sd_active = false;
	bool     sd_is_wr  = false;
	int      sd_drv    = 0;
	uint32_t sd_lba    = 0;
	uint32_t sd_words  = 0;
	uint32_t sd_idx    = 0;
	int      sd_phase  = 0;
	uint32_t last_cd_lba = 0;
	uint32_t last_cd_cnt = 0;

	int pass_cnt = 0;
	int fail_cnt = 0;

	ScsiTestHarness() : ram(65536, 0x00) {
		dut.clk_40       = 0;
		dut.reset        = 1;
		dut.ce_20m       = 0;
		dut.ce_10m       = 0;
		dut.scsi_cs      = 0;
		dut.cpu_as_n     = 1;
		dut.cpu_ds_n     = 1;
		dut.cpu_rw       = 1;
		dut.cpu_siz      = 0;
		dut.cpu_addr     = 0;
		dut.cpu_wdata    = 0;
		dut.dma_rdata    = 0;
		dut.dma_ack      = 0;
		dut.dma_berr     = 0;
		dut.img_mounted  = 0;
		dut.img_readonly = 0;
		dut.img_size     = 0;
		dut.sd_ack       = 0;
		dut.sd_buff_addr = 0;
		dut.sd_buff_dout = 0;
		dut.sd_buff_wr   = 0;
	}

	void check(bool cond, const char *name) {
		if (cond) {
			pass_cnt++;
		} else {
			fail_cnt++;
			std::printf("  [FAIL] %s (cycle %llu)\n", name, (unsigned long long)cycle);
		}
	}

	void tick() {
		// Service 32-bit FMC bus-master DMA (1-cycle ack)
		dut.dma_ack  = 0;
		dut.dma_berr = 0;
		if (dut.dma_req) {
			uint32_t addr = dut.dma_addr & 0xFFFCu;
			if (dut.dma_we) {
				uint8_t be = dut.dma_be;
				uint32_t w = dut.dma_wdata;
				if (be & 0x8) ram[addr + 0] = (w >> 24) & 0xFF;
				if (be & 0x4) ram[addr + 1] = (w >> 16) & 0xFF;
				if (be & 0x2) ram[addr + 2] = (w >>  8) & 0xFF;
				if (be & 0x1) ram[addr + 3] = (w >>  0) & 0xFF;
			} else {
				uint32_t r = ((uint32_t)ram[addr + 0] << 24) |
				             ((uint32_t)ram[addr + 1] << 16) |
				             ((uint32_t)ram[addr + 2] <<  8) |
				             ((uint32_t)ram[addr + 3] <<  0);
				dut.dma_rdata = r;
			}
			dut.dma_ack = 1;
		}

		// Service hps_io WIDE=1 SD block interface
		dut.sd_buff_wr = 0;
		if (!sd_active) {
			dut.sd_ack = 0;
			for (int d = 0; d < 4; d++) {
				if ((dut.sd_rd & (1 << d)) || (dut.sd_wr & (1 << d))) {
					sd_active = true;
					sd_is_wr  = (dut.sd_wr & (1 << d)) != 0;
					sd_drv    = d;
					uint32_t lba_arr[4] = { dut.sd_lba_0, dut.sd_lba_1, dut.sd_lba_2, dut.sd_lba_3 };
					uint32_t cnt_arr[4] = { dut.sd_blk_cnt_0, dut.sd_blk_cnt_1, dut.sd_blk_cnt_2, dut.sd_blk_cnt_3 };
					sd_lba    = lba_arr[d];
					uint32_t nsec = cnt_arr[d] + 1;
					if (d == 3) {
						last_cd_lba = sd_lba;
						last_cd_cnt = cnt_arr[d];
					}
					sd_words  = nsec * 256; // 256 x 16-bit words per 512B sector
					sd_idx    = 0;
					sd_phase  = 0;
					dut.sd_ack = (1 << d);
					break;
				}
			}
		} else {
			dut.sd_ack = (1 << sd_drv);
			uint32_t base_byte = sd_lba * 512;
			if (!sd_is_wr) {
				// Host -> Target (SD read): WIDE=1 lo=even byte, hi=odd byte
				if (sd_idx < sd_words) {
					uint32_t boff = base_byte + sd_idx * 2;
					uint8_t lo = (boff + 0 < disk[sd_drv].size()) ? disk[sd_drv][boff + 0] : 0;
					uint8_t hi = (boff + 1 < disk[sd_drv].size()) ? disk[sd_drv][boff + 1] : 0;
					dut.sd_buff_addr = sd_idx;
					dut.sd_buff_dout = (uint16_t)lo | ((uint16_t)hi << 8);
					dut.sd_buff_wr   = 1;
					sd_idx++;
				} else {
					sd_active  = false;
					dut.sd_ack = 0;
				}
			} else {
				// Target -> Host (SD write): 1-cycle M10K read latency
				if (sd_idx < sd_words) {
					if (sd_phase == 0) {
						dut.sd_buff_addr = sd_idx;
						sd_phase = 1;
					} else {
						uint16_t din_arr[4] = { dut.sd_buff_din_0, dut.sd_buff_din_1, dut.sd_buff_din_2, dut.sd_buff_din_3 };
						uint16_t w = din_arr[sd_drv];
						uint32_t boff = base_byte + sd_idx * 2;
						if (boff + 1 < disk[sd_drv].size()) {
							disk[sd_drv][boff + 0] = w & 0xFF;
							disk[sd_drv][boff + 1] = (w >> 8) & 0xFF;
						}
						sd_idx++;
						sd_phase = 0;
					}
				} else {
					sd_active  = false;
					dut.sd_ack = 0;
				}
			}
		}

		dut.ce_20m = ((cycle & 1) == 0) ? 1 : 0;
		dut.ce_10m = ((cycle & 3) == 0) ? 1 : 0;

		dut.clk_40 = 1;
		dut.eval();
		dut.clk_40 = 0;
		dut.eval();
		cycle++;
	}

	void do_reset() {
		dut.reset = 1;
		for (int i = 0; i < 8; i++) tick();
		dut.reset = 0;
		for (int i = 0; i < 4; i++) tick();
	}

	void mount_drive(int id, size_t size_bytes, bool readonly) {
		disk[id].assign(size_bytes, 0x00);
		dut.img_size     = size_bytes;
		dut.img_readonly = readonly ? 1 : 0;
		dut.img_mounted  = (1 << id);
		tick();
		dut.img_mounted  = 0;
		tick();
	}

	// 8-bit 68030 slave read (returns D31:24; sets got_berr if /BERR asserted)
	uint8_t read8(uint16_t addr, bool *got_berr = nullptr, bool *is_8bit = nullptr) {
		dut.scsi_cs  = 1;
		dut.cpu_as_n = 0;
		dut.cpu_ds_n = 0;
		dut.cpu_rw   = 1;
		dut.cpu_siz  = 1;
		dut.cpu_addr = addr;
		uint8_t val = 0;
		bool berr = false;
		bool port8 = false;
		for (int t = 0; t < 20000; t++) {
			tick();
			if (!dut.scsi_berr_n) {
				berr = true;
				break;
			}
			if (!dut.scsi_dsack0_n || !dut.scsi_dsack1_n) {
				port8 = (!dut.scsi_dsack0_n && dut.scsi_dsack1_n);
				val = (dut.scsi_rdata >> 24) & 0xFF;
				break;
			}
		}
		dut.scsi_cs  = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		tick();
		if (got_berr) *got_berr = berr;
		if (is_8bit)  *is_8bit  = port8;
		return val;
	}

	void write8(uint16_t addr, uint8_t data, bool *got_berr = nullptr) {
		dut.scsi_cs   = 1;
		dut.cpu_as_n  = 0;
		dut.cpu_ds_n  = 0;
		dut.cpu_rw    = 0;
		dut.cpu_siz   = 1;
		dut.cpu_addr  = addr;
		dut.cpu_wdata = ((uint32_t)data << 24);
		bool berr = false;
		for (int t = 0; t < 20000; t++) {
			tick();
			if (!dut.scsi_berr_n) {
				berr = true;
				break;
			}
			if (!dut.scsi_dsack0_n || !dut.scsi_dsack1_n)
				break;
		}
		dut.scsi_cs  = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		tick();
		if (got_berr) *got_berr = berr;
	}

	uint32_t read32(uint16_t addr, bool *is_32bit = nullptr) {
		dut.scsi_cs  = 1;
		dut.cpu_as_n = 0;
		dut.cpu_ds_n = 0;
		dut.cpu_rw   = 1;
		dut.cpu_siz  = 0;
		dut.cpu_addr = addr;
		uint32_t val = 0;
		bool port32 = false;
		for (int t = 0; t < 100; t++) {
			tick();
			if (!dut.scsi_dsack0_n || !dut.scsi_dsack1_n) {
				port32 = (!dut.scsi_dsack0_n && !dut.scsi_dsack1_n);
				val = dut.scsi_rdata;
				break;
			}
		}
		dut.scsi_cs  = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		tick();
		if (is_32bit) *is_32bit = port32;
		return val;
	}

	void write32(uint16_t addr, uint32_t data) {
		dut.scsi_cs   = 1;
		dut.cpu_as_n  = 0;
		dut.cpu_ds_n  = 0;
		dut.cpu_rw    = 0;
		dut.cpu_siz   = 0;
		dut.cpu_addr  = addr;
		dut.cpu_wdata = data;
		for (int t = 0; t < 100; t++) {
			tick();
			if (!dut.scsi_dsack0_n || !dut.scsi_dsack1_n)
				break;
		}
		dut.scsi_cs  = 0;
		dut.cpu_as_n = 1;
		dut.cpu_ds_n = 1;
		tick();
	}

	// Select target ID via 53C80 arbitration + selection; returns true if BSY asserted
	bool scsi_select(int target_id) {
		write8(R_ICR, 0x00);
		write8(R_MR, 0x00);
		write8(R_TCR, 0x00);
		// Auto-arbitrate as initiator ID 7
		write32(R_DCTRL, DCTRL_ARBIDEN | DCTRL_ARBID(7));
		write8(R_MR, 0x01); // iARB
		uint32_t dc = read32(R_DCTRL);
		if (!(dc & DCTRL_WONARB)) return false;

		// Drive target | initiator ID, assert SEL + DataBus
		write8(R_ODR, (uint8_t)((1u << target_id) | (1u << 7)));
		write8(R_ICR, 0x05); // AssertSEL | AssertDataBus
		write8(R_MR, 0x00);  // Release iARB (drops initiator BSY)

		// Poll CSR for target BSY
		bool got_bsy = false;
		for (int i = 0; i < 64; i++) {
			if (read8(R_CSR) & 0x40) {
				got_bsy = true;
				break;
			}
			tick();
		}
		// Deassert SEL and DataBus
		write8(R_ICR, 0x00);
		return got_bsy;
	}

	bool wait_req(int max_polls = 2000) {
		for (int i = 0; i < max_polls; i++) {
			if (read8(R_CSR) & 0x20) return true;
			tick();
		}
		return false;
	}

	uint8_t get_phase() {
		return (read8(R_CSR) >> 2) & 0x07;
	}

	// PIO byte out (COMMAND or DATA OUT)
	void pio_write_byte(uint8_t b) {
		wait_req();
		write8(R_ODR, b);
		write8(R_ICR, 0x01); // AssertDataBus
		write8(R_ICR, 0x11); // AssertACK | AssertDataBus
		for (int i = 0; i < 100 && (read8(R_CSR) & 0x20); i++) tick();
		write8(R_ICR, 0x00);
	}

	// PIO byte in (DATA IN, STATUS, MSG IN)
	uint8_t pio_read_byte() {
		wait_req();
		uint8_t b = read8(R_CDR);
		write8(R_ICR, 0x10); // AssertACK
		for (int i = 0; i < 100 && (read8(R_CSR) & 0x20); i++) tick();
		write8(R_ICR, 0x00);
		return b;
	}

	void send_cdb(const std::vector<uint8_t> &cdb) {
		write8(R_TCR, 0x02); // COMMAND phase
		for (uint8_t b : cdb)
			pio_write_byte(b);
	}

	uint8_t finish_status_msg() {
		wait_req();
		write8(R_TCR, 0x03); // STATUS
		uint8_t st = pio_read_byte();
		wait_req();
		write8(R_TCR, 0x07); // MSG IN
		uint8_t msg = pio_read_byte();
		(void)msg;
		// Wait for bus free
		for (int i = 0; i < 100 && (read8(R_CSR) & 0x40); i++) tick();
		return st;
	}

	// Execute a simple PIO Data-In command
	uint8_t scsi_cmd_pio_in(int id, const std::vector<uint8_t> &cdb, std::vector<uint8_t> &out) {
		out.clear();
		if (!scsi_select(id)) return 0xFF;
		send_cdb(cdb);
		while (true) {
			wait_req();
			uint8_t ph = get_phase();
			if (ph == 0x01) { // DATA IN
				write8(R_TCR, 0x01);
				out.push_back(pio_read_byte());
			} else {
				break;
			}
		}
		return finish_status_msg();
	}
};

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	ScsiTestHarness tb;
	tb.do_reset();

	// -------------------------------------------------------------------------
	// Test 1: TestForSCSIDMA + 53C80 loopback + auto-arbitration
	// -------------------------------------------------------------------------
	std::printf("Test 1: TestForSCSIDMA, 53C80 loopback, auto-arbitration\n");
	{
		bool is32 = false, is8 = false;
		tb.write32(R_DADDR, 0x12345678);
		tb.write32(R_DCNT,  0x00001000);
		tb.write32(R_DTIME, 0x00010000);
		tb.write32(R_TEST,  0xCAFEBABE);
		tb.check(tb.read32(R_DADDR, &is32) == 0x12345678 && is32, "sDADDR 32-bit R/W + DSACK0/1");
		tb.check(tb.read32(R_DCNT)  == 0x00001000, "sDCNT 32-bit R/W");
		tb.check(tb.read32(R_DTIME) == 0x00010000, "sDTIME 32-bit R/W");
		tb.check(tb.read32(R_TEST)  == 0xCAFEBABE, "sTEST 32-bit R/W");

		// 53C80 TestMode loopback (sICR[6]=1)
		tb.write8(R_ICR, 0x40);
		tb.write8(R_ODR, 0xA5);
		uint8_t lb = tb.read8(R_CDR, nullptr, &is8);
		tb.check(lb == 0xA5 && is8, "53C80 loopback sODR->sCDR + 8-bit DSACK0");
		tb.write8(R_ICR, 0x00);

		// Auto-arbitration (bARBIDEN=1, iARBID=7, sMR.iARB=1)
		tb.write32(R_DCTRL, DCTRL_ARBIDEN | DCTRL_ARBID(7));
		tb.write8(R_MR, 0x01);
		uint8_t icr = tb.read8(R_ICR);
		uint32_t dc = tb.read32(R_DCTRL);
		tb.check((icr & 0x60) == 0x40, "53C80 AIP=1, LA=0 on sMR.iARB");
		tb.check((dc & DCTRL_WONARB) != 0, "GDU bWONARB=1 on auto-arb");
		tb.write8(R_MR, 0x00);
	}

	// Mount HDD ID 0 (256 blocks = 128 KB), RO HDD ID 1 (64 blocks = 32 KB), leave ID 2 unmounted
	tb.mount_drive(0, 256 * 512, false);
	tb.mount_drive(1,  64 * 512, true);

	// Populate ID 0 LBA 0 with HFS Driver Descriptor Record ('ER') and LBA 1 with 'PM'
	tb.disk[0][0] = 0x45; // 'E'
	tb.disk[0][1] = 0x52; // 'R'
	tb.disk[0][2] = 0x02; // sbBlkSize = 512
	tb.disk[0][3] = 0x00;
	for (int i = 4; i < 512; i++) tb.disk[0][i] = (uint8_t)((i * 7 + 3) & 0xFF);
	tb.disk[0][512 + 0] = 0x50; // 'P'
	tb.disk[0][512 + 1] = 0x4D; // 'M'
	for (int i = 2; i < 512; i++) tb.disk[0][512 + i] = (uint8_t)((0xA0 + i) & 0xFF);

	// -------------------------------------------------------------------------
	// Test 2: Unpopulated SCSI ID selection timeout
	// -------------------------------------------------------------------------
	std::printf("Test 2: Unpopulated SCSI ID selection timeout\n");
	{
		tb.check(!tb.scsi_select(5), "Unpopulated ID 5 selection times out");
		tb.check(!tb.scsi_select(2), "Unmounted HDD ID 2 selection times out");
	}

	// -------------------------------------------------------------------------
	// Test 3: Unit Attention + REQUEST SENSE + TEST UNIT READY
	// -------------------------------------------------------------------------
	std::printf("Test 3: Unit Attention, REQUEST SENSE, TEST UNIT READY\n");
	{
		std::vector<uint8_t> buf;
		uint8_t st = tb.scsi_cmd_pio_in(0, {0x00, 0, 0, 0, 0, 0}, buf);
		tb.check(st == 0x02, "First TUR after mount returns CHECK CONDITION (UA)");

		st = tb.scsi_cmd_pio_in(0, {0x03, 0, 0, 0, 18, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 18 && buf[2] == 0x06 && buf[12] == 0x28,
		         "REQUEST SENSE reports Unit Attention 06/28/00");

		st = tb.scsi_cmd_pio_in(0, {0x00, 0, 0, 0, 0, 0}, buf);
		tb.check(st == 0x00, "Second TUR returns GOOD");
	}

	// -------------------------------------------------------------------------
	// Test 4: INQUIRY, READ CAPACITY, MODE SENSE ($30 & $3F)
	// -------------------------------------------------------------------------
	std::printf("Test 4: INQUIRY, READ CAPACITY, MODE SENSE ($30 & $3F)\n");
	{
		std::vector<uint8_t> buf;
		uint8_t st = tb.scsi_cmd_pio_in(0, {0x12, 0, 0, 0, 36, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 36 && buf[0] == 0x00, "HDD INQUIRY status & devtype");
		tb.check(std::memcmp(&buf[8],  "QUANTUM ", 8) == 0, "HDD INQUIRY vendor QUANTUM");
		tb.check(std::memcmp(&buf[16], "LP105S 910109405", 16) == 0, "HDD INQUIRY product");

		st = tb.scsi_cmd_pio_in(0, {0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0}, buf);
		uint32_t last_lba = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
		                    ((uint32_t)buf[2] <<  8) | buf[3];
		uint32_t blk_len  = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
		                    ((uint32_t)buf[6] <<  8) | buf[7];
		tb.check(st == 0x00 && last_lba == 255 && blk_len == 512, "HDD READ CAPACITY (255, 512B)");

		// MODE SENSE page $30 (Apple Vendor Page)
		st = tb.scsi_cmd_pio_in(0, {0x1A, 0x00, 0x30, 0, 64, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 36 && buf[12] == 0x30 && buf[13] == 0x16,
		         "MODE SENSE page $30 header");
		tb.check(std::memcmp(&buf[14], "APPLE COMPUTER, INC   ", 22) == 0,
		         "MODE SENSE page $30 Apple signature");

		// MODE SENSE page $3F (All Pages)
		st = tb.scsi_cmd_pio_in(0, {0x1A, 0x00, 0x3F, 0, 128, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 112 && buf[12] == 0x01 && buf[12 + 76] == 0x30,
		         "MODE SENSE page $3F returns all pages incl. $30");
	}

	// -------------------------------------------------------------------------
	// Test 5: Blind handshaked slave pDMA (bHSKEN=1, 4x8-bit MOVE.L cycles)
	// -------------------------------------------------------------------------
	std::printf("Test 5: Slave pDMA READ(6) & WRITE(6) with bHSKEN=1\n");
	{
		// READ(6) LBA 0, 1 block via blind handshaked pDMA
		tb.write32(R_DTIME, 0x00010000);
		tb.check(tb.scsi_select(0), "pDMA READ(6) select ID 0");
		tb.send_cdb({0x08, 0x00, 0x00, 0x00, 0x01, 0x00});
		tb.write8(R_TCR, 0x01); // DATA IN
		tb.write32(R_DCTRL, DCTRL_HSKEN);
		tb.write8(R_MR, 0x02);  // iDMA
		tb.write8(R_IDMARX, 0x00);

		std::vector<uint8_t> rx(512);
		bool any_berr = false;
		// Simulate 128 x MOVE.L (each = 4 sequential 8-bit reads at +$60..+$63)
		for (int w = 0; w < 128; w++) {
			for (int b = 0; b < 4; b++) {
				bool berr = false;
				rx[w * 4 + b] = tb.read8((uint16_t)(R_IDR + b), &berr);
				if (berr) any_berr = true;
			}
		}
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		uint8_t st = tb.finish_status_msg();
		tb.check(!any_berr && st == 0x00, "pDMA READ(6) completed with GOOD status");
		tb.check(rx[0] == 0x45 && rx[1] == 0x52 && std::memcmp(rx.data(), &tb.disk[0][0], 512) == 0,
		         "pDMA READ(6) byte-0/1 'ER' & 512B payload match");

		// WRITE(6) LBA 2, 1 block via blind handshaked pDMA
		std::vector<uint8_t> tx(512);
		for (int i = 0; i < 512; i++) tx[i] = (uint8_t)(0x55 ^ i);
		tb.write32(R_DTIME, 0x00010000);
		tb.check(tb.scsi_select(0), "pDMA WRITE(6) select ID 0");
		tb.send_cdb({0x0A, 0x00, 0x00, 0x02, 0x01, 0x00});
		tb.write8(R_TCR, 0x00); // DATA OUT
		tb.write8(R_ICR, 0x01); // AssertDataBus
		tb.write32(R_DCTRL, DCTRL_HSKEN);
		tb.write8(R_MR, 0x02);  // iDMA
		tb.write8(R_DMATX, 0x00);

		any_berr = false;
		for (int w = 0; w < 128; w++) {
			for (int b = 0; b < 4; b++) {
				bool berr = false;
				tb.write8((uint16_t)(R_ODR + b), tx[w * 4 + b], &berr);
				if (berr) any_berr = true;
			}
		}
		tb.write8(R_MR, 0x00);
		tb.write8(R_ICR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		st = tb.finish_status_msg();
		tb.check(!any_berr && st == 0x00, "pDMA WRITE(6) completed with GOOD status");
		tb.check(std::memcmp(tx.data(), &tb.disk[0][2 * 512], 512) == 0,
		         "pDMA WRITE(6) persisted to hps_io backing store");
	}

	// -------------------------------------------------------------------------
	// Test 6: Aligned 32-bit Bus-Master DMA READ(10) & WRITE(10)
	// -------------------------------------------------------------------------
	std::printf("Test 6: Aligned 32-bit Bus-Master DMA READ(10) & WRITE(10)\n");
	{
		// READ(10) LBA 0, 2 blocks (1024B) -> RAM $1000
		std::memset(&tb.ram[0x1000], 0xCC, 1024);
		tb.check(tb.scsi_select(0), "BM-DMA READ(10) select ID 0");
		tb.send_cdb({0x28, 0, 0, 0, 0, 0, 0, 0, 2, 0});
		tb.write8(R_TCR, 0x01); // DATA IN
		tb.write32(R_DADDR, 0x00001000);
		tb.write32(R_DCNT,  1024);
		tb.write32(R_DTIME, 0x00020000);
		tb.write8(R_MR, 0x0A);  // iIEOP | iDMA
		tb.write8(R_IDMARX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		bool done = false;
		for (int i = 0; i < 40000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq) {
				done = true;
				break;
			}
		}
		uint8_t bsr = tb.read8(R_BSR);
		uint32_t dcnt = tb.read32(R_DCNT);
		uint32_t daddr = tb.read32(R_DADDR);
		tb.check(done && (bsr & 0x90) == 0x90, "BM-DMA READ(10) EndDMA + IRQ asserted");
		tb.check(dcnt == 0 && daddr == 0x1400, "BM-DMA READ(10) sDCNT==0 & sDADDR==$1400");
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET); // clear IRQ after disabling DMA mode
		uint8_t st = tb.finish_status_msg();
		tb.check(st == 0x00 && std::memcmp(&tb.ram[0x1000], &tb.disk[0][0], 1024) == 0,
		         "BM-DMA READ(10) 1024B RAM matches LBA 0..1");

		// WRITE(10) RAM $1800 -> LBA 4, 2 blocks (1024B)
		for (int i = 0; i < 1024; i++) tb.ram[0x1800 + i] = (uint8_t)((i * 13 + 0x11) & 0xFF);
		tb.check(tb.scsi_select(0), "BM-DMA WRITE(10) select ID 0");
		tb.send_cdb({0x2A, 0, 0, 0, 0, 4, 0, 0, 2, 0});
		tb.write8(R_TCR, 0x00); // DATA OUT
		tb.write8(R_ICR, 0x01); // AssertDataBus
		tb.write32(R_DADDR, 0x00001800);
		tb.write32(R_DCNT,  1024);
		tb.write32(R_DTIME, 0x00020000);
		tb.write8(R_MR, 0x0A);  // iIEOP | iDMA
		tb.write8(R_DMATX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		done = false;
		for (int i = 0; i < 40000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq) {
				done = true;
				break;
			}
		}
		bsr   = tb.read8(R_BSR);
		dcnt  = tb.read32(R_DCNT);
		daddr = tb.read32(R_DADDR);
		tb.check(done && (bsr & 0x90) == 0x90, "BM-DMA WRITE(10) EndDMA + IRQ asserted");
		tb.check(dcnt == 0 && daddr == 0x1C00, "BM-DMA WRITE(10) sDCNT==0 & sDADDR==$1C00");
		tb.write8(R_MR, 0x00);
		tb.write8(R_ICR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET);
		st = tb.finish_status_msg();
		tb.check(st == 0x00 && std::memcmp(&tb.ram[0x1800], &tb.disk[0][4 * 512], 1024) == 0,
		         "BM-DMA WRITE(10) 1024B persisted to LBA 4..5");
	}

	// -------------------------------------------------------------------------
	// Test 7: Unaligned 32-bit Bus-Master DMA (sDADDR=$2001, sDCNT=513 & TX $3003)
	// -------------------------------------------------------------------------
	std::printf("Test 7: Unaligned 32-bit Bus-Master DMA ($2001, 513B RX & $3003, 512B TX)\n");
	{
		// Place sentinel guards at $2000 and $2202
		std::memset(&tb.ram[0x2000], 0xEE, 1024);
		tb.ram[0x2000] = 0xDE;
		tb.ram[0x2202] = 0xAD;

		// READ(10) 2 blocks (1024B) from LBA 0, but DMA only 513 bytes to $2001
		tb.check(tb.scsi_select(0), "Unaligned BM-DMA RX select ID 0");
		tb.send_cdb({0x28, 0, 0, 0, 0, 0, 0, 0, 2, 0});
		tb.write8(R_TCR, 0x01); // DATA IN
		tb.write32(R_DADDR, 0x00002001);
		tb.write32(R_DCNT,  513);
		tb.write32(R_DTIME, 0x00020000);
		tb.write8(R_MR, 0x0A);  // iIEOP | iDMA
		tb.write8(R_IDMARX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		bool done = false;
		for (int i = 0; i < 40000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq) {
				done = true;
				break;
			}
		}
		tb.check(done && tb.read32(R_DCNT) == 0 && tb.read32(R_DADDR) == 0x2202,
		         "Unaligned BM-DMA RX sDCNT==0 & sDADDR==$2202");
		tb.check(tb.ram[0x2000] == 0xDE && tb.ram[0x2202] == 0xAD,
		         "Unaligned BM-DMA RX sentinel guard bytes untouched");
		tb.check(std::memcmp(&tb.ram[0x2001], &tb.disk[0][0], 513) == 0,
		         "Unaligned BM-DMA RX all 513 bytes exact match (incl. LBA1 byte 0 'P')");

		// Drain remaining 511 bytes of the 2-block command cleanly via PIO
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET);
		for (int i = 0; i < 511; i++) tb.pio_read_byte();
		tb.check(tb.finish_status_msg() == 0x00, "Unaligned BM-DMA RX drain + GOOD status");

		// Unaligned TX: RAM $3003 -> LBA 6, 512 bytes
		for (int i = 0; i < 512; i++) tb.ram[0x3003 + i] = (uint8_t)((0xF0 - i) & 0xFF);
		tb.check(tb.scsi_select(0), "Unaligned BM-DMA TX select ID 0");
		tb.send_cdb({0x2A, 0, 0, 0, 0, 6, 0, 0, 1, 0});
		tb.write8(R_TCR, 0x00);
		tb.write8(R_ICR, 0x01);
		tb.write32(R_DADDR, 0x00003003);
		tb.write32(R_DCNT,  512);
		tb.write32(R_DTIME, 0x00020000);
		tb.write8(R_MR, 0x0A);
		tb.write8(R_DMATX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		done = false;
		for (int i = 0; i < 40000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq) {
				done = true;
				break;
			}
		}
		tb.check(done && tb.read32(R_DCNT) == 0 && tb.read32(R_DADDR) == 0x3203,
		         "Unaligned BM-DMA TX sDCNT==0 & sDADDR==$3203");
		tb.write8(R_MR, 0x00);
		tb.write8(R_ICR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET);
		uint8_t st = tb.finish_status_msg();
		tb.check(st == 0x00 && std::memcmp(&tb.ram[0x3003], &tb.disk[0][6 * 512], 512) == 0,
		         "Unaligned BM-DMA TX 512B persisted accurately to LBA 6");
	}

	// -------------------------------------------------------------------------
	// Test 8: sDTIME watchdog /BERR on stalled bHSKEN read
	// -------------------------------------------------------------------------
	std::printf("Test 8: sDTIME watchdog /BERR on stalled bHSKEN slave pDMA read\n");
	{
		// Bus is free (no DRQ), enable DMA RX + bHSKEN + short sDTIME
		tb.write8(R_TCR, 0x01);
		tb.write32(R_DTIME, 25); // 25 ticks @ 10 MHz = 100 clk_40 cycles
		tb.write32(R_DCTRL, DCTRL_HSKEN | DCTRL_TIMEEN | DCTRL_INTREN);
		tb.write8(R_MR, 0x02);   // iDMA
		tb.write8(R_IDMARX, 0x00);

		bool got_berr = false;
		tb.read8(R_IDR, &got_berr);
		uint32_t dc = tb.read32(R_DCTRL);
		tb.check(got_berr, "Stalled bHSKEN read terminated with /BERR");
		tb.check((dc & DCTRL_TIMEP) != 0 && tb.dut.scsi_irq == 1,
		         "Watchdog sets bTIMEP & scsi_irq");

		// Writing sDTIME clears bTIMEP and deasserts scsi_irq
		tb.write32(R_DTIME, 0x00010000);
		dc = tb.read32(R_DCTRL);
		tb.check((dc & DCTRL_TIMEP) == 0 && tb.dut.scsi_irq == 0,
		         "Writing sDTIME clears bTIMEP & scsi_irq");
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, DCTRL_RESET);
	}

	// -------------------------------------------------------------------------
	// Test 9: Read-only HDD ID 1 Data Protect (07/27/00)
	// -------------------------------------------------------------------------
	std::printf("Test 9: Read-only HDD ID 1 WRITE(6) -> Data Protect 07/27/00\n");
	{
		std::vector<uint8_t> buf;
		// Clear UA on ID 1
		tb.scsi_cmd_pio_in(1, {0x03, 0, 0, 0, 18, 0}, buf);
		uint8_t st = tb.scsi_cmd_pio_in(1, {0x0A, 0, 0, 0, 1, 0}, buf);
		tb.check(st == 0x02, "RO HDD WRITE(6) returns CHECK CONDITION");
		st = tb.scsi_cmd_pio_in(1, {0x03, 0, 0, 0, 18, 0}, buf);
		tb.check(st == 0x00 && buf[2] == 0x07 && buf[12] == 0x27,
		         "RO HDD REQUEST SENSE returns 07/27/00 Data Protect");
	}

	// -------------------------------------------------------------------------
	// Test 10: ID 3 CD-ROM (AppleCD 300 / Sony CDU-8003A, 2048B blocks)
	// -------------------------------------------------------------------------
	std::printf("Test 10: ID 3 CD-ROM Not Ready, INQUIRY, READ TOC, 2048B READ(10)\n");
	{
		std::vector<uint8_t> buf;
		// Unmounted CD-ROM -> TUR returns CHECK CONDITION, sense 02/3A/00
		uint8_t st = tb.scsi_cmd_pio_in(3, {0x00, 0, 0, 0, 0, 0}, buf);
		tb.check(st == 0x02, "Unmounted CD-ROM TUR returns CHECK CONDITION");
		st = tb.scsi_cmd_pio_in(3, {0x03, 0, 0, 0, 18, 0}, buf);
		tb.check(st == 0x00 && buf[2] == 0x02 && buf[12] == 0x3A,
		         "Unmounted CD-ROM sense is 02/3A/00 Not Ready");

		// Mount 200-block (400 KB) ISO image on ID 3
		tb.mount_drive(3, 200 * 2048, true);
		// Populate CD LBA 16 (ISO9660 PVD) with exact byte-0/byte-1 markers
		size_t pvd = 16 * 2048;
		tb.disk[3][pvd + 0] = 0x01;
		tb.disk[3][pvd + 1] = 'C';
		tb.disk[3][pvd + 2] = 'D';
		tb.disk[3][pvd + 3] = '0';
		tb.disk[3][pvd + 4] = '0';
		tb.disk[3][pvd + 5] = '1';
		for (int i = 6; i < 2048; i++) tb.disk[3][pvd + i] = (uint8_t)((i * 3 + 0x21) & 0xFF);

		// INQUIRY (exempt from UA)
		st = tb.scsi_cmd_pio_in(3, {0x12, 0, 0, 0, 36, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 36 && buf[0] == 0x05 && buf[1] == 0x80,
		         "CD-ROM INQUIRY DevType=$05, Removable=$80");
		tb.check(std::memcmp(&buf[8],  "SONY    ", 8) == 0 &&
		         std::memcmp(&buf[16], "CD-ROM CDU-8003A", 16) == 0 &&
		         std::memcmp(&buf[32], "1.9a", 4) == 0,
		         "CD-ROM INQUIRY SONY CD-ROM CDU-8003A 1.9a");

		// Clear UA via REQUEST SENSE
		tb.scsi_cmd_pio_in(3, {0x03, 0, 0, 0, 18, 0}, buf);

		// READ CAPACITY -> last_lba=199, blk_len=2048
		st = tb.scsi_cmd_pio_in(3, {0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0}, buf);
		uint32_t last_lba = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
		                    ((uint32_t)buf[2] <<  8) | buf[3];
		uint32_t blk_len  = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
		                    ((uint32_t)buf[6] <<  8) | buf[7];
		tb.check(st == 0x00 && last_lba == 199 && blk_len == 2048, "CD-ROM READ CAPACITY (199, 2048B)");

		// READ TOC (LBA format: cdb[1]=0x00)
		st = tb.scsi_cmd_pio_in(3, {0x43, 0x00, 0, 0, 0, 0, 0, 0, 20, 0}, buf);
		uint32_t lo_lba = ((uint32_t)buf[16] << 24) | ((uint32_t)buf[17] << 16) |
		                  ((uint32_t)buf[18] <<  8) | buf[19];
		tb.check(st == 0x00 && buf.size() == 20 && buf[2] == 1 && buf[3] == 1 &&
		         buf[14] == 0xAA && lo_lba == 200,
		         "CD-ROM READ TOC (LBA) lead-out == 200");

		// READ TOC (MSF format: cdb[1]=0x02; 200+150=350 frames = 00:04:50)
		st = tb.scsi_cmd_pio_in(3, {0x43, 0x02, 0, 0, 0, 0, 0, 0, 20, 0}, buf);
		tb.check(st == 0x00 && buf.size() == 20 && buf[10] == 2 &&
		         buf[17] == 0 && buf[18] == 4 && buf[19] == 50,
		         "CD-ROM READ TOC (MSF) track1=00:02:00, lead-out=00:04:50");

		// READ(10) LBA 16 (2048 bytes) via 32-bit Bus-Master DMA -> RAM $4000
		std::memset(&tb.ram[0x4000], 0x00, 2048);
		tb.check(tb.scsi_select(3), "CD-ROM READ(10) select ID 3");
		tb.send_cdb({0x28, 0, 0, 0, 0, 16, 0, 0, 1, 0});
		tb.write8(R_TCR, 0x01); // DATA IN
		tb.write32(R_DADDR, 0x00004000);
		tb.write32(R_DCNT,  2048);
		tb.write32(R_DTIME, 0x00040000);
		tb.write8(R_MR, 0x0A);  // iIEOP | iDMA
		tb.write8(R_IDMARX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		bool done = false;
		for (int i = 0; i < 80000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq) {
				done = true;
				break;
			}
		}
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET);
		st = tb.finish_status_msg();
		tb.check(done && st == 0x00, "CD-ROM 2048B BM-DMA READ(10) GOOD status");
		tb.check(tb.last_cd_lba == 64 && tb.last_cd_cnt == 3,
		         "CD-ROM hps_io sd_lba_3 == 16*4 (64) & sd_blk_cnt_3 == 3 (<=7)");
		tb.check(tb.ram[0x4000] == 0x01 && std::memcmp(&tb.ram[0x4001], "CD001", 5) == 0 &&
		         std::memcmp(&tb.ram[0x4000], &tb.disk[3][pvd], 2048) == 0,
		         "CD-ROM 2048B payload & hps_io WIDE=1 byte-0/1 order exact match");
	}

	// -------------------------------------------------------------------------
	// Test 11: Phase-mismatch residual flush on unaligned BM-DMA + $E000 window
	// -------------------------------------------------------------------------
	std::printf("Test 11: Phase-mismatch residual flush + $E000 handshaked pDMA window\n");
	{
		// Start INQUIRY (36B) with sDCNT=100, sDADDR=$5001 -> target switches to STATUS after 36B
		std::memset(&tb.ram[0x5000], 0xAA, 64);
		tb.ram[0x5000] = 0x5A;
		tb.ram[0x5025] = 0xA5;
		tb.check(tb.scsi_select(0), "Phase-mismatch BM-DMA select ID 0");
		tb.send_cdb({0x12, 0, 0, 0, 36, 0});
		tb.write8(R_TCR, 0x01); // DATA IN
		tb.write32(R_DADDR, 0x00005001);
		tb.write32(R_DCNT,  100);
		tb.write32(R_DTIME, 0x00020000);
		tb.write8(R_MR, 0x02);  // iDMA
		tb.write8(R_IDMARX, 0x00);
		tb.write32(R_DCTRL, DCTRL_DMAEN | DCTRL_INTREN);

		bool got_irq = false;
		for (int i = 0; i < 20000; i++) {
			tb.tick();
			if (tb.dut.scsi_irq && ((tb.read32(R_DCTRL) & (1u << 4)) == 0)) {
				got_irq = true;
				break;
			}
		}
		tb.check(got_irq && tb.read32(R_DCNT) == 64 && tb.read32(R_DADDR) == 0x5025,
		         "Phase-mismatch flushed residual FIFO (36B @ $5001 -> $5025)");
		tb.check(tb.ram[0x5000] == 0x5A && tb.ram[0x5025] == 0xA5 &&
		         std::memcmp(&tb.ram[0x5001 + 8], "QUANTUM ", 8) == 0,
		         "Phase-mismatch residual flush payload & guard bytes exact");
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		tb.read8(R_RESET);
		tb.check(tb.finish_status_msg() == 0x00, "Phase-mismatch command finished with GOOD");

		// $E000 handshaked /DACK pDMA window (cpu_addr[14:13] == 2'b11 -> offset 0x6000)
		tb.write32(R_DTIME, 0x00010000);
		tb.check(tb.scsi_select(0), "$E000 window select ID 0");
		tb.send_cdb({0x12, 0, 0, 0, 36, 0});
		tb.write8(R_TCR, 0x01);
		tb.write32(R_DCTRL, DCTRL_HSKEN);
		tb.write8(R_MR, 0x02);
		tb.write8(R_IDMARX, 0x00);
		std::vector<uint8_t> inq(36);
		bool berr = false;
		for (int i = 0; i < 36; i++) {
			bool b = false;
			inq[i] = tb.read8((uint16_t)(0x6000 + (i & 3)), &b);
			if (b) berr = true;
		}
		tb.write8(R_MR, 0x00);
		tb.write32(R_DCTRL, 0x00);
		uint8_t st = tb.finish_status_msg();
		tb.check(!berr && st == 0x00 && std::memcmp(&inq[8], "QUANTUM ", 8) == 0,
		         "$E000 handshaked /DACK window INQUIRY exact match");
	}

	std::printf("\nSUMMARY: %d passed, %d failed\n", tb.pass_cnt, tb.fail_cnt);
	return (tb.fail_cnt == 0) ? 0 : 1;
}
