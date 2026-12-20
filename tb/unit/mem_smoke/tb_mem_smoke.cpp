#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <unordered_map>
#include <vector>

#include "Vtb_mem_smoke.h"
#include "verilated.h"

namespace {

constexpr uint32_t DDR3_VRAM_WORD_BASE = 0x04800000u;
constexpr uint32_t DDR3_ROM_WORD_BASE  = 0x04900000u;
constexpr uint32_t DDR3_FLP0_WORD_BASE = 0x04920000u;

constexpr uint8_t RAM_CFG_4MB   = 0;
constexpr uint8_t RAM_CFG_8MB   = 1;
constexpr uint8_t RAM_CFG_16MB  = 2;
constexpr uint8_t RAM_CFG_32MB  = 3;
constexpr uint8_t RAM_CFG_64MB  = 4;
constexpr uint8_t RAM_CFG_128MB = 5;

struct DdrBeat {
	uint32_t ready_at_tick;
	uint64_t data;
};

struct BurstFillBeat {
	uint32_t word_addr;
	uint32_t data;
};

struct CpuCycleResult {
	uint32_t rdata;
	bool     berr;
	uint32_t clk40_cycles;
	bool     saw_retry;
	bool     saw_cback;
	std::vector<BurstFillBeat> fills;
};

class MemSmokeHarness {
public:
	Vtb_mem_smoke dut;
	uint64_t tick80 = 0;
	uint64_t tick40 = 0;
	int pass_count = 0;
	int fail_count = 0;

	std::unordered_map<uint32_t, uint64_t> ddr3_mem;
	std::deque<DdrBeat> ddr3_q;
	bool inject_ddr_busy = false;
	uint32_t ddr_cmd_log_count = 0;
	std::vector<uint32_t> ddr_cmd_addrs;
	std::vector<uint8_t>  ddr_cmd_bursts;
	std::vector<bool>     ddr_cmd_is_wr;

	MemSmokeHarness() {
		dut.clk_80           = 0;
		dut.clk_40           = 0;
		dut.clk_ram_ph       = 1;
		dut.reset            = 1;
		dut.cold_reset       = 1;
		dut.cfg_ram_size_sel = RAM_CFG_128MB;
		dut.rom_overlay_map0 = 1;
		dut.rom_wait_cfg     = 3;
		dut.rpu_enable       = 0;
		dut.fmc_io_cs        = 0;
		dut.fmc_io_we        = 0;
		dut.fmc_io_addr      = 0;
		dut.fmc_io_din_d24   = 0;
		dut.rpu_io_cs        = 0;
		dut.rpu_io_we        = 0;
		dut.rpu_io_addr      = 0;
		dut.rpu_io_din_d24   = 0;
		dut.cpu_req          = 0;
		dut.cpu_req_addr     = 0;
		dut.cpu_req_nbytes   = 4;
		dut.cpu_req_total    = 4;
		dut.cpu_req_rw       = 1;
		dut.cpu_req_ciout    = 0;
		dut.cpu_req_cbreq    = 0;
		dut.cpu_req_cache    = 0;
		dut.cpu_req_wdata    = 0;
		dut.dma_req          = 0;
		dut.dma_we           = 0;
		dut.dma_addr         = 0;
		dut.dma_be           = 0;
		dut.dma_wdata        = 0;
		dut.DDRAM_BUSY       = 0;
		dut.DDRAM_DOUT       = 0;
		dut.DDRAM_DOUT_READY = 0;
		dut.vscan_rd_req     = 0;
		dut.vscan_word_addr  = 0;
		dut.vscan_burst_len  = 1;
		dut.rom_wr_req       = 0;
		dut.rom_wr_word_addr = 0;
		dut.rom_wr_be        = 0;
		dut.rom_wr_data      = 0;
		dut.vcpu_req         = 0;
		dut.vcpu_we          = 0;
		dut.vcpu_word_addr   = 0;
		dut.vcpu_be          = 0;
		dut.vcpu_wdata       = 0;
		dut.flp_req          = 0;
		dut.flp_we           = 0;
		dut.flp_word_addr    = 0;
		dut.flp_be           = 0;
		dut.flp_wdata        = 0;
		dut.eval();
	}

	void check(bool cond, const char* msg) {
		if (cond) {
			pass_count++;
		} else {
			fail_count++;
			std::fprintf(stderr, "[FAIL] %s (tick40=%llu)\n", msg,
			             static_cast<unsigned long long>(tick40));
		}
	}

	// Execute one clk_80 period (12.5 ns); even=true coincides with posedge clk_40,
	// even=false coincides with negedge clk_40.
	void step_clk80(bool clk40_level) {
		dut.eval();

		const bool     pre_rd    = dut.DDRAM_RD != 0;
		const bool     pre_we    = dut.DDRAM_WE != 0;
		const bool     pre_busy  = dut.DDRAM_BUSY != 0;
		const uint32_t pre_addr  = dut.DDRAM_ADDR;
		const uint8_t  pre_burst = dut.DDRAM_BURSTCNT;
		const uint64_t pre_din   = dut.DDRAM_DIN;
		const uint8_t  pre_be    = dut.DDRAM_BE;

		// Rising edge of clk_80 (and posedge/negedge of clk_40)
		dut.clk_80     = 1;
		dut.clk_40     = clk40_level ? 1 : 0;
		dut.clk_ram_ph = 0;
		dut.eval();

		// Synchronous HPS DDR3 Avalon-MM slave responder
		if (pre_rd && pre_we) {
			check(false, "DDRAM_RD and DDRAM_WE asserted simultaneously");
		}
		if (pre_rd || pre_we) {
			if (pre_addr < DDR3_VRAM_WORD_BASE) {
				check(false, "DDRAM_ADDR collided with reserved <0x2400_0000 window");
			}
		}
		if (!pre_busy && pre_we) {
			uint64_t cur = ddr3_mem[pre_addr];
			for (int b = 0; b < 8; b++) {
				if ((pre_be >> b) & 1u) {
					const uint64_t mask = 0xFFull << (8 * b);
					cur = (cur & ~mask) | (pre_din & mask);
				}
			}
			ddr3_mem[pre_addr] = cur;
			ddr_cmd_log_count++;
			ddr_cmd_addrs.push_back(pre_addr);
			ddr_cmd_bursts.push_back(pre_burst);
			ddr_cmd_is_wr.push_back(true);
		} else if (!pre_busy && pre_rd) {
			const uint32_t len = (pre_burst == 0) ? 1u : pre_burst;
			uint32_t base_ready = static_cast<uint32_t>(tick80) + 2u;
			if (!ddr3_q.empty() && ddr3_q.back().ready_at_tick >= base_ready) {
				base_ready = ddr3_q.back().ready_at_tick + 1u;
			}
			for (uint32_t i = 0; i < len; i++) {
				const auto it = ddr3_mem.find(pre_addr + i);
				const uint64_t val = (it != ddr3_mem.end()) ? it->second : 0ull;
				ddr3_q.push_back(DdrBeat{base_ready + i, val});
			}
			ddr_cmd_log_count++;
			ddr_cmd_addrs.push_back(pre_addr);
			ddr_cmd_bursts.push_back(pre_burst);
			ddr_cmd_is_wr.push_back(false);
		}

		if (!ddr3_q.empty() && ddr3_q.front().ready_at_tick <= static_cast<uint32_t>(tick80)) {
			dut.DDRAM_DOUT_READY = 1;
			dut.DDRAM_DOUT       = ddr3_q.front().data;
			ddr3_q.pop_front();
		} else {
			dut.DDRAM_DOUT_READY = 0;
			dut.DDRAM_DOUT       = 0;
		}

		if (inject_ddr_busy) {
			dut.DDRAM_BUSY = ((tick80 % 3u) == 1u) ? 1 : 0;
		} else {
			dut.DDRAM_BUSY = 0;
		}
		dut.eval();

		// Falling edge of clk_80 + rising edge of phase-shifted SDRAM_CLK
		dut.clk_80     = 0;
		dut.clk_ram_ph = 1;
		dut.eval();

		tick80++;
	}

	// Advance one full 40 MHz MC68030 clock (2 x clk_80 cycles).
	void step_clk40() {
		step_clk80(true);
		step_clk80(false);
		tick40++;
	}

	void reset_system(bool cold) {
		dut.reset      = 1;
		dut.cold_reset = cold ? 1 : 0;
		for (int i = 0; i < 8; i++) step_clk40();
		dut.cold_reset = 0;
		dut.reset      = 0;
		if (cold) {
			int guard = 0;
			while (!dut.sdram_ready && guard < 10000) {
				step_clk40();
				guard++;
			}
			check(dut.sdram_ready != 0, "SDRAM dual-rank startup sequence completed");
			check(dut.sdram_proto_errors == 0, "Zero SDRAM JEDEC protocol errors during startup");
		} else {
			for (int i = 0; i < 4; i++) step_clk40();
		}
	}

	// Multi-clock 68030 I/O cycle on FMC ($50F1_C000) to verify edge-detect guard
	void fmc_io_write(uint8_t addr5, bool d24, int hold_clks = 3) {
		dut.fmc_io_addr    = addr5 & 0x1Fu;
		dut.fmc_io_we      = 1;
		dut.fmc_io_din_d24 = d24 ? 1 : 0;
		dut.fmc_io_cs      = 1;
		for (int i = 0; i < hold_clks; i++) step_clk40();
		dut.fmc_io_cs      = 0;
		dut.fmc_io_we      = 0;
		step_clk40();
	}

	bool fmc_io_read(uint8_t addr5, int hold_clks = 3) {
		dut.fmc_io_addr = addr5 & 0x1Fu;
		dut.fmc_io_we   = 0;
		dut.fmc_io_cs   = 1;
		dut.eval();
		const bool first_bit = dut.fmc_io_dout_d24 != 0;
		bool last_bit = first_bit;
		for (int i = 0; i < hold_clks; i++) {
			step_clk40();
			last_bit = dut.fmc_io_dout_d24 != 0;
		}
		if (first_bit != last_bit) {
			check(false, "fmc_io_dout_d24 changed mid-cycle before 68030 S5 latch");
		}
		dut.fmc_io_cs = 0;
		step_clk40();
		return last_bit;
	}

	void fmc_shift_write16(uint16_t val, bool latch_after) {
		for (int i = 0; i < 16; i++) {
			fmc_io_write(0x00, ((val >> i) & 1u) != 0);
		}
		if (latch_after) {
			fmc_io_write(0x10, false);
		}
	}

	uint16_t fmc_shift_read16() {
		uint16_t v = 0;
		for (int i = 0; i < 16; i++) {
			if (fmc_io_read(0x00)) {
				v |= static_cast<uint16_t>(1u << i);
			}
		}
		return v;
	}

	// Multi-clock 68030 I/O cycle on RPU ($50F1_E000)
	void rpu_io_write(uint8_t addr5, bool d24, int hold_clks = 3) {
		dut.rpu_io_addr    = addr5 & 0x1Fu;
		dut.rpu_io_we      = 1;
		dut.rpu_io_din_d24 = d24 ? 1 : 0;
		dut.rpu_io_cs      = 1;
		for (int i = 0; i < hold_clks; i++) step_clk40();
		dut.rpu_io_cs      = 0;
		dut.rpu_io_we      = 0;
		step_clk40();
	}

	bool rpu_io_read(uint8_t addr5, int hold_clks = 3) {
		dut.rpu_io_addr = addr5 & 0x1Fu;
		dut.rpu_io_we   = 0;
		dut.rpu_io_cs   = 1;
		for (int i = 0; i < hold_clks; i++) step_clk40();
		const bool b = dut.rpu_io_dout_d24 != 0;
		dut.rpu_io_cs = 0;
		step_clk40();
		return b;
	}

	// Execute an authentic MC68030 bus transfer via ap030_bus
	CpuCycleResult cpu_xfer(uint32_t addr, uint8_t nbytes, bool is_read, uint32_t wdata,
	                        bool cacheable, bool allow_burst, bool ciout = false) {
		CpuCycleResult res{};
		dut.cpu_req        = 1;
		dut.cpu_req_addr   = addr;
		dut.cpu_req_nbytes = nbytes;
		dut.cpu_req_total  = nbytes;
		dut.cpu_req_rw     = is_read ? 1 : 0;
		dut.cpu_req_ciout  = ciout ? 1 : 0;
		dut.cpu_req_cbreq  = allow_burst ? 1 : 0;
		dut.cpu_req_cache  = cacheable ? 1 : 0;
		dut.cpu_req_wdata  = wdata;
		dut.eval();

		int guard = 0;
		while (!dut.cpu_req_ack && guard < 200) {
			step_clk40();
			dut.eval();
			guard++;
		}
		if (!dut.cpu_req_ack) {
			check(false, "ap030_bus failed to acknowledge cpu_req");
			dut.cpu_req = 0;
			return res;
		}

		// Clock S0 start on posedge clk_40
		step_clk80(true);
		dut.cpu_req = 0;
		dut.eval();
		if (dut.obs_berr_n == 0 && dut.obs_halt_n == 0) res.saw_retry = true;
		if (dut.obs_as_n == 0 && dut.obs_sterm_n == 0 && dut.obs_cback_n == 0) res.saw_cback = true;
		if (dut.cpu_fill_stb) {
			res.fills.push_back(BurstFillBeat{dut.cpu_fill_addr << 2, dut.cpu_fill_data});
		}
		step_clk80(false);
		if (dut.obs_berr_n == 0 && dut.obs_halt_n == 0) res.saw_retry = true;
		if (dut.obs_as_n == 0 && dut.obs_sterm_n == 0 && dut.obs_cback_n == 0) res.saw_cback = true;
		tick40++;

		uint32_t cyc = 0;
		bool got_done = false;
		while ((!got_done || dut.cpu_busy) && cyc < 400) {
			step_clk80(true);
			cyc++;
			if (dut.obs_berr_n == 0 && dut.obs_halt_n == 0) res.saw_retry = true;
			if (dut.obs_as_n == 0 && dut.obs_sterm_n == 0 && dut.obs_cback_n == 0) res.saw_cback = true;
			if (dut.cpu_fill_stb) {
				res.fills.push_back(BurstFillBeat{dut.cpu_fill_addr << 2, dut.cpu_fill_data});
			}
			if (dut.cpu_done) {
				got_done          = true;
				res.rdata         = dut.cpu_rd_data;
				res.berr          = dut.cpu_res_berr != 0;
				res.clk40_cycles  = cyc;
			}
			step_clk80(false);
			if (dut.obs_berr_n == 0 && dut.obs_halt_n == 0) res.saw_retry = true;
			if (dut.obs_as_n == 0 && dut.obs_sterm_n == 0 && dut.obs_cback_n == 0) res.saw_cback = true;
			tick40++;
		}
		if (!got_done) {
			check(false, "ap030_bus transfer timed out");
		}
		return res;
	}

	uint32_t cpu_read32(uint32_t addr, bool cache = false, bool burst = false, bool ciout = false) {
		return cpu_xfer(addr, 4, true, 0, cache, burst, ciout).rdata;
	}

	void cpu_write32(uint32_t addr, uint32_t val) {
		cpu_xfer(addr, 4, false, val, false, false, false);
	}

	// Execute a SCSI Bus-Master DMA transaction (clk_40 master protocol)
	bool dma_xfer(uint32_t addr, bool we, uint8_t be, uint32_t wdata, uint32_t& rdata_out, bool& berr_out) {
		dut.dma_addr  = addr;
		dut.dma_we    = we ? 1 : 0;
		dut.dma_be    = be & 0xFu;
		dut.dma_wdata = wdata;
		dut.dma_req   = 1;

		int guard = 0;
		bool finished = false;
		rdata_out = 0;
		berr_out  = false;
		while (guard < 200) {
			step_clk80(true);
			const bool ack_now  = dut.dma_ack != 0;
			const bool berr_now = dut.dma_berr != 0;
			const uint32_t rd_now = dut.dma_rdata;
			step_clk80(false);
			tick40++;
			guard++;
			if (ack_now || berr_now) {
				rdata_out   = rd_now;
				berr_out    = berr_now;
				dut.dma_req = 0;
				dut.dma_we  = 0;
				finished    = true;
				break;
			}
		}
		step_clk40();
		return finished;
	}

	// Populate 512 KB ROM in DDR3 with deterministic pattern
	static uint32_t rom_pattern_word(uint32_t byte_off) {
		const uint32_t widx = (byte_off & 0x7FFFCu) >> 2;
		return 0xA5000000u ^ (widx * 0x01010103u) ^ 0x4147DD77u;
	}

	void preload_rom_512k() {
		for (uint32_t w64 = 0; w64 < (512u * 1024u / 8u); w64++) {
			const uint32_t hi = rom_pattern_word(w64 * 8u + 0u);
			const uint32_t lo = rom_pattern_word(w64 * 8u + 4u);
			ddr3_mem[DDR3_ROM_WORD_BASE + w64] = (static_cast<uint64_t>(hi) << 32) | lo;
		}
	}
};

// 1. FMCRegTest (#8F): 16-bit walking-1s & walking-0s shift in/out without FMCLatch
void test_fmc_reg(MemSmokeHarness& h) {
	std::printf("[TEST 1] FMCRegTest (#8F) serial configuration shift & latch...\n");
	h.check(h.dut.fmc_parity_en == 0, "Reset active_cfg=0xF3EF keeps fmc_parity_en=0");

	const uint16_t init_rd1 = h.fmc_shift_read16();
	const uint16_t init_rd2 = h.fmc_shift_read16();
	h.check(init_rd1 == 0xF3EFu, "First 16-bit serial read returns 0xF3EF");
	h.check(init_rd2 == 0xF3EFu, "Non-destructive rotate restores 0xF3EF on second read");

	// Shift walking-1s and walking-0s (including bit 4 = 1) WITHOUT strobing FMCLatch (+$10)
	for (int bit = 0; bit < 16; bit++) {
		const uint16_t w1 = static_cast<uint16_t>(1u << bit);
		h.fmc_shift_write16(w1, false);
		h.check(h.dut.fmc_parity_en == 0, "Unlatched shift_reg write does not alter active_cfg[4]");
		const uint16_t r1 = h.fmc_shift_read16();
		h.check(r1 == w1, "Walking-1 serial readback matches shifted pattern");

		const uint16_t w0 = static_cast<uint16_t>(~w1);
		h.fmc_shift_write16(w0, false);
		h.check(h.dut.fmc_parity_en == 0, "Unlatched walking-0 write does not alter active_cfg[4]");
		const uint16_t r0 = h.fmc_shift_read16();
		h.check(r0 == w0, "Walking-0 serial readback matches shifted pattern");
	}

	// Restore 0xF3EF without latch, then test FMCLatch (+$10)
	h.fmc_shift_write16(0xF3FFu, true);
	h.check(h.dut.fmc_parity_en == 1, "FMCLatch commits bit 4 = 1 (fmc_parity_en=1)");
	h.fmc_shift_write16(0xF3EFu, true);
	h.check(h.dut.fmc_parity_en == 0, "FMCLatch restores 0xF3EF (fmc_parity_en=0)");
}

// Helper mimicking Universal ROM DataBusTest ('Tina' / ~'Tina') and power-of-2 aliasing SizeBank
uint32_t probe_bank_size_bytes(MemSmokeHarness& h, uint32_t base) {
	constexpr uint32_t TINA     = 0x54696E61u;
	constexpr uint32_t NOT_TINA = ~TINA;

	h.cpu_write32(base, TINA);
	h.cpu_write32(base + 4u, 0x12345678u); // Discharge bus
	const uint32_t rd1 = h.cpu_read32(base, false, false, true);
	if (rd1 != TINA) {
		h.check(rd1 == 0x00000000u, "Unpopulated Bank B returns 0x0000_0000 failing Tina cleanly");
		return 0;
	}
	h.cpu_write32(base, NOT_TINA);
	h.cpu_write32(base + 4u, 0x87654321u);
	const uint32_t rd2 = h.cpu_read32(base, false, false, true);
	if (rd2 != NOT_TINA) return 0;

	// Power-of-2 aliasing detection across 4 MB, 16 MB, 64 MB inside 64 MB bank window
	const uint32_t probes[3] = {4u << 20, 16u << 20, 64u << 20};
	h.cpu_write32(base + (16u << 20), 0xCAFE0010u);
	h.cpu_write32(base + (4u << 20),  0xCAFE0004u);
	h.cpu_write32(base + 0u,          0xCAFE0000u);

	if (h.cpu_read32(base + (4u << 20), false, false, true) == 0xCAFE0000u) {
		return probes[0]; // 4 MB
	}
	if (h.cpu_read32(base + (16u << 20), false, false, true) == 0xCAFE0000u) {
		return probes[1]; // 16 MB
	}
	return probes[2]; // 64 MB
}

// 2. SizeMemory + DataBusTest ('Tina') across 4/8/16/32/64/128 MB + Bank B stitching
void test_size_memory_and_stitching(MemSmokeHarness& h) {
	std::printf("[TEST 2] SizeMemory + DataBusTest ('Tina') across 4..128 MB & Bank B stitching...\n");
	struct Preset {
		uint8_t  cfg;
		uint32_t exp_a;
		uint32_t exp_b;
		uint8_t  stitch_bbase_bits; // active_cfg[7:6]
	};
	const Preset presets[6] = {
		{RAM_CFG_4MB,    4u << 20,  0u,       0x3u},
		{RAM_CFG_8MB,    4u << 20,  4u << 20, 0x0u}, // Bank B stitched at 4 MB
		{RAM_CFG_16MB,  16u << 20,  0u,       0x3u},
		{RAM_CFG_32MB,  16u << 20, 16u << 20, 0x2u}, // Bank B stitched at 16 MB
		{RAM_CFG_64MB,  64u << 20,  0u,       0x3u},
		{RAM_CFG_128MB, 64u << 20, 64u << 20, 0x3u}, // Bank B stitched at 64 MB
	};

	h.dut.rom_overlay_map0 = 0;

	for (const auto& p : presets) {
		h.dut.cfg_ram_size_sel = p.cfg;
		// Power-on default FMCConfig = 0xF3EF puts Bank B at 64 MB ($0400_0000)
		h.fmc_shift_write16(0xF3EFu, true);

		const uint32_t sz_a = probe_bank_size_bytes(h, 0x00000000u);
		const uint32_t sz_b = probe_bank_size_bytes(h, 0x04000000u);
		h.check(sz_a == p.exp_a, "Detected Bank A physical SIMM size matches preset");
		h.check(sz_b == p.exp_b, "Detected Bank B physical SIMM size matches preset");

		if (p.exp_b > 0) {
			// Stitch Bank B directly above Bank A via FMCConfig[7:6] + FMCLatch
			const uint16_t cfg_word = static_cast<uint16_t>((0xF3EFu & ~0x00C0u) | (p.stitch_bbase_bits << 6));
			h.fmc_shift_write16(cfg_word, true);

			const uint32_t end_of_a   = p.exp_a - 4u;
			const uint32_t start_of_b = p.exp_a;
			const uint32_t end_of_b   = p.exp_a + p.exp_b - 4u;

			h.cpu_write32(0x00000000u, 0x11110000u ^ p.cfg);
			h.cpu_write32(end_of_a,    0x2222AAAAu ^ p.cfg);
			h.cpu_write32(start_of_b,  0x3333BBBBu ^ p.cfg);
			h.cpu_write32(end_of_b,    0x4444CCCCu ^ p.cfg);

			h.check(h.cpu_read32(0x00000000u, false, false, true) == (0x11110000u ^ p.cfg),
			        "Stitched Bank A base retains value without Bank B collision");
			h.check(h.cpu_read32(end_of_a, false, false, true) == (0x2222AAAAu ^ p.cfg),
			        "Stitched Bank A top retains value");
			h.check(h.cpu_read32(start_of_b, false, false, true) == (0x3333BBBBu ^ p.cfg),
			        "Stitched Bank B base is contiguous right above Bank A");
			h.check(h.cpu_read32(end_of_b, false, false, true) == (0x4444CCCCu ^ p.cfg),
			        "Stitched Bank B top retains value");
		}
	}

	// Test 8 MB Bank B boundary mode (active_cfg[7:6] = 2'b01 -> $0080_0000) and 1 GB RAM mirroring
	h.dut.cfg_ram_size_sel = RAM_CFG_128MB;
	h.fmc_shift_write16(static_cast<uint16_t>((0xF3EFu & ~0x00C0u) | (0x1u << 6)), true);
	h.cpu_write32(0x007FFFFCu, 0xDEAD0007u);
	h.cpu_write32(0x00800000u, 0xBEEF0008u);
	h.check(h.cpu_read32(0x007FFFFCu, false, false, true) == 0xDEAD0007u, "8 MB boundary below hits Bank A");
	h.check(h.cpu_read32(0x00800000u, false, false, true) == 0xBEEF0008u, "8 MB boundary at $0080_0000 hits Bank B");

	h.fmc_shift_write16(0xF3EFu, true);
	h.cpu_write32(0x00000100u, 0x55AA33CCu);
	h.check(h.cpu_read32(0x08000100u, false, false, true) == 0x55AA33CCu, "128 MB mirror at $0800_0100 aliases $0000_0100");
	h.check(h.cpu_read32(0x38000100u, false, false, true) == 0x55AA33CCu, "1 GB RAM aperture top $3800_0100 aliases $0000_0100");

	// Byte and word sub-lane writes in SDRAM
	h.cpu_write32(0x00000200u, 0x11223344u);
	h.cpu_xfer(0x00000201u, 1, false, 0x99u,   false, false, false); // byte +1
	h.cpu_xfer(0x00000202u, 2, false, 0xAABBu, false, false, false); // word +2..+3
	h.check(h.cpu_read32(0x00000200u, false, false, true) == 0x1199AABBu,
	        "MC68030 byte/word big-endian write lanes merge accurately in SDRAM");
	h.check(h.cpu_xfer(0x00000201u, 1, true, 0, false, false, true).rdata == 0x99u,
	        "MC68030 single byte read extracts big-endian lane +1");
}

// 3. FMCCacheTest (#90): 2-clk hit, /BERR+/HALT miss retry + 4-LW burst fill,
//    MAP1 ROM overlay retention, write-through update, and DMA write snooping
void test_fmc_cache_and_dma(MemSmokeHarness& h) {
	std::printf("[TEST 3] FMCCacheTest (#90) 32 KB L2 cache, MAP1 toggle, write-through & DMA snoop...\n");
	h.preload_rom_512k();
	h.dut.cfg_ram_size_sel = RAM_CFG_128MB;
	h.dut.rom_overlay_map0 = 1; // MAP1 = 0: ROM overlaid at $0000_0000..$3FFF_FFFF
	h.reset_system(false);      // Clears L2 valid bits in 1 clock

	// Verify 512 KB ROM mirroring across $4000_0000..$4FFF_FFFF
	h.check(h.cpu_read32(0x40000000u, false, false, true) == MemSmokeHarness::rom_pattern_word(0x00000u),
	        "ROM read at $4000_0000 matches header checksum word");
	h.check(h.cpu_read32(0x40080000u, false, false, true) == MemSmokeHarness::rom_pattern_word(0x00000u),
	        "512 KB ROM mirrors at $4008_0000");
	h.check(h.cpu_read32(0x4FF88004u, false, false, true) == MemSmokeHarness::rom_pattern_word(0x08004u),
	        "512 KB ROM mirrors at $4FF8_8004");

	// Non-burst read miss must NOT allocate L2 cache
	const auto nb_miss = h.cpu_xfer(0x00008100u, 4, true, 0, true, false, false);
	h.check(nb_miss.saw_retry && !nb_miss.saw_cback,
	        "Single non-burst read miss triggers /BERR+/HALT retry without /CBACK");
	h.check(nb_miss.rdata == MemSmokeHarness::rom_pattern_word(0x08100u),
	        "Single non-burst read miss returns correct ROM word");
	const auto nb_again = h.cpu_xfer(0x00008100u, 4, true, 0, true, false, false);
	h.check(nb_again.saw_retry, "Single non-burst miss did NOT allocate L2 cache line");

	// Burst read miss starting at wrapped offset +8 ($0000_8008 -> +8, +12, +0, +4)
	const auto b_miss = h.cpu_xfer(0x00008008u, 4, true, 0, true, true, false);
	h.check(b_miss.saw_retry && b_miss.saw_cback,
	        "Burst read miss triggers /BERR+/HALT retry followed by /CBACK+/STERM burst");
	h.check(b_miss.fills.size() == 4, "Burst fill delivered all 4 longwords to MC68030");
	if (b_miss.fills.size() == 4) {
		h.check(b_miss.fills[0].word_addr == 0x00008008u &&
		        b_miss.fills[1].word_addr == 0x0000800Cu &&
		        b_miss.fills[2].word_addr == 0x00008000u &&
		        b_miss.fills[3].word_addr == 0x00008004u,
		        "Burst fill wraps critical-word-first (+8, +12, +0, +4)");
		h.check(b_miss.fills[2].data == MemSmokeHarness::rom_pattern_word(0x08000u) &&
		        b_miss.fills[3].data == MemSmokeHarness::rom_pattern_word(0x08004u) &&
		        b_miss.fills[0].data == MemSmokeHarness::rom_pattern_word(0x08008u) &&
		        b_miss.fills[1].data == MemSmokeHarness::rom_pattern_word(0x0800Cu),
		        "All 4 wrapped burst longwords match ROM backing store");
	}

	// Subsequent read of all 4 longwords must hit L2 in exact 2 clk_40 cycles (50 ns) without /CBACK
	for (uint32_t off = 0; off < 16; off += 4) {
		const auto hit = h.cpu_xfer(0x00008000u + off, 4, true, 0, true, true, false);
		h.check(!hit.saw_retry && !hit.saw_cback && hit.clk40_cycles == 2,
		        "L2 cache read hit completes in exact 2 clk_40 cycles (50 ns) with /CBACK negated");
		h.check(hit.rdata == MemSmokeHarness::rom_pattern_word(0x08000u + off),
		        "L2 cache hit data matches filled ROM longword");
	}

	// Fill additional lines across the 32 KB window ($0000_8000..$0000_FFF0) while MAP1=0
	const uint32_t test_lines[4] = {0x00008000u, 0x0000A420u, 0x0000C840u, 0x0000FFF0u};
	for (uint32_t base : test_lines) {
		h.cpu_xfer(base, 4, true, 0, true, true, false);
	}

	// Writes to ROM space ($4000_8000 and $0000_8000 while MAP1=0) must be ignored
	h.cpu_write32(0x40008000u, 0x00000000u);
	h.cpu_write32(0x00008000u, 0x00000000u);
	const auto rom_still_hit = h.cpu_xfer(0x00008000u, 4, true, 0, true, true, false);
	h.check(!rom_still_hit.saw_retry && rom_still_hit.rdata == MemSmokeHarness::rom_pattern_word(0x08000u),
	        "Writes while in ROM space complete via /STERM without corrupting L2 cache");

	// Toggle MAP1 = 1 (rom_overlay_map0 = 0): RAM is now exposed at $0000_0000..$3FFF_FFFF!
	h.dut.rom_overlay_map0 = 0;

	// Verify valid L2 lines continue to hit across MAP1=0->1 toggle
	for (uint32_t base : test_lines) {
		const auto hit_map1 = h.cpu_xfer(base, 4, true, 0, true, true, false);
		h.check(!hit_map1.saw_retry && hit_map1.clk40_cycles == 2 &&
		        hit_map1.rdata == MemSmokeHarness::rom_pattern_word(base),
		        "L2 cache retains valid lines across MAP1=0->1 toggle (physical tag addr[31:15] match)");
	}

	// Write ~ROM across those lines while MAP1=1 (2-clock buffered write-through updates L2 + SDRAM!)
	for (uint32_t base : test_lines) {
		for (uint32_t off = 0; off < 16; off += 4) {
			const uint32_t inv = ~MemSmokeHarness::rom_pattern_word(base + off);
			const auto wr = h.cpu_xfer(base + off, 4, false, inv, false, false, false);
			if (off == 0) {
				h.check(wr.clk40_cycles == 2, "1-deep write buffer completes CPU write in 2 clk_40 cycles");
			}
		}
	}

	// Toggle MAP1 = 0 (rom_overlay_map0 = 1, ROM behind $0000_8000 again): L2 hit must return ~ROM!
	h.dut.rom_overlay_map0 = 1;
	for (uint32_t base : test_lines) {
		for (uint32_t off = 0; off < 16; off += 4) {
			const auto hit_inv = h.cpu_xfer(base + off, 4, true, 0, true, true, false);
			h.check(!hit_inv.saw_retry && hit_inv.clk40_cycles == 2 &&
			        hit_inv.rdata == ~MemSmokeHarness::rom_pattern_word(base + off),
			        "Write-through updated L2 Data SRAM (verified with MAP1=0)");
		}
	}

	// Cache-inhibited read (!cpu_ciout_n -> ciout=true) while MAP1=0 must bypass L2 and read true ROM!
	const auto ci_rd = h.cpu_xfer(0x00008000u, 4, true, 0, false, false, true);
	h.check(ci_rd.saw_retry && ci_rd.rdata == MemSmokeHarness::rom_pattern_word(0x08000u),
	        "Cache-inhibited (!cpu_ciout_n) read bypasses L2 and reads backing ROM");

	// Evict L2 lines by burst-reading $4000_8000 + offset (same index [14:4], different tag [31:15])
	for (uint32_t base : test_lines) {
		const auto ev = h.cpu_xfer(0x40000000u + base, 4, true, 0, true, true, false);
		h.check(ev.saw_retry && ev.rdata == MemSmokeHarness::rom_pattern_word(base),
		        "Reading $4000_8000+ misses and evicts $0000_8000+ L2 lines");
	}

	// Toggle MAP1 = 1 (rom_overlay_map0 = 0): reading $0000_8000+ now misses L2 and proves ~ROM reached SDRAM!
	h.dut.rom_overlay_map0 = 0;
	for (uint32_t base : test_lines) {
		const auto dram_rd = h.cpu_xfer(base, 4, true, 0, true, true, false);
		h.check(dram_rd.saw_retry && dram_rd.rdata == ~MemSmokeHarness::rom_pattern_word(base),
		        "After L2 eviction, DRAM backing read returns ~ROM written via write-through");
	}

	// SCSI Bus-Master DMA write snooping into valid L2 cache line + out-of-range dma_berr
	h.cpu_write32(0x00020000u, 0x10203040u);
	h.cpu_write32(0x00020004u, 0x50607080u);
	h.cpu_write32(0x00020008u, 0x90A0B0C0u);
	h.cpu_write32(0x0002000Cu, 0xD0E0F001u);

	// Burst-allocate $0002_0000..0C into L2 cache
	h.cpu_xfer(0x00020000u, 4, true, 0, true, true, false);
	const auto pre_snoop = h.cpu_xfer(0x00020004u, 4, true, 0, true, true, false);
	h.check(!pre_snoop.saw_retry && pre_snoop.clk40_cycles == 2 && pre_snoop.rdata == 0x50607080u,
	        "Target DMA line $0002_0004 is resident in L2 cache");

	// DMA partial byte-enabled write (middle 2 bytes be=0110) to cached $0002_0004
	uint32_t dma_rd = 0;
	bool dma_err = false;
	const bool ok_w = h.dma_xfer(0x00020004u, true, 0x6u, 0xFFAA55FFu, dma_rd, dma_err);
	h.check(ok_w && !dma_err, "DMA partial write to $0002_0004 acknowledged cleanly");

	// CPU read of $0002_0004 must HIT L2 in 2 clocks with merged 0x50AA5580!
	const auto post_snoop = h.cpu_xfer(0x00020004u, 4, true, 0, true, true, false);
	h.check(!post_snoop.saw_retry && post_snoop.clk40_cycles == 2 && post_snoop.rdata == 0x50AA5580u,
	        "DMA write snooped L2 tag and updated matching byte lanes in L2 Data SRAM");

	// DMA read back from $0002_0004 must also see 0x50AA5580 in SDRAM
	const bool ok_r = h.dma_xfer(0x00020004u, false, 0xFu, 0, dma_rd, dma_err);
	h.check(ok_r && !dma_err && dma_rd == 0x50AA5580u, "DMA read returns updated SDRAM longword");

	// DMA write to uncached line $0003_0000 must NOT allocate L2
	h.dma_xfer(0x00030000u, true, 0xFu, 0xCAFEBABEu, dma_rd, dma_err);
	const auto uncached_after_dma = h.cpu_xfer(0x00030000u, 4, true, 0, true, false, false);
	h.check(uncached_after_dma.saw_retry && uncached_after_dma.rdata == 0xCAFEBABEu,
	        "DMA write to uncached RAM updates SDRAM without allocating L2");

	// DMA access outside RAM (>= $4000_0000) must assert dma_berr
	const bool ok_berr = h.dma_xfer(0x40000000u, false, 0xFu, 0, dma_rd, dma_err);
	h.check(ok_berr && dma_err, "DMA access to >= $4000_0000 asserts dma_berr");

	// Concurrent CPU + DMA contention & back-to-back cross-row write-buffer saturation test
	for (int iter = 0; iter < 8; iter++) {
		// Different rows in the same SDRAM bank (stride 0x1000 = 4 KB = 4 rows) to saturate wbuf
		const uint32_t row_addr = 0x00100000u + static_cast<uint32_t>(iter) * 0x1000u;
		h.cpu_write32(row_addr, 0x77000000u | static_cast<uint32_t>(iter));
	}
	// Immediate read-after-write of last row before write buffer has drained
	h.check(h.cpu_read32(0x00107000u, true, true, false) == 0x77000007u,
	        "Immediate read-after-write after 8 cross-row writes drains wbuf before SDRAM fill");
	for (int iter = 0; iter < 7; iter++) {
		const uint32_t row_addr = 0x00100000u + static_cast<uint32_t>(iter) * 0x1000u;
		h.check(h.cpu_read32(row_addr, false, false, true) == (0x77000000u | static_cast<uint32_t>(iter)),
		        "Cross-row saturated write buffer committed every longword intact");
	}

	// Launch CPU cached read and DMA write on the exact same clk_40 edge
	h.dut.cpu_req        = 1;
	h.dut.cpu_req_addr   = 0x00107000u; // Currently in L2 cache (0x77000007)
	h.dut.cpu_req_nbytes = 4;
	h.dut.cpu_req_total  = 4;
	h.dut.cpu_req_rw     = 1;
	h.dut.cpu_req_ciout  = 0;
	h.dut.cpu_req_cbreq  = 1;
	h.dut.cpu_req_cache  = 1;

	h.dut.dma_req        = 1;
	h.dut.dma_we         = 1;
	h.dut.dma_addr       = 0x00107000u;
	h.dut.dma_be         = 0xFu;
	h.dut.dma_wdata      = 0x8899AABBu;

	bool sim_cpu_acked = false, sim_cpu_done = false, sim_dma_done = false;
	uint32_t sim_cpu_val = 0;
	for (int cyc = 0; cyc < 100; cyc++) {
		h.dut.eval();
		if (h.dut.cpu_req && h.dut.cpu_req_ack) sim_cpu_acked = true;
		h.step_clk80(true);
		if (sim_cpu_acked) h.dut.cpu_req = 0;
		const bool d_ack = h.dut.dma_ack != 0;
		if (h.dut.cpu_done) {
			sim_cpu_done = true;
			sim_cpu_val  = h.dut.cpu_rd_data;
		}
		h.step_clk80(false);
		h.tick40++;
		if (d_ack) {
			sim_dma_done  = true;
			h.dut.dma_req = 0;
			h.dut.dma_we  = 0;
		}
		if (sim_cpu_done && sim_dma_done && !h.dut.cpu_busy) break;
	}
	h.check(sim_cpu_done && sim_dma_done && sim_cpu_val == 0x8899AABBu,
	        "Simultaneous CPU read + DMA snoop write arbitrate cleanly without deadlock");
}

// 4. RPUTest (#93): WWP parity fault injection, rpu_irq firing on read, healing, and clear
void test_rpu_parity(MemSmokeHarness& h) {
	std::printf("[TEST 4] RPUTest (#93) WWP fault injection, rpu_irq NMI, healing & clear...\n");
	h.dut.rom_overlay_map0 = 0;

	// Disabled RPU must stay silent
	h.dut.rpu_enable = 0;
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, true);
	h.check(!h.rpu_io_read(0x00) && h.dut.rpu_irq == 0,
	        "When rpu_enable=0, io_dout_d24=0 and rpu_irq=0");

	// Enable RPU and run TestForRPU (both with and without rpuReset pointer reset on reads)
	h.dut.rpu_enable = 1;
	h.step_clk40();

	h.rpu_io_write(0x10, false); // rpuReset -> ptr = 0
	h.rpu_io_write(0x00, true);  // write WWP = 1 (ptr -> 1)
	h.check(h.rpu_io_read(0x00), "RPU read without rpuReset returns WWP=1");
	h.rpu_io_write(0x10, false); // rpuReset -> ptr = 0
	h.check(h.rpu_io_read(0x00), "RPU read after rpuReset returns WWP=1 (ptr remains 0)");
	h.rpu_io_write(0x00, false); // write WWP = 0 at ptr 0
	h.check(!h.rpu_io_read(0x00), "RPU read without rpuReset returns WWP=0");
	h.rpu_io_write(0x10, false);
	h.check(!h.rpu_io_read(0x00), "RPU read after rpuReset returns WWP=0");

	// Enable FMC parity checking (FMCConfig bit 4 = 1 -> 0xF3FF)
	h.fmc_shift_write16(0xF3FFu, true);
	h.check(h.dut.fmc_parity_en == 1, "fmc_parity_en enabled via FMCConfig[4]");

	// Clean write to $0004_0000 with WWP = 0
	h.cpu_write32(0x00040000u, 0x12345678u);
	h.check(h.dut.rpu_irq == 0, "Normal write does not set rpu_irq");

	// Inject bad parity ONLY on byte lane +2 (be = 4'b0010) at $0004_0002
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, true); // WWP = 1
	h.cpu_xfer(0x00040002u, 1, false, 0xEEu, false, false, false);
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, false); // WWP = 0
	h.check(h.dut.rpu_irq == 0, "WWP write injects bad parity without immediately asserting rpu_irq");

	// Reading unaffected byte +0 ($0004_0000, SIZ=1, non-burst) must NOT trigger rpu_irq
	const auto clean_byte = h.cpu_xfer(0x00040000u, 1, true, 0, false, false, true);
	h.check(clean_byte.rdata == 0x12u && h.dut.rpu_irq == 0,
	        "Reading clean byte lane +0 does not trigger rpu_irq");

	// Reading poisoned byte +2 ($0004_0002, SIZ=1) MUST trigger rpu_irq!
	const auto bad_byte = h.cpu_xfer(0x00040002u, 1, true, 0, false, false, true);
	h.check(bad_byte.rdata == 0xEEu && h.dut.rpu_irq == 1,
	        "Reading WWP-poisoned byte lane +2 asserts rpu_irq");

	// Clear rpu_irq via rpuReset (+$10), write 0 at ptr 0, write 1 at ptr 1
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, false); // ptr 0: WWP = 0, ptr -> 1
	h.rpu_io_write(0x00, true);  // ptr 1: clear rpu_irq!
	h.check(h.dut.rpu_irq == 0, "Writing 1 at RPU bit pointer 1 clears rpu_irq");

	// Longword read of $0004_0000 still intersects bad lane +2 -> rpu_irq fires again
	h.cpu_read32(0x00040000u, false, false, true);
	h.check(h.dut.rpu_irq == 1, "Unhealed bad parity fires rpu_irq again on 32-bit read");

	// Clear rpu_irq, then heal byte +2 by overwriting with WWP = 0
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, false);
	h.rpu_io_write(0x00, true);
	h.cpu_xfer(0x00040002u, 1, false, 0x56u, false, false, false);
	for (int i = 0; i < 3; i++) h.step_clk40();

	const uint32_t healed_lw = h.cpu_read32(0x00040000u, false, false, true);
	h.check(healed_lw == 0x12345678u && h.dut.rpu_irq == 0,
	        "Normal write with WWP=0 heals bad parity in RPU CAM");

	// Also verify rpu_irq fires on L2 cache hit when bad parity was written through to cached line,
	// and clears automatically when fmc_parity_en drops to 0
	h.cpu_xfer(0x00040000u, 4, true, 0, true, true, false); // Allocate in L2
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, true); // WWP = 1
	h.cpu_write32(0x00040000u, 0xBAD0BEEFu); // Write-through bad parity into L2 + DRAM
	h.rpu_io_write(0x10, false);
	h.rpu_io_write(0x00, false); // WWP = 0
	const auto l2_bad_hit = h.cpu_xfer(0x00040000u, 4, true, 0, true, true, false);
	h.check(!l2_bad_hit.saw_retry && l2_bad_hit.rdata == 0xBAD0BEEFu && h.dut.rpu_irq == 1,
	        "L2 cache read hit on WWP-poisoned address asserts rpu_irq");

	h.fmc_shift_write16(0xF3EFu, true); // Disable fmc_parity_en
	h.step_clk40();
	h.check(h.dut.rpu_irq == 0, "Disabling fmc_parity_en clears rpu_irq");
}

// 5. iifx_ddram_arb concurrent 4-port priority arbitration with DDRAM_BUSY backpressure
void test_ddram_arb_concurrency(MemSmokeHarness& h) {
	std::printf("[TEST 5] iifx_ddram_arb concurrent 4-port priority arbitration...\n");
	h.dut.rom_overlay_map0 = 0; // Keep CPU off ROM; CPU bus is idle

	// Preload VRAM & Floppy DDR3 test words
	for (uint32_t i = 0; i < 4; i++) {
		h.ddr3_mem[DDR3_VRAM_WORD_BASE + 0x100u + i] = 0xAA00000000000000ull | i;
	}
	h.ddr3_mem[DDR3_ROM_WORD_BASE + 0x0020u] = 0x1111222233334444ull;
	h.ddr3_mem[DDR3_ROM_WORD_BASE + 0x0021u] = 0x5555666677778888ull;
	h.ddr3_mem[DDR3_VRAM_WORD_BASE + 0x0200u] = 0x0102030405060708ull;
	h.ddr3_mem[DDR3_FLP0_WORD_BASE + 0x0300u] = 0xF0E0D0C0B0A09080ull;

	h.inject_ddr_busy = true;
	h.ddr_cmd_addrs.clear();
	h.ddr_cmd_bursts.clear();
	h.ddr_cmd_is_wr.clear();

	// Trigger a ROM miss in FMC (Port 1B: line 0x0010 -> word offset 0x0020, burst 2) WHILE
	// simultaneously asserting Port 0 (vscan burst 4), Port 1A (rom_wr), Port 2 (vcpu write),
	// and Port 3 (flp write) on the exact same clk_80 edge!
	h.dut.vscan_rd_req     = 1;
	h.dut.vscan_word_addr  = 0x00100u;
	h.dut.vscan_burst_len  = 4;

	h.dut.rom_wr_req       = 1;
	h.dut.rom_wr_word_addr = 0x0050u;
	h.dut.rom_wr_be        = 0xF0u;
	h.dut.rom_wr_data      = 0xCAFEBABE11111111ull;
	h.ddr3_mem[DDR3_ROM_WORD_BASE + 0x0050u] = 0x0000000022222222ull;

	// Kick an uncached ROM read via ap030_bus at $4000_0100 (line_addr = 0x010 -> DDR3_ROM_WORD_BASE + 0x0020)
	h.dut.cpu_req        = 1;
	h.dut.cpu_req_addr   = 0x40000100u;
	h.dut.cpu_req_nbytes = 4;
	h.dut.cpu_req_total  = 4;
	h.dut.cpu_req_rw     = 1;
	h.dut.cpu_req_ciout  = 1;
	h.dut.cpu_req_cbreq  = 0;
	h.dut.cpu_req_cache  = 0;

	h.dut.vcpu_req       = 1;
	h.dut.vcpu_we        = 1;
	h.dut.vcpu_word_addr = 0x00200u;
	h.dut.vcpu_be        = 0x0Fu;
	h.dut.vcpu_wdata     = 0x99999999AABBCCDDull;

	h.dut.flp_req        = 1;
	h.dut.flp_we         = 1;
	h.dut.flp_word_addr  = 0x00300u;
	h.dut.flp_be         = 0xFFu;
	h.dut.flp_wdata      = 0x13579BDF2468ACE0ull;

	bool vscan_acked = false;
	bool romwr_acked = false;
	bool vcpu_acked  = false;
	bool flp_acked   = false;
	bool cpu_acked   = false;
	bool cpu_done    = false;
	uint32_t cpu_rom_word = 0;
	std::vector<uint64_t> vscan_beats;
	std::vector<int> ack_order; // 0=vscan, 1=rom_wr, 2=vcpu, 3=flp

	for (int step = 0; step < 200; step++) {
		const bool clk40_lvl = ((step & 1) == 0);
		h.dut.eval();
		if (clk40_lvl && h.dut.cpu_req && h.dut.cpu_req_ack) {
			cpu_acked = true;
		}
		if (h.dut.vscan_rd_req && h.dut.vscan_rd_ack) {
			vscan_acked = true;
			ack_order.push_back(0);
		}
		if (h.dut.rom_wr_req && h.dut.rom_wr_ack) {
			romwr_acked = true;
			ack_order.push_back(1);
		}
		if (h.dut.vcpu_req && h.dut.vcpu_ack) {
			vcpu_acked = true;
			ack_order.push_back(2);
		}
		if (h.dut.flp_req && h.dut.flp_ack) {
			flp_acked = true;
			ack_order.push_back(3);
		}

		h.step_clk80(clk40_lvl);
		if (!clk40_lvl) h.tick40++;

		if (cpu_acked)   h.dut.cpu_req      = 0;
		if (vscan_acked) h.dut.vscan_rd_req = 0;
		if (romwr_acked) h.dut.rom_wr_req   = 0;
		if (vcpu_acked)  h.dut.vcpu_req     = 0;
		if (flp_acked)   h.dut.flp_req      = 0;

		if (h.dut.vscan_rd_valid) {
			vscan_beats.push_back(h.dut.vscan_rd_data);
		}
		if (clk40_lvl && h.dut.cpu_done) {
			cpu_done     = true;
			cpu_rom_word = h.dut.cpu_rd_data;
		}
		if (vscan_acked && romwr_acked && vcpu_acked && flp_acked && cpu_done &&
		    vscan_beats.size() == 4 && !h.dut.cpu_busy) {
			break;
		}
	}

	h.check(vscan_acked && romwr_acked && vcpu_acked && flp_acked && cpu_done,
	        "All 5 concurrent DDR3 client requests completed under DDRAM_BUSY backpressure");
	h.check(ack_order.size() == 4 &&
	        ack_order[0] == 0 && ack_order[1] == 1 && ack_order[2] == 2 && ack_order[3] == 3,
	        "Strict priority order 0(vscan) -> 1A(rom_wr) -> 2(vcpu) -> 3(flp) enforced");
	h.check(vscan_beats.size() == 4 &&
	        vscan_beats[0] == 0xAA00000000000000ull &&
	        vscan_beats[3] == 0xAA00000000000003ull,
	        "Port 0 vscan 4-word DDR3 burst returned all 4 beats intact");
	h.check(h.ddr3_mem[DDR3_ROM_WORD_BASE + 0x0050u] == 0xCAFEBABE22222222ull,
	        "Port 1A rom_wr byte-enabled 64-bit write updated upper 32 bits only");
	h.check(cpu_rom_word == 0x11112222u,
	        "Port 1B rom_rd 2-beat burst delivered 0x11112222 to FMC/CPU");
	h.check(h.ddr3_mem[DDR3_VRAM_WORD_BASE + 0x0200u] == 0x01020304AABBCCDDull,
	        "Port 2 vcpu byte-enabled 64-bit write updated lower 32 bits only");
	h.check(h.ddr3_mem[DDR3_FLP0_WORD_BASE + 0x0300u] == 0x13579BDF2468ACE0ull,
	        "Port 3 flp 64-bit write updated floppy track cache in DDR3");

	// Also verify Port 2 vcpu read and Port 3 flp read simultaneously (Port 2 wins over Port 3)
	h.dut.vcpu_req       = 1;
	h.dut.vcpu_we        = 0;
	h.dut.vcpu_word_addr = 0x00200u;
	h.dut.flp_req        = 1;
	h.dut.flp_we         = 0;
	h.dut.flp_word_addr  = 0x00300u;

	bool got_vcpu_rd = false, got_flp_rd = false;
	uint64_t vcpu_rv = 0, flp_rv = 0;
	bool vcpu_a2 = false, flp_a2 = false;
	for (int step = 0; step < 80; step++) {
		h.dut.eval();
		if (h.dut.vcpu_req && h.dut.vcpu_ack) vcpu_a2 = true;
		if (h.dut.flp_req && h.dut.flp_ack)   flp_a2  = true;
		h.step_clk80((step & 1) == 0);
		if (vcpu_a2) h.dut.vcpu_req = 0;
		if (flp_a2)  h.dut.flp_req  = 0;
		if (h.dut.vcpu_rvalid) { got_vcpu_rd = true; vcpu_rv = h.dut.vcpu_rdata; }
		if (h.dut.flp_rvalid)  { got_flp_rd  = true; flp_rv  = h.dut.flp_rdata;  }
		if (got_vcpu_rd && got_flp_rd) break;
	}
	h.check(got_vcpu_rd && vcpu_rv == 0x01020304AABBCCDDull,
	        "Port 2 vcpu read returned exact 64-bit VRAM word");
	h.check(got_flp_rd && flp_rv == 0x13579BDF2468ACE0ull,
	        "Port 3 flp read returned exact 64-bit floppy cache word");

	h.inject_ddr_busy = false;
}

} // namespace

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);
	MemSmokeHarness h;

	std::printf("=== Mac IIfx FMC / L2 Cache / RPU / SDRAM / DDR3 Smoke Suite ===\n");
	h.reset_system(true);

	test_fmc_reg(h);
	test_size_memory_and_stitching(h);
	test_fmc_cache_and_dma(h);
	test_rpu_parity(h);
	test_ddram_arb_concurrency(h);

	// Final SDRAM dual-rank JEDEC protocol & refresh sanity check across entire run
	for (int i = 0; i < 1000; i++) h.step_clk40();
	h.check(h.dut.sdram_proto_errors == 0,
	        "Zero SDRAM JEDEC protocol errors across Rank 0 & Rank 1 including auto-refresh");

	std::printf("=== SUMMARY: %d passed, %d failed (tick40=%llu, tick80=%llu) ===\n",
	            h.pass_count, h.fail_count,
	            static_cast<unsigned long long>(h.tick40),
	            static_cast<unsigned long long>(h.tick80));
	return (h.fail_count == 0) ? 0 : 1;
}
