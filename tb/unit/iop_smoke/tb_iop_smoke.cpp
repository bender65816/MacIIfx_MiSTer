#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <verilated.h>
#include "Viop_smoke_top.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, fmt, ...) do { \
	if (cond) { \
		g_pass++; \
	} else { \
		g_fail++; \
		std::printf("  [FAIL] " fmt "\n", ##__VA_ARGS__); \
	} \
} while (0)

struct SimEnv {
	Viop_smoke_top top;
	uint64_t ticks = 0;
	uint32_t acc_15m6 = 0;
	uint8_t  div_1m9584 = 0;

	// Mock peripheral registers and DMA FIFO
	uint8_t  periph_regs[16] = {};
	bool     periph_cs_prev = false;
	std::vector<uint8_t> dma_rx_fifo;
	size_t   dma_rx_idx = 0;
	std::vector<uint8_t> dma_tx_log;
	bool     dma_mode = false;
	uint8_t  dma_rx_reg = 3;
	uint8_t  dma_tx_reg = 5;

	uint8_t  ps2_key_stb = 0;
	uint8_t  ps2_mse_stb = 0;

	SimEnv() {
		top.clk_40 = 0;
		top.reset = 1;
		top.ce_15m6 = 0;
		top.ce_1m9584 = 0;
		top.host_cs = 0;
		top.host_as_n = 1;
		top.host_ds_n = 1;
		top.host_rw = 1;
		top.host_addr = 0;
		top.host_din = 0;
		top.periph_rdata = 0xFF;
		top.periph_irq = 0;
		top.periph_dreq1 = 0;
		top.periph_dreq2 = 0;
		top.ps2_key = 0;
		top.ps2_mouse = 0;
		ps2_key_stb = 0;
		ps2_mse_stb = 0;
		top.ps2_key = 0;
		top.ps2_mouse = 0;
	}

	void tick() {
		// Exact fractional clock enables: ce_15m6 = 1224/3125, ce_1m9584 = ce_15m6 / 8
		acc_15m6 += 1224;
		bool ce15 = false;
		if (acc_15m6 >= 3125) {
			acc_15m6 -= 3125;
			ce15 = true;
		}
		bool ce1m9 = false;
		if (ce15) {
			div_1m9584 = (div_1m9584 + 1) & 7;
			if (div_1m9584 == 0)
				ce1m9 = true;
		}
		top.ce_15m6 = ce15 ? 1 : 0;
		top.ce_1m9584 = ce1m9 ? 1 : 0;

		// Combinational peripheral read response
		if (dma_mode && top.periph_addr == dma_rx_reg && dma_rx_idx < dma_rx_fifo.size()) {
			top.periph_rdata = dma_rx_fifo[dma_rx_idx];
		} else {
			top.periph_rdata = periph_regs[top.periph_addr & 0xF];
		}

		// Update DREQ in DMA mode
		if (dma_mode) {
			top.periph_dreq1 = (dma_rx_idx < dma_rx_fifo.size()) ? 1 : 0;
			top.periph_dreq2 = 1;
		}

		top.clk_40 = 0;
		top.eval();
		top.clk_40 = 1;
		top.eval();

		// Edge-detect peripheral strobe end (capture write / pop RX FIFO)
		bool cs_now = top.periph_cs != 0;
		if (cs_now && !periph_cs_prev) {
			if (top.periph_wr) {
				periph_regs[top.periph_addr & 0xF] = top.periph_wdata;
				if (dma_mode && top.periph_addr == dma_tx_reg)
					dma_tx_log.push_back(top.periph_wdata);
			}
		} else if (!cs_now && periph_cs_prev) {
			if (dma_mode && top.periph_addr == dma_rx_reg && dma_rx_idx < dma_rx_fifo.size()) {
				// Pop on trailing edge of read strobe
				dma_rx_idx++;
			}
		}
		periph_cs_prev = cs_now;
		ticks++;
	}

	void reset_dut() {
		top.reset = 1;
		top.host_cs = 0;
		top.host_as_n = 1;
		top.host_ds_n = 1;
		top.host_rw = 1;
		top.periph_irq = 0;
		top.periph_dreq1 = 0;
		top.periph_dreq2 = 0;
		top.ps2_key = 0;
		top.ps2_mouse = 0;
		ps2_key_stb = 0;
		ps2_mse_stb = 0;
		dma_mode = false;
		dma_rx_fifo.clear();
		dma_rx_idx = 0;
		dma_tx_log.clear();
		std::memset(periph_regs, 0, sizeof(periph_regs));
		for (int i = 0; i < 16; i++) tick();
		top.reset = 0;
		for (int i = 0; i < 8; i++) tick();
	}

	void run_65c02_cycles(int n) {
		int seen = 0;
		while (seen < n) {
			tick();
			if (top.ce_1m9584) seen++;
		}
	}

	// 68030 single-byte bus read (returns false on /BERR)
	bool host_read(uint8_t offset, uint8_t &val) {
		top.host_cs = 1;
		top.host_as_n = 0;
		top.host_ds_n = 0;
		top.host_rw = 1;
		top.host_addr = offset & 0x3F;
		bool berr = false;
		int guard = 0;
		while (top.host_dsack0_n && top.host_berr_n && guard < 200) {
			tick();
			guard++;
		}
		val = top.host_dout;
		berr = (top.host_berr_n == 0);
		top.host_ds_n = 1;
		top.host_as_n = 1;
		top.host_cs = 0;
		tick();
		tick();
		return !berr && guard < 200;
	}

	// 68030 single-byte bus write (returns false on /BERR)
	bool host_write(uint8_t offset, uint8_t val) {
		top.host_cs = 1;
		top.host_as_n = 0;
		top.host_ds_n = 0;
		top.host_rw = 0;
		top.host_addr = offset & 0x3F;
		top.host_din = val;
		bool berr = false;
		int guard = 0;
		while (top.host_dsack0_n && top.host_berr_n && guard < 200) {
			tick();
			guard++;
		}
		berr = (top.host_berr_n == 0);
		top.host_ds_n = 1;
		top.host_as_n = 1;
		top.host_cs = 0;
		tick();
		tick();
		return !berr && guard < 200;
	}

	// 68030 odd-word write to +$01 (iopRamAddrH then iopRamAddrL via dynamic bus sizing)
	void host_set_ram_addr_odd_word(uint16_t addr) {
		host_write(0x01, (addr >> 8) & 0x7F);
		host_write(0x02, addr & 0xFF);
	}

	void sram_write_block(uint16_t addr, const uint8_t *data, size_t len) {
		uint8_t ctl = 0;
		host_read(0x04, ctl);
		host_write(0x04, (ctl & 0x04) | 0x02); // iopIncEnable=1, preserve iopRun
		host_set_ram_addr_odd_word(addr);
		for (size_t i = 0; i < len; i++)
			host_write(0x08, data[i]);
	}

	void sram_write_byte(uint16_t addr, uint8_t val) {
		sram_write_block(addr, &val, 1);
	}

	uint8_t sram_read_byte(uint16_t addr) {
		uint8_t ctl = 0, val = 0;
		host_read(0x04, ctl);
		host_write(0x04, (ctl & 0x04)); // iopIncEnable=0
		host_write(0x00, (addr >> 8) & 0x7F);
		host_write(0x02, addr & 0xFF);
		host_read(0x08, val);
		return val;
	}

	void set_iop_run(bool run) {
		host_write(0x04, run ? 0x04 : 0x00);
	}

	void inject_ps2_key(bool down, bool ext, uint8_t sc) {
		ps2_key_stb ^= 1;
		top.ps2_key = ((uint16_t)ps2_key_stb << 10) |
		              ((uint16_t)(down ? 1 : 0) << 9) |
		              ((uint16_t)(ext ? 1 : 0) << 8) | sc;
		for (int i = 0; i < 4; i++) tick();
	}

	void inject_ps2_mouse(bool btn_l, int8_t dx, int8_t dy) {
		ps2_mse_stb ^= 1;
		uint8_t flags = (btn_l ? 0x01 : 0x00) |
		                ((dx < 0) ? 0x10 : 0x00) |
		                ((dy < 0) ? 0x20 : 0x00);
		top.ps2_mouse = ((uint32_t)ps2_mse_stb << 24) |
		                ((uint32_t)(uint8_t)dy << 16) |
		                ((uint32_t)(uint8_t)dx << 8) |
		                flags;
		for (int i = 0; i < 4; i++) tick();
	}
};

// Tiny helper to emit 65C02 machine code into a buffer
struct Asm65 {
	std::vector<uint8_t> buf;
	uint16_t base;
	explicit Asm65(uint16_t b) : base(b) {}
	uint16_t pc() const { return base + (uint16_t)buf.size(); }
	void b(uint8_t v) { buf.push_back(v); }
	void w(uint16_t v) { buf.push_back(v & 0xFF); buf.push_back(v >> 8); }
	void op(uint8_t o) { b(o); }
	void op_b(uint8_t o, uint8_t v) { b(o); b(v); }
	void op_w(uint8_t o, uint16_t v) { b(o); w(v); }
	void patch_rel(size_t pos, uint16_t target) {
		int diff = (int)target - (int)(base + pos + 1);
		buf[pos] = (uint8_t)(diff & 0xFF);
	}
};

// ============================================================================
// Suite 1: 65C02 CMOS ISA & Cycle Accuracy
// ============================================================================
static void test_suite1_65c02_isa(SimEnv &sim) {
	std::printf("=== Suite 1: 65C02 CMOS ISA ===\n");
	sim.reset_dut();

	Asm65 a(0x0400);

	// 1) INA ($1A), DEA ($3A), PHX ($DA), PLX ($FA), PHY ($5A), PLY ($7A)
	a.op_b(0xA9, 0x10); // LDA #$10
	a.op(0x1A);         // INA -> $11
	a.op(0x1A);         // INA -> $12
	a.op(0x3A);         // DEA -> $11
	a.op_w(0x8D, 0x0200); // STA $0200 (expect $11)

	a.op_b(0xA2, 0x55); // LDX #$55
	a.op_b(0xA0, 0xAA); // LDY #$AA
	a.op(0xDA);         // PHX
	a.op(0x5A);         // PHY
	a.op_b(0xA2, 0x00); // LDX #0
	a.op_b(0xA0, 0x00); // LDY #0
	a.op(0x7A);         // PLY -> $AA
	a.op(0xFA);         // PLX -> $55
	a.op_w(0x8E, 0x0201); // STX $0201 (expect $55)
	a.op_w(0x8C, 0x0202); // STY $0202 (expect $AA)

	// 2) STZ zp ($64), STZ zp,X ($74), STZ abs ($9C), STZ abs,X ($9E)
	a.op_b(0xA9, 0xFF);
	a.op_b(0x85, 0x10); // STA $10
	a.op_b(0x85, 0x13); // STA $13
	a.op_w(0x8D, 0x0203);
	a.op_w(0x8D, 0x0204);
	a.op_b(0x64, 0x10); // STZ $10
	a.op_b(0xA2, 0x03);
	a.op_b(0x74, 0x10); // STZ $10,X -> $13
	a.op_w(0x9C, 0x0203); // STZ $0203
	a.op_b(0xA2, 0x01);
	a.op_w(0x9E, 0x0203); // STZ $0203,X -> $0204
	a.op_b(0xA5, 0x10); a.op_w(0x8D, 0x0205); // expect $00
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x0206); // expect $00

	// 3) TSB ($04/$0C) and TRB ($14/$1C)
	a.op_b(0xA9, 0x5A); a.op_b(0x85, 0x20); // $20 = $5A
	a.op_b(0xA9, 0x0F);
	a.op_b(0x04, 0x20); // TSB $20 -> $5F, Z=0 (since $5A & $0F != 0)
	a.op(0x08); a.op(0x68); a.op_w(0x8D, 0x0207); // PHP; PLA; STA $0207 (Z=0)
	a.op_b(0xA5, 0x20); a.op_w(0x8D, 0x0208);     // expect $5F
	a.op_b(0xA9, 0xA0);
	a.op_b(0x14, 0x20); // TRB $20 -> $5F & ~$A0 = $5F, Z=1 ($5F & $A0 == 0)
	a.op(0x08); a.op(0x68); a.op_w(0x8D, 0x0209); // Z=1
	a.op_b(0xA9, 0x0F);
	a.op_w(0x1C, 0x0208); // TRB $0208 -> $5F & ~$0F = $50

	// 4) BIT #imm ($89) modifies ONLY Z, preserves N & V!
	a.op_b(0xA9, 0xC0); // N=1, V=0
	a.op_w(0x8D, 0x020A);
	a.op_w(0x2C, 0x020A); // BIT $020A -> sets N=1, V=1, Z=0
	a.op_b(0xA9, 0x01);   // N=0, Z=0, V still 1
	a.op_b(0x89, 0x00);   // BIT #$00 -> Z=1, N MUST stay 0, V MUST stay 1!
	a.op(0x08); a.op(0x68); a.op_w(0x8D, 0x020B); // expect N=0, V=1, Z=1 (bits 7,6,1 = 0,1,1)

	// 5) BRA ($80) forward & backward
	a.op_b(0x80, 0x02); // BRA +2 (skip next 2 bytes)
	a.op_b(0xA9, 0xEE); // skipped
	a.op_b(0xA9, 0x77);
	a.op_w(0x8D, 0x020C); // expect $77

	// 6) (zp) indirect addressing ($92 STA (zp), $B2 LDA (zp))
	a.op_b(0xA9, 0x0D); a.op_b(0x85, 0x30); // ptr = $020D
	a.op_b(0xA9, 0x02); a.op_b(0x85, 0x31);
	a.op_b(0xA9, 0x3C);
	a.op_b(0x92, 0x30); // STA ($30) -> $020D = $3C
	a.op_b(0xA9, 0x00);
	a.op_b(0xB2, 0x30); // LDA ($30) -> $3C
	a.op_w(0x8D, 0x020E); // expect $3C

	// 7) CMOS BCD ADC & SBC valid N/V/Z/C flags (D=1)
	a.op(0xF8);         // SED
	a.op(0x18);         // CLC
	a.op_b(0xA9, 0x45);
	a.op_b(0x69, 0x55); // 45 + 55 = 00, C=1, Z=1, N=0
	a.op_w(0x8D, 0x020F); // expect $00
	a.op(0x08); a.op(0x68); a.op_w(0x8D, 0x0210); // C=1, Z=1, N=0

	a.op(0x38);         // SEC
	a.op_b(0xA9, 0x00);
	a.op_b(0xE9, 0x01); // 00 - 01 = 99, C=0, N=1, Z=0
	a.op_w(0x8D, 0x0211); // expect $99
	a.op(0x08); a.op(0x68); a.op_w(0x8D, 0x0212); // C=0, N=1, Z=0
	a.op(0xD8);         // CLD

	// 8) CMOS unused NOPs ($03 1B, $02 2B, $44 2B, $DC 3B) do not hang
	a.op(0x03);
	a.op_b(0x02, 0x99);
	a.op_b(0x44, 0x88);
	a.op_w(0xDC, 0x1234);

	// 9) JMP (abs) across page boundary $05FF/$0600 (CMOS fix!)
	// Put target address at $05FF (lo) and $0600 (hi)
	a.op_w(0x6C, 0x05FF);

	uint16_t after_jmp_ind = a.pc();
	a.op_b(0xA9, 0xA5);
	a.op_w(0x8D, 0x0213); // expect $A5

	// 10) JMP (abs,X) ($7C)
	a.op_b(0xA2, 0x02);
	a.op_w(0x7C, 0x0610); // reads vector from $0612/$0613

	uint16_t after_jmp_absx = a.pc();
	a.op_b(0xA9, 0x5A);
	a.op_w(0x8D, 0x0214); // expect $5A

	// 11) BRK clears D=0 on CMOS 65C02
	a.op(0xF8);         // SED
	a.op(0x00); a.b(0x00); // BRK + sig

	// Done marker & spin loop
	a.op_b(0xA9, 0x42);
	a.op_w(0x8D, 0x021F);
	uint16_t spin = a.pc();
	a.op_w(0x4C, spin);

	// BRK/IRQ handler at $0700: stores P (expect D=0!) at $0215, then RTI
	Asm65 irq(0x0700);
	irq.op(0x08); irq.op(0x68); irq.op_w(0x8D, 0x0215); // PHP; PLA; STA $0215
	irq.op(0x40); // RTI

	// Upload code & vectors
	sim.sram_write_block(0x0400, a.buf.data(), a.buf.size());
	sim.sram_write_block(0x0700, irq.buf.data(), irq.buf.size());
	// JMP ($05FF) pointer across page boundary
	sim.sram_write_byte(0x05FF, after_jmp_ind & 0xFF);
	sim.sram_write_byte(0x0600, after_jmp_ind >> 8);
	// JMP ($0610,X) pointer at $0612/$0613
	sim.sram_write_byte(0x0612, after_jmp_absx & 0xFF);
	sim.sram_write_byte(0x0613, after_jmp_absx >> 8);
	// Reset vector ($7FFC/$7FFD -> $0400), IRQ/BRK vector ($7FFE/$7FFF -> $0700)
	uint8_t vecs[4] = {0x00, 0x04, 0x00, 0x07};
	sim.sram_write_block(0x7FFC, vecs, 4);

	sim.set_iop_run(true);
	sim.run_65c02_cycles(400);

	CHECK(sim.sram_read_byte(0x021F) == 0x42, "Suite1 finished marker (got %02X)", sim.sram_read_byte(0x021F));
	CHECK(sim.sram_read_byte(0x0200) == 0x11, "INA/DEA (got %02X)", sim.sram_read_byte(0x0200));
	CHECK(sim.sram_read_byte(0x0201) == 0x55, "PHX/PLX (got %02X)", sim.sram_read_byte(0x0201));
	CHECK(sim.sram_read_byte(0x0202) == 0xAA, "PHY/PLY (got %02X)", sim.sram_read_byte(0x0202));
	CHECK(sim.sram_read_byte(0x0203) == 0x00, "STZ abs (got %02X)", sim.sram_read_byte(0x0203));
	CHECK(sim.sram_read_byte(0x0204) == 0x00, "STZ abs,X (got %02X)", sim.sram_read_byte(0x0204));
	CHECK(sim.sram_read_byte(0x0205) == 0x00, "STZ zp (got %02X)", sim.sram_read_byte(0x0205));
	CHECK(sim.sram_read_byte(0x0206) == 0x00, "STZ zp,X (got %02X)", sim.sram_read_byte(0x0206));
	CHECK((sim.sram_read_byte(0x0207) & 0x02) == 0x00, "TSB Z=0 (P=%02X)", sim.sram_read_byte(0x0207));
	CHECK(sim.sram_read_byte(0x0208) == 0x50, "TSB then TRB abs (got %02X)", sim.sram_read_byte(0x0208));
	CHECK((sim.sram_read_byte(0x0209) & 0x02) == 0x02, "TRB Z=1 (P=%02X)", sim.sram_read_byte(0x0209));
	uint8_t bit_p = sim.sram_read_byte(0x020B);
	CHECK((bit_p & 0xC2) == 0x42, "BIT #imm preserves N=0,V=1 sets Z=1 (P=%02X)", bit_p);
	CHECK(sim.sram_read_byte(0x020C) == 0x77, "BRA (got %02X)", sim.sram_read_byte(0x020C));
	CHECK(sim.sram_read_byte(0x020E) == 0x3C, "(zp) STA/LDA (got %02X)", sim.sram_read_byte(0x020E));
	CHECK(sim.sram_read_byte(0x020F) == 0x00, "BCD ADC 45+55=00 (got %02X)", sim.sram_read_byte(0x020F));
	CHECK((sim.sram_read_byte(0x0210) & 0x83) == 0x03, "BCD ADC C=1,Z=1,N=0 (P=%02X)", sim.sram_read_byte(0x0210));
	CHECK(sim.sram_read_byte(0x0211) == 0x99, "BCD SBC 00-01=99 (got %02X)", sim.sram_read_byte(0x0211));
	CHECK((sim.sram_read_byte(0x0212) & 0x83) == 0x80, "BCD SBC C=0,N=1,Z=0 (P=%02X)", sim.sram_read_byte(0x0212));
	CHECK(sim.sram_read_byte(0x0213) == 0xA5, "JMP ($05FF) page-wrap fix (got %02X)", sim.sram_read_byte(0x0213));
	CHECK(sim.sram_read_byte(0x0214) == 0x5A, "JMP (abs,X) (got %02X)", sim.sram_read_byte(0x0214));
	CHECK((sim.sram_read_byte(0x0215) & 0x08) == 0x00, "BRK clears D=0 (P=%02X)", sim.sram_read_byte(0x0215));
}

// ============================================================================
// Suite 2: Odd-Word +$01 iopRamAddr, Full 32 KB InitIOPMgr RAM Test, ErrSccIop Stub
// ============================================================================
static void test_suite2_ram_and_errscciop(SimEnv &sim) {
	std::printf("=== Suite 2: 32 KB RAM Test & ErrSccIop 18-byte Stub ===\n");
	sim.reset_dut();

	// Verify reset state: BYPASS=1, iopRun=0, iopSCCWrReq=1 (inactive)
	uint8_t stat = 0;
	sim.host_read(0x04, stat);
	CHECK((stat & 0x07) == 0x01, "Reset iopStatCtl BYPASS=1,RUN=0 (got %02X)", stat);
	CHECK((stat & 0x80) == 0x80, "Reset iopSCCWrReq=1 inactive (got %02X)", stat);

	// Odd-word write to +$01 / +$02 -> verify readback from +$00 / +$02
	sim.host_set_ram_addr_odd_word(0x5A3C);
	uint8_t rh = 0, rl = 0;
	sim.host_read(0x00, rh);
	sim.host_read(0x02, rl);
	CHECK(rh == 0x5A && rl == 0x3C, "Odd-word +$01 iopRamAddr (got %02X%02X)", rh, rl);

	// Full 32 KB SRAM write & verify with iopIncEnable=1 (InitIOPMgr style)
	sim.host_write(0x04, 0x02); // iopIncEnable=1
	sim.host_set_ram_addr_odd_word(0x0000);
	for (uint32_t i = 0; i < 32768; i++) {
		uint8_t pat = (uint8_t)((i ^ (i >> 8) ^ 0xA5) & 0xFF);
		sim.host_write(0x08, pat);
	}
	// Verify wraparound back to 0x0000
	sim.host_read(0x00, rh);
	sim.host_read(0x02, rl);
	CHECK(rh == 0x00 && rl == 0x00, "32 KB auto-inc wrap to 0000 (got %02X%02X)", rh, rl);

	int mismatches = 0;
	for (uint32_t i = 0; i < 32768; i++) {
		uint8_t got = 0;
		sim.host_read(0x08, got);
		uint8_t exp = (uint8_t)((i ^ (i >> 8) ^ 0xA5) & 0xFF);
		if (got != exp) mismatches++;
	}
	CHECK(mismatches == 0, "Full 32 KB SRAM verify (%d mismatches)", mismatches);

	// Upload 18-byte ErrSccIop stub at $7FEE..$7FFF (exits bypass + raises int0)
	// $7FEE: STZ $F030 (3B), LDA #$04 (2B), STA $F035 (3B), BRA -2 (2B), pad (4B), vecs (4B) = 18B
	uint8_t stub[18] = {
		0x9C, 0x30, 0xF0,       // $7FEE: STZ $F030 (clear BYPASS)
		0xA9, 0x04,             // $7FF1: LDA #$04
		0x8D, 0x35, 0xF0,       // $7FF3: STA $F035 (set int0_active)
		0x80, 0xFE,             // $7FF6: BRA $7FF6 (spin)
		0xEA, 0xEA, 0xEA, 0xEA, // $7FF8..$7FFB: pad
		0xEE, 0x7F,             // $7FFC/$7FFD: RESET -> $7FEE (aliases $FFFC/$FFFD)
		0xEE, 0x7F              // $7FFE/$7FFF: IRQ
	};
	sim.sram_write_block(0x7FEE, stub, 18);
	sim.set_iop_run(true);
	sim.run_65c02_cycles(40);

	sim.host_read(0x04, stat);
	CHECK((stat & 0x01) == 0x00, "ErrSccIop cleared BYPASS (stat=%02X)", stat);
	CHECK((stat & 0x10) == 0x10, "ErrSccIop set int0_active (stat=%02X)", stat);
	CHECK(sim.top.host_irq == 1, "host_irq asserted on int0_active");

	// Clear int0_active via W1C
	sim.host_write(0x04, 0x14); // bit4=W1C int0, bit2=keep iopRun=1
	sim.host_read(0x04, stat);
	CHECK((stat & 0x10) == 0x00, "iopStatCtl W1C cleared int0_active (stat=%02X)", stat);
	CHECK(sim.top.host_irq == 0, "host_irq deasserted after W1C");
}

// ============================================================================
// Suite 3: Bypass vs Enhanced (/BERR), Timer + $F034 Vector, Chained DMA, $F035 W1S
// ============================================================================
static void test_suite3_bypass_timer_dma_irq(SimEnv &sim) {
	std::printf("=== Suite 3: Bypass/BERR, Timer, Chained DMA, W1S/W1C IRQs ===\n");
	sim.reset_dut();

	// 1) Bypass mode: 68030 read/write +$20..+$3E succeeds; bit 0 RO to 68030
	sim.host_write(0x04, 0x00); // attempt to clear bit 0 -> must be ignored
	uint8_t stat = 0;
	sim.host_read(0x04, stat);
	CHECK((stat & 0x01) == 0x01, "BYPASS bit 0 RO to 68030 (stat=%02X)", stat);

	bool ok = sim.host_write(0x26, 0xA7); // periph_addr = (0x26>>1)&0xF = 3
	CHECK(ok, "Bypass write +$26 succeeded without /BERR");
	uint8_t rd = 0;
	ok = sim.host_read(0x26, rd);
	CHECK(ok && rd == 0xA7, "Bypass read +$26 returned 0xA7 (ok=%d got=%02X)", ok, rd);

	// Check bypass IRQ and active-low iopSCCWrReq
	sim.top.periph_irq = 1;
	sim.top.periph_dreq1 = 1;
	sim.tick();
	sim.host_read(0x04, stat);
	CHECK((stat & 0x40) == 0x40 && sim.top.host_irq == 1, "Bypass periph_irq -> bit6 & host_irq");
	CHECK((stat & 0x80) == 0x00, "periph_dreq1=1 -> iopSCCWrReq=0 active-low (stat=%02X)", stat);
	sim.top.periph_irq = 0;
	sim.top.periph_dreq1 = 0;
	sim.tick();

	// 2) Enhanced mode: 65C02 clears BYPASS, tests timer, host IRQ, 2-ch chained DMA, $F035 W1S
	Asm65 p(0x0400);
	p.op_w(0x9C, 0xF030); // STZ $F030 -> BYPASS=0
	p.op_b(0xA9, 0x22); p.op_w(0x8D, 0xF031); // IOControlReg = $22 (fast DMA)
	p.op_b(0xA9, 0x36); p.op_w(0x8D, 0xF033); // IntMask = TMR(5)|HST(4)|DMA2(2)|DMA1(1)
	p.op_w(0x9C, 0x0200); // IRQ log index = 0

	// Test $F035 W1S: set int0 ($04), write $00 (must NOT clear), set int1 ($08)
	p.op_b(0xA9, 0x04); p.op_w(0x8D, 0xF035);
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF035);
	p.op_w(0xAD, 0xF035); p.op_w(0x8D, 0x0220); // expect $04
	p.op_b(0xA9, 0x08); p.op_w(0x8D, 0xF035);
	p.op_w(0xAD, 0xF035); p.op_w(0x8D, 0x0221); // expect $0C

	// Start 16-bit one-shot timer = 20 ticks ($0014)
	p.op_b(0xA9, 0x14); p.op_w(0x8D, 0xF010);
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF011);

	// Setup DMA2 (SRAM $0300 -> Periph reg 5, 8 bytes, DEN2ON1=1, en=0)
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF029); // addrL
	p.op_b(0xA9, 0x03); p.op_w(0x8D, 0xF02A); // addrH
	p.op_b(0xA9, 0x08); p.op_w(0x8D, 0xF02B); // cntL
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF02C); // cntH
	p.op_b(0xA9, 0x58); p.op_w(0x8D, 0xF028); // ioa=5, chain=1 (DEN2ON1), dir=0 (SRAM->P), en=0

	// Setup DMA1 (Periph reg 3 -> SRAM $0300, 8 bytes, en=1)
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF021);
	p.op_b(0xA9, 0x03); p.op_w(0x8D, 0xF022);
	p.op_b(0xA9, 0x08); p.op_w(0x8D, 0xF023);
	p.op_b(0xA9, 0x00); p.op_w(0x8D, 0xF024);
	p.op_b(0xA9, 0x35); p.op_w(0x8D, 0xF020); // ioa=3, chain=0, dir=1 (P->SRAM), en=1

	p.op(0x58); // CLI
	uint16_t idle = p.pc();
	p.op_w(0x4C, idle);

	// IRQ handler at $0500: reads $F034, logs to $0210[idx++], clears via W1C, RTI
	Asm65 isr(0x0500);
	isr.op(0x48); isr.op(0xDA); // PHA; PHX
	isr.op_w(0xAD, 0xF034);     // LDA $F034
	isr.op_w(0xAE, 0x0200);     // LDX $0200
	isr.op_w(0x9D, 0x0210);     // STA $0210,X
	isr.op(0xE8);               // INX
	isr.op_w(0x8E, 0x0200);     // STX $0200
	isr.op_w(0x8D, 0xF034);     // STA $F034 (W1C)
	isr.op(0xFA); isr.op(0x68); // PLX; PLA
	isr.op(0x40);               // RTI

	sim.sram_write_block(0x0400, p.buf.data(), p.buf.size());
	sim.sram_write_block(0x0500, isr.buf.data(), isr.buf.size());
	uint8_t vecs[4] = {0x00, 0x04, 0x00, 0x05};
	sim.sram_write_block(0x7FFC, vecs, 4);

	// Prepare 8-byte DMA RX stream
	sim.dma_rx_fifo = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
	sim.dma_rx_idx = 0;
	sim.dma_tx_log.clear();
	sim.dma_mode = true;

	sim.set_iop_run(true);
	sim.run_65c02_cycles(150);

	// Trigger host->IOP interrupt (iopGenInterrupt bit 3)
	sim.host_write(0x04, 0x0C); // bit3=iopGenInterrupt, bit2=iopRun
	sim.run_65c02_cycles(60);

	// Verify /BERR on bypass window when BYPASS=0
	ok = sim.host_read(0x26, rd);
	CHECK(!ok, "Enhanced mode +$26 read asserts /BERR");
	ok = sim.host_write(0x26, 0x55);
	CHECK(!ok, "Enhanced mode +$26 write asserts /BERR");

	// Verify $F035 W1S
	CHECK(sim.sram_read_byte(0x0220) == 0x04, "$F035 W1S: write 0 did not clear int0 (got %02X)", sim.sram_read_byte(0x0220));
	CHECK(sim.sram_read_byte(0x0221) == 0x0C, "$F035 W1S: set int1 kept int0 (got %02X)", sim.sram_read_byte(0x0221));

	// Verify 68030 W1C clears int0 and int1 independently
	sim.host_write(0x04, 0x14); // clear int0 only
	sim.host_read(0x04, stat);
	CHECK((stat & 0x30) == 0x20 && sim.top.host_irq == 1, "W1C int0 leaves int1 active (stat=%02X)", stat);
	sim.host_write(0x04, 0x24); // clear int1
	sim.host_read(0x04, stat);
	CHECK((stat & 0x30) == 0x00 && sim.top.host_irq == 0, "W1C int1 clears host_irq (stat=%02X)", stat);

	// Verify 2-channel chained DMA transferred all 8 bytes into SRAM and back to Periph reg 5!
	bool dma_sram_ok = true;
	for (int i = 0; i < 8; i++) {
		if (sim.sram_read_byte(0x0300 + i) != sim.dma_rx_fifo[i]) dma_sram_ok = false;
	}
	CHECK(dma_sram_ok, "DMA1 Periph->SRAM transferred 8 bytes");
	CHECK(sim.dma_tx_log == sim.dma_rx_fifo, "DMA2 chained (DEN2ON1) SRAM->Periph transferred 8 bytes (got %zu bytes)", sim.dma_tx_log.size());

	// Verify $F034 IRQ log saw all 4 sources (TMR=0x20, HST=0x10, DMA1=0x02, DMA2=0x04) and all even!
	uint8_t irq_cnt = sim.sram_read_byte(0x0200);
	uint8_t seen_mask = 0;
	bool all_even = true;
	for (int i = 0; i < irq_cnt && i < 16; i++) {
		uint8_t v = sim.sram_read_byte(0x0210 + i);
		seen_mask |= v;
		if (v & 0xC1) all_even = false;
	}
	CHECK(all_even, "All $F034 vectors valid even jump-table offsets");
	CHECK((seen_mask & 0x36) == 0x36, "Saw TMR|HST|DMA2|DMA1 IRQs (mask=%02X, cnt=%d)", seen_mask, irq_cnt);
}

// ============================================================================
// Suite 4: $F032 GPOUT0 Readback + Full 65C02 Bit-Banged ADB Handshake & SRQ
// ============================================================================
static void test_suite4_adb_bitbang(SimEnv &sim) {
	std::printf("=== Suite 4: GPOUT0 Readback & 65C02 Bit-Banged ADB ===\n");
	sim.reset_dut();

	// Zero-page variables for 65C02 ADB driver:
	// $10: cmd byte, $11: tmp/bitcnt, $12: srq_flag, $13: resp_ok
	// $14: rx_hi, $15: rx_lo, $16: tx_hi, $17: tx_lo, $18: low_cnt, $19: high_cnt
	Asm65 a(0x0400);

	// Subroutines at fixed addresses:
	// delay_x ($0400): X*5 cycles + overhead
	uint16_t fn_delay_x = a.pc();
	a.op(0xCA);         // DEX (2)
	a.op_b(0xD0, 0xFD); // BNE -3 (3)
	a.op(0x60);         // RTS (6)

	// send_bit ($0404): Carry = bit to send
	uint16_t fn_send_bit = a.pc();
	a.op_b(0xB0, 0x00); size_t br_send1 = a.buf.size() - 1; // BCS send1
	// bit 0: 65 us low, 35 us high
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 23);   a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 12);   a.op_w(0x20, fn_delay_x);
	a.op(0x60);
	// bit 1: 35 us low, 65 us high
	a.patch_rel(br_send1, a.pc());
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 12);   a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 23);   a.op_w(0x20, fn_delay_x);
	a.op(0x60);

	// send_byte ($10 -> 8 bits MSB first)
	uint16_t fn_send_byte = a.pc();
	a.op_b(0xA0, 0x08); // LDY #8
	uint16_t sb_loop = a.pc();
	a.op_b(0x06, 0x10); // ASL $10
	a.op_w(0x20, fn_send_bit);
	a.op(0x88);         // DEY
	a.op_b(0xD0, (uint8_t)((int)sb_loop - (int)(a.pc() + 2)));
	a.op(0x60);

	// send_cmd (A = cmd byte; outputs $12 = srq_flag)
	uint16_t fn_send_cmd = a.pc();
	a.op_b(0x85, 0x10); // STA $10
	a.op_b(0x64, 0x12); // STZ $12
	// Attention: ~800 us low (Y=12 * X=25)
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA0, 12);
	uint16_t attn_l = a.pc();
	a.op_b(0xA2, 25); a.op_w(0x20, fn_delay_x);
	a.op(0x88);
	a.op_b(0xD0, (uint8_t)((int)attn_l - (int)(a.pc() + 2)));
	// Sync: ~70 us high
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 24); a.op_w(0x20, fn_delay_x);
	// 8 command bits
	a.op_w(0x20, fn_send_byte);
	// Stop bit: ~70 us low, then release
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 24); a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	// Sample bus after ~20 us to detect SRQ (GPIN0 = bit 2 == 0)
	a.op_b(0xA2, 7); a.op_w(0x20, fn_delay_x);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xD0, 0x00); size_t br_no_srq = a.buf.size() - 1;
	a.op_b(0xA9, 0x01); a.op_b(0x85, 0x12); // $12 = 1 (SRQ detected)
	// Wait until bus returns high (SRQ ends)
	uint16_t wait_hi = a.pc();
	a.patch_rel(br_no_srq, wait_hi);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)wait_hi - (int)(a.pc() + 2)));
	a.op(0x60);

	// recv_2bytes: waits for Start bit + receives 16 bits into $14/$15, sets $13=1 (or 0 on timeout)
	uint16_t fn_recv_2bytes = a.pc();
	a.op_b(0x64, 0x13); // STZ $13
	// Wait for Start bit falling edge (up to ~550 us: 100 iterations of 11 cycles)
	a.op_b(0xA2, 100);
	uint16_t w_start_lo = a.pc();
	a.op_w(0xAD, 0xF032); // 4
	a.op_b(0x29, 0x04);   // 2
	a.op_b(0xF0, 0x00); size_t br_got_start = a.buf.size() - 1;
	a.op(0xCA);           // DEX
	a.op_b(0xD0, (uint8_t)((int)w_start_lo - (int)(a.pc() + 2)));
	a.op(0x60);           // timeout -> $13 = 0
	// got_start: wait for Start bit rising edge
	uint16_t w_start_hi = a.pc();
	a.patch_rel(br_got_start, w_start_hi);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)w_start_hi - (int)(a.pc() + 2)));

	// Receive 16 bits
	a.op_b(0xA0, 16);
	uint16_t rx_loop = a.pc();
	// Wait falling edge
	uint16_t w_fall = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xD0, (uint8_t)((int)w_fall - (int)(a.pc() + 2)));
	// Measure low duration in X
	a.op_b(0xA2, 0);
	uint16_t m_lo = a.pc();
	a.op(0xE8);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)m_lo - (int)(a.pc() + 2)));
	a.op_b(0x86, 0x18); // STX $18 (low_cnt)
	// Measure high duration in X
	a.op_b(0xA2, 0);
	uint16_t m_hi = a.pc();
	a.op(0xE8);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xD0, (uint8_t)((int)m_hi - (int)(a.pc() + 2)));
	// Bit = 1 if low_cnt < high_cnt (i.e. X > $18 -> CPX $18 sets C if X >= $18)
	a.op_b(0xE4, 0x18); // CPX $18 -> C = (high_cnt >= low_cnt)
	a.op_b(0x26, 0x15); // ROL $15 (lo)
	a.op_b(0x26, 0x14); // ROL $14 (hi)
	a.op(0x88);         // DEY
	a.op_b(0xD0, (uint8_t)((int)rx_loop - (int)(a.pc() + 2)));
	// Wait Stop bit rising edge
	uint16_t w_stop_hi = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)w_stop_hi - (int)(a.pc() + 2)));
	a.op_b(0xA9, 0x01); a.op_b(0x85, 0x13); // $13 = 1
	a.op(0x60);

	// send_listen_2bytes ($16/$17): waits Tlt (~200 us), sends Start '1' + 16 bits + Stop '0'
	uint16_t fn_send_listen = a.pc();
	a.op_b(0xA2, 75); a.op_w(0x20, fn_delay_x); // ~200 us Tlt
	a.op(0x38); a.op_w(0x20, fn_send_bit);      // Start bit '1'
	a.op_b(0xA5, 0x16); a.op_b(0x85, 0x10); a.op_w(0x20, fn_send_byte);
	a.op_b(0xA5, 0x17); a.op_b(0x85, 0x10); a.op_w(0x20, fn_send_byte);
	// Stop bit: ~70 us low then release
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 24); a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	a.op(0x60);

	// Main program entry
	uint16_t main_pc = a.pc();
	a.op_w(0x9C, 0xF030); // Exit bypass

	// 1) CheckForAltADB: write $02 to $F032, read back bit 1 (GPOUT0), then clear
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_w(0xAD, 0xF032); a.op_w(0x8D, 0x0200); // expect bit 1 == 1, bit 2 (GPIN0) == 0
	a.op_w(0x9C, 0xF032);
	a.op_w(0xAD, 0xF032); a.op_w(0x8D, 0x0201); // expect bit 1 == 0, bit 2 (GPIN0) == 1

	// 2) ADB Reset pulse (~3.0 ms low: Y=46 * X=25)
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA0, 46);
	uint16_t rst_l = a.pc();
	a.op_b(0xA2, 25); a.op_w(0x20, fn_delay_x);
	a.op(0x88);
	a.op_b(0xD0, (uint8_t)((int)rst_l - (int)(a.pc() + 2)));
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 50); a.op_w(0x20, fn_delay_x); // settle

	// 3) Talk Reg 3 to Keyboard ($2F) -> store ok, hi, lo at $0202..$0204
	a.op_b(0xA9, 0x2F); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x0202);
	a.op_b(0xA5, 0x14); a.op_w(0x8D, 0x0203);
	a.op_b(0xA5, 0x15); a.op_w(0x8D, 0x0204);

	// 4) Talk Reg 3 to Mouse ($3F) -> store ok, hi, lo at $0205..$0207
	a.op_b(0xA9, 0x3F); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x0205);
	a.op_b(0xA5, 0x14); a.op_w(0x8D, 0x0206);
	a.op_b(0xA5, 0x15); a.op_w(0x8D, 0x0207);

	// 5) Listen Reg 3 to Keyboard ($2B): relocate to addr $8 (data = $28FE: SRQ=1, addr=8, handler=$FE)
	a.op_b(0xA9, 0x28); a.op_b(0x85, 0x16);
	a.op_b(0xA9, 0xFE); a.op_b(0x85, 0x17);
	a.op_b(0xA9, 0x2B); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_send_listen);
	a.op_b(0xA2, 50); a.op_w(0x20, fn_delay_x);

	// Verify Keyboard now responds at $8F (and NOT at $2F!)
	a.op_b(0xA9, 0x8F); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x0208); // expect 1
	a.op_b(0xA5, 0x15); a.op_w(0x8D, 0x0209); // expect handler $02

	a.op_b(0xA9, 0x2F); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x020A); // expect 0 (relocated!)

	// Signal Phase 1 complete ($021E = $01), wait for host to inject PS/2 events ($021D != 0)
	a.op_b(0xA9, 0x01); a.op_w(0x8D, 0x021E);
	uint16_t wait_inj = a.pc();
	a.op_w(0xAD, 0x021D);
	a.op_b(0xF0, (uint8_t)((int)wait_inj - (int)(a.pc() + 2)));

	// 6) Talk Reg 0 to Keyboard at $8 ($8C): expect SRQ=1 (from Mouse $3!) AND keycodes $00, $80!
	a.op_b(0xA9, 0x8C); a.op_w(0x20, fn_send_cmd);
	a.op_b(0xA5, 0x12); a.op_w(0x8D, 0x020B); // srq_flag (expect 1!)
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x020C); // ok (expect 1)
	a.op_b(0xA5, 0x14); a.op_w(0x8D, 0x020D); // key0 (expect $00 = 'A' down)
	a.op_b(0xA5, 0x15); a.op_w(0x8D, 0x020E); // key1 (expect $80 = 'A' up)

	// 7) Talk Reg 0 to Mouse at $3 ($3C): expect SRQ=0 AND {~btn_l, dy=-5} = $7B, {1, dx=+12} = $8C
	a.op_b(0xA9, 0x3C); a.op_w(0x20, fn_send_cmd);
	a.op_b(0xA5, 0x12); a.op_w(0x8D, 0x020F); // srq_flag (expect 0)
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA5, 0x13); a.op_w(0x8D, 0x0210); // ok (expect 1)
	a.op_b(0xA5, 0x14); a.op_w(0x8D, 0x0211); // byte0 (expect $7B)
	a.op_b(0xA5, 0x15); a.op_w(0x8D, 0x0212); // byte1 (expect $8C)

	// Done marker ($021F = $AA)
	a.op_b(0xA9, 0xAA); a.op_w(0x8D, 0x021F);
	uint16_t done_spin = a.pc();
	a.op_w(0x4C, done_spin);

	sim.sram_write_block(0x0400, a.buf.data(), a.buf.size());
	sim.sram_write_byte(0x021D, 0x00);
	sim.sram_write_byte(0x021E, 0x00);
	sim.sram_write_byte(0x021F, 0x00);
	uint8_t vecs[4] = {(uint8_t)(main_pc & 0xFF), (uint8_t)(main_pc >> 8), 0x00, 0x04};
	sim.sram_write_block(0x7FFC, vecs, 4);

	sim.set_iop_run(true);

	// Wait for Phase 1 (~18 ms of 1.9584 MHz time)
	for (int i = 0; i < 60 && sim.sram_read_byte(0x021E) == 0; i++)
		sim.run_65c02_cycles(1000);
	CHECK(sim.sram_read_byte(0x021E) == 0x01, "ADB Phase 1 reached");

	// Inject PS/2 'A' press (0x1C) + release (0x1C) and mouse (btn_l=1, dx=+12, dy=+5 up -> ADB -5)
	sim.inject_ps2_key(true,  false, 0x1C);
	sim.inject_ps2_key(false, false, 0x1C);
	sim.inject_ps2_mouse(true, 12, 5);
	sim.sram_write_byte(0x021D, 0x01);

	for (int i = 0; i < 40 && sim.sram_read_byte(0x021F) == 0; i++)
		sim.run_65c02_cycles(1000);

	CHECK(sim.sram_read_byte(0x021F) == 0xAA, "ADB Phase 2 finished");
	CHECK((sim.sram_read_byte(0x0200) & 0x06) == 0x02, "$F032 GPOUT0=1 readback & GPIN0=0 (got %02X)", sim.sram_read_byte(0x0200));
	CHECK((sim.sram_read_byte(0x0201) & 0x06) == 0x04, "$F032 GPOUT0=0 readback & GPIN0=1 (got %02X)", sim.sram_read_byte(0x0201));
	CHECK(sim.sram_read_byte(0x0202) == 0x01 && sim.sram_read_byte(0x0204) == 0x02,
	      "ADB Kbd $2 Talk3 handler=$02 (ok=%d h=%02X)", sim.sram_read_byte(0x0202), sim.sram_read_byte(0x0204));
	CHECK(sim.sram_read_byte(0x0205) == 0x01 && sim.sram_read_byte(0x0207) == 0x01,
	      "ADB Mouse $3 Talk3 handler=$01 (ok=%d h=%02X)", sim.sram_read_byte(0x0205), sim.sram_read_byte(0x0207));
	CHECK(sim.sram_read_byte(0x0208) == 0x01 && sim.sram_read_byte(0x0209) == 0x02,
	      "ADB Kbd relocated to $8 via Listen3 (ok=%d h=%02X)", sim.sram_read_byte(0x0208), sim.sram_read_byte(0x0209));
	CHECK(sim.sram_read_byte(0x020A) == 0x00, "ADB Kbd no longer answers at $2 (ok=%d)", sim.sram_read_byte(0x020A));
	CHECK(sim.sram_read_byte(0x020B) == 0x01, "ADB SRQ detected from Mouse during Kbd Talk0 (srq=%d)", sim.sram_read_byte(0x020B));
	CHECK(sim.sram_read_byte(0x020C) == 0x01 &&
	      sim.sram_read_byte(0x020D) == 0x00 &&
	      sim.sram_read_byte(0x020E) == 0x80,
	      "ADB Kbd Talk0 'A' down/up = $00/$80 (ok=%d %02X %02X)",
	      sim.sram_read_byte(0x020C), sim.sram_read_byte(0x020D), sim.sram_read_byte(0x020E));
	CHECK(sim.sram_read_byte(0x020F) == 0x00, "ADB SRQ cleared during Mouse Talk0 (srq=%d)", sim.sram_read_byte(0x020F));
	CHECK(sim.sram_read_byte(0x0210) == 0x01 &&
	      sim.sram_read_byte(0x0211) == 0x7B &&
	      sim.sram_read_byte(0x0212) == 0x8C,
	      "ADB Mouse Talk0 btn=down,dy=-5,dx=+12 = $7B/$8C (ok=%d %02X %02X)",
	      sim.sram_read_byte(0x0210), sim.sram_read_byte(0x0211), sim.sram_read_byte(0x0212));
}

// ============================================================================
// Suite 5: Ordered ADB Mouse Segment Queue (Multi-Packet Drain + Double-Click)
// ============================================================================
static void test_suite5_adb_mouse_queue(SimEnv &sim) {
	std::printf("=== Suite 5: Ordered ADB Mouse Segment Queue ===\n");
	sim.reset_dut();

	Asm65 a(0x0400);

	uint16_t fn_delay_x = a.pc();
	a.op(0xCA);
	a.op_b(0xD0, 0xFD);
	a.op(0x60);

	uint16_t fn_send_bit = a.pc();
	a.op_b(0xB0, 0x00); size_t br_send1 = a.buf.size() - 1;
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 23);   a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 12);   a.op_w(0x20, fn_delay_x);
	a.op(0x60);
	a.patch_rel(br_send1, a.pc());
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 12);   a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 23);   a.op_w(0x20, fn_delay_x);
	a.op(0x60);

	uint16_t fn_send_byte = a.pc();
	a.op_b(0xA0, 0x08);
	uint16_t sb_loop = a.pc();
	a.op_b(0x06, 0x10);
	a.op_w(0x20, fn_send_bit);
	a.op(0x88);
	a.op_b(0xD0, (uint8_t)((int)sb_loop - (int)(a.pc() + 2)));
	a.op(0x60);

	uint16_t fn_send_cmd = a.pc();
	a.op_b(0x85, 0x10);
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA0, 12);
	uint16_t attn_l = a.pc();
	a.op_b(0xA2, 25); a.op_w(0x20, fn_delay_x);
	a.op(0x88);
	a.op_b(0xD0, (uint8_t)((int)attn_l - (int)(a.pc() + 2)));
	a.op_w(0x9C, 0xF032);
	a.op_b(0xA2, 24); a.op_w(0x20, fn_delay_x);
	a.op_w(0x20, fn_send_byte);
	a.op_b(0xA9, 0x02); a.op_w(0x8D, 0xF032);
	a.op_b(0xA2, 24); a.op_w(0x20, fn_delay_x);
	a.op_w(0x9C, 0xF032);
	uint16_t wait_hi = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)wait_hi - (int)(a.pc() + 2)));
	a.op(0x60);

	uint16_t fn_recv_2bytes = a.pc();
	a.op_b(0x64, 0x13);
	a.op_b(0xA2, 100);
	uint16_t w_start_lo = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, 0x00); size_t br_got_start = a.buf.size() - 1;
	a.op(0xCA);
	a.op_b(0xD0, (uint8_t)((int)w_start_lo - (int)(a.pc() + 2)));
	a.op(0x60);
	uint16_t w_start_hi = a.pc();
	a.patch_rel(br_got_start, w_start_hi);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)w_start_hi - (int)(a.pc() + 2)));
	a.op_b(0xA0, 16);
	uint16_t rx_loop = a.pc();
	uint16_t w_fall = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xD0, (uint8_t)((int)w_fall - (int)(a.pc() + 2)));
	a.op_b(0xA2, 0);
	uint16_t m_lo = a.pc();
	a.op(0xE8);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)m_lo - (int)(a.pc() + 2)));
	a.op_b(0x86, 0x18);
	a.op_b(0xA2, 0);
	uint16_t m_hi = a.pc();
	a.op(0xE8);
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xD0, (uint8_t)((int)m_hi - (int)(a.pc() + 2)));
	a.op_b(0xE4, 0x18);
	a.op_b(0x26, 0x15);
	a.op_b(0x26, 0x14);
	a.op(0x88);
	a.op_b(0xD0, (uint8_t)((int)rx_loop - (int)(a.pc() + 2)));
	uint16_t w_stop_hi = a.pc();
	a.op_w(0xAD, 0xF032);
	a.op_b(0x29, 0x04);
	a.op_b(0xF0, (uint8_t)((int)w_stop_hi - (int)(a.pc() + 2)));
	a.op_b(0xA9, 0x01); a.op_b(0x85, 0x13);
	a.op(0x60);

	uint16_t main_pc = a.pc();
	a.op_w(0x9C, 0xF030);
	// Signal ready ($023E = 1) and wait for burst injection ($023D != 0)
	a.op_b(0xA9, 0x01); a.op_w(0x8D, 0x023E);
	uint16_t wait_inj = a.pc();
	a.op_w(0xAD, 0x023D);
	a.op_b(0xF0, (uint8_t)((int)wait_inj - (int)(a.pc() + 2)));

	// Poll Mouse Talk 0 ($3C) 8 times, storing {ok, hi, lo} at $0240 + 3*i
	a.op_b(0x64, 0x1A); // idx = 0
	a.op_b(0xA9, 0x08); a.op_b(0x85, 0x1B); // polls_left = 8
	uint16_t poll_loop = a.pc();
	a.op_b(0xA9, 0x3C); a.op_w(0x20, fn_send_cmd);
	a.op_w(0x20, fn_recv_2bytes);
	a.op_b(0xA6, 0x1A);
	a.op_b(0xA5, 0x13); a.op_w(0x9D, 0x0240); a.op(0xE8);
	a.op_b(0xA5, 0x14); a.op_w(0x9D, 0x0240); a.op(0xE8);
	a.op_b(0xA5, 0x15); a.op_w(0x9D, 0x0240); a.op(0xE8);
	a.op_b(0x86, 0x1A);
	a.op_b(0xA2, 40); a.op_w(0x20, fn_delay_x);
	a.op_b(0xC6, 0x1B);
	a.op_b(0xD0, (uint8_t)((int)poll_loop - (int)(a.pc() + 2)));

	a.op_b(0xA9, 0x55); a.op_w(0x8D, 0x023F);
	uint16_t done_spin = a.pc();
	a.op_w(0x4C, done_spin);

	sim.sram_write_block(0x0400, a.buf.data(), a.buf.size());
	sim.sram_write_byte(0x023D, 0x00);
	sim.sram_write_byte(0x023E, 0x00);
	sim.sram_write_byte(0x023F, 0x00);
	uint8_t vecs[4] = {(uint8_t)(main_pc & 0xFF), (uint8_t)(main_pc >> 8), 0x00, 0x04};
	sim.sram_write_block(0x7FFC, vecs, 4);

	sim.set_iop_run(true);
	for (int i = 0; i < 20 && sim.sram_read_byte(0x023E) == 0; i++)
		sim.run_65c02_cycles(500);
	CHECK(sim.sram_read_byte(0x023E) == 0x01, "Suite 5 ready for mouse burst");

	// Inject coalesced >63 motion, double-click (down/up/down/up), and trailing motion before any poll
	sim.inject_ps2_mouse(false, 60, 50);
	sim.inject_ps2_mouse(false, 40, 40);
	sim.inject_ps2_mouse(true,   0,  0);
	sim.inject_ps2_mouse(false,  0,  0);
	sim.inject_ps2_mouse(true,   0,  0);
	sim.inject_ps2_mouse(false,  0,  0);
	sim.inject_ps2_mouse(false, -25, -10);
	sim.sram_write_byte(0x023D, 0x01);

	for (int i = 0; i < 120 && sim.sram_read_byte(0x023F) == 0; i++)
		sim.run_65c02_cycles(1000);
	CHECK(sim.sram_read_byte(0x023F) == 0x55, "Suite 5 completed 8 Talk0 polls");

	const uint8_t exp[7][3] = {
		{1, 0xC0, 0xBF}, // Poll 0: btn=up, dy=-64, dx=+63
		{1, 0xE6, 0xA5}, // Poll 1: btn=up, dy=-26, dx=+37 (pre-click motion fully drained)
		{1, 0x00, 0x80}, // Poll 2: 1st press (btn=down, dy=0, dx=0)
		{1, 0x80, 0x80}, // Poll 3: 1st release (btn=up, dy=0, dx=0)
		{1, 0x00, 0x80}, // Poll 4: 2nd press (btn=down, dy=0, dx=0)
		{1, 0x80, 0x80}, // Poll 5: 2nd release (btn=up, dy=0, dx=0)
		{1, 0x8A, 0xE7}, // Poll 6: trailing motion separate from release (btn=up, dy=+10, dx=-25)
	};
	for (int i = 0; i < 7; i++) {
		uint8_t ok = sim.sram_read_byte(0x0240 + 3 * i + 0);
		uint8_t hi = sim.sram_read_byte(0x0240 + 3 * i + 1);
		uint8_t lo = sim.sram_read_byte(0x0240 + 3 * i + 2);
		CHECK(ok == exp[i][0] && hi == exp[i][1] && lo == exp[i][2],
		      "Mouse queue poll %d: got ok=%d %02X/%02X exp ok=%d %02X/%02X",
		      i, ok, hi, lo, exp[i][0], exp[i][1], exp[i][2]);
	}
	CHECK(sim.sram_read_byte(0x0240 + 3 * 7 + 0) == 0,
	      "Mouse queue poll 7 empty -> no Talk0 response (ok=%d)",
	      sim.sram_read_byte(0x0240 + 3 * 7 + 0));
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	SimEnv sim;

	test_suite1_65c02_isa(sim);
	test_suite2_ram_and_errscciop(sim);
	test_suite3_bypass_timer_dma_irq(sim);
	test_suite4_adb_bitbang(sim);
	test_suite5_adb_mouse_queue(sim);

	std::printf("\n========================================\n");
	std::printf("IOP/ADB SMOKE RESULT: %d passed, %d failed\n", g_pass, g_fail);
	std::printf("========================================\n");
	return (g_fail == 0) ? 0 : 1;
}
