// MC68030UM Chapter 11 Cycle-Accuracy Measurement & Verification Suite.
// Reference: Motorola MC68030UM/AD Section 11 (Instruction Execution Timing).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "Vtb_cpu_cycle.h"
#include "verilated.h"

namespace {

constexpr uint32_t RAM_BYTES     = 128u * 1024u;
constexpr uint32_t DONE_MAILBOX  = 0x00FFFFF0u;
constexpr uint32_t DONE_OK       = 0xCAFE0001u;
constexpr uint32_t BCLK_REG      = 0x10000000u;
constexpr uint32_t CBACK_CTL_REG = 0x10000004u;
constexpr uint32_t STAT_SNG_REG  = 0x10000010u;
constexpr uint32_t STAT_BST_REG  = 0x10000014u;
constexpr uint32_t STAT_BCNT_REG = 0x10000018u;

constexpr uint32_t CODE_BASE     = 0x00001000u;
constexpr uint32_t DATA_BASE     = 0x00008000u;
constexpr uint32_t RESULTS_BASE  = 0x00009000u;
constexpr uint32_t ISP_TOP       = 0x00010000u;

struct AsmBuf {
	uint32_t base;
	std::vector<uint8_t> bytes;

	explicit AsmBuf(uint32_t b = CODE_BASE) : base(b) {}
	uint32_t pc() const { return base + static_cast<uint32_t>(bytes.size()); }

	void w16(uint16_t v) {
		bytes.push_back(static_cast<uint8_t>(v >> 8));
		bytes.push_back(static_cast<uint8_t>(v & 0xFF));
	}
	void w32(uint32_t v) {
		w16(static_cast<uint16_t>(v >> 16));
		w16(static_cast<uint16_t>(v & 0xFFFF));
	}

	void nop() { w16(0x4E71); }
	void moveq(int dn, int8_t imm) {
		w16(static_cast<uint16_t>(0x7000 | ((dn & 7) << 9) | static_cast<uint8_t>(imm)));
	}
	void move_l_imm_dn(int dn, uint32_t imm) {
		w16(static_cast<uint16_t>(0x203C | ((dn & 7) << 9)));
		w32(imm);
	}
	void movea_l_imm(int an, uint32_t imm) {
		w16(static_cast<uint16_t>(0x207C | ((an & 7) << 9)));
		w32(imm);
	}
	void move_l_absl_dn(uint32_t addr, int dn) {
		w16(static_cast<uint16_t>(0x2039 | ((dn & 7) << 9)));
		w32(addr);
	}
	void move_l_dn_absl(int dn, uint32_t addr) {
		w16(static_cast<uint16_t>(0x23C0 | (dn & 7)));
		w32(addr);
	}
	void move_l_imm_absl(uint32_t imm, uint32_t addr) {
		w16(0x23FC);
		w32(imm);
		w32(addr);
	}
	void sub_l_dn_dn(int src, int dst) {
		w16(static_cast<uint16_t>(0x9080 | ((dst & 7) << 9) | (src & 7)));
	}
	void movec_to_cacr(int dn) {
		w16(0x4E7B);
		w16(static_cast<uint16_t>((dn & 7) << 12 | 0x002));
	}
	void dbra(int dn, uint32_t target_pc) {
		int16_t disp = static_cast<int16_t>(static_cast<int32_t>(target_pc) - static_cast<int32_t>(pc() + 2u));
		w16(static_cast<uint16_t>(0x51C8 | (dn & 7)));
		w16(static_cast<uint16_t>(disp));
	}
	void bne_w(uint32_t target_pc) {
		int16_t disp = static_cast<int16_t>(static_cast<int32_t>(target_pc) - static_cast<int32_t>(pc() + 2u));
		w16(0x6600);
		w16(static_cast<uint16_t>(disp));
	}
	void finish_ok() {
		move_l_imm_absl(DONE_OK, DONE_MAILBOX);
		w16(0x6000);
		w16(0xFFFE);
	}
};

class CycleHarness {
public:
	Vtb_cpu_cycle *top;
	uint64_t ticks = 0;

	CycleHarness() {
		top = new Vtb_cpu_cycle;
		top->clk_80 = 0;
		top->clk_40 = 0;
		top->reset = 1;
		top->mem_ext_we = 0;
		top->mem_ext_addr = 0;
		top->mem_ext_wdata = 0;
		top->eval();
	}

	~CycleHarness() { delete top; }

	void step_clk40() {
		top->clk_80 = 1;
		top->clk_40 = 1;
		top->eval();
		top->clk_80 = 0;
		top->eval();
		top->clk_80 = 1;
		top->clk_40 = 0;
		top->eval();
		top->clk_80 = 0;
		top->eval();
		ticks++;
	}

	void wr32(uint32_t addr, uint32_t val) {
		top->mem_ext_we = 1;
		top->mem_ext_addr = (addr >> 2) & 0x7FFFu;
		top->mem_ext_wdata = val;
		step_clk40();
		top->mem_ext_we = 0;
	}

	uint32_t rd32(uint32_t addr) {
		top->mem_ext_we = 0;
		top->mem_ext_addr = (addr >> 2) & 0x7FFFu;
		top->eval();
		return top->mem_ext_rdata;
	}

	void clear_ram() {
		top->reset = 1;
		for (uint32_t a = 0; a < RAM_BYTES; a += 4) wr32(a, 0);
	}

	void load_code(const AsmBuf &cb) {
		std::vector<uint8_t> p = cb.bytes;
		while ((p.size() % 4u) != 0u) p.push_back(0);
		for (size_t i = 0; i < p.size(); i += 4) {
			uint32_t w = (static_cast<uint32_t>(p[i]) << 24) |
			             (static_cast<uint32_t>(p[i + 1]) << 16) |
			             (static_cast<uint32_t>(p[i + 2]) << 8) |
			             static_cast<uint32_t>(p[i + 3]);
			wr32(cb.base + static_cast<uint32_t>(i), w);
		}
	}

	void reset_cpu(uint32_t entry_pc = CODE_BASE) {
		wr32(0u, ISP_TOP);
		wr32(4u, entry_pc);
		top->reset = 1;
		for (int i = 0; i < 20; i++) step_clk40();
		top->reset = 0;
	}

	bool run_until_done(uint64_t max_cycles = 20000000ull) {
		for (uint64_t c = 0; c < max_cycles; c++) {
			step_clk40();
			if (top->dbg_halted) {
				std::fprintf(stderr, "CPU HALTED at PC=0x%08X\n", top->dbg_pc);
				return false;
			}
			if (top->done_flag) {
				return top->done_code == DONE_OK;
			}
		}
		std::fprintf(stderr, "TIMEOUT after %llu cycles (PC=0x%08X)\n",
			static_cast<unsigned long long>(max_cycles), top->dbg_pc);
		return false;
	}
};

// Emit a warmed-cache multi-iteration loop measuring net BCLKs into RESULTS_BASE + slot*4
// Warm-up: 4 iterations; Measure: 100 iterations (DBRA D7 from 99..0 -> 100 body executions).
void emit_timed_loop(AsmBuf &cb, uint32_t result_addr, int unroll_count,
                     const std::function<void(AsmBuf &)> &emit_one) {
	// D7 = 103 (4 warm-up + 100 measured -> total 104 iterations; read timer after 4 warm-up!)
	// Even cleaner: run a 4-iter warm-up loop, then read BCLK_REG -> D6, then 100-iter timed loop, read BCLK_REG -> D5!
	cb.moveq(7, 3); // 4 warm-up iterations
	uint32_t warm_top = cb.pc();
	for (int i = 0; i < unroll_count; i++) emit_one(cb);
	cb.dbra(7, warm_top);

	// Now I-cache is warmed across the entire body if <= 256B!
	cb.move_l_absl_dn(BCLK_REG, 6); // t0 -> D6
	cb.moveq(7, 99);                // 100 iterations
	uint32_t meas_top = cb.pc();
	for (int i = 0; i < unroll_count; i++) emit_one(cb);
	cb.dbra(7, meas_top);
	cb.move_l_absl_dn(BCLK_REG, 5); // t1 -> D5
	cb.sub_l_dn_dn(6, 5);           // D5 = t1 - t0
	cb.move_l_dn_absl(5, result_addr);
}

struct CycleExpect {
	const char *name;
	uint32_t slot;
	int unroll;
	int iters;
	double um_target;
	double tol;
};

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	CycleHarness h;
	h.clear_ram();

	// Initialize data fixtures
	for (uint32_t i = 0; i < 64; i++) {
		h.wr32(DATA_BASE + i * 4u, 0x10000000u + i);
	}

	AsmBuf cb(CODE_BASE);

	// 0) Single STERM 2-BCLK read test (caches disabled, CBACK=0)
	cb.move_l_imm_dn(0, 0x00000808u); // CI + CD, caches disabled
	cb.movec_to_cacr(0);
	cb.move_l_imm_absl(0u, CBACK_CTL_REG); // CBACK disabled
	cb.move_l_absl_dn(DATA_BASE, 1);       // Trigger 2-BCLK single STERM read
	cb.move_l_absl_dn(STAT_SNG_REG, 1);
	cb.move_l_dn_absl(1, RESULTS_BASE + 0x00u);

	// 1) Enable I-cache + D-cache + IBE + DBE + WA ($0000_3111) + CBACK=1 -> 5-BCLK 4-LW burst fill!
	cb.move_l_imm_absl(1u, CBACK_CTL_REG);
	cb.move_l_imm_dn(0, 0x00003919u); // EI + CI + IBE + ED + CD + DBE + WA
	cb.movec_to_cacr(0);
	cb.move_l_absl_dn(DATA_BASE + 0x40u, 1); // Trigger 5-BCLK 4-LW CBACK burst fill
	cb.move_l_absl_dn(STAT_BST_REG, 1);
	cb.move_l_dn_absl(1, RESULTS_BASE + 0x04u);
	cb.move_l_absl_dn(STAT_BCNT_REG, 1);
	cb.move_l_dn_absl(1, RESULTS_BASE + 0x08u);

	// 2) Baseline empty loop overhead (100 iterations of DBRA D7)
	emit_timed_loop(cb, RESULTS_BASE + 0x10u, 0, [](AsmBuf &) {});

	// 3) Cached ADD.L D0, D1 (32 unrolled x 100 iters = 3200 ops, 64B body in 256B I$)
	cb.move_l_imm_dn(0, 0x12345678u);
	cb.move_l_imm_dn(1, 0x00000001u);
	emit_timed_loop(cb, RESULTS_BASE + 0x14u, 32, [](AsmBuf &a) {
		a.w16(0xD280u); // ADD.L D0, D1
	});

	// 4) Cached MOVEQ #42, D1 (32 unrolled x 100 iters = 3200 ops)
	emit_timed_loop(cb, RESULTS_BASE + 0x18u, 32, [](AsmBuf &a) {
		a.moveq(1, 42);
	});

	// 5) Cached MULU.W D0, D1 (8 unrolled x 100 iters = 800 ops)
	cb.move_l_imm_dn(0, 0x1234u);
	cb.move_l_imm_dn(1, 0x5678u);
	emit_timed_loop(cb, RESULTS_BASE + 0x1Cu, 8, [](AsmBuf &a) {
		a.w16(0xC2C0u); // MULU.W D0, D1
	});

	// 6) Cached MULU.L D0, D1 (8 unrolled x 100 iters = 800 ops)
	cb.move_l_imm_dn(0, 0x00012345u);
	cb.move_l_imm_dn(1, 0x00006789u);
	emit_timed_loop(cb, RESULTS_BASE + 0x20u, 8, [](AsmBuf &a) {
		a.w16(0x4C00u); a.w16(0x1000u); // MULU.L D0, D1
	});

	// 7) Cached DIVU.W D0, D1 (8 unrolled x 100 iters = 800 ops)
	// Reload D1 = $00100007 each time? Use D2=$00100007 -> MOVE.L D2, D1 + DIVU.W D0, D1 or divide D1 by 1!
	cb.moveq(0, 1);
	cb.moveq(1, 100);
	emit_timed_loop(cb, RESULTS_BASE + 0x24u, 8, [](AsmBuf &a) {
		a.w16(0x82C0u); // DIVU.W D0, D1 (100/1=100, constant operand -> steady timing)
	});

	// 8) Cached LSL.L #4, D1 (32 unrolled x 100 iters)
	emit_timed_loop(cb, RESULTS_BASE + 0x28u, 32, [](AsmBuf &a) {
		a.w16(0xE989u); // LSL.L #4, D1
	});

	// 9) Cached BFTST D1{4:8} & BFEXTU D1{4:8}, D2 (16 unrolled x 100 iters)
	emit_timed_loop(cb, RESULTS_BASE + 0x2Cu, 16, [](AsmBuf &a) {
		a.w16(0xE8C1u); a.w16(0x0108u); // BFTST D1{4:8}
	});
	emit_timed_loop(cb, RESULTS_BASE + 0x30u, 16, [](AsmBuf &a) {
		a.w16(0xE9C1u); a.w16(0x2108u); // BFEXTU D1{4:8}, D2
	});

	// 10) DBcc not-taken (DBT D0, $+4 -> 16 unrolled x 100 iters)
	emit_timed_loop(cb, RESULTS_BASE + 0x34u, 16, [](AsmBuf &a) {
		a.w16(0x50C8u); a.w16(0x0000u); // DBT D0, $+2
	});

	// 11) DBcc taken: inner loop of 32 iterations inside 100 outer iterations = 3200 DBRA-taken steps!
	cb.moveq(4, 3);
	uint32_t db_warm = cb.pc();
	cb.moveq(3, 31);
	uint32_t db_w_in = cb.pc();
	cb.dbra(3, db_w_in);
	cb.dbra(4, db_warm);

	cb.move_l_absl_dn(BCLK_REG, 6);
	cb.moveq(4, 99);
	uint32_t db_out = cb.pc();
	cb.moveq(3, 31); // 2 BCLK
	uint32_t db_in = cb.pc();
	cb.dbra(3, db_in);
	cb.dbra(4, db_out);
	cb.move_l_absl_dn(BCLK_REG, 5);
	cb.sub_l_dn_dn(6, 5);
	cb.move_l_dn_absl(5, RESULTS_BASE + 0x38u);

	// 11b) DBEQ taken (cc != F, Z=0 so EQ is false -> loops!): 32 inner x 100 outer = 3200 DBEQ-taken steps (exact 6.0 BCLKs)
	cb.moveq(4, 3);
	uint32_t dbne_warm = cb.pc();
	cb.moveq(3, 31); // clears Z=0!
	uint32_t dbne_w_in = cb.pc();
	cb.w16(0x57CBu); cb.w16(static_cast<uint16_t>(static_cast<int32_t>(dbne_w_in) - static_cast<int32_t>(cb.pc())));
	cb.dbra(4, dbne_warm);

	cb.move_l_absl_dn(BCLK_REG, 6);
	cb.moveq(4, 99);
	uint32_t dbne_out = cb.pc();
	cb.moveq(3, 31); // 2 BCLK, sets Z=0
	uint32_t dbne_in = cb.pc();
	cb.w16(0x57CBu); cb.w16(static_cast<uint16_t>(static_cast<int32_t>(dbne_in) - static_cast<int32_t>(cb.pc())));
	cb.dbra(4, dbne_out);
	cb.move_l_absl_dn(BCLK_REG, 5);
	cb.sub_l_dn_dn(6, 5);
	cb.move_l_dn_absl(5, RESULTS_BASE + 0x68u);

	// 12) MOVEM.L (A0), D0-D3 cached D-cache hit vs uncached STERM read & posted-write overlap
	cb.movea_l_imm(0, DATA_BASE + 0x100u);
	emit_timed_loop(cb, RESULTS_BASE + 0x3Cu, 8, [](AsmBuf &a) {
		a.w16(0x4CD0u); a.w16(0x000Fu); // MOVEM.L (A0), D0-D3 (cached)
	});

	// Disable D-cache (keep I-cache enabled!) to measure uncached STERM MOVEM.L read + posted-write overlap
	cb.move_l_imm_dn(4, 0x00000811u); // EI + IBE + CD (D-cache disabled)
	cb.movec_to_cacr(4);
	emit_timed_loop(cb, RESULTS_BASE + 0x40u, 8, [](AsmBuf &a) {
		a.w16(0x4CD0u); a.w16(0x000Fu); // MOVEM.L (A0), D0-D3 (STERM uncached)
	});
	emit_timed_loop(cb, RESULTS_BASE + 0x44u, 8, [](AsmBuf &a) {
		a.w16(0x48D0u); a.w16(0x000Fu); // MOVEM.L D0-D3, (A0)
		a.w16(0xD280u);                 // ADD.L D0, D1 (overlaps with posted write!)
	});

	// 13) Re-enable I-cache + D-cache + WA for memory-<ea>, branch, call/return, and full-ext benchmarks
	cb.move_l_imm_dn(4, 0x00003919u); // EI + CI + IBE + ED + CD + DBE + WA
	cb.movec_to_cacr(4);
	cb.movea_l_imm(0, DATA_BASE + 0x80u);
	cb.movea_l_imm(1, DATA_BASE + 0x90u);

	// ADD.L (A0), D1 (cached D$ hit)
	emit_timed_loop(cb, RESULTS_BASE + 0x48u, 16, [](AsmBuf &a) {
		a.w16(0xD290u); // ADD.L (A0), D1
	});

	// MOVE.L (A0), D1 (cached D$ hit)
	emit_timed_loop(cb, RESULTS_BASE + 0x4Cu, 16, [](AsmBuf &a) {
		a.w16(0x2210u); // MOVE.L (A0), D1
	});

	// MOVE.L D1, (A0) (cached WA D$ hit + posted write)
	emit_timed_loop(cb, RESULTS_BASE + 0x50u, 16, [](AsmBuf &a) {
		a.w16(0x2081u); // MOVE.L D1, (A0)
	});

	// MOVE.L (A0)+, (A1)+ / MOVE.L -(A1), -(A0) block copy (4 fwd + 4 rev = 8 moves/iter)
	emit_timed_loop(cb, RESULTS_BASE + 0x54u, 1, [](AsmBuf &a) {
		for (int k = 0; k < 4; k++) a.w16(0x22D8u); // MOVE.L (A0)+, (A1)+
		for (int k = 0; k < 4; k++) a.w16(0x2121u); // MOVE.L -(A1), -(A0)
	});

	// BEQ.S not-taken (emit_timed_loop's MOVEQ #99, D7 sets Z=0, preserved across DBRA)
	emit_timed_loop(cb, RESULTS_BASE + 0x58u, 16, [](AsmBuf &a) {
		a.w16(0x6702u); // BEQ.S $+4 (falls through when Z=0; would hit ILLEGAL if taken on odd slot)
	});
	cb.nop(); // guard word for last BEQ.S $+4 target offset

	// BNE.S taken (Z=0 preserved across DBRA)
	cb.moveq(0, 1); // Z = 0
	emit_timed_loop(cb, RESULTS_BASE + 0x5Cu, 16, [](AsmBuf &a) {
		a.w16(0x6602u); // BNE.S $+4 (jumps over ILLEGAL word)
		a.w16(0x4AFCu); // skipped if branch is taken
	});

	// JSR (A2) + RTS pair (subroutine sits immediately before loop in same 256B I-cache region)
	uint32_t skip_sub = cb.pc();
	cb.w16(0x6002u); // BRA.S +2 over RTS
	uint32_t sub_rts_pc = cb.pc();
	(void)skip_sub;
	cb.w16(0x4E75u); // RTS
	cb.movea_l_imm(2, sub_rts_pc);
	emit_timed_loop(cb, RESULTS_BASE + 0x60u, 8, [](AsmBuf &a) {
		a.w16(0x4E92u); // JSR (A2) -> RTS
	});

	// Full-extension scaled index MOVE.L (16, A0, D2.L*4), D1 (A0 + 16 + 2*4 = DATA_BASE + 0x98)
	cb.moveq(2, 2);
	emit_timed_loop(cb, RESULTS_BASE + 0x64u, 8, [](AsmBuf &a) {
		a.w16(0x2230u); // MOVE.L (bd,A0,Xn), D1
		a.w16(0x2D20u); // Full ext: D2.L * 4, BS=0, IS=0, BD=word (10), I/IS=000
		a.w16(0x0010u); // bd16 = +16
	});

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);

	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: cpu_cycle simulation aborted\n");
		return 1;
	}

	const uint32_t single_bclk = h.rd32(RESULTS_BASE + 0x00u);
	const uint32_t burst_bclk  = h.rd32(RESULTS_BASE + 0x04u);
	const uint32_t burst_cnt   = h.rd32(RESULTS_BASE + 0x08u);
	const uint32_t base_total  = h.rd32(RESULTS_BASE + 0x10u);

	std::printf("Bus timing pins:\n");
	std::printf("  STERM single access : %u BCLKs (MC68030UM target: 2)\n", single_bclk);
	std::printf("  CBREQ/CBACK 4-LW    : %u BCLKs (MC68030UM target: 5, bursts=%u)\n", burst_bclk, burst_cnt);

	bool failed = false;
	if (single_bclk != 2u) {
		std::fprintf(stderr, "FAIL: STERM single access = %u BCLKs (expected 2)\n", single_bclk);
		failed = true;
	}
	if (burst_bclk != 5u || burst_cnt == 0u) {
		std::fprintf(stderr, "FAIL: CBACK 4-LW burst = %u BCLKs (cnt=%u, expected 5 BCLKs)\n",
			burst_bclk, burst_cnt);
		failed = true;
	}

	const CycleExpect tests[] = {
		{"ADD.L D0,D1 (cached)",   0x14u, 32, 100, 2.0,  0.15},
		{"MOVEQ #imm,D1 (cached)", 0x18u, 32, 100, 2.0,  0.15},
		{"MULU.W D0,D1 (cached)",  0x1Cu,  8, 100, 28.0, 2.0},
		{"MULU.L D0,D1 (cached)",  0x20u,  8, 100, 44.0, 2.0},
		{"DIVU.W D0,D1 (cached)",  0x24u,  8, 100, 56.0, 12.0},
		{"LSL.L #4,D1 (cached)",   0x28u, 32, 100, 4.0,  1.0},
		{"BFTST D1{4:8} (cached)", 0x2Cu, 16, 100, 6.0,  2.0},
		{"BFEXTU D1{4:8} (cached)",0x30u, 16, 100, 8.0,  2.0},
		{"DBT not-taken (cached)", 0x34u, 16, 100, 6.0,  2.0},
		{"MOVEM.L rd (D$ hit)",    0x3Cu,  8, 100, 12.0, 4.0},
		{"MOVEM.L rd (STERM)",     0x40u,  8, 100, 12.0, 4.0},
		{"MOVEM.L wr+ADD overlap", 0x44u,  8, 100, 12.0, 6.0},
		{"ADD.L (A0),D1 (D$ hit)", 0x48u, 16, 100,  4.0, 1.5},
		{"MOVE.L (A0),D1 (D$ hit)",0x4Cu, 16, 100,  4.0, 1.5},
		{"MOVE.L D1,(A0) (posted)",0x50u, 16, 100,  4.0, 1.5},
		{"MOVE.L (A0)+,(A1)+ blk", 0x54u,  8, 100,  7.0, 1.5},
		{"BEQ.S not-taken (I$)",   0x58u, 16, 100,  4.0, 0.5},
		{"BNE.S taken (I$)",       0x5Cu, 16, 100,  6.0, 1.5},
		{"JSR (A2) + RTS pair",    0x60u,  8, 100, 15.0, 2.0},
		{"MOVE.L (16,A0,D2.L*4)",  0x64u,  8, 100, 10.0, 2.0},
	};

	std::printf("\nInstruction timing (net BCLKs/op after subtracting empty loop %u BCLKs):\n", base_total);
	for (const auto &t : tests) {
		uint32_t raw = h.rd32(RESULTS_BASE + t.slot);
		double net = (raw > base_total)
			? static_cast<double>(raw - base_total) / static_cast<double>(t.unroll * t.iters)
			: 0.0;
		std::printf("  %-24s : %6.2f BCLKs  (MC68030UM ref ~%5.1f)\n", t.name, net, t.um_target);
		if (std::fabs(net - t.um_target) > t.tol) {
			std::fprintf(stderr, "FAIL: %s = %.2f BCLKs (MC68030UM target %.2f +- %.2f)\n",
				t.name, net, t.um_target, t.tol);
			failed = true;
		}
	}

	// DBRA taken measurement: total - (base_total + 100*MOVEQ(2)) / 3200
	uint32_t db_raw = h.rd32(RESULTS_BASE + 0x38u);
	double db_taken = static_cast<double>(db_raw - base_total - 200u) / 3200.0;
	std::printf("  %-24s : %6.2f BCLKs  (MC68030UM ref ~  6.0)\n", "DBRA taken (cached)", db_taken);
	if (std::fabs(db_taken - 6.0) > 0.25) {
		std::fprintf(stderr, "FAIL: DBRA taken = %.2f BCLKs (MC68030UM target 6.0 +- 0.25)\n", db_taken);
		failed = true;
	}

	uint32_t dbne_raw = h.rd32(RESULTS_BASE + 0x68u);
	double dbne_taken = static_cast<double>(dbne_raw - base_total - 200u) / 3200.0;
	std::printf("  %-24s : %6.2f BCLKs  (MC68030UM ref ~  6.0)\n", "DBEQ taken (cached)", dbne_taken);
	if (std::fabs(dbne_taken - 6.0) > 0.25) {
		std::fprintf(stderr, "FAIL: DBEQ taken = %.2f BCLKs (MC68030UM target 6.0 +- 0.25)\n", dbne_taken);
		failed = true;
	}

	if (failed) return 1;
	std::printf("\nPASS [cpu_cycle]: All Chapter 11 timing benchmarks completed\n");
	return 0;
}
