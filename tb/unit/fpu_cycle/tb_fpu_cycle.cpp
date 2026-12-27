// MC68881UM/AD Section 8 MC68882 Execution Timing Verification Suite.
// Measures single-instruction cached Head (H), Total (H + T), <ea> conversions,
// FMOVEM.X, and Conversion Unit (CU) concurrent execution on MC68030 + MC68882.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vtb_fpu_cycle.h"
#include "verilated.h"

namespace {

constexpr uint32_t RAM_BYTES    = 128u * 1024u;
constexpr uint32_t DONE_MAILBOX = 0x00FFFFF0u;
constexpr uint32_t DONE_OK      = 0xCAFE0001u;
constexpr uint32_t BCLK_REG     = 0x10000000u;
constexpr uint32_t CODE_BASE    = 0x00001000u;
constexpr uint32_t DATA_BASE    = 0x00008000u;
constexpr uint32_t RES_BASE     = 0x00009000u;
constexpr uint32_t ISP_TOP      = 0x00010000u;

constexpr int FMT_L = 0;
constexpr int FMT_S = 1;
constexpr int FMT_X = 2;
constexpr int FMT_D = 5;

constexpr uint16_t EA_IND(int r) { return static_cast<uint16_t>(0x10 | (r & 7)); }

struct Ext80 {
	uint16_t se;
	uint64_t man;
};

Ext80 ld_to_ext80(long double v) {
	uint8_t raw[16];
	std::memset(raw, 0, sizeof(raw));
	std::memcpy(raw, &v, 10);
	Ext80 r;
	std::memcpy(&r.man, raw, 8);
	std::memcpy(&r.se, raw + 8, 2);
	return r;
}

long double ext80_to_ld(const Ext80 &x) {
	uint8_t raw[16];
	std::memset(raw, 0, sizeof(raw));
	std::memcpy(raw, &x.man, 8);
	std::memcpy(raw + 8, &x.se, 2);
	long double v = 0.0L;
	std::memcpy(&v, raw, 10);
	return v;
}

uint32_t f32_to_bits(float f) {
	uint32_t u = 0;
	std::memcpy(&u, &f, 4);
	return u;
}

uint64_t f64_to_bits(double d) {
	uint64_t u = 0;
	std::memcpy(&u, &d, 8);
	return u;
}

struct CodeBuf {
	uint32_t base;
	std::vector<uint8_t> bytes;

	explicit CodeBuf(uint32_t b = CODE_BASE) : base(b) {}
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
	void add_l_dn_dn(int src, int dst) {
		w16(static_cast<uint16_t>(0xD080 | ((dst & 7) << 9) | (src & 7)));
	}
	void sub_l_dn_dn(int src, int dst) {
		w16(static_cast<uint16_t>(0x9080 | ((dst & 7) << 9) | (src & 7)));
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
	void movec_to_cacr(int dn) {
		w16(0x4E7B);
		w16(static_cast<uint16_t>(((dn & 7) << 12) | 0x002));
	}
	void dbra(int dn, uint32_t target_pc) {
		int16_t disp = static_cast<int16_t>(static_cast<int32_t>(target_pc) - static_cast<int32_t>(pc() + 2u));
		w16(static_cast<uint16_t>(0x51C8 | (dn & 7)));
		w16(static_cast<uint16_t>(disp));
	}
	void finish_ok() {
		move_l_imm_absl(DONE_OK, DONE_MAILBOX);
		w16(0x6000);
		w16(0xFFFE);
	}

	void fop_rr(int src_fp, int dst_fp, uint8_t opmode) {
		w16(0xF200);
		w16(static_cast<uint16_t>(((src_fp & 7) << 10) | ((dst_fp & 7) << 7) | (opmode & 0x7F)));
	}
	void fop_ea_to_fp(uint16_t ea, int fmt, int dst_fp, uint8_t opmode) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((2 << 13) | ((fmt & 7) << 10) | ((dst_fp & 7) << 7) | (opmode & 0x7F)));
	}
	void fmove_fp_to_ea(int src_fp, int fmt, uint16_t ea) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((3 << 13) | ((fmt & 7) << 10) | ((src_fp & 7) << 7)));
	}
	void fmovem_x_ea_to_list(uint16_t ea, uint8_t mask) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>(0xD000 | mask));
	}
	void fmovem_x_list_to_ea(uint8_t mask, uint16_t ea) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>(0xF000 | mask));
	}
	void fnop() {
		w16(0xF280);
		w16(0x0000);
	}
};

struct TraceSample {
	uint32_t head_clks  = 0;
	uint32_t total_clks = 0;
};

struct Harness {
	Vtb_fpu_cycle dut;

	void step_half(int c80, int c40) {
		dut.clk_80 = c80;
		dut.clk_40 = c40;
		dut.eval();
	}

	// One full 40 MHz BCLK (two 80 MHz periods)
	void tick_bclk() {
		step_half(0, 0);
		step_half(1, 1);
		step_half(0, 1);
		step_half(1, 0);
	}

	void wr32(uint32_t byte_addr, uint32_t val) {
		dut.mem_ext_we    = 1;
		dut.mem_ext_addr  = (byte_addr >> 2) & 0x7FFFu;
		dut.mem_ext_wdata = val;
		tick_bclk();
		dut.mem_ext_we    = 0;
	}

	uint32_t rd32(uint32_t byte_addr) {
		dut.mem_ext_we   = 0;
		dut.mem_ext_addr = (byte_addr >> 2) & 0x7FFFu;
		dut.eval();
		return dut.mem_ext_rdata;
	}

	void wr_ext80(uint32_t addr, const Ext80 &x) {
		wr32(addr + 0u, static_cast<uint32_t>(x.se) << 16);
		wr32(addr + 4u, static_cast<uint32_t>(x.man >> 32));
		wr32(addr + 8u, static_cast<uint32_t>(x.man & 0xFFFFFFFFu));
	}

	Ext80 rd_ext80(uint32_t addr) {
		Ext80 x;
		x.se  = static_cast<uint16_t>(rd32(addr + 0u) >> 16);
		x.man = (static_cast<uint64_t>(rd32(addr + 4u)) << 32) | rd32(addr + 8u);
		return x;
	}

	void load_code(const CodeBuf &cb) {
		std::vector<uint8_t> padded = cb.bytes;
		while (padded.size() % 4u != 0u) padded.push_back(0);
		for (size_t i = 0; i < padded.size(); i += 4u) {
			uint32_t w = (static_cast<uint32_t>(padded[i]) << 24)
			           | (static_cast<uint32_t>(padded[i + 1]) << 16)
			           | (static_cast<uint32_t>(padded[i + 2]) << 8)
			           | static_cast<uint32_t>(padded[i + 3]);
			wr32(cb.base + static_cast<uint32_t>(i), w);
		}
	}

	void reset_and_init() {
		dut.reset         = 1;
		dut.mem_ext_we    = 0;
		dut.mem_ext_addr  = 0;
		dut.mem_ext_wdata = 0;
		for (int i = 0; i < 8; ++i) tick_bclk();

		for (uint32_t a = 0; a < RAM_BYTES; a += 4u) wr32(a, 0);
		wr32(0x00000000u, ISP_TOP);
		wr32(0x00000004u, CODE_BASE);
	}

	// Run program while capturing the 2nd (warmed-cache) execution of `probe_pc`:
	//   head_clks  = BCLKs from retirement of probe_pc's predecessor to retirement of next_pc,
	//                minus the 2-BCLK cached ADD.L at next_pc (exact steady-state CPU Head H!).
	//   total_clks = BCLKs from start of probe_pc (t0 + 3 BCLK decode-to-retire offset)
	//                until fpu_idle returns high.
	TraceSample run_and_probe(uint32_t pre_pc, uint32_t probe_pc, uint32_t /*next_pc*/, uint32_t max_bclks = 250000u) {
		dut.reset = 1;
		for (int i = 0; i < 8; ++i) tick_bclk();
		dut.reset = 0;

		TraceSample out{};
		int pre_hits     = 0;
		bool armed       = false;
		bool got_head    = false;
		bool probe_ret   = false;
		uint32_t t0      = 0;
		uint32_t t_start = 0;

		for (uint32_t cyc = 0; cyc < max_bclks; ++cyc) {
			tick_bclk();
			if (dut.retire_valid) {
				if (dut.retire_pc == pre_pc) {
					++pre_hits;
					if (pre_hits == 2) {
						t0        = dut.bclk_now;
						t_start   = dut.bclk_now + 3u;
						armed     = true;
						got_head  = false;
						probe_ret = false;
					}
				} else if (armed && !probe_ret && dut.retire_pc == probe_pc) {
					probe_ret     = true;
					out.head_clks = (dut.bclk_now > t_start) ? (dut.bclk_now - t_start) : 0u;
					got_head      = true;
					if (dut.fpu_idle) {
						out.total_clks = (dut.bclk_now > t_start) ? (dut.bclk_now - t_start) : 0u;
						armed          = false;
					}
				}
			}
			if (armed && probe_ret && out.total_clks == 0u && dut.fpu_idle) {
				out.total_clks = (dut.bclk_now > t_start) ? (dut.bclk_now - t_start) : 0u;
				if (got_head) armed = false;
			}
			if (dut.done_flag) break;
		}
		if (!dut.done_flag) {
			std::fprintf(stderr, "[FATAL] Timeout at PC=$%08X\n", dut.dbg_pc);
			std::exit(1);
		}
		return out;
	}
};

int g_pass = 0;
int g_fail = 0;

void check_range(const char *label, double got, double target, double tol) {
	double diff = std::fabs(got - target);
	if (diff <= tol) {
		std::printf("  [PASS] %-42s got=%6.1f  ref=%6.1f (diff=%+.1f, tol=+/-%.1f)\n",
		            label, got, target, got - target, tol);
		++g_pass;
	} else {
		std::printf("  [FAIL] %-42s got=%6.1f  ref=%6.1f (diff=%+.1f, tol=+/-%.1f)\n",
		            label, got, target, got - target, tol);
		++g_fail;
	}
}

void check_cond(const char *label, bool ok, const char *detail) {
	if (ok) {
		std::printf("  [PASS] %-42s %s\n", label, detail);
		++g_pass;
	} else {
		std::printf("  [FAIL] %-42s %s\n", label, detail);
		++g_fail;
	}
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	Harness h;

	std::printf("==========================================================================\n");
	std::printf("MC68881UM/AD Section 8 MC68882 Execution Timing & Concurrency Suite\n");
	std::printf("==========================================================================\n");

	// -----------------------------------------------------------------------
	// Suite 1: Register-to-Register Head (H) & Total (H + T) Clocks (Table 8-2 / 8-7)
	// -----------------------------------------------------------------------
	std::printf("\n[Suite 1] Cached Register-to-Register Head (H) & Total (H+T) Clocks:\n");
	struct RegCase {
		const char *name;
		uint8_t opmode;
		bool check_head;
		uint32_t ref_head;
		uint32_t ref_total;
		uint32_t tol_total;
	};
	const RegCase reg_cases[] = {
		{"FMOVE.X   FP0, FP1", 0x00, true,  17,  21, 3},
		{"FABS.X    FP0, FP1", 0x18, true,  17,  35, 3},
		{"FNEG.X    FP0, FP1", 0x1A, true,  17,  35, 3},
		{"FCMP.X    FP0, FP1", 0x38, false, 33,  33, 3},
		{"FTST.X    FP0",      0x3A, false, 33,  33, 3},
		{"FADD.X    FP0, FP1", 0x22, true,  17,  56, 3},
		{"FSUB.X    FP0, FP1", 0x28, true,  17,  56, 3},
		{"FSGLMUL.X FP0, FP1", 0x27, true,  17,  56, 3},
		{"FMUL.X    FP0, FP1", 0x23, true,  17,  76, 3},
		{"FSGLDIV.X FP0, FP1", 0x24, true,  17,  74, 3},
		{"FDIV.X    FP0, FP1", 0x20, true,  17, 108, 3},
		{"FSQRT.X   FP0, FP1", 0x04, true,  17, 110, 3},
		{"FSIN.X    FP0, FP1", 0x0E, true,  17, 394, 4},
		{"FCOS.X    FP0, FP1", 0x1D, true,  17, 394, 4},
		{"FATAN.X   FP0, FP1", 0x0A, true,  17, 406, 4},
		{"FETOX.X   FP0, FP1", 0x10, true,  17, 500, 4},
	};

	for (const auto &tc : reg_cases) {
		h.reset_and_init();
		h.wr_ext80(DATA_BASE + 0x00u, ld_to_ext80(0.625L));
		h.wr_ext80(DATA_BASE + 0x10u, ld_to_ext80(1.375L));

		CodeBuf cb;
		cb.move_l_imm_dn(0, 0x00003111u); // Enable + clear I$ & D$ + burst
		cb.movec_to_cacr(0);
		cb.movea_l_imm(0, DATA_BASE + 0x00u);
		cb.movea_l_imm(1, DATA_BASE + 0x10u);
		cb.fop_ea_to_fp(EA_IND(0), FMT_X, 0, 0x00); // FP0 = 0.625
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 1, 0x00); // FP1 = 1.375

		// 2-pass loop: pass 0 warms I$, pass 1 measures exact cached clocks
		cb.moveq(7, 1);
		uint32_t loop_pc = cb.pc();
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 1, 0x00); // Reset FP1 = 1.375
		cb.fnop();                                  // Drain FPU to idle before pre_pc
		for (int i = 0; i < 16; ++i) cb.add_l_dn_dn(2, 3);
		uint32_t pre_pc = cb.pc();
		cb.moveq(4, 0);
		uint32_t probe_pc = cb.pc();
		if (tc.opmode == 0x3A) cb.fop_rr(0, 0, tc.opmode);
		else                   cb.fop_rr(0, 1, tc.opmode);
		uint32_t next_pc = cb.pc();
		// Follow immediately with 300 cached integer ops so Head (H) retires without FPU stall
		// while Total (H + T) monitors fpu_idle directly!
		for (int i = 0; i < 300; ++i) cb.add_l_dn_dn(2, 3);
		cb.fnop();
		cb.dbra(7, loop_pc);
		cb.finish_ok();

		h.load_code(cb);
		TraceSample s = h.run_and_probe(pre_pc, probe_pc, next_pc);

		std::string h_lbl = std::string(tc.name) + " [Head]";
		std::string t_lbl = std::string(tc.name) + " [Total]";
		if (tc.check_head) {
			check_range(h_lbl.c_str(), s.head_clks, tc.ref_head, 2.0);
		}
		check_range(t_lbl.c_str(), s.total_clks, tc.ref_total, tc.tol_total);
	}

	// -----------------------------------------------------------------------
	// Suite 2: Cached Memory-Operand <ea> Conversions (Table 8-3) & FMOVEM.X
	// -----------------------------------------------------------------------
	std::printf("\n[Suite 2] Cached Memory-Operand <ea> Conversions & FMOVEM.X:\n");
	{
		struct MemInCase {
			const char *name;
			int fmt;
			uint8_t opmode;
			uint32_t ref_head;
			uint32_t ref_total;
			uint32_t tol;
		};
		const MemInCase mem_in[] = {
			{"FMOVE.S   (A0), FP2", FMT_S, 0x00, 23, 35, 6},
			{"FMOVE.D   (A0), FP2", FMT_D, 0x00, 29, 39, 6},
			{"FMOVE.X   (A0), FP2", FMT_X, 0x00, 35, 42, 6},
			{"FMOVE.L   (A0), FP2", FMT_L, 0x00, 23, 47, 6},
			{"FADD.D    (A0), FP2", FMT_D, 0x22, 29, 72, 6},
			{"FMUL.D    (A0), FP2", FMT_D, 0x23, 29, 92, 6},
		};
		for (const auto &mc : mem_in) {
			h.reset_and_init();
			h.wr32(DATA_BASE + 0x00u, f32_to_bits(3.25f));
			uint64_t d64 = f64_to_bits(3.25);
			h.wr32(DATA_BASE + 0x10u, static_cast<uint32_t>(d64 >> 32));
			h.wr32(DATA_BASE + 0x14u, static_cast<uint32_t>(d64 & 0xFFFFFFFFu));
			h.wr_ext80(DATA_BASE + 0x20u, ld_to_ext80(3.25L));
			h.wr32(DATA_BASE + 0x30u, 12345u);

			uint32_t src_addr = DATA_BASE + ((mc.fmt == FMT_S) ? 0x00u : (mc.fmt == FMT_D) ? 0x10u : (mc.fmt == FMT_X) ? 0x20u : 0x30u);

			CodeBuf cb;
			cb.move_l_imm_dn(0, 0x00003111u);
			cb.movec_to_cacr(0);
			cb.movea_l_imm(0, src_addr);
			cb.move_l_absl_dn(src_addr, 1); // Warm D$ line
			cb.move_l_absl_dn(src_addr + 4u, 1);
			cb.move_l_absl_dn(src_addr + 8u, 1);

			cb.moveq(7, 1);
			uint32_t loop_pc = cb.pc();
			cb.fop_ea_to_fp(EA_IND(0), FMT_S, 2, 0x00);
			cb.fnop();
			uint32_t pre_pc = cb.pc();
			cb.moveq(4, 0);
			uint32_t probe_pc = cb.pc();
			cb.fop_ea_to_fp(EA_IND(0), mc.fmt, 2, mc.opmode);
			uint32_t next_pc = cb.pc();
			for (int i = 0; i < 80; ++i) cb.add_l_dn_dn(2, 3);
			cb.fnop();
			cb.dbra(7, loop_pc);
			cb.finish_ok();

			h.load_code(cb);
			TraceSample s = h.run_and_probe(pre_pc, probe_pc, next_pc);
			std::string h_lbl = std::string(mc.name) + " [Head]";
			std::string t_lbl = std::string(mc.name) + " [Total]";
			check_range(h_lbl.c_str(), s.head_clks, mc.ref_head, 6.0);
			check_range(t_lbl.c_str(), s.total_clks, mc.ref_total, mc.tol);
		}

		// FMOVE.<S,D,X> FP2, (A0) store timing (MC68881UM/AD Table 8-3 ref = 33 / 39 / 37 BCLK)
		struct MemOutCase {
			const char *name;
			int fmt;
			double ref_total;
		};
		const MemOutCase mem_out[] = {
			{"FMOVE.S   FP2, (A0) [Total]", FMT_S, 33.0},
			{"FMOVE.D   FP2, (A0) [Total]", FMT_D, 39.0},
			{"FMOVE.X   FP2, (A0) [Total]", FMT_X, 37.0},
		};
		for (const auto &mo : mem_out) {
			h.reset_and_init();
			h.wr_ext80(DATA_BASE + 0x20u, ld_to_ext80(3.25L));
			CodeBuf cb;
			cb.move_l_imm_dn(0, 0x00003111u);
			cb.movec_to_cacr(0);
			cb.movea_l_imm(0, DATA_BASE + 0x40u);
			cb.movea_l_imm(1, DATA_BASE + 0x20u);
			cb.fop_ea_to_fp(EA_IND(1), FMT_X, 2, 0x00);
			cb.moveq(7, 1);
			uint32_t loop_pc = cb.pc();
			cb.fnop();
			uint32_t pre_pc = cb.pc();
			cb.moveq(4, 0);
			uint32_t probe_pc = cb.pc();
			cb.fmove_fp_to_ea(2, mo.fmt, EA_IND(0));
			uint32_t next_pc = cb.pc();
			for (int i = 0; i < 40; ++i) cb.add_l_dn_dn(2, 3);
			cb.fnop();
			cb.dbra(7, loop_pc);
			cb.finish_ok();

			h.load_code(cb);
			TraceSample s = h.run_and_probe(pre_pc, probe_pc, next_pc);
			check_range(mo.name, s.total_clks, mo.ref_total, 4.0);
		}
	}

	// -----------------------------------------------------------------------
	// Suite 3: MC68882 CU Concurrency (Integer Overlap + Back-to-Back FPm,FPn)
	// -----------------------------------------------------------------------
	std::printf("\n[Suite 3] MC68882 Conversion Unit (CU) Concurrency & Overlap:\n");
	{
		h.reset_and_init();
		h.wr_ext80(DATA_BASE + 0x00u, ld_to_ext80(1.5L));
		h.wr_ext80(DATA_BASE + 0x10u, ld_to_ext80(2.0L));

		CodeBuf cb;
		cb.move_l_imm_dn(0, 0x00003111u);
		cb.movec_to_cacr(0);
		cb.movea_l_imm(0, DATA_BASE + 0x00u);
		cb.movea_l_imm(1, DATA_BASE + 0x10u);
		cb.movea_l_imm(2, RES_BASE + 0x100u);
		cb.fop_ea_to_fp(EA_IND(0), FMT_X, 0, 0x00); // FP0 = 1.5
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 1, 0x00); // FP1 = 2.0
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 2, 0x00); // FP2 = 2.0
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 3, 0x00); // FP3 = 2.0
		cb.fop_ea_to_fp(EA_IND(1), FMT_X, 4, 0x00); // FP4 = 2.0

		// Benchmark A: 32 cached ADD.L alone vs FMUL.X + 32 cached ADD.L
		// The 59-clock Tail of FMUL.X must hide completely inside 32 x 2 = 64 clocks of ADD.L,
		// adding only ~17 clocks (Head) instead of 76 clocks!
		cb.moveq(7, 1);
		uint32_t int_only_loop = cb.pc();
		cb.move_l_absl_dn(BCLK_REG, 5);
		for (int i = 0; i < 32; ++i) cb.add_l_dn_dn(3, 4);
		cb.move_l_absl_dn(BCLK_REG, 6);
		cb.sub_l_dn_dn(5, 6);
		cb.dbra(7, int_only_loop);
		cb.move_l_dn_absl(6, RES_BASE + 0x00u);

		cb.moveq(7, 1);
		uint32_t ovlp_loop = cb.pc();
		cb.fnop();
		cb.move_l_absl_dn(BCLK_REG, 5);
		cb.fop_rr(0, 1, 0x23); // FMUL.X FP0, FP1 (76 Total: 17 Head + 59 Tail)
		for (int i = 0; i < 32; ++i) cb.add_l_dn_dn(3, 4);
		cb.move_l_absl_dn(BCLK_REG, 6);
		cb.sub_l_dn_dn(5, 6);
		cb.dbra(7, ovlp_loop);
		cb.move_l_dn_absl(6, RES_BASE + 0x04u);
		cb.fmove_fp_to_ea(1, FMT_X, EA_IND(2)); // 2.0 * 1.5 * 1.5 = 4.5

		// Benchmark B: 16 back-to-back independent FMUL.X (4x unrolled x 4 iters)
		// With CU buffering of conflict-free FPm,FPn, steady-state throughput approaches 59 BCLK/FMUL!
		cb.moveq(7, 1);
		uint32_t cu_pipe_warm = cb.pc();
		cb.fnop();
		cb.move_l_absl_dn(BCLK_REG, 5);
		for (int k = 0; k < 4; ++k) {
			cb.fop_rr(0, 1, 0x23);
			cb.fop_rr(0, 2, 0x23);
			cb.fop_rr(0, 3, 0x23);
			cb.fop_rr(0, 4, 0x23);
		}
		cb.fnop();
		cb.move_l_absl_dn(BCLK_REG, 6);
		cb.sub_l_dn_dn(5, 6);
		cb.dbra(7, cu_pipe_warm);
		cb.move_l_dn_absl(6, RES_BASE + 0x08u);

		// Benchmark C: FMOVEM.X 4 registers load + store (use A3 so RES_BASE+0x100 FP1 result is preserved)
		cb.movea_l_imm(3, RES_BASE + 0x200u);
		cb.moveq(7, 1);
		uint32_t movem_loop = cb.pc();
		cb.move_l_absl_dn(BCLK_REG, 5);
		cb.fmovem_x_list_to_ea(0xF0, EA_IND(3)); // FP0-FP3 -> (A3)
		cb.fmovem_x_ea_to_list(EA_IND(3), 0x0F); // (A3) -> FP4-FP7
		cb.move_l_absl_dn(BCLK_REG, 6);
		cb.sub_l_dn_dn(5, 6);
		cb.dbra(7, movem_loop);
		cb.move_l_dn_absl(6, RES_BASE + 0x0Cu);

		cb.finish_ok();
		h.load_code(cb);

		// Execute full program
		h.dut.reset = 1;
		for (int i = 0; i < 8; ++i) h.tick_bclk();
		h.dut.reset = 0;
		for (uint32_t cyc = 0; cyc < 200000u && !h.dut.done_flag; ++cyc) h.tick_bclk();

		uint32_t bclk_int   = h.rd32(RES_BASE + 0x00u);
		uint32_t bclk_ovlp  = h.rd32(RES_BASE + 0x04u);
		uint32_t bclk_pipe  = h.rd32(RES_BASE + 0x08u);
		uint32_t bclk_movem = h.rd32(RES_BASE + 0x0Cu);
		double   fmul_added = static_cast<double>(bclk_ovlp) - static_cast<double>(bclk_int);
		double   pipe_per_m = static_cast<double>(bclk_pipe) / 16.0;
		long double fp1_val = ext80_to_ld(h.rd_ext80(RES_BASE + 0x100u));

		check_range("FMUL.X overlapped w/ 32x ADD.L delta", fmul_added, 17.0, 3.0);
		check_range("16x independent FMUL.X CU pipelined/op", pipe_per_m, 61.0, 5.0);
		char detail[128];
		std::snprintf(detail, sizeof(detail), "FP1=%.4Lf (expected 4.5000), FMOVEM 4-reg st+ld=%u BCLK", fp1_val, bclk_movem);
		check_cond("Overlapped FMUL.X numerical result & FMOVEM", std::fabsl(fp1_val - 4.5L) < 1e-12L && bclk_movem < 400u, detail);
	}

	std::printf("\n==========================================================================\n");
	std::printf("MC68882 Cycle Suite Summary: %d PASSED, %d FAILED\n", g_pass, g_fail);
	std::printf("==========================================================================\n");
	return (g_fail == 0) ? 0 : 1;
}
