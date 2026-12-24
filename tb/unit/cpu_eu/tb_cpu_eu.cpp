#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#include "Vtb_cpu_eu.h"
#include "verilated.h"

namespace {

// Matches mc68030_pkg::op_size_t
constexpr uint8_t SZ_BYTE = 0;
constexpr uint8_t SZ_WORD = 1;
constexpr uint8_t SZ_LONG = 2;

// Matches mc68030_pkg::eu_op_t
enum EuOp : uint8_t {
	EU_PASS_A = 0, EU_PASS_B = 1,
	EU_ADD = 2, EU_ADDX = 3, EU_SUB = 4, EU_SUB_REV = 5, EU_SUBX = 6,
	EU_CMP = 7, EU_NEG = 8, EU_NEGX = 9,
	EU_AND = 10, EU_OR = 11, EU_EOR = 12, EU_NOT = 13, EU_CLR = 14, EU_TST = 15,
	EU_EXT_W = 16, EU_EXT_L = 17, EU_EXTB_L = 18, EU_SWAP = 19,
	EU_ABCD = 20, EU_SBCD = 21, EU_NBCD = 22, EU_PACK = 23, EU_UNPK = 24,
	EU_TAS = 25, EU_BSET = 26, EU_BCLR = 27, EU_BCHG = 28, EU_BTST = 29,
	EU_CHK = 30, EU_CHK2_LO = 31, EU_CHK2_HI = 32,
	EU_ASL = 33, EU_ASR = 34, EU_LSL = 35, EU_LSR = 36,
	EU_ROL = 37, EU_ROR = 38, EU_ROXL = 39, EU_ROXR = 40,
	EU_BFTST = 41, EU_BFEXTU = 42, EU_BFEXTS = 43, EU_BFCHG = 44,
	EU_BFCLR = 45, EU_BFSET = 46, EU_BFINS = 47, EU_BFFFO = 48,
	EU_PMMU_FIELD = 49,
	EU_MUL_START = 50, EU_MUL_DONE = 51,
	EU_DIV_START = 52, EU_DIV_DONE = 53,
	EU_RES_HI = 54, EU_MASK_CLR_BIT = 55
};

// Matches mc68030_pkg::cc_mode_t
enum CcMode : uint8_t {
	CC_KEEP = 0, CC_LOGIC = 1, CC_ADD = 2, CC_SUB = 3, CC_CMP = 4,
	CC_ADDX = 5, CC_SUBX = 6, CC_BCD = 7, CC_SHIFT = 8, CC_BIT = 9,
	CC_BF = 10, CC_MUL = 11, CC_DIV = 12, CC_CHK = 13, CC_CHK2 = 14
};

uint64_t g_checks = 0;
uint64_t g_errors = 0;

void fail_msg(const char* tag, uint64_t got, uint64_t exp) {
	if (g_errors < 20) {
		std::fprintf(stderr, "FAIL [%s]: got=0x%08llx exp=0x%08llx\n",
		             tag, (unsigned long long)got, (unsigned long long)exp);
	}
	++g_errors;
}

inline void check_eq(const char* tag, uint64_t got, uint64_t exp) {
	++g_checks;
	if (got != exp) fail_msg(tag, got, exp);
}

void tick(Vtb_cpu_eu* tb) {
	tb->clk = 0;
	tb->eval();
	tb->clk = 1;
	tb->eval();
}

void reset_dut(Vtb_cpu_eu* tb) {
	tb->ce = 1;
	tb->reset = 1;
	tb->rf_d_we = 0;
	tb->eu_op = EU_PASS_A;
	tb->eu_cc_mode = CC_KEEP;
	tick(tb);
	tick(tb);
	tb->reset = 0;
	tb->eval();
}

uint32_t sz_mask(uint8_t sz) {
	if (sz == SZ_BYTE) return 0x000000FFu;
	if (sz == SZ_WORD) return 0x0000FFFFu;
	return 0xFFFFFFFFu;
}

int32_t sext_sz(uint32_t v, uint8_t sz) {
	if (sz == SZ_BYTE) return (int32_t)(int8_t)(v & 0xFFu);
	if (sz == SZ_WORD) return (int32_t)(int16_t)(v & 0xFFFFu);
	return (int32_t)v;
}

// ---------------------------------------------------------------------------
// 1. Register File tests: banking, sub-word merges, sign-ext, deferred bypass
// ---------------------------------------------------------------------------
void test_regfile(Vtb_cpu_eu* tb, std::mt19937& rng) {
	reset_dut(tb);
	uint32_t model[32];
	std::memset(model, 0, sizeof(model));

	auto map_sp = [](uint8_t addr, bool raw_sp, bool s, bool m) -> uint8_t {
		if (!raw_sp && addr == 15) return !s ? 15 : (!m ? 16 : 17);
		return addr;
	};

	auto check_dbg = [&]() {
		for (int i = 0; i < 18; ++i) {
			check_eq("rf_dbg_arch", tb->rf_dbg_arch_regs[i], model[i]);
		}
	};

	// Deterministic banking test across USP(15), ISP(16), MSP(17)
	tb->rf_sr_s = 0; tb->rf_sr_m = 0;
	tb->rf_d_we = 1; tb->rf_d_addr = 15; tb->rf_d_raw_sp = 0;
	tb->rf_d_size = SZ_LONG; tb->rf_d_is_areg = 1; tb->rf_d_wdata = 0x11110015u;
	tick(tb);
	model[15] = 0x11110015u;
	// Immediate next-cycle read via deferred bypass
	tb->rf_d_we = 0; tb->rf_a_addr = 15; tb->rf_a_raw_sp = 0;
	tb->rf_b_addr = 15; tb->rf_b_raw_sp = 1;
	tb->eval();
	check_eq("rf_usp_bypass_a", tb->rf_a_rdata, 0x11110015u);
	check_eq("rf_usp_bypass_b", tb->rf_b_rdata, 0x11110015u);
	check_dbg();

	// Write ISP via S=1, M=0
	tb->rf_sr_s = 1; tb->rf_sr_m = 0;
	tb->rf_d_we = 1; tb->rf_d_addr = 15; tb->rf_d_raw_sp = 0;
	tb->rf_d_size = SZ_WORD; tb->rf_d_is_areg = 1; tb->rf_d_wdata = 0x00008123u;
	tick(tb);
	model[16] = 0xFFFF8123u;
	tb->rf_d_we = 0; tb->rf_a_addr = 15; tb->rf_a_raw_sp = 0;
	tb->rf_b_addr = 15; tb->rf_b_raw_sp = 1; // raw USP while in supervisor mode
	tb->eval();
	check_eq("rf_isp_sx_bypass", tb->rf_a_rdata, 0xFFFF8123u);
	check_eq("rf_raw_usp_in_supv", tb->rf_b_rdata, 0x11110015u);
	check_dbg();

	// Write MSP via S=1, M=1
	tb->rf_sr_s = 1; tb->rf_sr_m = 1;
	tb->rf_d_we = 1; tb->rf_d_addr = 15; tb->rf_d_raw_sp = 0;
	tb->rf_d_size = SZ_WORD; tb->rf_d_is_areg = 0; // slot 17 is still an A-reg slot
	tb->rf_d_wdata = 0xDEAD7FFF;
	tick(tb);
	model[17] = 0x00007FFFu;
	tb->rf_d_we = 0; tb->rf_a_addr = 15; tb->rf_a_raw_sp = 0;
	tb->rf_b_addr = 16; tb->rf_b_raw_sp = 1;
	tb->eval();
	check_eq("rf_msp_sx", tb->rf_a_rdata, 0x00007FFFu);
	check_eq("rf_isp_committed", tb->rf_b_rdata, 0xFFFF8123u);
	check_dbg();

	// Back-to-back sub-word lane writes on D0 (.L -> .W -> .B -> .W)
	tb->rf_d_we = 1; tb->rf_d_addr = 0; tb->rf_d_raw_sp = 0;
	tb->rf_d_size = SZ_LONG; tb->rf_d_is_areg = 0; tb->rf_d_wdata = 0xAABBCCDDu;
	tick(tb); model[0] = 0xAABBCCDDu;
	tb->rf_a_addr = 0; tb->rf_a_raw_sp = 0; tb->eval();
	check_eq("rf_d0_l", tb->rf_a_rdata, model[0]);

	tb->rf_d_size = SZ_WORD; tb->rf_d_wdata = 0x12345566u;
	tick(tb); model[0] = (model[0] & 0xFFFF0000u) | 0x5566u;
	tb->eval();
	check_eq("rf_d0_w", tb->rf_a_rdata, model[0]);

	tb->rf_d_size = SZ_BYTE; tb->rf_d_wdata = 0x998877EEu;
	tick(tb); model[0] = (model[0] & 0xFFFFFF00u) | 0xEEu;
	tb->eval();
	check_eq("rf_d0_b", tb->rf_a_rdata, model[0]);

	// Verify ce=0 holds state cleanly
	tb->ce = 0;
	tb->rf_d_we = 1; tb->rf_d_size = SZ_LONG; tb->rf_d_wdata = 0x00000000u;
	tick(tb);
	tb->eval();
	check_eq("rf_ce0_hold", tb->rf_a_rdata, model[0]);
	tb->ce = 1;
	tb->rf_d_we = 0;
	tick(tb);
	tb->eval();
	check_eq("rf_d0_post_commit", tb->rf_a_rdata, model[0]);

	// 20,000 randomized read/write/bank/bypass cycles
	for (int iter = 0; iter < 20000; ++iter) {
		bool sr_s = (rng() & 1u) != 0;
		bool sr_m = (rng() & 1u) != 0;
		bool we   = (rng() % 5) != 0;
		uint8_t d_addr = rng() & 31u;
		bool d_raw = (rng() & 3u) == 0;
		uint8_t d_sz = rng() % 3u;
		bool d_areg = (rng() & 7u) == 0;
		uint32_t wdata = rng();

		uint8_t a_addr = (rng() & 3u) ? (rng() & 31u) : d_addr;
		uint8_t b_addr = (rng() & 3u) ? (rng() & 31u) : d_addr;
		bool a_raw = (rng() & 3u) == 0;
		bool b_raw = (rng() & 3u) == 0;

		tb->rf_sr_s = sr_s;
		tb->rf_sr_m = sr_m;
		tb->rf_a_addr = a_addr;
		tb->rf_a_raw_sp = a_raw;
		tb->rf_b_addr = b_addr;
		tb->rf_b_raw_sp = b_raw;
		tb->rf_d_we = we;
		tb->rf_d_addr = d_addr;
		tb->rf_d_raw_sp = d_raw;
		tb->rf_d_size = d_sz;
		tb->rf_d_is_areg = d_areg;
		tb->rf_d_wdata = wdata;
		tb->eval();

		uint8_t ea = map_sp(a_addr, a_raw, sr_s, sr_m);
		uint8_t eb = map_sp(b_addr, b_raw, sr_s, sr_m);
		check_eq("rf_rand_a", tb->rf_a_rdata, model[ea]);
		check_eq("rf_rand_b", tb->rf_b_rdata, model[eb]);
		if ((iter & 63) == 0) check_dbg();

		tick(tb);
		if (we) {
			uint8_t ed = map_sp(d_addr, d_raw, sr_s, sr_m);
			bool areg_eff = d_areg || (ed >= 8 && ed <= 17);
			if (areg_eff) {
				model[ed] = (d_sz == SZ_WORD) ? (uint32_t)(int32_t)(int16_t)(wdata & 0xFFFFu) : wdata;
			} else if (d_sz == SZ_BYTE) {
				model[ed] = (model[ed] & 0xFFFFFF00u) | (wdata & 0xFFu);
			} else if (d_sz == SZ_WORD) {
				model[ed] = (model[ed] & 0xFFFF0000u) | (wdata & 0xFFFFu);
			} else {
				model[ed] = wdata;
			}
		}
	}
	tb->rf_d_we = 0;
	std::printf("[PASS] Register file: banking, sub-word lanes, deferred bypass (20,000+ cycles)\n");
}

// ---------------------------------------------------------------------------
// 2. Integer ALU / Logic / Bit Ops vs MC68030 ISA reference
// ---------------------------------------------------------------------------
void test_alu_ref(Vtb_cpu_eu* tb, std::mt19937& rng) {
	reset_dut(tb);
	const uint32_t edges[] = {
		0x00000000u, 0x00000001u, 0x0000007Fu, 0x00000080u, 0x000000FFu,
		0x00007FFFu, 0x00008000u, 0x0000FFFFu, 0x7FFFFFFFu, 0x80000000u,
		0xFFFFFFFFu, 0x55555555u, 0xAAAAAAAAu, 0x12345678u, 0x89ABCDEFu
	};

	auto msb_bit = [](uint32_t v, uint8_t sz) -> bool {
		if (sz == SZ_BYTE) return ((v >> 7) & 1u) != 0;
		if (sz == SZ_WORD) return ((v >> 15) & 1u) != 0;
		return ((v >> 31) & 1u) != 0;
	};

	const struct { EuOp eu; CcMode cc; const char* name; } ops[] = {
		{EU_ADD,     CC_ADD,   "ADD"},
		{EU_ADDX,    CC_ADDX,  "ADDX"},
		{EU_SUB,     CC_SUB,   "SUB"},
		{EU_SUB_REV, CC_SUB,   "SUB_REV"},
		{EU_SUBX,    CC_SUBX,  "SUBX"},
		{EU_CMP,     CC_CMP,   "CMP"},
		{EU_NEG,     CC_SUB,   "NEG"},
		{EU_NEGX,    CC_SUBX,  "NEGX"},
		{EU_AND,     CC_LOGIC, "AND"},
		{EU_OR,      CC_LOGIC, "OR"},
		{EU_EOR,     CC_LOGIC, "EOR"},
		{EU_NOT,     CC_LOGIC, "NOT"},
		{EU_CLR,     CC_LOGIC, "CLR"},
		{EU_TST,     CC_LOGIC, "TST"},
		{EU_PASS_A,  CC_LOGIC, "PASS_A"},
	};

	for (const auto& om : ops) {
		for (uint8_t sz = 0; sz <= 2; ++sz) {
			uint32_t m = sz_mask(sz);
			for (int i = 0; i < 400; ++i) {
				uint32_t a = (i < 225) ? edges[i % 15] : rng();
				uint32_t b = (i < 225) ? edges[(i / 15) % 15] : rng();
				uint8_t ccr = rng() & 0x1Fu;

				tb->eu_op = om.eu;
				tb->eu_op_size = sz;
				tb->eu_cc_mode = om.cc;
				tb->eu_op_a = a;
				tb->eu_op_b = b;
				tb->eu_ccr_in = ccr;
				tb->eval();

				uint32_t am = a & m, bm = b & m;
				uint32_t exp_res = a;
				uint8_t exp_ccr = ccr;
				bool x_in = (ccr & 0x10u) != 0;
				bool z_in = (ccr & 0x04u) != 0;

				auto calc_add = [&](uint32_t lhs, uint32_t rhs, bool cin, bool z_and) {
					uint64_t sum = uint64_t(lhs) + uint64_t(rhs) + (cin ? 1ull : 0ull);
					uint32_t r = uint32_t(sum) & m;
					bool c = ((sum >> ((sz == SZ_BYTE) ? 8 : (sz == SZ_WORD) ? 16 : 32)) & 1ull) != 0;
					bool n = msb_bit(r, sz);
					bool z = (r == 0) && (!z_and || z_in);
					bool v = (msb_bit(lhs, sz) == msb_bit(rhs, sz)) && (n != msb_bit(lhs, sz));
					exp_res = r;
					exp_ccr = (c ? 0x11u : 0u) | (n ? 8u : 0u) | (z ? 4u : 0u) | (v ? 2u : 0u);
				};
				auto calc_sub = [&](uint32_t lhs, uint32_t rhs, bool cin, bool z_and, bool keep_x, bool keep_a) {
					uint64_t rhs_c = uint64_t(rhs) + (cin ? 1ull : 0ull);
					uint32_t r = (lhs - uint32_t(rhs_c)) & m;
					bool c = uint64_t(lhs) < rhs_c;
					bool n = msb_bit(r, sz);
					bool z = (r == 0) && (!z_and || z_in);
					bool v = (msb_bit(lhs, sz) != msb_bit(rhs, sz)) && (n != msb_bit(lhs, sz));
					exp_res = keep_a ? a : r;
					uint8_t xbit = keep_x ? (ccr & 0x10u) : (c ? 0x10u : 0u);
					exp_ccr = xbit | (n ? 8u : 0u) | (z ? 4u : 0u) | (v ? 2u : 0u) | (c ? 1u : 0u);
				};
				auto calc_logic = [&](uint32_t r, bool keep_a) {
					exp_res = keep_a ? a : r;
					bool n = msb_bit(r, sz);
					bool z = (r == 0);
					exp_ccr = (ccr & 0x10u) | (n ? 8u : 0u) | (z ? 4u : 0u);
				};

				switch (om.eu) {
					case EU_ADD:     calc_add((sz == SZ_LONG) ? a : am, bm, false, false); break;
					case EU_ADDX:    calc_add((sz == SZ_LONG) ? a : am, bm, x_in, true); break;
					case EU_SUB:     calc_sub((sz == SZ_LONG) ? a : am, bm, false, false, false, false); break;
					case EU_SUB_REV: calc_sub(bm, am, false, false, false, false); break;
					case EU_SUBX:    calc_sub((sz == SZ_LONG) ? a : am, bm, x_in, true, false, false); break;
					case EU_CMP:     calc_sub((sz == SZ_LONG) ? a : am, bm, false, false, true, true); break;
					case EU_NEG:     calc_sub(0u, am, false, false, false, false); break;
					case EU_NEGX:    calc_sub(0u, am, x_in, true, false, false); break;
					case EU_AND:     calc_logic(am & bm, false); break;
					case EU_OR:      calc_logic(am | bm, false); break;
					case EU_EOR:     calc_logic(am ^ bm, false); break;
					case EU_NOT:     calc_logic((~am) & m, false); break;
					case EU_CLR:     calc_logic(0u, false); break;
					case EU_TST:
					case EU_PASS_A:  calc_logic(am, true); break;
					default: break;
				}

				check_eq(om.name, tb->eu_res_lo, exp_res);
				check_eq(om.name, tb->eu_ccr_out, exp_ccr);
			}
		}
	}

	// Fixed-size ops: EXT_W, EXT_L, EXTB_L, SWAP, TAS, PASS_B
	for (int i = 0; i < 1000; ++i) {
		uint32_t a = (i < 15) ? edges[i] : rng();
		uint32_t b = rng();
		uint8_t ccr = rng() & 0x1Fu;
		uint8_t x = ccr & 0x10u;

		// EXT.W
		tb->eu_op = EU_EXT_W; tb->eu_op_size = SZ_WORD; tb->eu_cc_mode = CC_LOGIC;
		tb->eu_op_a = a; tb->eu_ccr_in = ccr;
		tb->eval();
		uint32_t extw = (uint32_t)(uint16_t)(int16_t)(int8_t)(a & 0xFFu);
		uint8_t extw_ccr = x | (((a >> 7) & 1u) ? 8u : 0u) | (((a & 0xFFu) == 0u) ? 4u : 0u);
		check_eq("EXT_W_res", tb->eu_res_lo, extw);
		check_eq("EXT_W_ccr", tb->eu_ccr_out, extw_ccr);

		// EXT.L
		tb->eu_op = EU_EXT_L; tb->eu_op_size = SZ_LONG; tb->eu_cc_mode = CC_LOGIC;
		tb->eval();
		uint32_t extl = (uint32_t)(int32_t)(int16_t)(a & 0xFFFFu);
		uint8_t extl_ccr = x | (((a >> 15) & 1u) ? 8u : 0u) | (((a & 0xFFFFu) == 0u) ? 4u : 0u);
		check_eq("EXT_L_res", tb->eu_res_lo, extl);
		check_eq("EXT_L_ccr", tb->eu_ccr_out, extl_ccr);

		// EXTB.L
		tb->eu_op = EU_EXTB_L; tb->eu_op_size = SZ_LONG; tb->eu_cc_mode = CC_LOGIC;
		tb->eval();
		uint32_t extbl = (uint32_t)(int32_t)(int8_t)(a & 0xFFu);
		check_eq("EXTB_L_res", tb->eu_res_lo, extbl);
		check_eq("EXTB_L_ccr", tb->eu_ccr_out, extw_ccr);

		// SWAP
		tb->eu_op = EU_SWAP; tb->eu_op_size = SZ_LONG; tb->eu_cc_mode = CC_LOGIC;
		tb->eval();
		uint32_t sw = ((a & 0xFFFFu) << 16) | (a >> 16);
		uint8_t sw_ccr = x | (((sw >> 31) & 1u) ? 8u : 0u) | ((sw == 0u) ? 4u : 0u);
		check_eq("SWAP_res", tb->eu_res_lo, sw);
		check_eq("SWAP_ccr", tb->eu_ccr_out, sw_ccr);

		// TAS
		tb->eu_op = EU_TAS; tb->eu_op_size = SZ_BYTE; tb->eu_cc_mode = CC_LOGIC;
		tb->eval();
		uint32_t tas = (a & 0xFFu) | 0x80u;
		check_eq("TAS_res", tb->eu_res_lo, tas);
		check_eq("TAS_ccr", tb->eu_ccr_out, extw_ccr);

		// PASS_B
		tb->eu_op = EU_PASS_B; tb->eu_op_size = SZ_LONG; tb->eu_cc_mode = CC_KEEP;
		tb->eu_op_b = b;
		tb->eval();
		check_eq("PASS_B_res", tb->eu_res_lo, b);
		check_eq("PASS_B_ccr", tb->eu_ccr_out, ccr);
	}

	// Single-bit ops: BTST, BSET, BCLR, BCHG (SZ_BYTE mod 8 and SZ_LONG mod 32)
	const struct { EuOp eu; const char* name; } bops[] = {
		{EU_BTST, "BTST"},
		{EU_BSET, "BSET"},
		{EU_BCLR, "BCLR"},
		{EU_BCHG, "BCHG"},
	};
	for (const auto& bo : bops) {
		for (uint8_t sz : {SZ_BYTE, SZ_LONG}) {
			uint32_t m = sz_mask(sz);
			for (int bit = 0; bit < 64; ++bit) {
				uint32_t a = rng();
				uint8_t ccr = rng() & 0x1Fu;
				tb->eu_op = bo.eu; tb->eu_op_size = sz; tb->eu_cc_mode = CC_BIT;
				tb->eu_op_a = a; tb->eu_op_b = (uint32_t)bit; tb->eu_ccr_in = ccr;
				tb->eval();

				int bidx = (sz == SZ_BYTE) ? (bit & 7) : (bit & 31);
				bool bval = ((a >> bidx) & 1u) != 0;
				uint32_t bmask = 1u << bidx;
				uint32_t exp_r = a & m;
				if (bo.eu == EU_BSET) exp_r |= bmask;
				else if (bo.eu == EU_BCLR) exp_r &= ~bmask;
				else if (bo.eu == EU_BCHG) exp_r ^= bmask;
				uint8_t exp_ccr = (ccr & ~0x04u) | (bval ? 0u : 0x04u);

				check_eq(bo.name, tb->eu_res_lo, exp_r);
				check_eq(bo.name, tb->eu_ccr_out, exp_ccr);
			}
		}
	}
	std::printf("[PASS] Integer ALU, logic, EXT/SWAP/TAS, single-bit ops vs MC68030 ISA\n");
}

// ---------------------------------------------------------------------------
// 3. Exhaustive BCD (all 256 x 256 x 2 pairs) + PACK/UNPK
// ---------------------------------------------------------------------------
void test_bcd_pack_unpk(Vtb_cpu_eu* tb, std::mt19937& rng) {
	auto ref_bcd = [](bool is_sub, uint8_t lhs, uint8_t rhs, uint8_t ccr, uint8_t& res_out) -> uint8_t {
		uint8_t x = (ccr >> 4) & 1u;
		uint8_t z_in = (ccr >> 2) & 1u;
		uint32_t lo5 = (lhs & 0xFu) + (is_sub ? ((~rhs & 0xFu) + (1u - x)) : ((rhs & 0xFu) + x));
		bool lo_adj = is_sub ? ((lo5 & 0x10u) == 0u) : (lo5 > 9u);
		uint32_t raw10 = uint32_t(lhs) + (is_sub ? ((~uint32_t(rhs) & 0x3FFu) + (1u - x)) : (uint32_t(rhs) + x));
		uint32_t cor10 = (raw10 + (lo_adj ? (is_sub ? 0x3FAu : 6u) : 0u)) & 0x3FFu;
		bool abcd_c = ((cor10 >> 4) & 0x3Fu) > 9u;
		bool hi_adj = is_sub ? (((raw10 >> 9) & 1u) != 0) : abcd_c;
		uint8_t hi_fin = (((cor10 >> 4) & 0xFu) + (hi_adj ? (is_sub ? 0xAu : 6u) : 0u)) & 0xFu;
		uint8_t res = uint8_t((hi_fin << 4) | (cor10 & 0xFu));
		bool c = is_sub ? (((cor10 >> 9) & 1u) != 0) : abcd_c;
		res_out = res;
		return uint8_t((c ? 0x11u : 0u) | ((res & 0x80u) ? 8u : 0u) | ((z_in && (res == 0)) ? 4u : 0u));
	};

	tb->eu_op_size = SZ_BYTE;
	tb->eu_cc_mode = CC_BCD;

	// ABCD: all 256 x 256 x 2
	tb->eu_op = EU_ABCD;
	for (int x = 0; x < 2; ++x) {
		for (int a = 0; a < 256; ++a) {
			for (int b = 0; b < 256; ++b) {
				uint8_t ccr = (x << 4) | (((a ^ b) & 1) << 2);
				tb->eu_op_a = a; tb->eu_op_b = b; tb->eu_ccr_in = ccr;
				tb->eval();
				uint8_t exp_r = 0;
				uint8_t exp_c = ref_bcd(false, uint8_t(a), uint8_t(b), ccr, exp_r);
				check_eq("ABCD_res", tb->eu_res_lo, exp_r);
				check_eq("ABCD_ccr", tb->eu_ccr_out, exp_c);
			}
		}
	}

	// SBCD: all 256 x 256 x 2
	tb->eu_op = EU_SBCD;
	for (int x = 0; x < 2; ++x) {
		for (int a = 0; a < 256; ++a) {
			for (int b = 0; b < 256; ++b) {
				uint8_t ccr = (x << 4) | (((a + b) & 1) << 2);
				tb->eu_op_a = a; tb->eu_op_b = b; tb->eu_ccr_in = ccr;
				tb->eval();
				uint8_t exp_r = 0;
				uint8_t exp_c = ref_bcd(true, uint8_t(a), uint8_t(b), ccr, exp_r);
				check_eq("SBCD_res", tb->eu_res_lo, exp_r);
				check_eq("SBCD_ccr", tb->eu_ccr_out, exp_c);
			}
		}
	}

	// NBCD: all 256 x 2 x 2
	tb->eu_op = EU_NBCD;
	for (int x = 0; x < 2; ++x) {
		for (int z = 0; z < 2; ++z) {
			for (int a = 0; a < 256; ++a) {
				uint8_t ccr = (x << 4) | (z << 2);
				tb->eu_op_a = a; tb->eu_op_b = 0; tb->eu_ccr_in = ccr;
				tb->eval();
				uint8_t exp_r = 0;
				uint8_t exp_c = ref_bcd(true, 0u, uint8_t(a), ccr, exp_r);
				check_eq("NBCD_res", tb->eu_res_lo, exp_r);
				check_eq("NBCD_ccr", tb->eu_ccr_out, exp_c);
			}
		}
	}

	// PACK & UNPK
	for (int i = 0; i < 4000; ++i) {
		uint32_t a = rng();
		uint32_t b = rng();
		uint8_t ccr = rng() & 0x1Fu;

		tb->eu_op = EU_PACK; tb->eu_op_size = SZ_WORD; tb->eu_cc_mode = CC_KEEP;
		tb->eu_op_a = a; tb->eu_op_b = b; tb->eu_ccr_in = ccr;
		tb->eval();
		uint16_t padj = (uint16_t)((a & 0xFFFFu) + (b & 0xFFFFu));
		uint32_t pexp = (((padj >> 8) & 0xFu) << 4) | (padj & 0xFu);
		check_eq("PACK_res", tb->eu_res_lo, pexp);
		check_eq("PACK_ccr", tb->eu_ccr_out, ccr);

		tb->eu_op = EU_UNPK; tb->eu_op_size = SZ_BYTE; tb->eu_cc_mode = CC_KEEP;
		tb->eu_op_a = a; tb->eu_op_b = b; tb->eu_ccr_in = ccr;
		tb->eval();
		uint16_t ubase = (uint16_t)((((a >> 4) & 0xFu) << 8) | (a & 0xFu));
		uint32_t uexp = (uint16_t)(ubase + (b & 0xFFFFu));
		check_eq("UNPK_res", tb->eu_res_lo, uexp);
		check_eq("UNPK_ccr", tb->eu_ccr_out, ccr);
	}
	std::printf("[PASS] Exhaustive ABCD (131,072), SBCD (131,072), NBCD (1,024), PACK/UNPK\n");
}

// ---------------------------------------------------------------------------
// 4. Shifts & Rotates across counts 0..63 and .B/.W/.L vs MC68030 ISA reference
// ---------------------------------------------------------------------------
void test_shifts_ref(Vtb_cpu_eu* tb, std::mt19937& rng) {
	const uint32_t samples[] = {
		0x00000000u, 0x00000001u, 0x00000080u, 0x000000C0u, 0x000000FFu,
		0x00007FFFu, 0x00008000u, 0x0000C000u, 0x0000FFFFu,
		0x7FFFFFFFu, 0x80000000u, 0xC0000000u, 0xFFFFFFFFu,
		0xA55AA55Au, 0x12345678u
	};
	const struct { EuOp eu; const char* name; } sops[] = {
		{EU_ASL,  "ASL"},
		{EU_ASR,  "ASR"},
		{EU_LSL,  "LSL"},
		{EU_LSR,  "LSR"},
		{EU_ROL,  "ROL"},
		{EU_ROR,  "ROR"},
		{EU_ROXL, "ROXL"},
		{EU_ROXR, "ROXR"},
	};

	tb->eu_cc_mode = CC_SHIFT;
	for (const auto& so : sops) {
		for (uint8_t sz = 0; sz <= 2; ++sz) {
			int w = (sz == SZ_BYTE) ? 8 : (sz == SZ_WORD) ? 16 : 32;
			uint32_t m = sz_mask(sz);
			for (int cnt = 0; cnt < 64; ++cnt) {
				for (int si = 0; si < 16; ++si) {
					uint32_t val = (si < 15) ? samples[si] : rng();
					uint8_t ccr = ((cnt ^ si) & 1) ? 0x15u : 0x0Au; // alternate X=0/1

					tb->eu_op = so.eu;
					tb->eu_op_size = sz;
					tb->eu_op_a = val;
					tb->eu_op_b = (uint32_t)cnt;
					tb->eu_ccr_in = ccr;
					tb->eval();

					uint32_t v = val & m;
					bool x_in = (ccr & 0x10u) != 0;
					bool x_out = x_in, c_out = false, v_out = false;
					uint32_t r = v;

					if (so.eu == EU_ASL || so.eu == EU_LSL) {
						bool orig_msb = ((v >> (w - 1)) & 1u) != 0;
						for (int k = 0; k < cnt; ++k) {
							c_out = ((r >> (w - 1)) & 1u) != 0;
							r = (r << 1) & m;
							if (((r >> (w - 1)) & 1u) != (orig_msb ? 1u : 0u)) v_out = true;
						}
						if (cnt == 0) { c_out = false; v_out = false; }
						else { x_out = c_out; if (so.eu == EU_LSL) v_out = false; }
					} else if (so.eu == EU_ASR || so.eu == EU_LSR) {
						uint32_t fill = (so.eu == EU_ASR && ((v >> (w - 1)) & 1u)) ? (1u << (w - 1)) : 0u;
						for (int k = 0; k < cnt; ++k) {
							c_out = (r & 1u) != 0;
							r = (r >> 1) | fill;
						}
						if (cnt == 0) c_out = false;
						else x_out = c_out;
					} else if (so.eu == EU_ROL) {
						for (int k = 0; k < cnt; ++k) {
							bool b = ((r >> (w - 1)) & 1u) != 0;
							r = ((r << 1) | (b ? 1u : 0u)) & m;
							c_out = b;
						}
						if (cnt == 0) c_out = false;
					} else if (so.eu == EU_ROR) {
						for (int k = 0; k < cnt; ++k) {
							bool b = (r & 1u) != 0;
							r = (r >> 1) | (b ? (1u << (w - 1)) : 0u);
							c_out = b;
						}
						if (cnt == 0) c_out = false;
					} else if (so.eu == EU_ROXL) {
						bool xbit = x_in;
						for (int k = 0; k < cnt; ++k) {
							bool msb = ((r >> (w - 1)) & 1u) != 0;
							r = ((r << 1) | (xbit ? 1u : 0u)) & m;
							xbit = msb;
						}
						x_out = xbit;
						c_out = xbit;
					} else if (so.eu == EU_ROXR) {
						bool xbit = x_in;
						for (int k = 0; k < cnt; ++k) {
							bool lsb = (r & 1u) != 0;
							r = (r >> 1) | (xbit ? (1u << (w - 1)) : 0u);
							xbit = lsb;
						}
						x_out = xbit;
						c_out = xbit;
					}

					bool n_out = ((r >> (w - 1)) & 1u) != 0;
					bool z_out = (r == 0);
					uint8_t exp_ccr = (x_out ? 0x10u : 0u) | (n_out ? 8u : 0u) |
					                  (z_out ? 4u : 0u) | (v_out ? 2u : 0u) | (c_out ? 1u : 0u);

					check_eq(so.name, tb->eu_res_lo, r);
					check_eq(so.name, tb->eu_ccr_out, exp_ccr);
				}
			}
		}
	}
	std::printf("[PASS] All 8 shifts/rotates x 3 sizes x 64 counts (24,576 vectors) vs MC68030 ISA\n");
}

// ---------------------------------------------------------------------------
// 5. Bitfields (register 32b circular wrap + 5-byte memory window) + PMMU_FIELD
// ---------------------------------------------------------------------------
void test_bitfields(Vtb_cpu_eu* tb, std::mt19937& rng) {
	reset_dut(tb);

	auto run_bf = [&](bool is_reg, uint8_t off, uint8_t w_enc,
	                  uint32_t op_a, uint32_t op_b, uint8_t hi_byte, uint8_t ccr) {
		int w = (w_enc == 0) ? 32 : w_enc;
		uint64_t orig = is_reg
			? ((uint64_t(op_a) << 32) | uint64_t(op_a))
			: ((uint64_t(op_a) << 32) | (uint64_t(hi_byte) << 24));
		uint32_t msb_fld = (uint32_t)((orig << off) >> 32);
		uint32_t fld_u = (w == 32) ? msb_fld : (msb_fld >> (32 - w));
		uint32_t fld_s = (w == 32) ? msb_fld : (uint32_t)(((int32_t)msb_fld) >> (32 - w));
		uint32_t tmask = (w == 32) ? 0xFFFFFFFFu : (0xFFFFFFFFu << (32 - w));
		uint32_t ins_msb = ((w == 32) ? op_b : (op_b << (32 - w))) & tmask;

		uint8_t exp_ccr_rd = (ccr & 0x10u) | ((msb_fld >> 31) << 3) | ((fld_u == 0 ? 1u : 0u) << 2);
		uint8_t exp_ccr_ins = (ccr & 0x10u) | ((ins_msb >> 31) << 3) | ((ins_msb == 0 ? 1u : 0u) << 2);

		int lz = w;
		for (int i = 0; i < w; ++i) {
			if (msb_fld & (1u << (31 - i))) { lz = i; break; }
		}

		auto build_mod = [&](uint32_t mod_msb, uint32_t& out_lo, uint8_t& out_hi) {
			uint64_t wmask64 = 0;
			for (int i = off; i < off + w; ++i) wmask64 |= (1ULL << (63 - i));
			uint64_t mod64 = (uint64_t(mod_msb) << 32) >> off;
			if (is_reg) {
				uint32_t rm = (uint32_t)(wmask64 >> 32) | (uint32_t)(wmask64 & 0xFFFFFFFFu);
				uint32_t rv = ((uint32_t)(mod64 >> 32) & (uint32_t)(wmask64 >> 32)) |
				              ((uint32_t)(mod64 & 0xFFFFFFFFu) & (uint32_t)(wmask64 & 0xFFFFFFFFu));
				out_lo = (op_a & ~rm) | rv;
				out_hi = 0;
			} else {
				uint64_t upd = (orig & ~wmask64) | (mod64 & wmask64);
				out_lo = (uint32_t)(upd >> 32);
				out_hi = (uint8_t)((upd >> 24) & 0xFFu);
			}
		};

		tb->eu_op_size = is_reg ? SZ_LONG : SZ_BYTE;
		tb->eu_cc_mode = CC_BF;
		tb->eu_op_a = op_a;
		tb->eu_op_b = op_b;
		tb->eu_op_hi = uint32_t(hi_byte) << 24;
		tb->eu_bf_offset = off;
		tb->eu_bf_width = w_enc;
		tb->eu_ccr_in = ccr;

		// BFTST
		tb->eu_op = EU_BFTST; tb->eval();
		check_eq("BFTST_res", tb->eu_res_lo, op_a);
		check_eq("BFTST_ccr", tb->eu_ccr_out, exp_ccr_rd);

		// BFEXTU
		tb->eu_op = EU_BFEXTU; tb->eval();
		check_eq("BFEXTU_res", tb->eu_res_lo, fld_u);
		check_eq("BFEXTU_ccr", tb->eu_ccr_out, exp_ccr_rd);

		// BFEXTS
		tb->eu_op = EU_BFEXTS; tb->eval();
		check_eq("BFEXTS_res", tb->eu_res_lo, fld_s);
		check_eq("BFEXTS_ccr", tb->eu_ccr_out, exp_ccr_rd);

		// BFFFO (3-step sequence: EU_BFEXTU extracts field & sets CC_BF, EU_BFFFO returns 6b lz, EU_ADD adds offset)
		tb->eu_op = EU_BFEXTU; tb->eval();
		uint32_t bfffo_fld = tb->eu_res_lo;
		uint8_t  bfffo_ccr = tb->eu_ccr_out;
		tb->eu_op_a = bfffo_fld;
		tb->eu_op = EU_BFFFO; tb->eval();
		check_eq("BFFFO_lz", tb->eu_res_lo, (uint32_t)lz);
		tb->eu_op_a = tb->eu_res_lo;
		tb->eu_op = EU_ADD; tb->eu_op_size = SZ_LONG; tb->eval();
		check_eq("BFFFO_res", tb->eu_res_lo, op_b + (uint32_t)lz);
		check_eq("BFFFO_ccr", bfffo_ccr, exp_ccr_rd);
		tb->eu_op_size = is_reg ? SZ_LONG : SZ_BYTE;
		tb->eu_op_a = op_a;

		// BFCHG / BFCLR / BFSET / BFINS + EU_RES_HI verification
		const struct { EuOp op; uint32_t mod_msb; uint8_t exp_ccr; const char* name; } mops[] = {
			{EU_BFCHG, msb_fld ^ tmask,             exp_ccr_rd,  "BFCHG"},
			{EU_BFCLR, msb_fld & ~tmask,            exp_ccr_rd,  "BFCLR"},
			{EU_BFSET, msb_fld | tmask,             exp_ccr_rd,  "BFSET"},
			{EU_BFINS, (msb_fld & ~tmask) | ins_msb,exp_ccr_ins, "BFINS"},
		};
		for (const auto& mo : mops) {
			uint32_t exp_lo; uint8_t exp_hi;
			build_mod(mo.mod_msb, exp_lo, exp_hi);
			tb->eu_op = mo.op;
			tb->eu_cc_mode = CC_BF;
			tb->eval();
			check_eq(mo.name, tb->eu_res_lo, exp_lo);
			check_eq(mo.name, tb->eu_res_hi, uint32_t(exp_hi) << 24);
			check_eq(mo.name, tb->eu_ccr_out, mo.exp_ccr);
			// Clock to latch res_hi, then verify EU_RES_HI
			tick(tb);
			tb->eu_op = EU_RES_HI;
			tb->eu_cc_mode = CC_KEEP;
			tb->eval();
			check_eq("BF_RES_HI", tb->eu_res_lo, uint32_t(exp_hi) << 24);
		}
	};

	// Exhaustive register grid (32 offsets x 32 widths = 1,024 configs x 8 ops = 8,192)
	for (uint8_t off = 0; off < 32; ++off) {
		for (uint8_t w = 0; w < 32; ++w) {
			run_bf(true, off, w, rng(), rng(), (uint8_t)(rng() & 0xFFu), rng() & 0x1Fu);
		}
	}
	// Exhaustive memory 5-byte grid (8 offsets x 32 widths x 4 samples = 1,024 configs x 8 ops)
	for (int rep = 0; rep < 4; ++rep) {
		for (uint8_t off = 0; off < 8; ++off) {
			for (uint8_t w = 0; w < 32; ++w) {
				uint32_t a = (rep == 0) ? 0u : (rep == 1) ? 0xFFFFFFFFu : rng();
				uint32_t b = (rep == 0) ? 0u : (rep == 1) ? 0xFFFFFFFFu : rng();
				uint8_t hi = (rep == 0) ? 0u : (rep == 1) ? 0xFFu : (uint8_t)(rng() & 0xFFu);
				run_bf(false, off, w, a, b, hi, rng() & 0x1Fu);
			}
		}
	}

	// EU_PMMU_FIELD across offsets 0..31 and widths 0..15
	tb->eu_op = EU_PMMU_FIELD;
	tb->eu_op_size = SZ_LONG;
	tb->eu_cc_mode = CC_KEEP;
	for (uint8_t off = 0; off < 32; ++off) {
		for (uint8_t w = 0; w <= 15; ++w) {
			if (off + w > 32) continue;
			uint32_t la = rng();
			tb->eu_op_a = la;
			tb->eu_bf_offset = off;
			tb->eu_bf_width = w;
			tb->eval();
			uint32_t exp = (w == 0) ? 0u : ((la << off) >> (32 - w));
			check_eq("PMMU_FIELD", tb->eu_res_lo, exp);
		}
	}
	std::printf("[PASS] Bitfields (all 8 ops, reg wrap + 5B mem + EU_RES_HI) & PMMU_FIELD\n");
}

// ---------------------------------------------------------------------------
// 6. CHK and 2-step CHK2/CMP2 (including silicon undocumented N/V flags)
// ---------------------------------------------------------------------------
uint8_t ref_chk2_nv(uint32_t lower, uint32_t upper, uint32_t val) {
	bool n = false, v = false;
	bool ln = (lower >> 31) != 0;
	bool un = (upper >> 31) != 0;
	bool vn = (val >> 31) != 0;
	uint32_t lv = lower - val;
	uint32_t uv = upper - val;
	uint32_t lu = lower - upper;
	bool vl31 = (lv == 0x80000000u) ? true : ((lv >> 31) == 0);
	bool v_lt_l = (lv != 0) && ((vn != ln) ? vn : ((lv >> 31) == 0));
	bool v_gt_l = !v_lt_l;
	bool v_lt_u = (uv != 0) && ((vn != un) ? vn : ((uv >> 31) == 0));
	bool v_gt_u = !v_lt_u;
	bool l_gt_u = (lu != 0) && ((ln != un) ? !ln : ((lu >> 31) == 0));

	if (lv == 0 || uv == 0) {
		n = false; v = false;
	} else if (ln && !un) {
		if (v_lt_l) n = true;
		if (!vn && v_lt_u) n = true;
		if (!vn && ((lv >> 31) == 0)) { v = true; n = v_gt_u; }
	} else if (!ln && un) {
		if (!vn) n = true;
		if (v_gt_u) n = true;
		if (v_gt_l && ((uv >> 31) == 0)) { v = true; n = false; }
	} else if (!ln && !un && l_gt_u) {
		if (v_gt_u && v_lt_l) n = true;
		if (vn && ((lv >> 31) != 0)) v = true;
		if (vn && ((lv >> 31) == 0)) n = true;
	} else if (!ln && !un) {
		if (!vn && v_lt_l) n = true;
		if (v_gt_u) n = true;
		if (vn && ((uv >> 31) != 0)) { v = true; n = true; }
	} else if (l_gt_u) {
		if (!vn) n = true;
		if (v_gt_u && v_lt_l) n = true;
		if (!vn && vl31) { n = false; v = true; }
	} else {
		if (v_lt_l) n = true;
		if (vn && v_gt_u) n = true;
		if (!vn && vl31) { n = true; v = true; }
	}
	return (uint8_t)((n ? 8 : 0) | (v ? 2 : 0));
}

void test_chk_chk2(Vtb_cpu_eu* tb, std::mt19937& rng) {
	reset_dut(tb);
	const uint32_t edges[] = {
		0u, 1u, 0x7Fu, 0x80u, 0xFFu, 0x7FFFu, 0x8000u, 0xFFFFu,
		0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu, 0x40000000u, 0xC0000000u
	};

	// CHK across .W and .L
	for (uint8_t sz : {SZ_WORD, SZ_LONG}) {
		for (int i = 0; i < 3000; ++i) {
			uint32_t val = (i < 169) ? edges[i % 13] : rng();
			uint32_t bnd = (i < 169) ? edges[(i / 13) % 13] : rng();
			uint8_t ccr  = rng() & 0x1Fu;

			tb->eu_op = EU_CHK; tb->eu_op_size = sz; tb->eu_cc_mode = CC_CHK;
			tb->eu_op_a = val; tb->eu_op_b = bnd; tb->eu_ccr_in = ccr;
			tb->eval();

			int32_t sv = sext_sz(val, sz);
			int32_t sb = sext_sz(bnd, sz);
			uint32_t d = (uint32_t)sb - (uint32_t)sv;
			bool out_of = (sv < 0) || (sv > sb);
			bool d_msb = (sz == SZ_WORD) ? (((d >> 15) & 1u) != 0) : (((d >> 31) & 1u) != 0);
			bool ovf = out_of && (((sv < 0) != (sb < 0)) && (d_msb != (sb < 0)));
			bool cf  = out_of && ((sv < 0) ? ((sv > sb) || (sb >= 0)) : (sb >= 0));
			uint8_t exp_ccr = (ccr & 0x10u) |
			                  ((sv < 0) ? 8u : 0u) |
			                  ((sv == 0) ? 4u : 0u) |
			                  (ovf ? 2u : 0u) |
			                  (cf ? 1u : 0u);
			check_eq("CHK_trap", tb->eu_chk_trap, out_of ? 1u : 0u);
			check_eq("CHK_ccr",  tb->eu_ccr_out,  exp_ccr);
		}
	}

	// 2-step CHK2 / CMP2 across .B, .W, .L
	for (uint8_t sz = 0; sz <= 2; ++sz) {
		uint32_t m = sz_mask(sz);
		for (int i = 0; i < 4000; ++i) {
			uint32_t lo  = (i < 1000) ? edges[rng() % 13] : rng();
			uint32_t hi  = (i < 1000) ? edges[rng() % 13] : rng();
			uint32_t val = (i < 1000) ? edges[rng() % 13] : rng();
			if ((i & 31) == 0) val = lo;
			if ((i & 31) == 1) val = hi;
			if ((i & 31) == 2) hi  = lo;
			if ((i & 31) == 3 && sz == SZ_LONG) { lo = 0x80000000u; val = 0u; } // lv == 0x80000000
			uint8_t ccr = rng() & 0x1Fu;

			// Step 1: EU_CHK2_LO
			tb->eu_op = EU_CHK2_LO; tb->eu_op_size = sz; tb->eu_cc_mode = CC_KEEP;
			tb->eu_op_a = val; tb->eu_op_b = lo; tb->eu_ccr_in = ccr;
			tick(tb);

			// Step 2: EU_CHK2_HI
			tb->eu_op = EU_CHK2_HI; tb->eu_op_size = sz; tb->eu_cc_mode = CC_CHK2;
			tb->eu_op_a = val; tb->eu_op_b = hi; tb->eu_ccr_in = ccr;
			tb->eval();

			uint32_t lou = lo & m, hiu = hi & m, vu = val & m;
			bool exp_z = (vu == lou) || (vu == hiu);
			bool exp_c = (lou <= hiu) ? ((vu < lou) || (vu > hiu)) : ((vu > hiu) && (vu < lou));
			uint8_t exp_nv = ref_chk2_nv((uint32_t)sext_sz(lo, sz),
			                             (uint32_t)sext_sz(hi, sz),
			                             (uint32_t)sext_sz(val, sz));
			uint8_t exp_ccr = (ccr & 0x10u) | exp_nv | (exp_z ? 4u : 0u) | (exp_c ? 1u : 0u);
			check_eq("CHK2_trap", tb->eu_chk_trap, exp_c ? 1u : 0u);
			check_eq("CHK2_ccr",  tb->eu_ccr_out,  exp_ccr);
		}
	}
	std::printf("[PASS] CHK (6,000 vectors) & 2-step CHK2/CMP2 (12,000 vectors, silicon N/V)\n");
}

// ---------------------------------------------------------------------------
// 7. MOVEM Priority Helper & M68000 ir_cc_cond Evaluator
// ---------------------------------------------------------------------------
void test_movem_and_cc(Vtb_cpu_eu* tb) {
	// Exhaustive 16 conditions x 32 CCR combinations = 512
	for (uint8_t ccr = 0; ccr < 32; ++ccr) {
		bool n = (ccr >> 3) & 1u;
		bool z = (ccr >> 2) & 1u;
		bool v = (ccr >> 1) & 1u;
		bool c = (ccr >> 0) & 1u;
		bool exp[16] = {
			true, false, (!c && !z), (c || z), !c, c, !z, z,
			!v, v, !n, n, (n == v), (n != v), (!z && (n == v)), (z || (n != v))
		};
		tb->eu_ccr_in = ccr;
		for (uint8_t cond = 0; cond < 16; ++cond) {
			tb->eu_ir_cc_cond = cond;
			tb->eval();
			check_eq("ir_cc_true", tb->eu_ir_cc_true, exp[cond] ? 1u : 0u);
		}
	}

	// MOVEM mask iteration for normal & predecrement order across all 16 single-bit & multi-bit masks
	tb->eu_op = EU_MASK_CLR_BIT;
	tb->eu_cc_mode = CC_KEEP;
	for (int predec = 0; predec < 2; ++predec) {
		tb->eu_movem_predec_dir = predec;
		uint16_t mask = 0xFFFFu;
		for (int step = 0; step < 16; ++step) {
			tb->eu_op_a = mask;
			tb->eval();
			check_eq("movem_nz", tb->eu_movem_mask_nz, 1u);
			uint8_t exp_reg = predec ? (15 - step) : step;
			check_eq("movem_reg", tb->eu_movem_reg_idx, exp_reg);
			mask = (uint16_t)tb->eu_res_lo;
		}
		tb->eu_op_a = mask;
		tb->eval();
		check_eq("movem_done_z", tb->eu_movem_mask_nz, 0u);
		check_eq("movem_done_mask", mask, 0u);
	}
	// Spot-check all 65,536 masks
	for (uint32_t m = 0; m < 65536u; ++m) {
		tb->eu_op_a = m;
		tb->eu_movem_predec_dir = (m & 1u);
		tb->eval();
		check_eq("movem_all_nz", tb->eu_movem_mask_nz, m != 0 ? 1u : 0u);
		if (m != 0) {
			int lsb = __builtin_ctz(m);
			uint8_t exp_reg = (m & 1u) ? (15 - lsb) : lsb;
			check_eq("movem_all_reg", tb->eu_movem_reg_idx, exp_reg);
			check_eq("movem_all_clr", tb->eu_res_lo, m & ~(1u << lsb));
		}
	}
	std::printf("[PASS] M68000 ir_cc_cond (512 exhaustive) & MOVEM mask helper (65,536 masks)\n");
}

// ---------------------------------------------------------------------------
// 8. Iterative Radix-4 Booth MUL & Non-Restoring 64/32 DIV vs MC68030 ISA
// ---------------------------------------------------------------------------
void test_muldiv_ref(Vtb_cpu_eu* tb, std::mt19937& rng) {
	reset_dut(tb);

	auto run_mul = [&](uint8_t sz, bool sgn, bool is64, bool hold_start,
	                   uint32_t a, uint32_t b, uint8_t ccr) {
		uint64_t prod64 = 0;
		if (sz == SZ_WORD) {
			if (sgn) {
				int64_t sa = int16_t(a & 0xFFFFu);
				int64_t sb = int16_t(b & 0xFFFFu);
				prod64 = uint64_t(sa * sb);
			} else {
				prod64 = uint64_t(a & 0xFFFFu) * uint64_t(b & 0xFFFFu);
			}
		} else if (sgn) {
			prod64 = uint64_t(int64_t(int32_t(a)) * int64_t(int32_t(b)));
		} else {
			prod64 = uint64_t(a) * uint64_t(b);
		}
		uint32_t ref_lo = uint32_t(prod64 & 0xFFFFFFFFull);
		uint32_t ref_hi = uint32_t(prod64 >> 32);

		// Launch DUT EU_MUL_START
		tb->eu_op = EU_MUL_START; tb->eu_op_size = sz; tb->eu_cc_mode = CC_KEEP;
		tb->eu_op_a = a; tb->eu_op_b = b; tb->eu_op_hi = 0;
		tb->eu_muldiv_signed = sgn; tb->eu_muldiv_64 = is64; tb->eu_ccr_in = ccr;
		tb->eval();
		check_eq("MUL_start_busy", tb->eu_busy, 1u);

		tick(tb);
		int cycles = 1;
		if (!hold_start) tb->eu_op = EU_MUL_DONE;

		while (cycles < 64) {
			if (!tb->eu_busy) break;
			tick(tb);
			++cycles;
		}
		if (hold_start) {
			tick(tb);
			tb->eu_op = EU_MUL_DONE;
			tb->eval();
		}
		tb->eu_cc_mode = CC_MUL;
		tb->eval();

		check_eq("MUL_cycles_ok", (cycles >= 14 && cycles <= 26) ? 1u : 0u, 1u);
		check_eq("MUL_res_lo", tb->eu_res_lo, ref_lo);
		if (sz == SZ_LONG) {
			check_eq("MUL_res_hi", tb->eu_res_hi, ref_hi);
		}

		bool exp_n, exp_z, exp_v;
		if (sz == SZ_LONG && is64) {
			exp_n = (ref_hi >> 31) != 0;
			exp_z = (ref_hi == 0) && (ref_lo == 0);
			exp_v = false;
		} else {
			exp_n = (ref_lo >> 31) != 0;
			exp_z = (ref_lo == 0);
			if (sz == SZ_LONG) {
				exp_v = sgn ? (ref_hi != (exp_n ? 0xFFFFFFFFu : 0u)) : (ref_hi != 0u);
			} else {
				exp_v = false;
			}
		}
		uint8_t exp_ccr = (ccr & 0x10u) | (exp_n ? 8u : 0u) | (exp_z ? 4u : 0u) | (exp_v ? 2u : 0u);
		check_eq("MUL_ccr", tb->eu_ccr_out, exp_ccr);

		tb->eu_op = EU_RES_HI; tb->eu_cc_mode = CC_KEEP; tb->eval();
		if (sz == SZ_LONG) check_eq("MUL_EU_RES_HI", tb->eu_res_lo, ref_hi);
	};

	auto run_div = [&](uint8_t sz, bool sgn, bool is64, bool hold_start,
	                   uint32_t hi, uint32_t lo, uint32_t dvr, uint8_t ccr) {
		bool is_zero = (sz == SZ_WORD) ? ((dvr & 0xFFFFu) == 0) : (dvr == 0);

		tb->eu_op = EU_DIV_START; tb->eu_op_size = sz; tb->eu_cc_mode = CC_KEEP;
		tb->eu_op_a = lo; tb->eu_op_b = dvr; tb->eu_op_hi = hi;
		tb->eu_muldiv_signed = sgn; tb->eu_muldiv_64 = is64; tb->eu_ccr_in = ccr;
		tb->eval();

		if (is_zero) {
			check_eq("DIV_zero_flag", tb->eu_div_zero, 1u);
			check_eq("DIV_zero_not_busy", tb->eu_busy, 0u);
			tick(tb);
			tb->eu_op = EU_PASS_A; tb->eval();
			check_eq("DIV_zero_latched", tb->eu_div_zero, 1u);
			return;
		}
		check_eq("DIV_nz_flag", tb->eu_div_zero, 0u);
		check_eq("DIV_start_busy", tb->eu_busy, 1u);

		// Pure 64/32 reference division
		uint32_t ref_q = 0, ref_r = 0;
		bool exp_ovf = false;
		if (sgn) {
			int64_t dvd = (sz == SZ_WORD || !is64)
				? int64_t(int32_t(lo))
				: int64_t((uint64_t(hi) << 32) | lo);
			int64_t dv = (sz == SZ_WORD) ? int64_t(int16_t(dvr & 0xFFFFu)) : int64_t(int32_t(dvr));
			bool q_neg = (dvd < 0) ^ (dv < 0);
			bool r_neg = (dvd < 0);
			uint64_t udvd = (dvd < 0) ? (0ull - uint64_t(dvd)) : uint64_t(dvd);
			uint64_t udv  = (dv < 0)  ? (0ull - uint64_t(dv))  : uint64_t(dv);
			uint64_t uq = udvd / udv;
			uint64_t ur = udvd % udv;
			if (sz == SZ_WORD) {
				if (q_neg ? (uq > 0x8000ull) : (uq > 0x7FFFull)) exp_ovf = true;
			} else {
				if (q_neg ? (uq > 0x80000000ull) : (uq > 0x7FFFFFFFull)) exp_ovf = true;
			}
			ref_q = q_neg ? uint32_t(0u - uint32_t(uq)) : uint32_t(uq);
			ref_r = r_neg ? uint32_t(0u - uint32_t(ur)) : uint32_t(ur);
		} else {
			uint64_t udvd = (sz == SZ_WORD || !is64)
				? uint64_t(lo)
				: ((uint64_t(hi) << 32) | lo);
			uint64_t udv = (sz == SZ_WORD) ? uint64_t(dvr & 0xFFFFu) : uint64_t(dvr);
			uint64_t uq = udvd / udv;
			uint64_t ur = udvd % udv;
			if (sz == SZ_WORD) {
				if (uq > 0xFFFFull) exp_ovf = true;
			} else {
				if (uq > 0xFFFFFFFFull) exp_ovf = true;
			}
			ref_q = uint32_t(uq);
			ref_r = uint32_t(ur);
		}

		tick(tb);
		int cycles = 1;
		if (!hold_start) tb->eu_op = EU_DIV_DONE;

		while (cycles < 64) {
			if (!tb->eu_busy) break;
			tick(tb);
			++cycles;
		}
		if (hold_start) {
			tick(tb);
			tb->eu_op = EU_DIV_DONE;
			tb->eval();
		}
		tb->eu_cc_mode = CC_DIV;
		tb->eval();

		check_eq("DIV_ovf", tb->eu_div_ovf, exp_ovf ? 1u : 0u);
		if (exp_ovf) {
			uint8_t exp_ccr = (ccr & 0x10u) | 0x0Au; // N=1, Z=0, V=1, C=0
			check_eq("DIV_ovf_ccr", tb->eu_ccr_out, exp_ccr);
		} else {
			if (sz == SZ_WORD) {
				uint32_t exp_pack = ((ref_r & 0xFFFFu) << 16) | (ref_q & 0xFFFFu);
				check_eq("DIV_W_res", tb->eu_res_lo, exp_pack);
				bool n = ((ref_q >> 15) & 1u) != 0;
				bool z = (ref_q & 0xFFFFu) == 0;
				uint8_t exp_ccr = (ccr & 0x10u) | (n ? 8u : 0u) | (z ? 4u : 0u);
				check_eq("DIV_W_ccr", tb->eu_ccr_out, exp_ccr);
			} else {
				check_eq("DIV_L_q", tb->eu_res_lo, ref_q);
				check_eq("DIV_L_r", tb->eu_res_hi, ref_r);
				bool n = (ref_q >> 31) != 0;
				bool z = (ref_q == 0);
				uint8_t exp_ccr = (ccr & 0x10u) | (n ? 8u : 0u) | (z ? 4u : 0u);
				check_eq("DIV_L_ccr", tb->eu_ccr_out, exp_ccr);
				tb->eu_op = EU_RES_HI; tb->eu_cc_mode = CC_KEEP; tb->eval();
				check_eq("DIV_EU_RES_HI", tb->eu_res_lo, ref_r);
			}
		}
	};

	// Edge cases for MUL
	const uint32_t mul_edges[] = {
		0u, 1u, 2u, 0x7FFFu, 0x8000u, 0xFFFFu,
		0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFEu, 0xFFFFFFFFu, 0x12345678u, 0xDEADBEEFu
	};
	for (uint32_t a : mul_edges) {
		for (uint32_t b : mul_edges) {
			run_mul(SZ_WORD, false, false, false, a, b, 0x15u);
			run_mul(SZ_WORD, true,  false, true,  a, b, 0x0Au);
			run_mul(SZ_LONG, false, false, false, a, b, 0x1Fu);
			run_mul(SZ_LONG, false, true,  true,  a, b, 0x00u);
			run_mul(SZ_LONG, true,  false, true,  a, b, 0x10u);
			run_mul(SZ_LONG, true,  true,  false, a, b, 0x05u);
		}
	}
	for (int i = 0; i < 2000; ++i) {
		run_mul((i & 1) ? SZ_LONG : SZ_WORD, (i & 2) != 0, (i & 4) != 0, (i & 8) != 0,
		        rng(), rng(), rng() & 0x1Fu);
	}

	// Edge cases for DIV (including /0, 0x80000000/-1, negative zero remainder, 64-bit boundaries)
	run_div(SZ_WORD, false, false, false, 0, 0x12345678u, 0xFFFF0000u, 0x15u); // .W div by 0
	run_div(SZ_WORD, true,  false, true,  0, 0x80000000u, 0x00000000u, 0x0Au); // .W div by 0
	run_div(SZ_LONG, false, true,  false, 0x11111111u, 0x22222222u, 0u, 0x1Fu); // .L div by 0
	run_div(SZ_LONG, true,  false, false, 0, 0x80000000u, 0xFFFFFFFFu, 0x15u); // -2^31 / -1 ovf
	run_div(SZ_LONG, true,  false, true,  0, 0x80000000u, 0x00000001u, 0x0Au); // -2^31 / +1 ok
	run_div(SZ_LONG, true,  true,  false, 0xC0000000u, 0x00000000u, 0x80000000u, 0x10u); // -2^62 / -2^31 ovf
	run_div(SZ_LONG, true,  true,  true,  0x40000000u, 0x00000000u, 0x80000000u, 0x05u); // +2^62 / -2^31 = -2^31 ok
	run_div(SZ_LONG, false, true,  false, 0xFFFFFFFEu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x1Fu); // max non-ovf unsigned 64/32
	run_div(SZ_LONG, false, true,  true,  0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00u); // immediate ovf
	run_div(SZ_LONG, true,  false, false, 0, (uint32_t)-7, 2u, 0x10u);
	run_div(SZ_LONG, true,  false, false, 0, (uint32_t)-6, 2u, 0x10u); // negative dividend, zero remainder
	run_div(SZ_LONG, true,  false, false, 0, 7u, (uint32_t)-2, 0x10u);
	run_div(SZ_LONG, true,  false, false, 0, (uint32_t)-7, (uint32_t)-2, 0x10u);
	run_div(SZ_LONG, true,  false, false, 0, (uint32_t)-1, 2u, 0x10u); // zero quotient, negative remainder
	run_div(SZ_WORD, false, false, false, 0, 0x00010000u, 1u, 0x00u); // .W unsigned ovf
	run_div(SZ_WORD, false, false, false, 0, 0x0000FFFFu, 1u, 0x00u); // .W unsigned max ok
	run_div(SZ_WORD, true,  false, false, 0, 0xFFFF8000u, 0xFFFFu, 0x00u); // -32768 / -1 ovf
	run_div(SZ_WORD, true,  false, false, 0, 0xFFFF8000u, 0x0001u, 0x00u); // -32768 / +1 ok
	run_div(SZ_WORD, true,  false, true,  0, 0x00007FFFu, 0x0001u, 0x00u); // +32767 / +1 ok
	run_div(SZ_WORD, true,  false, true,  0, 0x00008000u, 0x0001u, 0x00u); // +32768 / +1 ovf

	for (int i = 0; i < 2000; ++i) {
		uint8_t sz = (i & 1) ? SZ_LONG : SZ_WORD;
		bool sgn   = (i & 2) != 0;
		bool is64  = (i & 4) != 0;
		bool hold  = (i & 8) != 0;
		uint32_t dvr = rng();
		if ((i % 7) == 0) dvr = (dvr & 0xFFFFu) | 1u;
		uint32_t lo = rng();
		uint32_t hi = rng();
		// Bias half of 64-bit cases to be non-overflowing so we exercise full quotient/remainder range
		if (sz == SZ_LONG && is64 && (i & 16) && dvr != 0) {
			uint32_t mag = (sgn && (dvr >> 31)) ? (0u - dvr) : dvr;
			if (mag > 1) {
				uint32_t hmag = rng() % (sgn ? std::max(1u, mag >> 1) : mag);
				hi = (sgn && (rng() & 1u)) ? (0u - hmag - 1u) : hmag;
			}
		} else if (sz == SZ_WORD && (i & 16)) {
			uint32_t dm = dvr & 0xFFFFu;
			if (dm == 0) dm = 1;
			if (sgn) {
				int32_t sd = (int16_t)dm;
				int32_t q = (int16_t)(rng() & 0xFFFFu);
				int32_t r = (sd != 0) ? ((int32_t)(rng() % (uint32_t)std::abs(sd)) * (q < 0 ? -1 : 1)) : 0;
				lo = (uint32_t)(q * sd + r);
			} else {
				lo = (rng() & 0xFFFFu) * dm + (rng() % dm);
			}
		}
		run_div(sz, sgn, is64, hold, hi, lo, dvr, rng() & 0x1Fu);
	}
	std::printf("[PASS] Iterative Radix-4 Booth MUL (2,864) & Non-Restoring 64/32 DIV (2,020) vs MC68030 ISA\n");
}

} // namespace

int main(int argc, char** argv) {
	Verilated::commandArgs(argc, argv);
	auto* tb = new Vtb_cpu_eu;
	std::mt19937 rng(0x68030202u);

	test_regfile(tb, rng);
	test_alu_ref(tb, rng);
	test_bcd_pack_unpk(tb, rng);
	test_shifts_ref(tb, rng);
	test_bitfields(tb, rng);
	test_chk_chk2(tb, rng);
	test_movem_and_cc(tb);
	test_muldiv_ref(tb, rng);

	delete tb;

	std::printf("\nSUMMARY: %llu checks, %llu errors\n",
	            (unsigned long long)g_checks, (unsigned long long)g_errors);
	if (g_errors != 0) {
		std::fprintf(stderr, "FAILED with %llu errors\n", (unsigned long long)g_errors);
		return 1;
	}
	std::printf("ALL TESTS PASSED\n");
	return 0;
}
