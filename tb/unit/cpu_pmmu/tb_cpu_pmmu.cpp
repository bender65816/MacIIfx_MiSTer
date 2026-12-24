// Unit testbench for mc68030_pmmu (MC68030UM/AD Section 9).

#include "Vtb_cpu_pmmu.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <vector>

// Matches mc68030_pkg::pmmu_op_t
enum PmmuOp : uint8_t {
	PMMU_NOP         = 0,
	PMMU_REG_RD      = 1,
	PMMU_REG_WR      = 2,
	PMMU_PFLUSHA     = 3,
	PMMU_PFLUSH_FC   = 4,
	PMMU_PFLUSH_FCEA = 5,
	PMMU_PTEST0      = 6,
	PMMU_WALK_INIT   = 7,
	PMMU_WALK_STEP   = 8,
	PMMU_ATC_LOAD    = 9,
	PMMU_PTEST_FIN   = 10,
	PMMU_PLOAD_INIT  = 11
};

enum RegSel : uint8_t {
	REG_TC    = 0,
	REG_SRP   = 1,
	REG_CRP   = 2,
	REG_TT0   = 3,
	REG_TT1   = 4,
	REG_MMUSR = 5
};

// MMUSR bit masks (MC68030UM Figure 9-5)
static constexpr uint16_t MMUSR_B = 0x8000;
static constexpr uint16_t MMUSR_L = 0x4000;
static constexpr uint16_t MMUSR_S = 0x2000;
static constexpr uint16_t MMUSR_W = 0x0800;
static constexpr uint16_t MMUSR_I = 0x0400;
static constexpr uint16_t MMUSR_M = 0x0200;
static constexpr uint16_t MMUSR_T = 0x0040;

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, fmt, ...)                                                  \
	do {                                                                       \
		if (cond) {                                                            \
			g_pass++;                                                          \
		} else {                                                               \
			g_fail++;                                                          \
			std::fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __FILE__,          \
			             __LINE__, ##__VA_ARGS__);                             \
		}                                                                      \
	} while (0)

static inline uint32_t make_tc(bool e, bool sre, bool fcl, uint8_t ps,
                               uint8_t is, uint8_t tia, uint8_t tib,
                               uint8_t tic, uint8_t tid) {
	return (uint32_t(e) << 31) | (uint32_t(sre) << 25) | (uint32_t(fcl) << 24) |
	       (uint32_t(ps & 0xF) << 20) | (uint32_t(is & 0xF) << 16) |
	       (uint32_t(tia & 0xF) << 12) | (uint32_t(tib & 0xF) << 8) |
	       (uint32_t(tic & 0xF) << 4) | uint32_t(tid & 0xF);
}

static inline uint32_t make_rp_hi(bool lu, uint16_t lim, uint8_t dt) {
	return (uint32_t(lu) << 31) | (uint32_t(lim & 0x7FFF) << 16) | (dt & 3);
}

static inline uint32_t make_tt(uint8_t lab, uint8_t lam, bool e, bool ci,
                               bool rw, bool rwm, uint8_t fcb, uint8_t fcm) {
	return (uint32_t(lab) << 24) | (uint32_t(lam) << 16) |
	       (uint32_t(e) << 15) | (uint32_t(ci) << 10) | (uint32_t(rw) << 9) |
	       (uint32_t(rwm) << 8) | (uint32_t(fcb & 7) << 4) | uint32_t(fcm & 7);
}

static inline uint32_t make_short_desc(uint32_t addr, bool ci, bool m, bool u,
                                       bool wp, uint8_t dt) {
	return (addr & 0xFFFFFF00u) | (uint32_t(ci) << 6) | (uint32_t(m) << 4) |
	       (uint32_t(u) << 3) | (uint32_t(wp) << 2) | (dt & 3);
}

static inline uint32_t make_short_tbl(uint32_t tbl_addr, bool u, bool wp,
                                      uint8_t dt) {
	return (tbl_addr & 0xFFFFFFF0u) | (uint32_t(u) << 3) | (uint32_t(wp) << 2) |
	       (dt & 3);
}

static inline uint32_t make_long_hi(bool lu, uint16_t lim, bool s, bool ci,
                                    bool m, bool u, bool wp, uint8_t dt) {
	return (uint32_t(lu) << 31) | (uint32_t(lim & 0x7FFF) << 16) |
	       (uint32_t(s) << 8) | (uint32_t(ci) << 6) | (uint32_t(m) << 4) |
	       (uint32_t(u) << 3) | (uint32_t(wp) << 2) | (dt & 3);
}

struct PmmuHarness {
	Vtb_cpu_pmmu dut;
	std::unordered_map<uint32_t, uint32_t> mem;
	std::unordered_map<uint32_t, bool> berr_addr;

	PmmuHarness() {
		dut.clk = 0;
		dut.ce = 1;
		dut.reset = 0;
		dut.mmudis_n = 1;
		clear_inputs();
	}

	void clear_inputs() {
		dut.lu_req = 0;
		dut.lu_la = 0;
		dut.lu_fc = 0;
		dut.lu_rw = 1;
		dut.lu_rmw = 0;
		dut.pmmu_op = PMMU_NOP;
		dut.pmmu_reg_sel = 0;
		dut.pmmu_din_lo = 0;
		dut.pmmu_din_hi = 0;
		dut.pmmu_fc_arg = 0;
		dut.pmmu_mask_arg = 0;
		dut.pmmu_ptest_level = 0;
		dut.pmmu_ptest_rw = 1;
		dut.pmmu_walk_berr = 0;
	}

	void eval() { dut.eval(); }

	void tick() {
		dut.clk = 0;
		dut.eval();
		dut.clk = 1;
		dut.eval();
		dut.clk = 0;
		dut.eval();
	}

	void do_reset() {
		clear_inputs();
		dut.reset = 1;
		tick();
		tick();
		dut.reset = 0;
		dut.eval();
	}

	void mem_clear() {
		mem.clear();
		berr_addr.clear();
	}

	void mem_wr32(uint32_t pa, uint32_t val) { mem[pa & ~3u] = val; }

	uint32_t mem_rd32(uint32_t pa, bool &berr) {
		uint32_t a = pa & ~3u;
		auto bi = berr_addr.find(a);
		if (bi != berr_addr.end() && bi->second) {
			berr = true;
			return 0xDEADBEEFu;
		}
		berr = false;
		auto it = mem.find(a);
		return (it != mem.end()) ? it->second : 0u;
	}

	bool reg_wr(uint8_t sel, uint32_t lo, uint32_t hi = 0) {
		clear_inputs();
		dut.pmmu_op = PMMU_REG_WR;
		dut.pmmu_reg_sel = sel;
		dut.pmmu_din_lo = lo;
		dut.pmmu_din_hi = hi;
		eval();
		bool comb_err = dut.pmmu_cfg_err != 0;
		tick();
		dut.pmmu_op = PMMU_NOP;
		eval();
		bool reg_err = dut.pmmu_cfg_err != 0;
		CHECK(comb_err == reg_err,
		      "cfg_err comb(%d) != reg(%d) for sel=%u", comb_err, reg_err, sel);
		return comb_err;
	}

	void reg_rd(uint8_t sel, uint32_t &lo, uint32_t &hi) {
		clear_inputs();
		dut.pmmu_op = PMMU_REG_RD;
		dut.pmmu_reg_sel = sel;
		eval();
		lo = dut.pmmu_dout_lo;
		hi = dut.pmmu_dout_hi;
		dut.pmmu_op = PMMU_NOP;
		eval();
	}

	uint32_t reg_rd32(uint8_t sel) {
		uint32_t lo = 0, hi = 0;
		reg_rd(sel, lo, hi);
		return lo;
	}

	void pflusha() {
		clear_inputs();
		dut.pmmu_op = PMMU_PFLUSHA;
		tick();
		dut.pmmu_op = PMMU_NOP;
		eval();
	}

	void pflush_fc(uint8_t fc, uint8_t mask) {
		clear_inputs();
		dut.pmmu_op = PMMU_PFLUSH_FC;
		dut.pmmu_fc_arg = fc;
		dut.pmmu_mask_arg = mask;
		tick();
		dut.pmmu_op = PMMU_NOP;
		eval();
	}

	void pflush_fcea(uint8_t fc, uint8_t mask, uint32_t ea) {
		clear_inputs();
		dut.pmmu_op = PMMU_PFLUSH_FCEA;
		dut.pmmu_fc_arg = fc;
		dut.pmmu_mask_arg = mask;
		dut.pmmu_din_lo = ea;
		tick();
		dut.pmmu_op = PMMU_NOP;
		eval();
	}

	uint16_t ptest0(uint32_t ea, uint8_t fc, bool rw) {
		clear_inputs();
		dut.pmmu_op = PMMU_PTEST0;
		dut.pmmu_din_lo = ea;
		dut.pmmu_fc_arg = fc;
		dut.pmmu_ptest_rw = rw ? 1 : 0;
		tick();
		dut.pmmu_op = PMMU_NOP;
		eval();
		return uint16_t(reg_rd32(REG_MMUSR));
	}

	struct LookupRes {
		bool hit;
		uint32_t pa;
		bool ci;
		bool berr;
		bool wp;
		bool need_walk;
	};

	LookupRes lookup(uint32_t la, uint8_t fc, bool rw, bool rmw = false,
	                 bool consume = true) {
		clear_inputs();
		dut.lu_req = 1;
		dut.lu_la = la;
		dut.lu_fc = fc;
		dut.lu_rw = rw ? 1 : 0;
		dut.lu_rmw = rmw ? 1 : 0;
		eval();
		LookupRes r;
		r.hit = dut.lu_hit != 0;
		r.pa = dut.lu_pa;
		r.ci = dut.lu_ci != 0;
		r.berr = dut.lu_fault_berr != 0;
		r.wp = dut.lu_fault_wp != 0;
		r.need_walk = dut.lu_need_walk != 0;
		if (consume)
			tick();
		clear_inputs();
		eval();
		return r;
	}

	struct WalkRes {
		bool fault;
		int steps;
		int um_writes;
		uint16_t mmusr;
		uint32_t last_desc_pa;
	};

	// Microcode table-walk driver mirroring Track 5 sequences.
	WalkRes run_walk(uint32_t la, uint8_t fc, bool rw, bool rmw,
	                 bool use_pload, uint8_t ptest_level, bool load_atc) {
		WalkRes res{false, 0, 0, 0, 0};
		clear_inputs();
		if (use_pload) {
			dut.pmmu_op = PMMU_PLOAD_INIT;
			dut.pmmu_din_lo = la;
			dut.pmmu_fc_arg = fc;
			dut.pmmu_ptest_rw = rw ? 1 : 0;
			dut.pmmu_ptest_level = ptest_level;
		} else {
			dut.pmmu_op = PMMU_WALK_INIT;
			dut.lu_la = la;
			dut.lu_fc = fc;
			dut.lu_rw = rw ? 1 : 0;
			dut.lu_rmw = rmw ? 1 : 0;
		}
		tick();
		clear_inputs();
		eval();

		int guard = 0;
		while (!dut.pmmu_walk_done && guard < 16) {
			guard++;
			res.steps++;
			uint32_t desc_pa = dut.pmmu_dout_lo;
			bool is_long = dut.pmmu_walk_long_desc != 0;
			bool berr0 = false, berr1 = false;
			uint32_t w0 = mem_rd32(desc_pa, berr0);
			uint32_t w1 = 0;
			if (is_long && !berr0)
				w1 = mem_rd32(desc_pa + 4, berr1);

			clear_inputs();
			dut.pmmu_op = PMMU_WALK_STEP;
			dut.pmmu_walk_berr = (berr0 || berr1) ? 1 : 0;
			if (is_long) {
				dut.pmmu_din_hi = w0;
				dut.pmmu_din_lo = w1;
			} else {
				dut.pmmu_din_lo = w0;
				dut.pmmu_din_hi = 0;
			}
			tick();
			clear_inputs();
			eval();

			if (dut.pmmu_walk_need_um) {
				res.um_writes++;
				mem_wr32(desc_pa, dut.pmmu_dout_hi);
			}
		}

		res.fault = dut.pmmu_walk_fault != 0;

		if (use_pload && ptest_level != 0) {
			clear_inputs();
			dut.pmmu_op = PMMU_PTEST_FIN;
			tick();
			clear_inputs();
			eval();
			res.last_desc_pa = dut.pmmu_dout_lo;
			res.mmusr = uint16_t(reg_rd32(REG_MMUSR));
		} else if (load_atc) {
			clear_inputs();
			dut.pmmu_op = PMMU_ATC_LOAD;
			tick();
			clear_inputs();
			eval();
		}
		return res;
	}
};

// 1. ENABLE_PMMU=0 gating
static void test_enable_pmmu_zero(PmmuHarness &h) {
	h.do_reset();
	// Write TC/SRP/CRP/TT0 and verify ENABLE_PMMU=0 instance stays pure bypass
	h.reg_wr(REG_TC, make_tc(true, false, false, 12, 0, 10, 10, 0, 0));
	h.clear_inputs();
	h.dut.lu_req = 1;
	h.dut.lu_la = 0x12345678u;
	h.dut.lu_fc = 1;
	h.dut.lu_rw = 0;
	h.eval();
	CHECK(h.dut.off_lu_hit == 1, "off_lu_hit should be 1");
	CHECK(h.dut.off_lu_pa == 0x12345678u, "off_lu_pa should equal lu_la");
	CHECK(h.dut.off_lu_ci == 0, "off_lu_ci should be 0 for FC=1");
	CHECK(h.dut.off_lu_fault_berr == 0, "off_lu_fault_berr should be 0");
	CHECK(h.dut.off_lu_fault_wp == 0, "off_lu_fault_wp should be 0");
	CHECK(h.dut.off_lu_need_walk == 0, "off_lu_need_walk should be 0");
	CHECK(h.dut.off_pmmu_tc_enable == 0, "off_pmmu_tc_enable should be 0");

	h.dut.lu_fc = 7;
	h.eval();
	CHECK(h.dut.off_lu_ci == 1, "off_lu_ci should be 1 for FC=7");
	CHECK(h.dut.off_lu_pa == 0x12345678u, "off_lu_pa should equal lu_la for FC=7");
}

// 2. Register masking & configuration validation
static void test_reg_and_cfg_validation(PmmuHarness &h) {
	h.do_reset();
	CHECK(h.dut.pmmu_tc_enable == 0, "TC.E must be 0 after reset");

	// Valid SRP & CRP
	uint32_t rp_hi = make_rp_hi(false, 0x7FFF, 2);
	CHECK(!h.reg_wr(REG_SRP, 0x1000000Fu, rp_hi | 0x0000FFF0u), "valid SRP rejected");
	uint32_t lo = 0, hi = 0;
	h.reg_rd(REG_SRP, lo, hi);
	CHECK(lo == 0x10000000u && hi == rp_hi, "SRP mask mismatch lo=%08x hi=%08x", lo, hi);

	// Invalid SRP (DT=0) must raise cfg_err and reject update
	CHECK(h.reg_wr(REG_SRP, 0x20000000u, make_rp_hi(false, 0x100, 0)), "SRP DT=0 must fail");
	h.reg_rd(REG_SRP, lo, hi);
	CHECK(lo == 0x10000000u && hi == rp_hi, "SRP must remain unchanged on cfg_err");

	// Valid CRP & invalid CRP (DT=0)
	uint32_t crp_hi = make_rp_hi(false, 0x3FF, 3);
	CHECK(!h.reg_wr(REG_CRP, 0x00200000u, crp_hi), "valid CRP rejected");
	CHECK(h.reg_wr(REG_CRP, 0x00300000u, make_rp_hi(true, 0x10, 0)), "CRP DT=0 must fail");
	h.reg_rd(REG_CRP, lo, hi);
	CHECK(lo == 0x00200000u && hi == crp_hi, "CRP must remain unchanged on cfg_err");

	// TC with E=0 accepts arbitrary PS/IS/TIx
	uint32_t tc_dis = make_tc(false, false, false, 3, 2, 0, 1, 1, 1);
	CHECK(!h.reg_wr(REG_TC, tc_dis), "TC E=0 should not trigger cfg_err");
	CHECK(h.reg_rd32(REG_TC) == tc_dis, "TC E=0 readback mismatch");

	// TC with E=1, PS < 8 (PS=7) must fail
	CHECK(h.reg_wr(REG_TC, make_tc(true, false, false, 7, 5, 10, 10, 0, 0)),
	      "TC PS=7 with E=1 must fail");
	CHECK(h.reg_rd32(REG_TC) == tc_dis, "TC must remain unchanged on PS<8 err");

	// TC with E=1, TIA=0 must fail
	CHECK(h.reg_wr(REG_TC, make_tc(true, false, false, 15, 15, 0, 2, 0, 0)),
	      "TC TIA=0 with E=1 must fail");

	// TC with E=1, sum != 32 (31 and 33) must fail
	CHECK(h.reg_wr(REG_TC, make_tc(true, false, false, 12, 0, 10, 9, 0, 0)),
	      "TC sum=31 must fail");
	CHECK(h.reg_wr(REG_TC, make_tc(true, false, false, 12, 0, 10, 11, 0, 0)),
	      "TC sum=33 must fail");

	// TC with E=1, trailing nonzero TID after TIC=0 must succeed (12+0+10+10=32)
	uint32_t tc_trail = make_tc(true, true, false, 12, 0, 10, 10, 0, 7);
	CHECK(!h.reg_wr(REG_TC, tc_trail), "TC with nonzero TID after TIC=0 must succeed");
	CHECK(h.reg_rd32(REG_TC) == tc_trail, "TC readback mismatch");
	CHECK(h.dut.pmmu_tc_enable == 1, "pmmu_tc_enable must be 1");

	// TT0/TT1/MMUSR masking
	CHECK(!h.reg_wr(REG_TT0, 0xFFFFFFFFu), "TT0 write failed");
	CHECK(h.reg_rd32(REG_TT0) == 0xFFFF8777u, "TT0 mask mismatch: %08x", h.reg_rd32(REG_TT0));
	CHECK(!h.reg_wr(REG_TT1, 0xA55AFFFFu), "TT1 write failed");
	CHECK(h.reg_rd32(REG_TT1) == 0xA55A8777u, "TT1 mask mismatch: %08x", h.reg_rd32(REG_TT1));
	CHECK(!h.reg_wr(REG_MMUSR, 0xFFFFu), "MMUSR write failed");
	CHECK(h.reg_rd32(REG_MMUSR) == 0xEE47u, "MMUSR mask mismatch: %04x", h.reg_rd32(REG_MMUSR));
}

// 3. Bypass, mmudis_n, FC=7, TT0/TT1 rules and priority vs ATC
static void test_tt_and_bypass(PmmuHarness &h) {
	h.do_reset();
	h.mem_clear();

	// TC disabled (E=0), TT0 enabled for 0x50xx_xxxx..0x5Fxx_xxxx, CI=1, RWM=0, RW=1 (read-only), FC=5
	uint32_t tt0_val = make_tt(0x50, 0x0F, true, true, true, false, 5, 0);
	// TT1 enabled for 0x58xx_xxxx, CI=0, RWM=1 (R/W/RMW), FC=any (FCM=7)
	uint32_t tt1_val = make_tt(0x58, 0x00, true, false, false, true, 0, 7);
	h.reg_wr(REG_TT0, tt0_val);
	h.reg_wr(REG_TT1, tt1_val);

	// TC.E == 0, mmudis_n == 1: TT0 still active and drives CI=1
	auto r = h.lookup(0x51001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x51001234u && r.ci, "TT0 must be active when TC.E=0 & mmudis_n=1");

	// TT0 RWM=0, RW=1 does not match write -> falls through to disabled translation (CI=0)
	r = h.lookup(0x51001234u, 5, false, false);
	CHECK(r.hit && r.pa == 0x51001234u && !r.ci, "TT0 RW=1 RWM=0 must not match write");

	// TT0 RWM=0 does not match RMW read
	r = h.lookup(0x51001234u, 5, true, true);
	CHECK(r.hit && !r.ci, "TT0 RWM=0 must not match RMW");

	// TT0 + TT1 overlap at 0x58xx_xxxx (FC=5, read): CI = TT0.CI | TT1.CI = 1
	r = h.lookup(0x58000010u, 5, true, false);
	CHECK(r.hit && r.pa == 0x58000010u && r.ci, "TT0+TT1 overlap must OR CI");

	// TT1 RWM=1 matches RMW at 0x58xx_xxxx (TT0 doesn't match RMW -> CI = TT1.CI = 0)
	r = h.lookup(0x58000010u, 5, true, true);
	CHECK(r.hit && r.pa == 0x58000010u && !r.ci, "TT1 RWM=1 must match RMW");

	// mmudis_n = 0 disables TT0/TT1 completely
	h.dut.mmudis_n = 0;
	r = h.lookup(0x51001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x51001234u && !r.ci, "mmudis_n=0 must disable TT0 CI");
	// FC=7 still CI=1 even with mmudis_n=0
	r = h.lookup(0x51001234u, 7, true, false);
	CHECK(r.hit && r.pa == 0x51001234u && r.ci, "FC=7 must always be CI=1");
	h.dut.mmudis_n = 1;

	// Enable MMU (1-level 4KB via IS=12, TIA=8 -> 256 pages at 0x00000000..0x000FFFFF, or 2-level)
	// Use 2-level 4KB: PS=12, IS=0, TIA=10, TIB=10
	h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 2)); // Short root table at 0x10000
	h.reg_wr(REG_TC, make_tc(true, false, false, 12, 0, 10, 10, 0, 0));
	h.reg_wr(REG_TT0, make_tt(0x50, 0x00, true, true, true, false, 5, 0)); // 0x50xx_xxxx read FC=5 only

	// Map LA 0x5000_1000 -> PA 0x00AB_C000 with WP=1, U=1, M=0, CI=0
	// TIA(0x5000_1000) = 0x140, TIB = 0x001
	h.mem_wr32(0x00010000u + 0x140 * 4, make_short_tbl(0x00020000u, true, false, 2));
	h.mem_wr32(0x00020000u + 0x001 * 4, make_short_desc(0x00ABC000u, false, false, true, true, 1));

	// Load ATC entry for 0x5000_1000 (FC=5) via PLOADR
	auto w = h.run_walk(0x50001000u, 5, true, false, true, 0, true);
	CHECK(!w.fault && w.steps == 2, "PLOAD for TT overlap test failed");

	// Read to 0x5000_1234 (FC=5): TT0 overrides ATC -> PA = LA, CI = 1
	r = h.lookup(0x50001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x50001234u && r.ci, "TT0 must override ATC on matching read");

	// Write to 0x5000_1234 (FC=5): TT0 (RW=1, RWM=0) misses -> ATC hits with WP=1 -> lu_fault_wp!
	r = h.lookup(0x50001234u, 5, false, false);
	CHECK(!r.hit && r.wp && !r.berr && !r.need_walk,
	      "ATC WP fault must fire when TT0 does not match write");

	// RMW read to 0x5000_1234 (FC=5): TT0 (RWM=0) misses -> ATC hits with WP=1 -> lu_fault_wp!
	r = h.lookup(0x50001234u, 5, true, true);
	CHECK(!r.hit && r.wp, "ATC WP fault must fire on RMW when TT0 RWM=0");

	// FC=7 bypasses MMU even when TC.E=1 and no ATC entry
	r = h.lookup(0xCAFE0004u, 7, true, false);
	CHECK(r.hit && r.pa == 0xCAFE0004u && r.ci && !r.need_walk, "FC=7 must bypass MMU");

	// Verify auto-flush on valid CRP write, NO flush on invalid CRP write or MMUSR write
	h.reg_wr(REG_TT0, 0u); // disable TT0 (also flushes ATC)
	h.run_walk(0x50001000u, 5, true, false, true, 0, true);
	r = h.lookup(0x50001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x00ABC234u, "ATC entry must hit after reload");
	// Write MMUSR -> must NOT flush ATC
	h.reg_wr(REG_MMUSR, 0x0000u);
	r = h.lookup(0x50001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x00ABC234u, "MMUSR write must NOT flush ATC");
	// Invalid CRP write -> must NOT flush ATC
	CHECK(h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 0)), "invalid CRP must fail");
	r = h.lookup(0x50001234u, 5, true, false);
	CHECK(r.hit && r.pa == 0x00ABC234u, "invalid CRP write must NOT flush ATC");
	// Valid CRP write -> MUST flush ATC
	CHECK(!h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 2)), "valid CRP failed");
	r = h.lookup(0x50001234u, 5, true, false);
	CHECK(!r.hit && r.need_walk, "valid CRP write must flush ATC");
}

// 4. All 8 page sizes (256B..32KB, PS=8..15)
static void test_all_page_sizes(PmmuHarness &h) {
	for (uint8_t ps = 8; ps <= 15; ps++) {
		h.do_reset();
		h.mem_clear();

		// 2-level split: TIA = 8, TIB = 32 - ps - 8, IS = 0 (always valid: TIB = 9..16 -> split cleanly)
		// Use IS = 4 so remaining bits = 28 - ps (13..20): TIA = 8, TIB = 20 - ps (5..12)
		uint8_t is = 4;
		uint8_t tia = 8;
		uint8_t tib = uint8_t(32 - ps - is - tia);
		uint32_t page_size = 1u << ps;
		uint32_t page_mask = ~(page_size - 1u);

		CHECK(!h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 2)),
		      "PS=%u CRP failed", ps);
		CHECK(!h.reg_wr(REG_TC, make_tc(true, false, false, ps, is, tia, tib, 0, 0)),
		      "PS=%u TC failed", ps);

		uint32_t test_la_base = (0x05u << (ps + tib)) | (0x03u << ps);
		uint32_t test_pa_base = (0x12345000u & page_mask);
		// Ensure non-trivial low bits above bit 8 for small pages
		test_pa_base = (0x0A5A5A00u & page_mask);

		h.mem_wr32(0x00010000u + 0x05u * 4, make_short_tbl(0x00020000u, true, false, 2));
		h.mem_wr32(0x00020000u + 0x03u * 4, make_short_desc(test_pa_base, false, true, true, false, 1));

		auto w = h.run_walk(test_la_base, 1, true, false, false, 0, true);
		CHECK(!w.fault && w.steps == 2, "PS=%u walk failed", ps);

		// Lookup at offset 0 and offset (page_size - 1) and mid-page
		uint32_t offs[3] = {0u, page_size / 2u + 7u, page_size - 1u};
		for (uint32_t off : offs) {
			auto r = h.lookup(test_la_base | off, 1, true, false);
			CHECK(r.hit && r.pa == (test_pa_base | off),
			      "PS=%u off=%x: got hit=%d pa=%08x exp=%08x",
			      ps, off, r.hit, r.pa, test_pa_base | off);
		}
		// Adjacent page (+page_size) must miss
		auto rm = h.lookup(test_la_base + page_size, 1, true, false);
		CHECK(!rm.hit && rm.need_walk, "PS=%u adjacent page must miss", ps);
		// Different FC on same page must miss
		auto rfc = h.lookup(test_la_base, 5, true, false);
		CHECK(!rfc.hit && rfc.need_walk, "PS=%u different FC must miss", ps);
	}
}

// 5. 22-entry CAM full population, pseudo-LRU H eviction, MLAB same-cycle bypass
static void test_cam_22_lru_and_mlab_bypass(PmmuHarness &h) {
	h.do_reset();
	h.mem_clear();

	// 1-level 4KB table: PS=12, IS=12, TIA=8 -> 256 pages at 0x0000_0000..0x000F_F000
	h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 2));
	h.reg_wr(REG_TC, make_tc(true, false, false, 12, 12, 8, 0, 0, 0));

	for (uint32_t p = 0; p < 80; p++) {
		uint32_t pa = 0x10000000u + (p << 12);
		bool ci = (p & 1) != 0;
		bool wp = (p % 7) == 0;
		h.mem_wr32(0x00010000u + p * 4, make_short_desc(pa, ci, true, true, wp, 1));
	}

	// Test immediate same-cycle load-then-lookup (MLAB bypass) & back-to-back loads
	{
		// Walk page 0 & load into slot 0, then IMMEDIATELY lookup on very next cycle (wb_pend active!)
		auto w0 = h.run_walk(0x00000000u, 1, true, false, false, 0, true);
		CHECK(!w0.fault, "page 0 walk failed");
		auto r0_imm = h.lookup(0x00000123u, 1, true, false, false); // combinational check while wb_pend_valid=1
		CHECK(r0_imm.hit && r0_imm.pa == 0x10000123u && !r0_imm.ci,
		      "MLAB bypass failed on immediate lookup: hit=%d pa=%08x", r0_imm.hit, r0_imm.pa);
		h.tick(); // commits slot 0 to MLAB
		auto r0_post = h.lookup(0x00000456u, 1, true, false, true);
		CHECK(r0_post.hit && r0_post.pa == 0x10000456u, "Post-commit MLAB read failed");

		// Back-to-back load into slot 1 & slot 2
		h.run_walk(0x00001000u, 1, true, false, false, 0, true);
		// Immediately start page 2 walk & load (slot 1 commits while slot 2 enters wb_pend)
		h.run_walk(0x00002000u, 1, true, false, false, 0, true);
		auto r1 = h.lookup(0x00001004u, 1, true, false, false);
		CHECK(r1.hit && r1.pa == 0x10001004u && r1.ci, "slot 1 read failed");
		auto r2 = h.lookup(0x00002008u, 1, true, false, true);
		CHECK(r2.hit && r2.pa == 0x10002008u && !r2.ci, "slot 2 bypass read failed");
	}

	// Flush and populate all 22 entries (pages 0..21)
	h.pflusha();
	for (uint32_t p = 0; p < 22; p++) {
		auto w = h.run_walk(p << 12, 1, true, false, false, 0, true);
		CHECK(!w.fault, "fill page %u failed", p);
	}
	// All 22 must hit! (Read without consuming on pages 0..20 first to inspect state)
	for (uint32_t p = 0; p < 22; p++) {
		auto r = h.lookup((p << 12) | 0x321u, 1, true, false, false);
		CHECK(r.hit && r.pa == (0x10000000u | (p << 12) | 0x321u),
		      "22-entry full hit failed for page %u", p);
	}

	// Note: after loading page 21, all 22 H bits saturated so only slot 21 has H=1; slots 0..20 have H=0.
	// Warm pages 0, 1, 2, 5, 10 (consuming hits so their H bits become 1)
	const uint32_t hot_pages[5] = {0, 1, 2, 5, 10};
	for (uint32_t hp : hot_pages) {
		auto r = h.lookup(hp << 12, 1, true, false, true);
		CHECK(r.hit, "warm hit failed for page %u", hp);
	}

	// Load 16 new pages (22..37): must evict cold pages (3,4,6,7,8,9,11..20) and keep all 5 hot pages + page 21!
	for (uint32_t p = 22; p < 38; p++) {
		auto w = h.run_walk(p << 12, 1, true, false, false, 0, true);
		CHECK(!w.fault, "load page %u failed", p);
	}
	for (uint32_t hp : hot_pages) {
		auto r = h.lookup(hp << 12, 1, true, false, false);
		CHECK(r.hit && r.pa == (0x10000000u | (hp << 12)),
		      "pseudo-LRU evicted hot page %u prematurely!", hp);
	}
	auto r21 = h.lookup(21u << 12, 1, true, false, false);
	CHECK(r21.hit, "pseudo-LRU evicted hot page 21 prematurely!");

	// Verify cold page 3 was evicted
	auto r3 = h.lookup(3u << 12, 1, true, false, false);
	CHECK(!r3.hit && r3.need_walk, "cold page 3 should have been evicted");

	// Continue loading 35 more pages (>50 total loads) to verify wrap-around & H saturation resets cleanly
	for (uint32_t p = 38; p < 73; p++) {
		auto w = h.run_walk(p << 12, 1, true, false, false, 0, true);
		CHECK(!w.fault, "stress load page %u failed", p);
		auto r = h.lookup((p << 12) | 0xAA0u, 1, true, false, true);
		CHECK(r.hit && r.pa == (0x10000000u | (p << 12) | 0xAA0u),
		      "stress lookup failed for page %u", p);
	}
	// Verify exactly 22 pages out of 0..72 are currently resident in ATC
	int resident = 0;
	for (uint32_t p = 0; p < 73; p++) {
		auto r = h.lookup(p << 12, 1, true, false, false);
		if (r.hit)
			resident++;
	}
	CHECK(resident == 22, "expected 22 resident ATC entries, got %d", resident);
}

// 6. PFLUSHA, PFLUSH FC, PFLUSH FC,EA
static void test_pflush(PmmuHarness &h) {
	h.do_reset();
	h.mem_clear();

	h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x7FFF, 2));
	h.reg_wr(REG_TC, make_tc(true, false, false, 12, 12, 8, 0, 0, 0));

	for (uint32_t p = 0; p < 4; p++)
		h.mem_wr32(0x00010000u + p * 4, make_short_desc(0x20000000u + (p << 12), false, true, true, false, 1));

	// Load pages 0 and 1 for FC=1,2,5,6 (8 entries)
	uint8_t fcs[4] = {1, 2, 5, 6};
	for (uint8_t fc : fcs) {
		for (uint32_t p = 0; p < 2; p++)
			h.run_walk(p << 12, fc, true, false, false, 0, true);
	}

	// PFLUSH FC,EA with FC=5, mask=4 (matches FC[2]==1 -> FC=5,6), EA=page 0
	h.pflush_fcea(5, 4, 0x00000123u);
	CHECK(!h.lookup(0x00000000u, 5, true, false, false).hit, "FC=5 page 0 should be flushed");
	CHECK(!h.lookup(0x00000000u, 6, true, false, false).hit, "FC=6 page 0 should be flushed");
	CHECK(h.lookup(0x00001000u, 5, true, false, false).hit, "FC=5 page 1 must survive");
	CHECK(h.lookup(0x00001000u, 6, true, false, false).hit, "FC=6 page 1 must survive");
	CHECK(h.lookup(0x00000000u, 1, true, false, false).hit, "FC=1 page 0 must survive");
	CHECK(h.lookup(0x00000000u, 2, true, false, false).hit, "FC=2 page 0 must survive");

	// PFLUSH FC with FC=1, mask=7 (exact FC=1)
	h.pflush_fc(1, 7);
	CHECK(!h.lookup(0x00000000u, 1, true, false, false).hit, "FC=1 page 0 should be flushed");
	CHECK(!h.lookup(0x00001000u, 1, true, false, false).hit, "FC=1 page 1 should be flushed");
	CHECK(h.lookup(0x00000000u, 2, true, false, false).hit, "FC=2 page 0 must survive");
	CHECK(h.lookup(0x00001000u, 5, true, false, false).hit, "FC=5 page 1 must survive");

	// PFLUSHA clears everything
	h.pflusha();
	for (uint8_t fc : fcs)
		for (uint32_t p = 0; p < 2; p++)
			CHECK(!h.lookup(p << 12, fc, true, false, false).hit, "PFLUSHA missed fc=%u p=%u", fc, p);
}

// 7. Multi-level walks (FCL + 4 TIx), Short & Long, Early Term, Indirect, Limits, S/WP/U/M, BERR
static void test_table_walks_and_ptest(PmmuHarness &h) {
	// 7A: 5-level walk (FCL=1 + TIA=5, TIB=5, TIC=5, TID=5, PS=12) + SRE=1 + mixed Long/Short + Indirect
	h.do_reset();
	h.mem_clear();

	// CRP: Long root table at 0x00010000 (upper limit = 0x0000 -> FCL MUST ignore root limit!)
	h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x0000, 3));
	// SRP: Short root table at 0x00020000
	h.reg_wr(REG_SRP, 0x00020000u, make_rp_hi(false, 0x7FFF, 2));
	// TC: E=1, SRE=1, FCL=1, PS=12, IS=0, TIA=5, TIB=5, TIC=5, TID=5
	CHECK(!h.reg_wr(REG_TC, make_tc(true, true, true, 12, 0, 5, 5, 5, 5)), "5-level TC failed");

	// LA = 0x1A2B_3456:
	//   TIA[31:27] = 0x03
	//   TIB[26:22] = 0x08
	//   TIC[21:17] = 0x15
	//   TID[16:12] = 0x13
	//   off[11:0]  = 0x456
	uint32_t la = (0x03u << 27) | (0x08u << 22) | (0x15u << 17) | (0x13u << 12) | 0x456u;

	// Build CRP (FC=1) 5-level + Indirect chain:
	// L1 (FCL, Long at 0x10000 + 1*8): points to Short TIA table at 0x30000 (U=0 -> must set U=1!)
	h.mem_wr32(0x00010000u + 1 * 8 + 0, make_long_hi(false, 0x7FFF, false, false, false, false, false, 2));
	h.mem_wr32(0x00010000u + 1 * 8 + 4, 0x00030000u);
	// L2 (TIA, Short at 0x30000 + 3*4): points to Long TIB table at 0x40000 (U=0)
	h.mem_wr32(0x00030000u + 3 * 4, make_short_tbl(0x00040000u, false, false, 3));
	// L3 (TIB, Long at 0x40000 + 8*8): points to Short TIC table at 0x50000, lower limit L/U=1 lim=0x10 (idx=0x15 >= 0x10 OK), U=1
	h.mem_wr32(0x00040000u + 8 * 8 + 0, make_long_hi(true, 0x0010, false, false, false, true, false, 2));
	h.mem_wr32(0x00040000u + 8 * 8 + 4, 0x00050000u);
	// L4 (TIC, Short at 0x50000 + 0x15*4): points to Short TID table at 0x60000, U=1
	h.mem_wr32(0x00050000u + 0x15 * 4, make_short_tbl(0x00060000u, true, false, 2));
	// L5 (TID, Short at 0x60000 + 0x13*4): Indirect descriptor (DT=3 -> Long page desc at 0x70018)
	h.mem_wr32(0x00060000u + 0x13 * 4, 0x00070018u | 3u);
	// L6 (Indirect target, Long page desc at 0x70018): PA=0x0FED_C000, CI=1, U=0, M=0, WP=0
	h.mem_wr32(0x00070018u + 0, make_long_hi(false, 0x7FFF, false, true, false, false, false, 1));
	h.mem_wr32(0x00070018u + 4, 0x0FEDC000u);

	// First run PTESTR level 7: must NOT modify any U/M bits in memory!
	auto pt = h.run_walk(la, 1, true, false, true, 7, false);
	CHECK(!pt.fault && pt.steps == 6 && pt.um_writes == 0,
	      "PTEST 7 failed: fault=%d steps=%d um=%d", pt.fault, pt.steps, pt.um_writes);
	CHECK(pt.mmusr == 6u, "PTEST 7 MMUSR exp=0x0006 got=0x%04x", pt.mmusr);
	CHECK(pt.last_desc_pa == 0x00070018u, "PTEST 7 last_desc_pa=%08x", pt.last_desc_pa);
	CHECK((h.mem[0x00010008u] & 8u) == 0, "PTEST must not set U bit");

	// PTESTR level 2: stops after 2 descriptors (FCL + TIA), N=2, last_desc_pa = 0x3000C
	auto pt2 = h.run_walk(la, 1, true, false, true, 2, false);
	CHECK(!pt2.fault && pt2.steps == 2 && pt2.mmusr == 2u && pt2.last_desc_pa == 0x0003000Cu,
	      "PTEST 2 mismatch: mmusr=%04x pa=%08x", pt2.mmusr, pt2.last_desc_pa);

	// Real read walk: sets U=1 on L1, L2, L6 (M stays 0), loads ATC!
	auto wr = h.run_walk(la, 1, true, false, false, 0, true);
	CHECK(!wr.fault && wr.steps == 6 && wr.um_writes == 3,
	      "read walk mismatch: fault=%d steps=%d um=%d", wr.fault, wr.steps, wr.um_writes);
	CHECK((h.mem[0x00010008u] & 8u) != 0, "L1 U bit not set");
	CHECK((h.mem[0x0003000Cu] & 8u) != 0, "L2 U bit not set");
	CHECK((h.mem[0x00070018u] & 0x18u) == 0x08u, "L6 U=1 M=0 expected, got %08x", h.mem[0x00070018u]);

	// Read hits ATC with CI=1; write triggers lu_need_walk (M=0)!
	auto lr = h.lookup(la, 1, true, false);
	CHECK(lr.hit && lr.pa == 0x0FEDC456u && lr.ci, "read lookup after 6-step walk failed");
	auto lw = h.lookup(la, 1, false, false);
	CHECK(!lw.hit && lw.need_walk && !lw.wp && !lw.berr, "write on M=0 must trigger walk");

	// PTEST #0 before write walk: M=0, WP=0, I=0 -> MMUSR = 0x0000
	CHECK(h.ptest0(la, 1, true) == 0x0000u, "PTEST0 M=0 failed");

	// Write walk sets M=1 in L6 and upgrades ATC slot in-place
	auto ww = h.run_walk(la, 1, false, false, false, 0, true);
	CHECK(!ww.fault && ww.um_writes == 1, "write walk M upgrade failed");
	CHECK((h.mem[0x00070018u] & 0x18u) == 0x18u, "L6 M bit not set");
	lw = h.lookup(la, 1, false, false);
	CHECK(lw.hit && lw.pa == 0x0FEDC456u && lw.ci, "write lookup after M=1 upgrade failed");
	CHECK(h.ptest0(la, 1, false) == MMUSR_M, "PTEST0 M=1 expected 0x0200");

	// Test SRP selection (SRE=1, FC=5) with FCL Early Termination!
	// SRP FCL entry 5 (at 0x20000 + 5*4): Early-termination page desc base 0x4000_0000, U=1, M=1
	h.mem_wr32(0x00020000u + 5 * 4, make_short_desc(0x40000000u, false, true, true, false, 1));
	uint32_t sup_la = 0x01234567u;
	auto ws = h.run_walk(sup_la, 5, true, false, false, 0, true);
	CHECK(!ws.fault && ws.steps == 1, "SRP FCL early-term walk failed");
	auto ls = h.lookup(sup_la, 5, true, false);
	CHECK(ls.hit && ls.pa == 0x41234567u, "SRP FCL early-term PA=%08x exp=41234567", ls.pa);

	// 7B: Double-indirection invalid (indirect target has DT=2 instead of DT=1)
	h.mem_wr32(0x00070018u + 0, make_long_hi(false, 0x7FFF, false, false, false, true, false, 2));
	auto pt_ind_bad = h.run_walk(la, 1, true, false, true, 7, false);
	CHECK(pt_ind_bad.fault && pt_ind_bad.mmusr == (MMUSR_I | 6u),
	      "double-indirect fault mismatch: mmusr=%04x", pt_ind_bad.mmusr);

	// 7C: Root early-termination (DT=1 at CRP), valid & root limit violation
	h.do_reset();
	h.mem_clear();
	// PS=12, IS=8, TIA=12 (8+12+12=32)
	h.reg_wr(REG_TC, make_tc(true, false, false, 12, 8, 12, 0, 0, 0));
	// CRP DT=1, upper limit = 0x0100, base = 0x8000_0000
	h.reg_wr(REG_CRP, 0x80000000u, make_rp_hi(false, 0x0100, 1));
	// LA = 0xAA05_5789 -> IS drops 0xAA, TIA = 0x055 (<= 0x100 OK), PA = 0x8000_0000 + 0x0005_5789
	auto w_rt = h.run_walk(0xAA055789u, 1, false, false, false, 0, true);
	CHECK(!w_rt.fault && w_rt.steps == 0, "root early-term walk failed");
	auto l_rt = h.lookup(0xAA055789u, 1, false, false);
	CHECK(l_rt.hit && l_rt.pa == 0x80055789u, "root early-term PA=%08x", l_rt.pa);
	// Root early-term limit violation: TIA = 0x200 > 0x100
	auto pt_rt_lim = h.run_walk(0xAA200000u, 1, true, false, true, 7, false);
	CHECK(pt_rt_lim.fault && pt_rt_lim.mmusr == (MMUSR_L | MMUSR_I),
	      "root early-term limit MMUSR=%04x", pt_rt_lim.mmusr);
	// Verify PMMU_ATC_LOAD does NOT load an ATC entry on limit violation
	auto w_rt_lim = h.run_walk(0xAA200000u, 1, true, false, false, 0, true);
	CHECK(w_rt_lim.fault, "root limit walk must fault");
	CHECK(h.ptest0(0xAA200000u, 1, true) == MMUSR_I,
	      "limit violation must NOT load ATC entry (PTEST0 should miss with I=1, B=0)");

	// 7D: Long descriptor limit violation (table & early-term), S protection, WP sticky, BERR, DT=0
	h.do_reset();
	h.mem_clear();
	// 2-level 8KB (A/UX 3.0.1 style): PS=13, IS=0, TIA=9, TIB=10 (13+9+10=32)
	h.reg_wr(REG_CRP, 0x00010000u, make_rp_hi(false, 0x01FF, 3)); // Long TIA table
	h.reg_wr(REG_TC, make_tc(true, false, false, 13, 0, 9, 10, 0, 0));

	// Case 1: Long TIA desc with U=0, upper limit = 0x0010, WP=1 -> TIB=0x0020 violates limit, U STILL set!
	uint32_t la_lim = (0x01u << 23) | (0x020u << 13) | 0x123u;
	h.mem_wr32(0x00010000u + 1 * 8 + 0, make_long_hi(false, 0x0010, false, false, false, false, true, 3));
	h.mem_wr32(0x00010000u + 1 * 8 + 4, 0x00020000u);
	auto w_tlim = h.run_walk(la_lim, 1, true, false, false, 0, true);
	CHECK(w_tlim.fault && w_tlim.steps == 1 && w_tlim.um_writes == 1,
	      "table limit walk must fault and still write U=1");
	CHECK((h.mem[0x00010008u] & 8u) != 0, "U bit must be set before table limit abort");
	CHECK(h.ptest0(la_lim, 1, true) == MMUSR_I, "table limit must NOT load ATC entry");
	// PTEST level 1 on same descriptor must NOT check its limit (per MC68030UM Table 9-3)
	auto pt_l1 = h.run_walk(la_lim, 1, true, false, true, 1, false);
	CHECK(!pt_l1.fault && pt_l1.mmusr == (MMUSR_W | 1u),
	      "PTEST level 1 must not trigger L fault: mmusr=%04x", pt_l1.mmusr);
	// PTEST level 2 MUST report L|W|I|N=1
	auto pt_l2 = h.run_walk(la_lim, 1, true, false, true, 2, false);
	CHECK(pt_l2.fault && pt_l2.mmusr == (MMUSR_L | MMUSR_W | MMUSR_I | 1u),
	      "PTEST level 2 limit mismatch: mmusr=%04x", pt_l2.mmusr);

	// Case 2: Long Early-Termination at TIA with lower limit L/U=1 lim=0x0050
	uint32_t la_et_ok  = (0x02u << 23) | (0x050u << 13) | 0x0ABC;
	uint32_t la_et_bad = (0x02u << 23) | (0x04Fu << 13) | 0x0ABC;
	h.mem_wr32(0x00010000u + 2 * 8 + 0, make_long_hi(true, 0x0050, false, false, false, false, false, 1));
	h.mem_wr32(0x00010000u + 2 * 8 + 4, 0x30000000u);
	auto w_et_ok = h.run_walk(la_et_ok, 1, true, false, false, 0, true);
	CHECK(!w_et_ok.fault && w_et_ok.steps == 1, "ET lower-limit ok failed");
	auto l_et_ok = h.lookup(la_et_ok, 1, true, false);
	CHECK(l_et_ok.hit && l_et_ok.pa == (0x30000000u + (0x050u << 13) + 0x0ABC),
	      "ET PA=%08x", l_et_ok.pa);
	auto pt_et_bad = h.run_walk(la_et_bad, 1, true, false, true, 7, false);
	CHECK(pt_et_bad.fault && pt_et_bad.mmusr == (MMUSR_L | MMUSR_I | 1u),
	      "ET lower-limit bad MMUSR=%04x", pt_et_bad.mmusr);

	// Case 3: Supervisor-only (S=1) on Long table descriptor + WP=1 sticky propagation
	uint32_t la_sv = (0x03u << 23) | (0x005u << 13) | 0x100u;
	h.mem_wr32(0x00010000u + 3 * 8 + 0, make_long_hi(false, 0x7FFF, true, false, false, false, true, 2));
	h.mem_wr32(0x00010000u + 3 * 8 + 4, 0x00030000u);
	h.mem_wr32(0x00030000u + 5 * 4, make_short_desc(0x55550000u, false, true, false, false, 1));

	// User access (FC=1): walk completes to leaf (N=2), accrues S=1 & W=1, NO U/M writeback!
	auto pt_sv = h.run_walk(la_sv, 1, true, false, true, 7, false);
	CHECK(pt_sv.fault && pt_sv.mmusr == (MMUSR_S | MMUSR_W | MMUSR_M | 2u),
	      "PTEST S-violation MMUSR=%04x exp=%04x", pt_sv.mmusr, MMUSR_S | MMUSR_W | MMUSR_M | 2u);
	// Real walk for FC=1: no U writeback, loads B=1 entry into ATC -> lu_fault_berr=1 & PTEST0 B|I
	auto w_sv = h.run_walk(la_sv, 1, true, false, false, 0, true);
	CHECK(w_sv.fault && w_sv.um_writes == 0, "S-violation must not write U/M");
	auto l_sv = h.lookup(la_sv, 1, true, false);
	CHECK(!l_sv.hit && l_sv.berr && !l_sv.wp, "S-violation ATC entry must raise lu_fault_berr");
	CHECK((h.ptest0(la_sv, 1, true) & (MMUSR_B | MMUSR_I)) == (MMUSR_B | MMUSR_I),
	      "PTEST0 on B=1 entry must set B and I");

	// Supervisor access (FC=5) to same page: succeeds! WP=1 propagated from L1 table desc!
	auto w_sup = h.run_walk(la_sv, 5, true, false, false, 0, true);
	CHECK(!w_sup.fault && w_sup.um_writes == 2, "Supervisor walk must succeed and set U on L1 & L2");
	auto l_sup_r = h.lookup(la_sv, 5, true, false);
	CHECK(l_sup_r.hit && l_sup_r.pa == 0x55550100u, "Supervisor read failed");
	auto l_sup_w = h.lookup(la_sv, 5, false, false);
	CHECK(!l_sup_w.hit && l_sup_w.wp && !l_sup_w.berr, "Sticky WP from L1 must block supervisor write");

	// Case 4: Invalid descriptor (DT=0) at L2 -> I=1, N=2, loads B=1 into ATC
	uint32_t la_inv = (0x03u << 23) | (0x006u << 13);
	h.mem_wr32(0x00030000u + 6 * 4, 0x00000000u); // DT=0
	auto pt_inv = h.run_walk(la_inv, 5, true, false, true, 7, false);
	CHECK(pt_inv.fault && pt_inv.mmusr == (MMUSR_W | MMUSR_I | 2u),
	      "DT=0 PTEST MMUSR=%04x", pt_inv.mmusr);
	auto w_inv = h.run_walk(la_inv, 5, true, false, false, 0, true);
	CHECK(w_inv.fault, "DT=0 walk must fault");
	CHECK(h.lookup(la_inv, 5, true, false).berr, "DT=0 ATC entry must raise lu_fault_berr");

	// Case 5: Bus error on L2 descriptor fetch -> B=1, I=1, N=1 (excludes failed fetch!), last_desc_pa = L1
	uint32_t la_berr = (0x03u << 23) | (0x007u << 13);
	h.berr_addr[0x00030000u + 7 * 4] = true;
	auto pt_berr = h.run_walk(la_berr, 5, true, false, true, 7, false);
	CHECK(pt_berr.fault && pt_berr.mmusr == (MMUSR_B | MMUSR_W | MMUSR_I | 1u),
	      "BERR PTEST MMUSR=%04x exp=%04x", pt_berr.mmusr, MMUSR_B | MMUSR_W | MMUSR_I | 1u);
	CHECK(pt_berr.last_desc_pa == 0x00010018u, "BERR last_desc_pa=%08x exp=00010018", pt_berr.last_desc_pa);
	auto w_berr = h.run_walk(la_berr, 5, true, false, false, 0, true);
	CHECK(w_berr.fault, "BERR walk must fault");
	CHECK(h.lookup(la_berr, 5, true, false).berr, "BERR ATC entry must raise lu_fault_berr");

	// Case 6: PTEST #0 sets T on TT0 hit; PTEST #1..7 walks memory tables ignoring TT0 (T=0)
	h.reg_wr(REG_TT0, make_tt(0x01, 0x00, true, true, true, true, 5, 0)); // 0x01xx_xxxx FC=5
	CHECK(h.ptest0(la_sv, 5, true) == MMUSR_T, "PTEST0 TT hit must return 0x0040");
	auto pt_tt = h.run_walk(la_sv, 5, true, false, true, 7, false);
	CHECK(!pt_tt.fault && pt_tt.mmusr == (MMUSR_W | MMUSR_M | 2u),
	      "PTEST7 TT overlap must walk tables with T=0: MMUSR=%04x exp=%04x",
	      pt_tt.mmusr, MMUSR_W | MMUSR_M | 2u);
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	PmmuHarness h;

	test_enable_pmmu_zero(h);
	test_reg_and_cfg_validation(h);
	test_tt_and_bypass(h);
	test_all_page_sizes(h);
	test_cam_22_lru_and_mlab_bypass(h);
	test_pflush(h);
	test_table_walks_and_ptest(h);

	std::printf("mc68030_pmmu unit tests: %d passed, %d failed\n", g_pass, g_fail);
	return (g_fail == 0) ? 0 : 1;
}
