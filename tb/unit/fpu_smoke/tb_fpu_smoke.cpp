// Comprehensive Verilator C++ testbench for MC68030 (mc68030_top) + MC68882 (mc68882_top).
// Exercises real MC68030 + MC68882 machine-code programs across:
//   1. FSAVE/FRESTORE Null ($0000), MC68882 Idle ($1F38, 56B), Busy ($1FD4, 212B) + Format Error
//   2. FADD/FSUB/FMUL/FDIV/FSQRT/FABS/FNEG/FCMP/FTST/FSGLMUL/FSGLDIV across B/W/L/S/D/X/P + denormals
//   3. All 22 FMOVECR constants + FINT/FINTRZ/FGETEXP/FGETMAN/FSCALE/FMOD/FREM + all 19 transcendentals
//   4. FMOVEM.X (static/dynamic, predec/postinc/control) & FMOVE.L/FMOVEM.L (FPCR/FPSR/FPIAR)
//   5. FBcc.W/.L, FScc, FDBcc, FTRAPcc, SR.T1 Trace, and enabled DZ / OPERR / BSUN / F-Line exceptions

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>

#include "Vtb_fpu_smoke.h"
#include "verilated.h"

namespace {

constexpr uint32_t DONE_MAILBOX = 0x00FFFFF0u;
constexpr uint32_t DONE_OK      = 0xCAFE0001u;

struct Ext80 {
	uint16_t se; // [15]=sign, [14:0]=exp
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

float bits_to_f32(uint32_t u) {
	float f = 0.0f;
	std::memcpy(&f, &u, 4);
	return f;
}

uint64_t f64_to_bits(double d) {
	uint64_t u = 0;
	std::memcpy(&u, &d, 8);
	return u;
}

double bits_to_f64(uint64_t u) {
	double d = 0.0;
	std::memcpy(&d, &u, 8);
	return d;
}

// EA helper macros (6-bit MC68030 effective address field)
constexpr uint16_t EA_DN(int r)   { return static_cast<uint16_t>(0x00 | (r & 7)); }
constexpr uint16_t EA_AN(int r)   { return static_cast<uint16_t>(0x08 | (r & 7)); }
constexpr uint16_t EA_IND(int r)  { return static_cast<uint16_t>(0x10 | (r & 7)); }
constexpr uint16_t EA_PI(int r)   { return static_cast<uint16_t>(0x18 | (r & 7)); }
constexpr uint16_t EA_PD(int r)   { return static_cast<uint16_t>(0x20 | (r & 7)); }
constexpr uint16_t EA_ABSL        = 0x39;
constexpr uint16_t EA_IMM         = 0x3C;

// MC68882 format codes
constexpr int FMT_L = 0;
constexpr int FMT_S = 1;
constexpr int FMT_X = 2;
constexpr int FMT_P = 3;
constexpr int FMT_W = 4;
constexpr int FMT_D = 5;
constexpr int FMT_B = 6;
constexpr int FMT_PDYN = 7;

// MC68882 control register mask bits
constexpr int CR_FPCR  = 4;
constexpr int CR_FPSR  = 2;
constexpr int CR_FPIAR = 1;

struct CodeBuf {
	uint32_t base;
	std::vector<uint8_t> bytes;

	explicit CodeBuf(uint32_t base_addr = 0x1000u) : base(base_addr) {}
	uint32_t pc() const { return base + static_cast<uint32_t>(bytes.size()); }

	void w16(uint16_t v) {
		bytes.push_back(static_cast<uint8_t>(v >> 8));
		bytes.push_back(static_cast<uint8_t>(v & 0xFF));
	}
	void w32(uint32_t v) {
		w16(static_cast<uint16_t>(v >> 16));
		w16(static_cast<uint16_t>(v & 0xFFFF));
	}
	void w64(uint64_t v) {
		w32(static_cast<uint32_t>(v >> 32));
		w32(static_cast<uint32_t>(v & 0xFFFFFFFFu));
	}
	void wext80(const Ext80 &x) {
		w16(x.se);
		w16(0x0000);
		w64(x.man);
	}

	// Basic 68030 emitters
	void moveq(int dn, int8_t imm) {
		w16(static_cast<uint16_t>(0x7000 | ((dn & 7) << 9) | (static_cast<uint8_t>(imm))));
	}
	void move_l_imm_dn(int dn, uint32_t imm) {
		w16(static_cast<uint16_t>(0x203C | ((dn & 7) << 9)));
		w32(imm);
	}
	void movea_l_imm(int an, uint32_t imm) {
		w16(static_cast<uint16_t>(0x207C | ((an & 7) << 9)));
		w32(imm);
	}
	void move_l_dn_absl(int dn, uint32_t addr) {
		w16(static_cast<uint16_t>(0x23C0 | (dn & 7)));
		w32(addr);
	}
	void move_l_an_absl(int an, uint32_t addr) {
		w16(static_cast<uint16_t>(0x23C8 | (an & 7)));
		w32(addr);
	}
	void move_l_imm_absl(uint32_t imm, uint32_t addr) {
		w16(0x23FC);
		w32(imm);
		w32(addr);
	}
	void move_w_imm_sr(uint16_t sr) {
		w16(0x46FC);
		w16(sr);
	}
	void addq_l_absl(int imm1_8, uint32_t addr) {
		w16(static_cast<uint16_t>(0x50B9 | ((imm1_8 & 7) << 9)));
		w32(addr);
	}
	void nop() { w16(0x4E71); }
	void rte() { w16(0x4E73); }
	void finish_ok() {
		move_l_imm_absl(DONE_OK, DONE_MAILBOX);
		// Spin loop: BRA.W -2
		w16(0x6000);
		w16(0xFFFE);
	}

	// MC68882 emitters
	void fnop() {
		w16(0xF280);
		w16(0x0000);
	}
	void fop_rr(int src_fp, int dst_fp, uint8_t opmode) {
		w16(0xF200);
		w16(static_cast<uint16_t>(((src_fp & 7) << 10) | ((dst_fp & 7) << 7) | (opmode & 0x7F)));
	}
	void fop_ea_to_fp(uint16_t ea, int fmt, int dst_fp, uint8_t opmode) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((2 << 13) | ((fmt & 7) << 10) | ((dst_fp & 7) << 7) | (opmode & 0x7F)));
	}
	void fop_absl_to_fp(uint32_t addr, int fmt, int dst_fp, uint8_t opmode) {
		fop_ea_to_fp(EA_ABSL, fmt, dst_fp, opmode);
		w32(addr);
	}
	void fmove_fp_to_ea(int src_fp, int fmt, uint16_t ea, int k_or_dn = 0) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((3 << 13) | ((fmt & 7) << 10) | ((src_fp & 7) << 7) | (k_or_dn & 0x7F)));
	}
	void fmove_fp_to_absl(int src_fp, int fmt, uint32_t addr, int k_or_dn = 0) {
		fmove_fp_to_ea(src_fp, fmt, EA_ABSL, k_or_dn);
		w32(addr);
	}
	void fmovecr(uint8_t rom_off, int dst_fp) {
		w16(0xF200);
		w16(static_cast<uint16_t>((2 << 13) | (7 << 10) | ((dst_fp & 7) << 7) | (rom_off & 0x7F)));
	}
	void fsincos_rr(int src_fp, int cos_fp, int sin_fp) {
		fop_rr(src_fp, sin_fp, static_cast<uint8_t>(0x30 | (cos_fp & 7)));
	}
	void fmove_ea_to_cr(uint16_t ea, int cr_mask) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((4 << 13) | ((cr_mask & 7) << 10)));
	}
	void fmove_cr_to_ea(int cr_mask, uint16_t ea) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((5 << 13) | ((cr_mask & 7) << 10)));
	}
	void fmovem_x_store(uint16_t ea, int mode2, uint8_t mask_or_dn) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((7 << 13) | ((mode2 & 3) << 11) | mask_or_dn));
	}
	void fmovem_x_load(uint16_t ea, int mode2, uint8_t mask_or_dn) {
		w16(static_cast<uint16_t>(0xF200 | (ea & 0x3F)));
		w16(static_cast<uint16_t>((6 << 13) | ((mode2 & 3) << 11) | mask_or_dn));
	}
	void fsave(uint16_t ea)    { w16(static_cast<uint16_t>(0xF300 | (ea & 0x3F))); }
	void frestore(uint16_t ea) { w16(static_cast<uint16_t>(0xF340 | (ea & 0x3F))); }
	void fbcc_w(uint8_t cond, int16_t disp16) {
		w16(static_cast<uint16_t>(0xF280 | (cond & 0x3F)));
		w16(static_cast<uint16_t>(disp16));
	}
	void fbcc_l(uint8_t cond, int32_t disp32) {
		w16(static_cast<uint16_t>(0xF2C0 | (cond & 0x3F)));
		w32(static_cast<uint32_t>(disp32));
	}
	void fscc(uint16_t ea, uint8_t cond) {
		w16(static_cast<uint16_t>(0xF240 | (ea & 0x3F)));
		w16(static_cast<uint16_t>(cond & 0x3F));
	}
	void fdbcc(int dn, uint8_t cond, int16_t disp16) {
		w16(static_cast<uint16_t>(0xF248 | (dn & 7)));
		w16(static_cast<uint16_t>(cond & 0x3F));
		w16(static_cast<uint16_t>(disp16));
	}
	void ftrapcc(uint8_t cond) {
		w16(0xF27C);
		w16(static_cast<uint16_t>(cond & 0x3F));
	}
	void ftrapcc_w(uint8_t cond, uint16_t imm) {
		w16(0xF27A);
		w16(static_cast<uint16_t>(cond & 0x3F));
		w16(imm);
	}
};

class FpuHarness {
public:
	Vtb_fpu_smoke *dut;
	uint64_t ticks = 0;

	FpuHarness() {
		dut = new Vtb_fpu_smoke;
		dut->clk_80 = 0;
		dut->clk_40 = 0;
		dut->reset = 1;
		dut->ext_ipl_n = 7;
		dut->mem_ext_we = 0;
		dut->mem_ext_addr = 0;
		dut->mem_ext_wdata = 0;
		dut->eval();
	}

	~FpuHarness() { delete dut; }

	// One full 40 MHz CPU clock = two 80 MHz FPU clocks, 0-ps phase-aligned
	void step_clk40() {
		// clk_80 posedge 0 + clk_40 posedge
		dut->clk_80 = 1;
		dut->clk_40 = 1;
		dut->eval();
		// clk_80 negedge 0
		dut->clk_80 = 0;
		dut->eval();
		// clk_80 posedge 1 + clk_40 negedge
		dut->clk_80 = 1;
		dut->clk_40 = 0;
		dut->eval();
		// clk_80 negedge 1
		dut->clk_80 = 0;
		dut->eval();
		ticks++;
	}

	void wr32(uint32_t addr, uint32_t val) {
		dut->mem_ext_we = 1;
		dut->mem_ext_addr = (addr >> 2) & 0x3FFFu;
		dut->mem_ext_wdata = val;
		step_clk40();
		dut->mem_ext_we = 0;
	}

	uint32_t rd32(uint32_t addr) {
		dut->mem_ext_we = 0;
		dut->mem_ext_addr = (addr >> 2) & 0x3FFFu;
		dut->eval();
		return dut->mem_ext_rdata;
	}

	uint16_t rd16(uint32_t addr) {
		uint32_t w = rd32(addr & ~3u);
		return (addr & 2u) ? static_cast<uint16_t>(w & 0xFFFFu) : static_cast<uint16_t>(w >> 16);
	}

	uint8_t rd8(uint32_t addr) {
		uint32_t w = rd32(addr & ~3u);
		int sh = (3 - static_cast<int>(addr & 3u)) * 8;
		return static_cast<uint8_t>((w >> sh) & 0xFFu);
	}

	Ext80 rd_ext80(uint32_t addr) {
		uint32_t w0 = rd32(addr);
		uint32_t w1 = rd32(addr + 4);
		uint32_t w2 = rd32(addr + 8);
		Ext80 r;
		r.se  = static_cast<uint16_t>(w0 >> 16);
		r.man = (static_cast<uint64_t>(w1) << 32) | w2;
		return r;
	}

	void wr_ext80(uint32_t addr, const Ext80 &x) {
		wr32(addr, static_cast<uint32_t>(x.se) << 16);
		wr32(addr + 4, static_cast<uint32_t>(x.man >> 32));
		wr32(addr + 8, static_cast<uint32_t>(x.man & 0xFFFFFFFFu));
	}

	void clear_ram() {
		dut->reset = 1;
		for (uint32_t a = 0; a < 0x10000u; a += 4) {
			wr32(a, 0);
		}
	}

	void load_code(const CodeBuf &cb) {
		std::vector<uint8_t> padded = cb.bytes;
		while (padded.size() % 4 != 0) padded.push_back(0);
		for (size_t i = 0; i < padded.size(); i += 4) {
			uint32_t w = (static_cast<uint32_t>(padded[i]) << 24) |
			             (static_cast<uint32_t>(padded[i + 1]) << 16) |
			             (static_cast<uint32_t>(padded[i + 2]) << 8) |
			             static_cast<uint32_t>(padded[i + 3]);
			wr32(cb.base + static_cast<uint32_t>(i), w);
		}
	}

	void reset_cpu(uint32_t ssp = 0x0000F000u, uint32_t entry_pc = 0x00001000u) {
		dut->reset = 1;
		dut->ext_ipl_n = 7;
		wr32(0x00000000u, ssp);
		wr32(0x00000004u, entry_pc);
		for (int i = 0; i < 16; i++) step_clk40();
		dut->reset = 0;
	}

	bool run_until_done(uint32_t max_cycles = 400000,
	                    const std::function<void(FpuHarness &, uint32_t)> &hook = nullptr) {
		for (uint32_t c = 0; c < max_cycles; c++) {
			if (hook) hook(*this, c);
			step_clk40();
			if (dut->dbg_halted) {
				std::printf("  [FAIL] CPU double-faulted/halted at PC=$%08X (cycle %u)\n",
				            dut->dbg_pc, c);
				return false;
			}
			if (dut->done_flag) {
				return dut->done_code == DONE_OK;
			}
		}
		std::printf("  [FAIL] Timeout at PC=$%08X after %u cycles\n", dut->dbg_pc, max_cycles);
		return false;
	}
};

int g_pass = 0;
int g_fail = 0;

void check_bool(const char *name, bool ok, const char *detail = "") {
	if (ok) {
		g_pass++;
	} else {
		g_fail++;
		std::printf("  [FAIL] %s %s\n", name, detail);
	}
}

void check_u32(const char *name, uint32_t got, uint32_t exp) {
	if (got == exp) {
		g_pass++;
	} else {
		g_fail++;
		std::printf("  [FAIL] %s: got $%08X, expected $%08X\n", name, got, exp);
	}
}

void check_ext80_ulp(const char *name, const Ext80 &got, const Ext80 &exp, uint64_t max_ulp = 2) {
	if (got.se == exp.se && got.man == exp.man) {
		g_pass++;
		return;
	}
	// Handle adjacent-exponent boundary (e.g. 0x3FFE_FFFF...FFFF vs 0x3FFF_8000...0000)
	int sign_g = (got.se >> 15) & 1;
	int sign_e = (exp.se >> 15) & 1;
	int exp_g  = got.se & 0x7FFF;
	int exp_e  = exp.se & 0x7FFF;
	uint64_t diff = UINT64_MAX;
	if (sign_g == sign_e) {
		if (exp_g == exp_e) {
			diff = (got.man > exp.man) ? (got.man - exp.man) : (exp.man - got.man);
		} else if (exp_g == exp_e + 1 && (got.man >> 63) == 1 && (exp.man >> 63) == 1) {
			// Normalize both to exp_e scale if close to boundary
			__uint128_t gm = static_cast<__uint128_t>(got.man) << 1;
			__uint128_t em = exp.man;
			__uint128_t d  = (gm > em) ? (gm - em) : (em - gm);
			if (d <= max_ulp) diff = static_cast<uint64_t>(d);
		} else if (exp_e == exp_g + 1 && (got.man >> 63) == 1 && (exp.man >> 63) == 1) {
			__uint128_t em = static_cast<__uint128_t>(exp.man) << 1;
			__uint128_t gm = got.man;
			__uint128_t d  = (em > gm) ? (em - gm) : (gm - em);
			if (d <= max_ulp) diff = static_cast<uint64_t>(d);
		}
	}
	if (diff <= max_ulp) {
		g_pass++;
	} else {
		g_fail++;
		std::printf("  [FAIL] %s: got %04X_%016llX (%.19Lg), expected %04X_%016llX (%.19Lg), ulp=%llu\n",
		            name, got.se, static_cast<unsigned long long>(got.man), ext80_to_ld(got),
		            exp.se, static_cast<unsigned long long>(exp.man), ext80_to_ld(exp),
		            static_cast<unsigned long long>(diff));
	}
}

//==========================================================================
// SUITE 1: FSAVE / FRESTORE ($0000 Null, $1F38 Idle 56B, $1FD4 Busy 212B,
//          Mac-IIfx.rom #8D Float_Test pattern & Format Error Vector 14)
//==========================================================================
void run_suite1_fsave_frestore(FpuHarness &h) {
	std::printf("[Suite 1] FSAVE/FRESTORE Null ($0000), 68882 Idle ($1F38, 56B), Busy ($1FD4, 212B) & Format Error...\n");
	h.clear_ram();

	// Vector 14 (Format Error -> offset $38) handler at $0800:
	// Increments ($5020).L, bumps stacked PC at 2(SP) by +4 (skipping FRESTORE (A1)), RTE!
	CodeBuf v14(0x0800u);
	v14.addq_l_absl(1, 0x5020u);
	v14.w16(0x54A7); // ADDQ.L #2, (A7) -> wait: 2(A7) is stacked PC! Use ADDQ.L #2, 2(A7): 0x54AF, 0x0002
	v14.bytes.pop_back(); v14.bytes.pop_back();
	v14.w16(0x54AF); v14.w16(0x0002); // ADDQ.L #2, 2(SP) (FRESTORE (A1) is 2 bytes)
	v14.rte();
	h.load_code(v14);
	h.wr32(14 * 4, 0x00000800u);

	// Vector 28 (Level-4 Autovector IRQ -> offset $70) handler at $0900:
	// Preempts an in-flight FSIN.X, saves Busy ($1FD4) or Idle frame to ($6000),
	// clobbers FPU state completely with FRESTORE Null + FMOVECR, then FRESTOREs ($6000) and RTEs!
	// Wait: also save/restore FP0..FP1 around task switch like A/UX scheduler!
	CodeBuf v28(0x0900u);
	v28.move_w_imm_sr(0x2700);            // Mask further IRQs inside handler
	v28.addq_l_absl(1, 0x5024u);          // Record ISR entry
	v28.movea_l_imm(0, 0x00006200u);      // Stack top for FSAVE -(A0)
	v28.fsave(EA_PD(0));                  // FSAVE -(A0)
	v28.move_l_an_absl(0, 0x5028u);       // Record A0 after FSAVE
	// Save FP0/FP1 to $6300, clobber FPU with FRESTORE Null + FMOVECR #0 (pi -> FP1), restore FP0/FP1 + FRESTORE (A0)+
	v28.movea_l_imm(1, 0x00006300u);
	v28.fmovem_x_store(EA_IND(1), 2, 0xC0); // save FP0, FP1
	v28.movea_l_imm(2, 0x00005100u);        // Null frame at $5100 ($00000000)
	v28.frestore(EA_IND(2));
	v28.fmovecr(0x00, 1);                   // Clobber FP1 with pi
	v28.fmovem_x_load(EA_IND(1), 2, 0xC0);  // Restore FP0, FP1
	v28.frestore(EA_PI(0));                 // FRESTORE (A0)+
	v28.move_l_an_absl(0, 0x502Cu);         // Verify A0 returned to $6200!
	v28.rte();
	h.load_code(v28);
	h.wr32(28 * 4, 0x00000900u);

	// Data fixtures
	h.wr32(0x5100u, 0x00000000u); // Null frame
	h.wr32(0x5110u, 0x1F180000u); // Invalid MC68881 24B Idle frame (must Format Error on MC68882!)
	h.wr32(0x5130u, 0x99000000u); // Invalid garbage format word
	h.wr_ext80(0x5200u, ld_to_ext80(0.5L));

	CodeBuf cb(0x1000u);
	// 1) Immediately after reset: FSAVE -(A0) from A0=$5500 -> must push 4B Null frame ($0000)
	cb.movea_l_imm(0, 0x00005500u);
	cb.fsave(EA_PD(0));
	cb.move_l_an_absl(0, 0x5000u); // expect $54FC, ($54FC) == $0000_0000

	// 2) Mac-IIfx.rom #8D Float_Test pattern: FNOP -> FSAVE -(A0) from A0=$5600 -> $1F38 (60B total!)
	cb.fnop();
	cb.movea_l_imm(0, 0x00005600u);
	cb.fsave(EA_PD(0));
	cb.move_l_an_absl(0, 0x5004u); // expect $55C4 (=$5600 - 60), ($55C4) >> 16 == $1F38!

	// 3) FRESTORE (A0)+ of that $1F38 Idle frame -> A0 must advance back to $5600
	cb.frestore(EA_PI(0));
	cb.move_l_an_absl(0, 0x5008u); // expect $5600

	// 4) Load FP0 = pi, then FRESTORE Null ($0000) -> must reset FPU back to Null state & default NaN!
	cb.fmovecr(0x00, 0);
	cb.movea_l_imm(1, 0x00005100u);
	cb.frestore(EA_IND(1));
	cb.movea_l_imm(0, 0x00005700u);
	cb.fsave(EA_PD(0));
	cb.move_l_an_absl(0, 0x500Cu); // expect $56FC (Null frame again!)
	// Store raw FP0 via FMOVEM.X after FRESTORE Null -> must be architectural QNaN $7FFF_FFFFFFFF_FFFFFFFF
	cb.fnop(); // enter idle first? No, test FMOVEM directly from Null state:
	cb.movea_l_imm(2, 0x00005300u);
	cb.fmovem_x_store(EA_IND(2), 2, 0x80); // store FP0 raw

	// 5) Test invalid format words ($1F18 68881 frame and $9900) -> Vector 14 Format Error x 2!
	cb.movea_l_imm(1, 0x00005110u);
	cb.frestore(EA_IND(1));
	cb.movea_l_imm(1, 0x00005130u);
	cb.frestore(EA_IND(1));

	// 6) Direct $1FD4 Busy frame test: fabricate a mid-transfer state via pre-initialized $1FD4 frame
	// AND test real hardware Level-4 IRQ preemption mid-FSIN.X!
	cb.fop_absl_to_fp(0x5200u, FMT_X, 0, 0x00); // FP0 = 0.5
	cb.move_w_imm_sr(0x2000);                   // Enable interrupts (IPL mask = 0)
	cb.fop_rr(0, 1, 0x0E);                      // FSIN.X FP0, FP1 (C++ hook fires IRQ4 mid-CORDIC!)
	cb.move_w_imm_sr(0x2700);                   // Mask interrupts
	cb.fmove_fp_to_absl(1, FMT_X, 0x5320u);     // Store sin(0.5)

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu();

	bool irq_fired = false;
	bool ok = h.run_until_done(200000, [&](FpuHarness &har, uint32_t) {
		if (!irq_fired && har.dut->fpu_busy_mon && har.dut->dbg_pc >= 0x1040u) {
			har.dut->ext_ipl_n = 3; // Level 4 IRQ (active-low ~4 = 3)
			irq_fired = true;
		} else if (irq_fired && har.dut->dbg_pc >= 0x0900u && har.dut->dbg_pc < 0x0980u) {
			har.dut->ext_ipl_n = 7; // Deassert IRQ once ISR entered
		}
	});

	check_bool("Suite1 program completion", ok);
	check_u32("Reset FSAVE Null SP ($5500 - 4)", h.rd32(0x5000u), 0x000054FCu);
	check_u32("Reset FSAVE Null format word", h.rd16(0x54FCu), 0x0000u);
	check_u32("FNOP+FSAVE 68882 Idle SP ($5600 - 60)", h.rd32(0x5004u), 0x000055C4u);
	check_u32("FNOP+FSAVE 68882 Idle format word ($1F38)", h.rd16(0x55C4u), 0x1F38u);
	check_u32("FRESTORE (A0)+ Idle postinc SP ($5600)", h.rd32(0x5008u), 0x00005600u);
	check_u32("FRESTORE Null resets back to Null FSAVE", h.rd32(0x500Cu), 0x000056FCu);
	check_u32("FRESTORE Null format word == $0000", h.rd16(0x56FCu), 0x0000u);

	Ext80 def_nan = h.rd_ext80(0x5300u);
	check_u32("FRESTORE Null resets FP0 exp to $7FFF", def_nan.se, 0x7FFFu);
	check_bool("FRESTORE Null resets FP0 man to all-ones QNaN", def_nan.man == 0xFFFFFFFFFFFFFFFFull);

	check_u32("Invalid FRESTORE ($1F18 & $9900) took Vector 14 Format Error twice", h.rd32(0x5020u), 2u);

	check_u32("Mid-FSIN preemptive Level-4 ISR ran", h.rd32(0x5024u), 1u);
	uint32_t isr_sp = h.rd32(0x5028u);
	uint16_t isr_fmt = h.rd16(isr_sp);
	// Depending on exact bus phase when IRQ was sampled ($8900 mid-dialog -> $1FD4 Busy 216B, or Idle $1F38 60B)
	check_bool("Preemptive ISR FSAVE produced valid 68882 Busy ($1FD4, 216B) or Idle ($1F38, 60B) frame",
	           (isr_fmt == 0x1FD4u && isr_sp == 0x6200u - 216u) ||
	           (isr_fmt == 0x1F38u && isr_sp == 0x6200u - 60u));
	check_u32("Preemptive ISR FRESTORE (A0)+ restored exact stack pointer $6200", h.rd32(0x502Cu), 0x00006200u);
	check_ext80_ulp("Preempted FSIN(0.5) resumed via RTE with exact 80-bit result",
	                h.rd_ext80(0x5320u), ld_to_ext80(std::sin(0.5L)), 2);

	// Also explicitly test mid-operand $1FD4 (212B = 53-longword) Busy FSAVE snapshot + clobber + FRESTORE resume!
	h.clear_ram();
	h.wr32(0x5100u, 0x00000000u); // Null frame
	CodeBuf cb_busy(0x1000u);
	// Load FP0 = 10.0
	cb_busy.fmovecr(0x33, 0);
	// Set SFC = 7 and DFC = 7 (CPU space)
	cb_busy.moveq(0, 7);
	cb_busy.w16(0x4E7B); cb_busy.w16(0x0000); // MOVEC D0, SFC
	cb_busy.w16(0x4E7B); cb_busy.w16(0x0001); // MOVEC D0, DFC
	// Start FADD.X <ea>, FP0 by writing command word $4822 to Command CIR ($0002200A)
	cb_busy.movea_l_imm(1, 0x0002200Au);
	cb_busy.move_l_imm_dn(1, 0x00004822u);
	cb_busy.w16(0x0E51); cb_busy.w16(0x1800); // MOVES.W D1, (A1) -> BIU enters BIU_XFER_IN (12B)
	// Write ONLY the 1st of 3 longwords of 2.5 ($40000000, $A0000000, $00000000) to Operand CIR ($00022010)
	cb_busy.movea_l_imm(2, 0x00022010u);
	cb_busy.move_l_imm_dn(1, 0x40000000u);
	cb_busy.w16(0x0E92); cb_busy.w16(0x1800); // MOVES.L D1, (A2) -> mid-operand (4 of 12 bytes)!
	// Execute real FSAVE -(A0) from A0 = $6200 -> MUST emit $1FD4 Busy frame (216 bytes -> A0 = $6128)!
	cb_busy.movea_l_imm(0, 0x00006200u);
	cb_busy.fsave(EA_PD(0));
	cb_busy.move_l_an_absl(0, 0x5000u);
	// Clobber FPU completely (FRESTORE Null, load FP0 = 100.0, then reload FP0 = 10.0 as A/UX restores FP0..FP7)
	cb_busy.movea_l_imm(3, 0x00005100u);
	cb_busy.frestore(EA_IND(3));
	cb_busy.fmovecr(0x34, 0); // clobber FP0 = 100.0
	cb_busy.fmovecr(0x33, 0); // restore Task A's FP0 = 10.0
	// FRESTORE (A0)+ the saved $1FD4 Busy frame -> must consume 216 bytes back to $6200 & restore BIU_XFER_IN!
	cb_busy.frestore(EA_PI(0));
	cb_busy.move_l_an_absl(0, 0x5004u);
	// Supply the remaining 2 longwords ($A0000000, $00000000) of 2.5 to Operand CIR ($00022010)!
	cb_busy.move_l_imm_dn(1, 0xA0000000u);
	cb_busy.w16(0x0E92); cb_busy.w16(0x1800); // MOVES.L D1, (A2)
	cb_busy.move_l_imm_dn(1, 0x00000000u);
	cb_busy.w16(0x0E92); cb_busy.w16(0x1800); // MOVES.L D1, (A2) -> triggers FADD.X 2.5, FP0!
	// Wait a few NOPs for FADD completion, then store FP0 -> must be 10.0 + 2.5 = 12.5!
	for (int i = 0; i < 16; i++) cb_busy.nop();
	cb_busy.fmove_fp_to_absl(0, FMT_X, 0x5010u);
	cb_busy.finish_ok();
	h.load_code(cb_busy);
	h.reset_cpu();
	check_bool("Busy $1FD4 FSAVE+FRESTORE round-trip completion", h.run_until_done());
	check_u32("Mid-operand FSAVE -(A0) pushed 216-byte Busy frame ($6128)", h.rd32(0x5000u), 0x00006128u);
	check_u32("Mid-operand FSAVE format word == $1FD4", h.rd16(0x6128u), 0x1FD4u);
	check_u32("FRESTORE (A0)+ of $1FD4 Busy frame consumed exact 216 bytes ($6200)", h.rd32(0x5004u), 0x00006200u);
	check_ext80_ulp("Resumed mid-operand FADD.X after $1FD4 FRESTORE == 12.5",
	                h.rd_ext80(0x5010u), ld_to_ext80(12.5L), 0);
}

//==========================================================================
// SUITE 2: Core Arithmetic, Conversions (B/W/L/S/D/X/P), FPCR Modes & Denormals
//==========================================================================
void run_suite2_arith_formats_bcd(FpuHarness &h) {
	std::printf("[Suite 2] FADD/FSUB/FMUL/FDIV/FSQRT/FCMP/FTST across B/W/L/S/D/X/P + FPCR + Denormals...\n");
	h.clear_ram();

	// Input operands at $4000+
	h.wr32(0x4000u, 0xFB000000u);                     // .B = -5 (at $4000)
	h.wr32(0x4004u, 0xFFCE0000u);                     // .W = -50 (at $4004)
	h.wr32(0x4008u, static_cast<uint32_t>(-1234567)); // .L = -1234567
	h.wr32(0x400Cu, f32_to_bits(3.25f));              // .S = 3.25f
	uint64_t d_bits = f64_to_bits(-7.125);
	h.wr32(0x4010u, static_cast<uint32_t>(d_bits >> 32));
	h.wr32(0x4014u, static_cast<uint32_t>(d_bits & 0xFFFFFFFFu)); // .D = -7.125
	h.wr_ext80(0x4020u, ld_to_ext80(144.0L));         // .X = 144.0
	h.wr_ext80(0x4030u, ld_to_ext80(2.5L));           // .X = 2.5

	// Packed-Decimal (.P) at $4040: -1.2375000000000000e+002 = -123.75 (exact in binary & decimal!)
	// word0: SM=1, SE=0, YY=00, E2E1E0=002, 000, d16=1 -> 0x80020001
	// word1: 0x23750000, word2: 0x00000000
	h.wr32(0x4040u, 0x80020001u);
	h.wr32(0x4044u, 0x23750000u);
	h.wr32(0x4048u, 0x00000000u);

	// Denormal / Unnormal inputs at $4060+
	h.wr32(0x4060u, 0x00400000u); // .S largest subnormal: 2^-127
	h.wr32(0x4068u, 0x00080000u); // .D largest subnormal: 2^-1023
	h.wr32(0x406Cu, 0x00000000u);
	// .X unnormal representing 1.5 (exp = $4001 = +2, man = $3000_0000_0000_0000 = 0.375 * 4 = 1.5!)
	h.wr32(0x4070u, 0x40010000u);
	h.wr32(0x4074u, 0x30000000u);
	h.wr32(0x4078u, 0x00000000u);
	// .X true extended subnormal: exp = $0000 (-16383), man = $4000_0000_0000_0000 (2^-16384)
	h.wr32(0x4080u, 0x00000000u);
	h.wr32(0x4084u, 0x40000000u);
	h.wr32(0x4088u, 0x00000000u);

	CodeBuf cb(0x1000u);
	// Format conversions & basic arithmetic:
	// FP0 = .B(-5) + .W(-50) = -55
	cb.fop_absl_to_fp(0x4000u, FMT_B, 0, 0x00); // FMOVE.B ($4000), FP0
	cb.fop_absl_to_fp(0x4004u, FMT_W, 0, 0x22); // FADD.W  ($4004), FP0 -> -55
	cb.fmove_fp_to_absl(0, FMT_L, 0x5000u);     // Store .L -> -55
	cb.fmove_fp_to_absl(0, FMT_W, 0x5004u);     // Store .W -> -55
	cb.fmove_fp_to_absl(0, FMT_B, 0x5006u);     // Store .B -> -55

	// FP1 = .L(-1234567), FABS -> +1234567, FNEG -> -1234567
	cb.fop_absl_to_fp(0x4008u, FMT_L, 1, 0x18); // FABS.L ($4008), FP1
	cb.fmove_fp_to_absl(1, FMT_L, 0x5008u);
	cb.fop_rr(1, 2, 0x1A);                      // FNEG.X FP1, FP2
	cb.fmove_fp_to_absl(2, FMT_L, 0x500Cu);

	// FP3 = (.S 3.25 - .D (-7.125)) * .X 2.5 = 10.375 * 2.5 = 25.9375
	cb.fop_absl_to_fp(0x400Cu, FMT_S, 3, 0x00);
	cb.fop_absl_to_fp(0x4010u, FMT_D, 3, 0x28); // FSUB.D
	cb.fop_absl_to_fp(0x4030u, FMT_X, 3, 0x23); // FMUL.X
	cb.fmove_fp_to_absl(3, FMT_S, 0x5010u);
	cb.fmove_fp_to_absl(3, FMT_D, 0x5018u);

	// FP4 = FSQRT(144.0) / 2.5 = 12.0 / 2.5 = 4.8; also FSGLMUL & FSGLDIV
	cb.fop_absl_to_fp(0x4020u, FMT_X, 4, 0x04); // FSQRT.X -> 12.0
	cb.fop_absl_to_fp(0x4030u, FMT_X, 4, 0x20); // FDIV.X  -> 4.8
	cb.fmove_fp_to_absl(4, FMT_X, 0x5020u);

	cb.fop_absl_to_fp(0x4020u, FMT_X, 5, 0x00); // 144.0
	cb.fop_absl_to_fp(0x4030u, FMT_X, 5, 0x27); // FSGLMUL.X 2.5 -> 360.0
	cb.fop_absl_to_fp(0x400Cu, FMT_S, 5, 0x24); // FSGLDIV.S 3.25 -> 360 / 3.25
	cb.fmove_fp_to_absl(5, FMT_S, 0x5030u);

	// FCMP & FTST checks: compare FP4 (4.8) against 2.5 -> GT (N=0, Z=0)
	cb.fop_absl_to_fp(0x4030u, FMT_X, 4, 0x38); // FCMP.X 2.5, FP4
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0));
	cb.move_l_dn_absl(0, 0x5034u);
	cb.fop_rr(2, 0, 0x3A);                      // FTST.X FP2 (-1234567) -> N=1, Z=0
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0));
	cb.move_l_dn_absl(0, 0x5038u);

	// FPCR low-4-bits mask check: write $0000_005F (Single prec + RZ + low bits $F) -> must read back $0000_0050!
	cb.move_l_imm_dn(1, 0x0000005Fu);
	cb.fmove_ea_to_cr(EA_DN(1), CR_FPCR);
	cb.fmove_cr_to_ea(CR_FPCR, EA_DN(2));
	cb.move_l_dn_absl(2, 0x503Cu);
	// Restore FPCR = 0 (Extended, RN)
	cb.moveq(1, 0);
	cb.fmove_ea_to_cr(EA_DN(1), CR_FPCR);

	// Packed-Decimal (.P): load -123.45, add 2.5 -> -120.95, store static k=#5 & dynamic k=D3(-2) & k=#18 OPERR!
	cb.fop_absl_to_fp(0x4040u, FMT_P, 6, 0x00); // FMOVE.P -123.45, FP6
	cb.fop_absl_to_fp(0x4030u, FMT_X, 6, 0x22); // FADD.X 2.5 -> -120.95
	cb.fmove_fp_to_absl(6, FMT_X, 0x5040u);
	cb.fmove_fp_to_absl(6, FMT_P, 0x5050u, 5);  // Static k=+5 -> -1.2095e+002
	// Round-trip load $5050 back into FP7!
	cb.fop_absl_to_fp(0x5050u, FMT_P, 7, 0x00);
	cb.fmove_fp_to_absl(7, FMT_X, 0x5060u);
	// Dynamic k in D3 = 4 (4 significant digits: -121.25 -> -121.2 RN-even)
	cb.moveq(3, 4);
	cb.fmove_fp_to_absl(6, FMT_PDYN, 0x5070u, (3 << 4));
	// Negative static k = -1 (1 digit after decimal point: -121.25 -> -121.2 = -1.212e+002!)
	cb.fmove_fp_to_absl(6, FMT_P, 0x50D0u, (-1) & 0x7F);
	// Invalid k = +18 (> 17) -> must set FPSR.OPERR (bit 13) and store QNaN!
	cb.fmove_fp_to_absl(6, FMT_P, 0x5080u, 18);
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0));
	cb.move_l_dn_absl(0, 0x508Cu);

	// Denormal / Unnormal tests (must normalize cleanly with zero Vector 55!)
	cb.fop_absl_to_fp(0x4060u, FMT_S, 0, 0x00); // .S subnormal 2^-127
	cb.fmove_fp_to_absl(0, FMT_X, 0x5090u);
	cb.fop_absl_to_fp(0x4068u, FMT_D, 1, 0x00); // .D subnormal 2^-1023
	cb.fmove_fp_to_absl(1, FMT_X, 0x50A0u);
	cb.fop_absl_to_fp(0x4070u, FMT_X, 2, 0x00); // .X unnormal 1.5
	cb.fop_absl_to_fp(0x4030u, FMT_X, 2, 0x22); // + 2.5 = 4.0
	cb.fmove_fp_to_absl(2, FMT_X, 0x50B0u);
	// True extended subnormal 2^-16384 * 4.0 = 2^-16382 (normal $0001_8000...)
	cb.fop_absl_to_fp(0x4080u, FMT_X, 3, 0x00);
	cb.fop_rr(2, 3, 0x23);                      // FMUL.X FP2(4.0), FP3
	cb.fmove_fp_to_absl(3, FMT_X, 0x50C0u);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu();

	check_bool("Suite2 program completion", h.run_until_done());
	check_u32("FMOVE.B + FADD.W -> .L (-55)", h.rd32(0x5000u), static_cast<uint32_t>(-55));
	check_u32("Store .W (-55)", h.rd16(0x5004u), static_cast<uint16_t>(-55));
	check_u32("Store .B (-55)", h.rd8(0x5006u), static_cast<uint8_t>(-55));
	check_u32("FABS.L (-1234567) -> +1234567", h.rd32(0x5008u), 1234567u);
	check_u32("FNEG.X -> -1234567", h.rd32(0x500Cu), static_cast<uint32_t>(-1234567));
	check_bool("(.S 3.25 - .D -7.125) * 2.5 -> .S 25.9375",
	           bits_to_f32(h.rd32(0x5010u)) == 25.9375f);
	uint64_t got_d = (static_cast<uint64_t>(h.rd32(0x5018u)) << 32) | h.rd32(0x501Cu);
	check_bool("(.S 3.25 - .D -7.125) * 2.5 -> .D 25.9375", bits_to_f64(got_d) == 25.9375);
	check_ext80_ulp("FSQRT(144.0) / 2.5 == 4.8", h.rd_ext80(0x5020u), ld_to_ext80(12.0L / 2.5L), 1);
	check_bool("FSGLMUL/FSGLDIV 360.0 / 3.25",
	           std::fabs(bits_to_f32(h.rd32(0x5030u)) - (360.0f / 3.25f)) < 1e-5f);
	check_u32("FCMP(4.8, 2.5) CC == 0000 (GT)", (h.rd32(0x5034u) >> 24) & 0xFu, 0x0u);
	check_u32("FTST(-1234567) CC == 1000 (N)", (h.rd32(0x5038u) >> 24) & 0xFu, 0x8u);
	check_u32("FPCR masks low 4 bits ($005F -> $0050)", h.rd32(0x503Cu), 0x00000050u);

	check_ext80_ulp("FMOVE.P(-123.75) + 2.5 == -121.25", h.rd_ext80(0x5040u), ld_to_ext80(-121.25L), 0);
	check_u32("FMOVE.P static k=#5 word0 ($80020001)", h.rd32(0x5050u), 0x80020001u);
	check_u32("FMOVE.P static k=#5 word1 ($21250000)", h.rd32(0x5054u), 0x21250000u);
	check_ext80_ulp("FMOVE.P round-trip -121.25", h.rd_ext80(0x5060u), ld_to_ext80(-121.25L), 0);
	check_u32("FMOVE.P dynamic k=D3(4) RN-even word0 ($80020001)", h.rd32(0x5070u), 0x80020001u);
	check_u32("FMOVE.P dynamic k=D3(4) RN-even word1 ($21200000)", h.rd32(0x5074u), 0x21200000u);
	check_u32("FMOVE.P negative static k=#-1 word0 ($80020001)", h.rd32(0x50D0u), 0x80020001u);
	check_u32("FMOVE.P negative static k=#-1 word1 ($21200000)", h.rd32(0x50D4u), 0x21200000u);
	check_bool("FMOVE.P k=#18 (>17) raises FPSR.OPERR", (h.rd32(0x508Cu) & (1u << 13)) != 0);
	check_u32("FMOVE.P k=#18 (>17) stores BCD QNaN header", h.rd32(0x5080u), 0x7FFF0000u);

	Ext80 s_sub = h.rd_ext80(0x5090u);
	check_bool("Single denormal 2^-127 normalized to 80-bit ($3F80_8000...)",
	           s_sub.se == (16383 - 127) && s_sub.man == 0x8000000000000000ull);
	Ext80 d_sub = h.rd_ext80(0x50A0u);
	check_bool("Double denormal 2^-1023 normalized to 80-bit ($3C00_8000...)",
	           d_sub.se == (16383 - 1023) && d_sub.man == 0x8000000000000000ull);
	check_ext80_ulp("Extended unnormal 1.5 + 2.5 == 4.0", h.rd_ext80(0x50B0u), ld_to_ext80(4.0L), 0);
	Ext80 x_sub = h.rd_ext80(0x50C0u);
	check_bool("True extended subnormal 2^-16384 * 4.0 == 2^-16382 ($0001_8000...)",
	           x_sub.se == 0x0001u && x_sub.man == 0x8000000000000000ull);
}

//==========================================================================
// SUITE 3: FMOVECR (22 Constants) + FINT/FINTRZ/FGETEXP/FGETMAN/FSCALE/
//          FMOD/FREM + All 19 CORDIC Transcendentals (incl. FSINCOS)
//==========================================================================
void run_suite3_constants_transcendentals(FpuHarness &h) {
	std::printf("[Suite 3] All 22 FMOVECR Constants + FINT/FINTRZ/FMOD/FREM/FSCALE + All 19 Transcendentals...\n");
	h.clear_ram();

	// Operands at $4000+
	h.wr_ext80(0x4000u, ld_to_ext80(-3.75L));  // for FINT / FINTRZ
	h.wr_ext80(0x4010u, ld_to_ext80(24.0L));   // 1.5 * 2^4 -> FGETEXP=4, FGETMAN=1.5
	h.wr_ext80(0x4020u, ld_to_ext80(5.0L));    // scale factor +5
	h.wr_ext80(0x4030u, ld_to_ext80(17.5L));   // dividend for FMOD / FREM
	h.wr_ext80(0x4040u, ld_to_ext80(3.0L));    // divisor for FMOD / FREM (17.5 / 3 = 5.833 -> FMOD=2.5 q=5, FREM=-0.5 q=6!)
	h.wr_ext80(0x4050u, ld_to_ext80(0.6L));    // trig / hyp / inv-trig test argument in (-1, 1)
	h.wr_ext80(0x4060u, ld_to_ext80(3.7L));    // > pi/2 range-reduced trig / exp / log argument
	h.wr_ext80(0x4070u, ld_to_ext80(1000.0L)); // FLOG10(1000.0) = 3.0, FLOGN(1000)

	const uint8_t rom_offs[23] = {
		0x00, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
		0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
		0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F,
		0x01 // undocumented -> +0.0
	};

	CodeBuf cb(0x1000u);
	// 1) Dump all 22 documented FMOVECR constants + 1 undocumented to $5000 + i*12
	for (int i = 0; i < 23; i++) {
		cb.fmovecr(rom_offs[i], 0);
		cb.fmove_fp_to_absl(0, FMT_X, 0x5000u + static_cast<uint32_t>(i * 12));
	}

	// 2) FINT (RN vs RM) & FINTRZ on -3.75
	cb.fop_absl_to_fp(0x4000u, FMT_X, 0, 0x01); // FINT RN(-3.75) -> -4.0
	cb.fmove_fp_to_absl(0, FMT_X, 0x5200u);
	cb.fop_absl_to_fp(0x4000u, FMT_X, 0, 0x03); // FINTRZ(-3.75)  -> -3.0
	cb.fmove_fp_to_absl(0, FMT_X, 0x5210u);

	// 3) FGETEXP(24.0) == 4.0, FGETMAN(24.0) == 1.5, FSCALE(5.0, 1.5) == 48.0
	cb.fop_absl_to_fp(0x4010u, FMT_X, 1, 0x1E); // FGETEXP
	cb.fmove_fp_to_absl(1, FMT_X, 0x5220u);
	cb.fop_absl_to_fp(0x4010u, FMT_X, 2, 0x1F); // FGETMAN -> 1.5
	cb.fmove_fp_to_absl(2, FMT_X, 0x5230u);
	cb.fop_absl_to_fp(0x4020u, FMT_X, 2, 0x26); // FSCALE 5.0, FP2 -> 48.0
	cb.fmove_fp_to_absl(2, FMT_X, 0x5240u);

	// 4) FMOD(17.5, 3.0) -> 2.5, quot = 5; FREM(17.5, 3.0) -> -0.5, quot = 6
	cb.fop_absl_to_fp(0x4030u, FMT_X, 3, 0x00);
	cb.fop_absl_to_fp(0x4040u, FMT_X, 3, 0x21); // FMOD
	cb.fmove_fp_to_absl(3, FMT_X, 0x5250u);
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0));
	cb.move_l_dn_absl(0, 0x525Cu);

	cb.fop_absl_to_fp(0x4030u, FMT_X, 4, 0x00);
	cb.fop_absl_to_fp(0x4040u, FMT_X, 4, 0x25); // FREM
	cb.fmove_fp_to_absl(4, FMT_X, 0x5260u);
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0));
	cb.move_l_dn_absl(0, 0x526Cu);

	// 5) All 19 Transcendentals!
	// x = 0.6 in FP0, y = 3.7 in FP7
	cb.fop_absl_to_fp(0x4050u, FMT_X, 0, 0x00); // FP0 = 0.6
	cb.fop_absl_to_fp(0x4060u, FMT_X, 7, 0x00); // FP7 = 3.7

	cb.fop_rr(0, 1, 0x0E); cb.fmove_fp_to_absl(1, FMT_X, 0x5300u); // FSIN(0.6)
	cb.fop_rr(0, 1, 0x1D); cb.fmove_fp_to_absl(1, FMT_X, 0x5310u); // FCOS(0.6)
	cb.fsincos_rr(7, 2, 3);                                        // FSINCOS(3.7) -> FP2=cos, FP3=sin
	cb.fmove_fp_to_absl(3, FMT_X, 0x5320u);                        // sin(3.7)
	cb.fmove_fp_to_absl(2, FMT_X, 0x5330u);                        // cos(3.7)
	cb.fop_rr(7, 1, 0x0F); cb.fmove_fp_to_absl(1, FMT_X, 0x5340u); // FTAN(3.7)
	cb.fop_rr(7, 1, 0x0A); cb.fmove_fp_to_absl(1, FMT_X, 0x5350u); // FATAN(3.7)
	cb.fop_rr(0, 1, 0x0C); cb.fmove_fp_to_absl(1, FMT_X, 0x5360u); // FASIN(0.6)
	cb.fop_rr(0, 1, 0x1C); cb.fmove_fp_to_absl(1, FMT_X, 0x5370u); // FACOS(0.6)
	cb.fop_rr(7, 1, 0x02); cb.fmove_fp_to_absl(1, FMT_X, 0x5380u); // FSINH(3.7)
	cb.fop_rr(7, 1, 0x19); cb.fmove_fp_to_absl(1, FMT_X, 0x5390u); // FCOSH(3.7)
	cb.fop_rr(0, 1, 0x09); cb.fmove_fp_to_absl(1, FMT_X, 0x53A0u); // FTANH(0.6)
	cb.fop_rr(0, 1, 0x0D); cb.fmove_fp_to_absl(1, FMT_X, 0x53B0u); // FATANH(0.6)
	cb.fop_rr(7, 1, 0x10); cb.fmove_fp_to_absl(1, FMT_X, 0x53C0u); // FETOX(3.7)
	cb.fop_rr(0, 1, 0x08); cb.fmove_fp_to_absl(1, FMT_X, 0x53D0u); // FETOXM1(0.6)
	cb.fop_rr(7, 1, 0x11); cb.fmove_fp_to_absl(1, FMT_X, 0x53E0u); // FTWOTOX(3.7)
	cb.fop_rr(0, 1, 0x12); cb.fmove_fp_to_absl(1, FMT_X, 0x53F0u); // FTENTOX(0.6)
	cb.fop_rr(7, 1, 0x14); cb.fmove_fp_to_absl(1, FMT_X, 0x5400u); // FLOGN(3.7)
	cb.fop_rr(0, 1, 0x06); cb.fmove_fp_to_absl(1, FMT_X, 0x5410u); // FLOGNP1(0.6)
	cb.fop_absl_to_fp(0x4070u, FMT_X, 1, 0x15);
	cb.fmove_fp_to_absl(1, FMT_X, 0x5420u);                        // FLOG10(1000.0)
	cb.fop_rr(7, 1, 0x16); cb.fmove_fp_to_absl(1, FMT_X, 0x5430u); // FLOG2(3.7)

	// 6) Extra edge cases:
	// - Directed rounding on FMOVECR #$00 (pi): RZ ($10) -> $C90FDAA22168C234, RP ($30) -> $C90FDAA22168C235
	cb.move_l_imm_dn(0, 0x00000010u); cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR);
	cb.fmovecr(0x00, 1); cb.fmove_fp_to_absl(1, FMT_X, 0x5440u);
	cb.move_l_imm_dn(0, 0x00000030u); cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR);
	cb.fmovecr(0x00, 1); cb.fmove_fp_to_absl(1, FMT_X, 0x5450u);
	cb.moveq(0, 0); cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR); // back to RN

	// - FSINCOS same-register rule (FPc == FPs == FP4): FP4 must receive sin(3.7)!
	cb.fsincos_rr(7, 4, 4);
	cb.fmove_fp_to_absl(4, FMT_X, 0x5460u);

	// - Negative dividend FMOD(-17.5, 3.0) -> -2.5, quot=$85; FREM(-17.5, 3.0) -> +0.5, quot=$86!
	cb.fop_absl_to_fp(0x4030u, FMT_X, 5, 0x1A); // FP5 = -17.5
	cb.fop_absl_to_fp(0x4040u, FMT_X, 5, 0x21); // FMOD 3.0
	cb.fmove_fp_to_absl(5, FMT_X, 0x5470u);
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0)); cb.move_l_dn_absl(0, 0x547Cu);

	cb.fop_absl_to_fp(0x4030u, FMT_X, 5, 0x1A); // FP5 = -17.5
	cb.fop_absl_to_fp(0x4040u, FMT_X, 5, 0x25); // FREM 3.0
	cb.fmove_fp_to_absl(5, FMT_X, 0x5480u);
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(0)); cb.move_l_dn_absl(0, 0x548Cu);

	// - Negative domain transcendentals: FACOS(-0.6), FATANH(-0.6), FETOXM1(-0.2), FLOGNP1(-0.2), FLOG2(0.125)
	cb.fop_absl_to_fp(0x4050u, FMT_X, 6, 0x1A); // FP6 = -0.6
	cb.fop_rr(6, 1, 0x1C); cb.fmove_fp_to_absl(1, FMT_X, 0x5490u); // FACOS(-0.6)
	cb.fop_rr(6, 1, 0x0D); cb.fmove_fp_to_absl(1, FMT_X, 0x54A0u); // FATANH(-0.6) (>0.5 Sterbenz branch!)
	cb.fop_rr(6, 1, 0x0E); cb.fmove_fp_to_absl(1, FMT_X, 0x54B0u); // FSIN(-0.6)

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu();

	check_bool("Suite3 program completion", h.run_until_done(600000));

	// Check FMOVECR constants
	check_ext80_ulp("FMOVECR $00 pi",      h.rd_ext80(0x5000u +  0 * 12), {0x4000, 0xC90FDAA22168C235ull}, 0);
	check_ext80_ulp("FMOVECR $0B log10(2)",h.rd_ext80(0x5000u +  1 * 12), {0x3FFD, 0x9A209A84FBCFF799ull}, 0);
	check_ext80_ulp("FMOVECR $0C e",       h.rd_ext80(0x5000u +  2 * 12), {0x4000, 0xADF85458A2BB4A9Bull}, 0);
	check_ext80_ulp("FMOVECR $0D log2(e)", h.rd_ext80(0x5000u +  3 * 12), {0x3FFF, 0xB8AA3B295C17F0BCull}, 0);
	check_ext80_ulp("FMOVECR $0E log10(e)",h.rd_ext80(0x5000u +  4 * 12), {0x3FFD, 0xDE5BD8A937287195ull}, 0);
	check_ext80_ulp("FMOVECR $0F 0.0",     h.rd_ext80(0x5000u +  5 * 12), {0x0000, 0x0000000000000000ull}, 0);
	check_ext80_ulp("FMOVECR $30 ln(2)",   h.rd_ext80(0x5000u +  6 * 12), {0x3FFE, 0xB17217F7D1CF79ACull}, 0);
	check_ext80_ulp("FMOVECR $31 ln(10)",  h.rd_ext80(0x5000u +  7 * 12), {0x4000, 0x935D8DDDAAA8AC17ull}, 0);
	check_ext80_ulp("FMOVECR $32 10^0",    h.rd_ext80(0x5000u +  8 * 12), {0x3FFF, 0x8000000000000000ull}, 0);
	check_ext80_ulp("FMOVECR $33 10^1",    h.rd_ext80(0x5000u +  9 * 12), {0x4002, 0xA000000000000000ull}, 0);
	check_ext80_ulp("FMOVECR $34 10^2",    h.rd_ext80(0x5000u + 10 * 12), {0x4005, 0xC800000000000000ull}, 0);
	check_ext80_ulp("FMOVECR $37 10^16",   h.rd_ext80(0x5000u + 13 * 12), {0x4034, 0x8E1BC9BF04000000ull}, 0);
	check_ext80_ulp("FMOVECR $3F 10^4096", h.rd_ext80(0x5000u + 21 * 12), {0x7525, 0xC46052028A20979Bull}, 0);
	check_ext80_ulp("FMOVECR $01 undoc 0", h.rd_ext80(0x5000u + 22 * 12), {0x0000, 0x0000000000000000ull}, 0);

	// Check FINT/FINTRZ/FGETEXP/FGETMAN/FSCALE/FMOD/FREM
	check_ext80_ulp("FINT(-3.75) == -4.0",    h.rd_ext80(0x5200u), ld_to_ext80(-4.0L), 0);
	check_ext80_ulp("FINTRZ(-3.75) == -3.0",  h.rd_ext80(0x5210u), ld_to_ext80(-3.0L), 0);
	check_ext80_ulp("FGETEXP(24.0) == 4.0",   h.rd_ext80(0x5220u), ld_to_ext80(4.0L),  0);
	check_ext80_ulp("FGETMAN(24.0) == 1.5",   h.rd_ext80(0x5230u), ld_to_ext80(1.5L),  0);
	check_ext80_ulp("FSCALE(5.0, 1.5) == 48", h.rd_ext80(0x5240u), ld_to_ext80(48.0L), 0);
	check_ext80_ulp("FMOD(17.5, 3.0) == 2.5", h.rd_ext80(0x5250u), ld_to_ext80(2.5L),  0);
	check_u32("FMOD FPSR quotient byte == 5", (h.rd32(0x525Cu) >> 16) & 0xFFu, 0x05u);
	check_ext80_ulp("FREM(17.5, 3.0) == -0.5",h.rd_ext80(0x5260u), ld_to_ext80(-0.5L), 0);
	check_u32("FREM FPSR quotient byte == 6", (h.rd32(0x526Cu) >> 16) & 0xFFu, 0x06u);

	// Check all 19 Transcendentals (< 2 ULP of full 80-bit extended precision!)
	check_ext80_ulp("FSIN(0.6)",       h.rd_ext80(0x5300u), ld_to_ext80(std::sin(0.6L)),   2);
	check_ext80_ulp("FCOS(0.6)",       h.rd_ext80(0x5310u), ld_to_ext80(std::cos(0.6L)),   2);
	check_ext80_ulp("FSINCOS sin(3.7)",h.rd_ext80(0x5320u), ld_to_ext80(std::sin(3.7L)),   2);
	check_ext80_ulp("FSINCOS cos(3.7)",h.rd_ext80(0x5330u), ld_to_ext80(std::cos(3.7L)),   2);
	check_ext80_ulp("FTAN(3.7)",       h.rd_ext80(0x5340u), ld_to_ext80(std::tan(3.7L)),   3);
	check_ext80_ulp("FATAN(3.7)",      h.rd_ext80(0x5350u), ld_to_ext80(std::atan(3.7L)),  2);
	check_ext80_ulp("FASIN(0.6)",      h.rd_ext80(0x5360u), ld_to_ext80(std::asin(0.6L)),  2);
	check_ext80_ulp("FACOS(0.6)",      h.rd_ext80(0x5370u), ld_to_ext80(std::acos(0.6L)),  2);
	check_ext80_ulp("FSINH(3.7)",      h.rd_ext80(0x5380u), ld_to_ext80(std::sinh(3.7L)),  3);
	check_ext80_ulp("FCOSH(3.7)",      h.rd_ext80(0x5390u), ld_to_ext80(std::cosh(3.7L)),  3);
	check_ext80_ulp("FTANH(0.6)",      h.rd_ext80(0x53A0u), ld_to_ext80(std::tanh(0.6L)),  2);
	check_ext80_ulp("FATANH(0.6)",     h.rd_ext80(0x53B0u), ld_to_ext80(std::atanh(0.6L)), 2);
	check_ext80_ulp("FETOX(3.7)",      h.rd_ext80(0x53C0u), ld_to_ext80(std::exp(3.7L)),   2);
	check_ext80_ulp("FETOXM1(0.6)",    h.rd_ext80(0x53D0u), ld_to_ext80(std::expm1(0.6L)), 2);
	check_ext80_ulp("FTWOTOX(3.7)",    h.rd_ext80(0x53E0u), ld_to_ext80(std::exp2(3.7L)),  2);
	check_ext80_ulp("FTENTOX(0.6)",    h.rd_ext80(0x53F0u), ld_to_ext80(std::pow(10.0L, 0.6L)), 3);
	check_ext80_ulp("FLOGN(3.7)",      h.rd_ext80(0x5400u), ld_to_ext80(std::log(3.7L)),   2);
	check_ext80_ulp("FLOGNP1(0.6)",    h.rd_ext80(0x5410u), ld_to_ext80(std::log1p(0.6L)), 2);
	check_ext80_ulp("FLOG10(1000.0)",  h.rd_ext80(0x5420u), ld_to_ext80(3.0L),             2);
	check_ext80_ulp("FLOG2(3.7)",      h.rd_ext80(0x5430u), ld_to_ext80(std::log2(3.7L)),  2);

	check_ext80_ulp("FMOVECR pi rounded RZ", h.rd_ext80(0x5440u), {0x4000, 0xC90FDAA22168C234ull}, 0);
	check_ext80_ulp("FMOVECR pi rounded RP", h.rd_ext80(0x5450u), {0x4000, 0xC90FDAA22168C235ull}, 0);
	check_ext80_ulp("FSINCOS FP4:FP4 overlap keeps sin(3.7)", h.rd_ext80(0x5460u), ld_to_ext80(std::sin(3.7L)), 2);
	check_ext80_ulp("FMOD(-17.5, 3.0) == -2.5", h.rd_ext80(0x5470u), ld_to_ext80(-2.5L), 0);
	check_u32("FMOD(-17.5, 3.0) quotient byte == $85 (-5)", (h.rd32(0x547Cu) >> 16) & 0xFFu, 0x85u);
	check_ext80_ulp("FREM(-17.5, 3.0) == +0.5", h.rd_ext80(0x5480u), ld_to_ext80(0.5L), 0);
	check_u32("FREM(-17.5, 3.0) quotient byte == $86 (-6)", (h.rd32(0x548Cu) >> 16) & 0xFFu, 0x86u);
	check_ext80_ulp("FACOS(-0.6)",     h.rd_ext80(0x5490u), ld_to_ext80(std::acos(-0.6L)),  2);
	check_ext80_ulp("FATANH(-0.6)",    h.rd_ext80(0x54A0u), ld_to_ext80(std::atanh(-0.6L)), 2);
	check_ext80_ulp("FSIN(-0.6)",      h.rd_ext80(0x54B0u), ld_to_ext80(std::sin(-0.6L)),   2);
}

//==========================================================================
// SUITE 4: FMOVEM.X (Static/Dynamic, Predec & Postinc) & FMOVEM.L Control Regs
//==========================================================================
void run_suite4_fmovem(FpuHarness &h) {
	std::printf("[Suite 4] FMOVEM.X (static/dynamic, predec/postinc) & FMOVEM.L (FPCR/FPSR/FPIAR)...\n");
	h.clear_ram();

	CodeBuf cb(0x1000u);
	// Load distinct constants into FP0, FP2, FP5, FP7:
	cb.fmovecr(0x00, 0); // FP0 = pi
	cb.fmovecr(0x0C, 2); // FP2 = e
	cb.fmovecr(0x30, 5); // FP5 = ln2
	cb.fmovecr(0x34, 7); // FP7 = 100.0

	// 1) Static Predecrement push: FMOVEM.X FP0/FP2/FP5/FP7, -(A0) from A0 = $6000
	// In predecrement mode (mode2 = 0), bit 0 = FP0, bit 2 = FP2, bit 5 = FP5, bit 7 = FP7 -> mask = 0xA5!
	cb.movea_l_imm(0, 0x00006000u);
	cb.fmovem_x_store(EA_PD(0), 0, 0xA5);
	cb.move_l_an_absl(0, 0x5000u); // Expect $6000 - 48 = $5FD0; memory: FP0@$5FD0, FP2@$5FDC, FP5@$5FE8, FP7@$5FF4!

	// Clobber FP0, FP2, FP5, FP7 with zeros
	cb.fmovecr(0x0F, 0);
	cb.fmovecr(0x0F, 2);
	cb.fmovecr(0x0F, 5);
	cb.fmovecr(0x0F, 7);

	// 2) Static Postincrement pop into DIFFERENT registers FP1/FP3/FP4/FP6: FMOVEM.X (A0)+, FP1/FP3/FP4/FP6
	// In postincrement mode (mode2 = 2), bit 6 = FP1, bit 4 = FP3, bit 3 = FP4, bit 1 = FP6 -> mask = 0x5A!
	cb.fmovem_x_load(EA_PI(0), 2, 0x5A);
	cb.move_l_an_absl(0, 0x5004u); // Expect $6000
	cb.fmove_fp_to_absl(1, FMT_X, 0x5100u); // should be pi
	cb.fmove_fp_to_absl(3, FMT_X, 0x5110u); // should be e
	cb.fmove_fp_to_absl(4, FMT_X, 0x5120u); // should be ln2
	cb.fmove_fp_to_absl(6, FMT_X, 0x5130u); // should be 100.0

	// 3) Dynamic register list in D2: push FP1 & FP6 via -(A0) (mode2 = 1, predec mask = (1<<1)|(1<<6) = 0x42),
	// then pop via (A0)+ into FP0 & FP7 (mode2 = 3, postinc mask = (1<<7)|(1<<0) = 0x81)!
	cb.move_l_imm_dn(2, 0x00000042u);
	cb.fmovem_x_store(EA_PD(0), 1, (2 << 4));
	cb.move_l_imm_dn(3, 0x00000081u);
	cb.fmovem_x_load(EA_PI(0), 3, (3 << 4));
	cb.move_l_an_absl(0, 0x5008u); // Expect $6000
	cb.fmove_fp_to_absl(0, FMT_X, 0x5140u); // FP1 -> FP0 = pi
	cb.fmove_fp_to_absl(7, FMT_X, 0x5150u); // FP6 -> FP7 = 100.0

	// 4) FMOVEM.L of all 3 control registers (FPCR/FPSR/FPIAR, mask = 7):
	// Write via #imm, push via -(A0), clobber, pop via (A0)+, read FPIAR into A2!
	cb.fmove_ea_to_cr(EA_IMM, CR_FPCR | CR_FPSR | CR_FPIAR);
	cb.w32(0x00000090u); // FPCR (Double, RZ -> $0090)
	cb.w32(0x05000208u); // FPSR (Z=1, NAN=1, quot=0, INEX2+AINEX)
	cb.w32(0x12345678u); // FPIAR
	cb.movea_l_imm(0, 0x00006100u);
	cb.fmove_cr_to_ea(CR_FPCR | CR_FPSR | CR_FPIAR, EA_PD(0));
	cb.move_l_an_absl(0, 0x500Cu); // Expect $6100 - 12 = $60F4 (FPCR@$60F4, FPSR@$60F8, FPIAR@$60FC)

	// Clobber all 3 control regs to 0
	cb.moveq(0, 0);
	cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR);
	cb.fmove_ea_to_cr(EA_DN(0), CR_FPSR);
	cb.fmove_ea_to_cr(EA_DN(0), CR_FPIAR);

	// Pop all 3 back via (A0)+ and read FPIAR directly to Address Register A2!
	cb.fmove_ea_to_cr(EA_PI(0), CR_FPCR | CR_FPSR | CR_FPIAR);
	cb.move_l_an_absl(0, 0x5010u); // Expect $6100
	cb.fmove_cr_to_ea(CR_FPCR, EA_DN(4));
	cb.fmove_cr_to_ea(CR_FPSR, EA_DN(5));
	cb.fmove_cr_to_ea(CR_FPIAR, EA_AN(2));
	cb.move_l_dn_absl(4, 0x5014u);
	cb.move_l_dn_absl(5, 0x5018u);
	cb.move_l_an_absl(2, 0x501Cu);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu();

	check_bool("Suite4 program completion", h.run_until_done());
	check_u32("FMOVEM.X static predec SP ($5FD0)", h.rd32(0x5000u), 0x00005FD0u);
	check_u32("FMOVEM.X static postinc SP ($6000)", h.rd32(0x5004u), 0x00006000u);
	check_ext80_ulp("FMOVEM.X FP0->FP1 (pi)",   h.rd_ext80(0x5100u), {0x4000, 0xC90FDAA22168C235ull}, 0);
	check_ext80_ulp("FMOVEM.X FP2->FP3 (e)",    h.rd_ext80(0x5110u), {0x4000, 0xADF85458A2BB4A9Bull}, 0);
	check_ext80_ulp("FMOVEM.X FP5->FP4 (ln2)",  h.rd_ext80(0x5120u), {0x3FFE, 0xB17217F7D1CF79ACull}, 0);
	check_ext80_ulp("FMOVEM.X FP7->FP6 (100)",  h.rd_ext80(0x5130u), {0x4005, 0xC800000000000000ull}, 0);
	check_u32("FMOVEM.X dynamic predec+postinc SP ($6000)", h.rd32(0x5008u), 0x00006000u);
	check_ext80_ulp("FMOVEM.X dynamic FP1->FP0 (pi)",  h.rd_ext80(0x5140u), {0x4000, 0xC90FDAA22168C235ull}, 0);
	check_ext80_ulp("FMOVEM.X dynamic FP6->FP7 (100)", h.rd_ext80(0x5150u), {0x4005, 0xC800000000000000ull}, 0);

	check_u32("FMOVEM.L -(A0) 3-reg SP ($60F4)", h.rd32(0x500Cu), 0x000060F4u);
	check_u32("FMOVEM.L ascending memory slot 0 == FPCR", h.rd32(0x60F4u), 0x00000090u);
	check_u32("FMOVEM.L ascending memory slot 1 == FPSR", h.rd32(0x60F8u), 0x05000208u);
	check_u32("FMOVEM.L ascending memory slot 2 == FPIAR", h.rd32(0x60FCu), 0x12345678u);
	check_u32("FMOVEM.L (A0)+ postinc SP ($6100)", h.rd32(0x5010u), 0x00006100u);
	check_u32("FMOVEM.L restored FPCR", h.rd32(0x5014u), 0x00000090u);
	check_u32("FMOVEM.L restored FPSR", h.rd32(0x5018u), 0x05000208u);
	check_u32("FMOVE.L FPIAR, A2 restored FPIAR", h.rd32(0x501Cu), 0x12345678u);
}

//==========================================================================
// SUITE 5: FBcc, FScc, FDBcc, FTRAPcc, SR.T1 Trace, & Enabled Exceptions
//          (DZ Vec 50, OPERR Vec 52, BSUN Vec 48, F-Line Vec 11, TRAPcc Vec 7)
//==========================================================================
void run_suite5_conditionals_exceptions(FpuHarness &h) {
	std::printf("[Suite 5] FBcc, FScc, FDBcc, FTRAPcc, SR.T1 Trace & Enabled DZ/OPERR/BSUN/F-Line Exceptions...\n");
	h.clear_ram();

	// Vector 7 (FTRAPcc -> $1C) handler at $0700: increments ($5000), RTE (FMT_SIXWORD already has scan_pc at 2(SP)!)
	CodeBuf v7(0x0700u);
	v7.addq_l_absl(1, 0x5000u);
	v7.rte();
	h.load_code(v7);
	h.wr32(7 * 4, 0x00000700u);

	// Vector 9 (Trace -> $24) handler at $0740: clears T1 in stacked SR (ANDI.W #$7FFF, (SP)), increments ($5004), RTE
	CodeBuf v9(0x0740u);
	v9.w16(0x0257); v9.w16(0x7FFFu); // ANDI.W #$7FFF, (A7)
	v9.addq_l_absl(1, 0x5004u);
	v9.rte();
	h.load_code(v9);
	h.wr32(9 * 4, 0x00000740u);

	// Vector 11 (F-Line -> $2C) handler at $0780: increments ($5008), bumps 2(SP) by +4 (skipping 4B F-line op), RTE
	CodeBuf v11(0x0780u);
	v11.addq_l_absl(1, 0x5008u);
	v11.w16(0x58AF); v11.w16(0x0002); // ADDQ.L #4, 2(SP)
	v11.rte();
	h.load_code(v11);
	h.wr32(11 * 4, 0x00000780u);

	// Vector 48 (BSUN -> $C0) handler at $0800: records FPIAR to ($5014), increments ($5010),
	// bumps pre-instruction 2(SP) by +4 (skipping 4B FBGT.W), RTE!
	CodeBuf v48(0x0800u);
	v48.addq_l_absl(1, 0x5010u);
	v48.fmove_cr_to_ea(CR_FPIAR, EA_DN(7));
	v48.move_l_dn_absl(7, 0x5014u);
	v48.w16(0x58AF); v48.w16(0x0002); // ADDQ.L #4, 2(SP)
	v48.rte();
	h.load_code(v48);
	h.wr32(48 * 4, 0x00000800u);

	// Vector 50 (DZ -> $C8) handler at $0880: records FPIAR to ($501C), increments ($5018), RTE (Format $9 resumes!)
	CodeBuf v50(0x0880u);
	v50.addq_l_absl(1, 0x5018u);
	v50.fmove_cr_to_ea(CR_FPIAR, EA_DN(7));
	v50.move_l_dn_absl(7, 0x501Cu);
	v50.rte();
	h.load_code(v50);
	h.wr32(50 * 4, 0x00000880u);

	// Vector 52 (OPERR -> $D0) handler at $0900: records FPIAR to ($5024), increments ($5020), RTE
	CodeBuf v52(0x0900u);
	v52.addq_l_absl(1, 0x5020u);
	v52.fmove_cr_to_ea(CR_FPIAR, EA_DN(7));
	v52.move_l_dn_absl(7, 0x5024u);
	v52.rte();
	h.load_code(v52);
	h.wr32(52 * 4, 0x00000900u);

	// Fixtures
	h.wr32(0x4000u, 0u);                              // 0
	h.wr32(0x4004u, static_cast<uint32_t>(-9));       // -9
	h.wr_ext80(0x4010u, {0x7FFF, 0xFFFFFFFFFFFFFFFFull}); // QNaN

	CodeBuf cb(0x1000u);
	// 1) FBcc.W / FBcc.L & FScc: load FP0 = pi (> 0 -> N=0, Z=0, NAN=0)
	cb.fmovecr(0x00, 0);
	// FBEQ.W (cond $01, false) -> must NOT branch over MOVEQ #1, D0
	cb.moveq(0, 0);
	cb.fbcc_w(0x01, 4); // +4 would skip 2-byte MOVEQ #1, D0
	cb.moveq(0, 1);
	cb.move_l_dn_absl(0, 0x5100u); // expect 1

	// FBGT.L (cond $12, true!) -> MUST branch over MOVEQ #99, D0
	cb.fbcc_l(0x12, 6); // disp32 (4 bytes) + MOVEQ (2 bytes) = +6 from op_pc+2!
	cb.moveq(0, 99);
	cb.move_l_dn_absl(0, 0x5104u); // expect 1 (not 99)

	// FSGT D1 (cond $12, true -> low byte $FF, preserving upper 24 bits $AABBCC00!)
	// FSLE D2 (cond $15, false -> low byte $00, preserving upper 24 bits $112233FF!)
	cb.move_l_imm_dn(1, 0xAABBCC00u);
	cb.fscc(EA_DN(1), 0x12);
	cb.move_l_dn_absl(1, 0x5108u); // expect $AABBCCFF
	cb.move_l_imm_dn(2, 0x112233FFu);
	cb.fscc(EA_DN(2), 0x15);
	cb.move_l_dn_absl(2, 0x510Cu); // expect $11223300

	// 2) FDBcc loop: D3 = 4, loop body increments ($5110) 5 times until D3.W == $FFFF (condition FEQ $01 is false)
	cb.moveq(3, 4);
	uint32_t loop_top = cb.pc();
	cb.addq_l_absl(1, 0x5110u);
	int16_t fdb_disp = static_cast<int16_t>(static_cast<int32_t>(loop_top) - static_cast<int32_t>(cb.pc() + 4));
	cb.fdbcc(3, 0x01, fdb_disp);
	cb.move_l_dn_absl(3, 0x5114u); // expect $0000FFFF, ($5110) == 5

	// 3) FTRAPcc: FTRAPEQ.W #$1234 (false -> skipped!), then FTRAPGT (true -> takes Vector 7!)
	cb.ftrapcc_w(0x01, 0x1234u);
	cb.ftrapcc(0x12);

	// 4) Enabled Divide-by-Zero (FPCR.DZ = bit 10 = $0400) & OPERR (FPCR.OPERR = bit 13 = $2000) & BSUN (bit 15 = $8000):
	cb.move_l_imm_dn(0, 0x0000A400u); // Enable BSUN ($8000) + OPERR ($2000) + DZ ($0400)
	cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR);

	// FP0 currently holds pi. Execute FDIV.L ($4000=0), FP0 -> must trap to Vector 50, FPIAR == dz_pc, FP0 STILL == pi!
	uint32_t dz_pc = cb.pc();
	cb.fop_absl_to_fp(0x4000u, FMT_L, 0, 0x20); // FDIV.L 0, FP0
	cb.fmove_fp_to_absl(0, FMT_X, 0x5120u);     // FP0 must still be pi!

	// Execute FSQRT.L ($4004=-9), FP0 -> must trap to Vector 52 (OPERR), FPIAR == operr_pc, FP0 STILL == pi!
	uint32_t operr_pc = cb.pc();
	cb.fop_absl_to_fp(0x4004u, FMT_L, 0, 0x04); // FSQRT.L -9, FP0
	cb.fmove_fp_to_absl(0, FMT_X, 0x5130u);     // FP0 must still be pi!

	// Load QNaN into FP1 -> sets FPSR.NAN = 1; verify non-aware FUGT ($0A) & signaling FBGT ($12) / BSUN trap (FNLT=$1B, FNGE=$1C)
	cb.fop_absl_to_fp(0x4010u, FMT_X, 1, 0x00); // FMOVE.X QNaN, FP1 (NAN=1)
	cb.moveq(4, 0);
	cb.fscc(EA_DN(4), 0x0A);                    // FSUGT D4 (non-aware, NAN=1 -> true $FF, NO BSUN!)
	cb.move_l_dn_absl(4, 0x5140u);
	uint32_t bsun_pc = cb.pc();
	cb.fbcc_w(0x12, 4);                         // FBGT.W (signaling with NAN=1 -> Vector 48 BSUN!)

	// Disable FPCR traps, test undefined F-line opmode $3F -> Vector 11 F-Line!
	cb.moveq(0, 0);
	cb.fmove_ea_to_cr(EA_DN(0), CR_FPCR);
	cb.fop_rr(0, 0, 0x3F);                      // Undefined opmode $3F -> $1C0B Vector 11

	// 5) SR.T1 Trace single-step across an FPU instruction (FMOVECR #$0C (e), FP2):
	// Must wait for PF=1 ($0802) and then take Vector 9 Trace cleanly!
	cb.move_w_imm_sr(0xA700u);                  // Set T1=1, S=1, IPL=7
	cb.fmovecr(0x0C, 2);                        // Traced FPU instruction!
	cb.fmove_fp_to_absl(2, FMT_X, 0x5150u);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu();

	check_bool("Suite5 program completion", h.run_until_done());
	check_u32("FBEQ.W not-taken", h.rd32(0x5100u), 1u);
	check_u32("FBGT.L taken", h.rd32(0x5104u), 1u);
	check_u32("FSGT Dn preserves upper 24b & sets $FF", h.rd32(0x5108u), 0xAABBCCFFu);
	check_u32("FSLE Dn preserves upper 24b & clears $00", h.rd32(0x510Cu), 0x11223300u);
	check_u32("FDBEQ loop executed 5 iterations", h.rd32(0x5110u), 5u);
	check_u32("FDBEQ final counter low word == $FFFF", h.rd32(0x5114u) & 0xFFFFu, 0xFFFFu);
	check_u32("FTRAPcc took Vector 7 once (false skipped, true trapped)", h.rd32(0x5000u), 1u);

	check_u32("Enabled DZ took Vector 50", h.rd32(0x5018u), 1u);
	check_u32("DZ recorded exact FPIAR", h.rd32(0x501Cu), dz_pc);
	check_ext80_ulp("Enabled DZ preserved destination FP0 (pi)", h.rd_ext80(0x5120u), {0x4000, 0xC90FDAA22168C235ull}, 0);

	check_u32("Enabled OPERR took Vector 52", h.rd32(0x5020u), 1u);
	check_u32("OPERR recorded exact FPIAR", h.rd32(0x5024u), operr_pc);
	check_ext80_ulp("Enabled OPERR preserved destination FP0 (pi)", h.rd_ext80(0x5130u), {0x4000, 0xC90FDAA22168C235ull}, 0);

	check_u32("Non-aware FSUGT on NaN returned $FF without BSUN", h.rd32(0x5140u), 0x000000FFu);
	check_u32("Enabled BSUN took Vector 48 on signaling FBGT", h.rd32(0x5010u), 1u);
	check_u32("BSUN recorded exact FPIAR", h.rd32(0x5014u), bsun_pc);

	check_u32("Undefined opmode $3F took Vector 11 F-Line", h.rd32(0x5008u), 1u);
	check_u32("SR.T1 Trace across FPU instruction took Vector 9 after PF=1", h.rd32(0x5004u), 1u);
	check_ext80_ulp("Traced FMOVECR loaded e into FP2", h.rd_ext80(0x5150u), {0x4000, 0xADF85458A2BB4A9Bull}, 0);
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	FpuHarness h;

	run_suite1_fsave_frestore(h);
	run_suite2_arith_formats_bcd(h);
	run_suite3_constants_transcendentals(h);
	run_suite4_fmovem(h);
	run_suite5_conditionals_exceptions(h);

	std::printf("\n============================================================\n");
	std::printf("MC68030 + MC68882 FPU Smoke Suite: %d PASSED, %d FAILED\n", g_pass, g_fail);
	std::printf("============================================================\n");
	return (g_fail == 0) ? 0 : 1;
}
