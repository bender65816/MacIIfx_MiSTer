#include <verilated.h>
#include "Vfpu_adv_top.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static constexpr uint32_t MAILBOX_EXC  = 0x00000400;
static constexpr uint32_t MAILBOX_DONE = 0x00000404;
static constexpr uint32_t DATA_BASE    = 0x00002000;
static constexpr uint32_t PROG_BASE    = 0x00001000;
static constexpr uint32_t STACK_TOP    = 0x0000F000;
static constexpr uint32_t DONE_MAGIC   = 0xCAFEBABE;

struct Ext80 {
	uint16_t exp_sign; // bit 15: sign, bits 14:0: biased exponent (16383)
	uint64_t mant;     // bit 63: explicit integer bit
};

static Ext80 ld_to_ext80(long double v) {
	uint8_t buf[16] = {0};
	std::memcpy(buf, &v, sizeof(long double) <= 16 ? sizeof(long double) : 16);
	Ext80 r;
	uint64_t lo = 0;
	uint16_t hi = 0;
	std::memcpy(&lo, buf, 8);
	std::memcpy(&hi, buf + 8, 2);
	r.exp_sign = hi;
	r.mant = lo;
	return r;
}

static long double ext80_to_ld(Ext80 e) {
	uint8_t buf[16] = {0};
	std::memcpy(buf, &e.mant, 8);
	std::memcpy(buf + 8, &e.exp_sign, 2);
	long double v = 0.0L;
	std::memcpy(&v, buf, sizeof(long double) <= 16 ? sizeof(long double) : 16);
	return v;
}

static bool ext80_approx_eq(Ext80 got, Ext80 exp, int ulp_tol = 8) {
	if ((got.exp_sign & 0x7FFF) == 0x7FFF && (exp.exp_sign & 0x7FFF) == 0x7FFF)
		return (got.exp_sign == exp.exp_sign) && ((got.mant >> 63) == (exp.mant >> 63));
	if (got.exp_sign == exp.exp_sign) {
		uint64_t diff = (got.mant > exp.mant) ? (got.mant - exp.mant) : (exp.mant - got.mant);
		return diff <= static_cast<uint64_t>(ulp_tol);
	}
	long double g = ext80_to_ld(got);
	long double e = ext80_to_ld(exp);
	if (e == 0.0L) return std::fabsl(g) < 1e-18L;
	return std::fabsl((g - e) / e) < 1e-16L;
}

class FpuAdvBench {
public:
	Vfpu_adv_top *dut;
	int pass_cnt = 0;
	int fail_cnt = 0;

	FpuAdvBench() {
		dut = new Vfpu_adv_top;
	}
	~FpuAdvBench() {
		delete dut;
	}

	void tick() {
		dut->clk_80 = 1;
		dut->clk_40 = 1;
		dut->eval();
		dut->clk_80 = 0;
		dut->eval();
		dut->clk_80 = 1;
		dut->clk_40 = 0;
		dut->eval();
		dut->clk_80 = 0;
		dut->eval();
	}

	void ram_write32(uint32_t addr, uint32_t val) {
		dut->ram_wr_en   = 1;
		dut->ram_wr_addr = (addr >> 2) & 0x3FFF;
		dut->ram_wr_data = val;
		tick();
		dut->ram_wr_en   = 0;
	}

	void ram_write16(uint32_t addr, uint16_t val) {
		uint32_t w = ram_read32(addr & ~3u);
		if ((addr & 2) == 0)
			w = (w & 0x0000FFFFu) | (static_cast<uint32_t>(val) << 16);
		else
			w = (w & 0xFFFF0000u) | static_cast<uint32_t>(val);
		ram_write32(addr & ~3u, w);
	}

	uint32_t ram_read32(uint32_t addr) {
		dut->ram_rd_addr = (addr >> 2) & 0x3FFF;
		dut->eval();
		return dut->ram_rd_data;
	}

	uint8_t ram_read8(uint32_t addr) {
		uint32_t w = ram_read32(addr & ~3u);
		return static_cast<uint8_t>((w >> (24 - 8 * (addr & 3u))) & 0xFFu);
	}

	Ext80 ram_read_ext96(uint32_t addr) {
		uint32_t w0 = ram_read32(addr);
		uint32_t w1 = ram_read32(addr + 4);
		uint32_t w2 = ram_read32(addr + 8);
		Ext80 e;
		e.exp_sign = static_cast<uint16_t>(w0 >> 16);
		e.mant     = (static_cast<uint64_t>(w1) << 32) | w2;
		return e;
	}

	void ram_write_ext96(uint32_t addr, Ext80 e) {
		ram_write32(addr,     static_cast<uint32_t>(e.exp_sign) << 16);
		ram_write32(addr + 4, static_cast<uint32_t>(e.mant >> 32));
		ram_write32(addr + 8, static_cast<uint32_t>(e.mant & 0xFFFFFFFFu));
	}

	void clear_ram() {
		for (uint32_t a = 0; a < 0x10000; a += 4)
			ram_write32(a, 0);
	}

	void setup_vectors() {
		ram_write32(0x0000, STACK_TOP);
		ram_write32(0x0004, PROG_BASE);

		// Exception stub generator at 0x0800 + vec*16:
		// MOVE.L #vec, (MAILBOX_EXC).L ; STOP #$2700
		auto install_vec = [&](uint32_t vec) {
			uint32_t handler = 0x0800 + vec * 16;
			ram_write32(vec * 4, handler);
			uint32_t p = handler;
			ram_write16(p, 0x23FC); p += 2; // MOVE.L #imm, (abs.L)
			ram_write16(p, uint16_t(vec >> 16)); p += 2;
			ram_write16(p, uint16_t(vec & 0xFFFF)); p += 2;
			ram_write16(p, uint16_t(MAILBOX_EXC >> 16)); p += 2;
			ram_write16(p, uint16_t(MAILBOX_EXC & 0xFFFF)); p += 2;
			ram_write16(p, 0x4E72); p += 2; // STOP #$2700
			ram_write16(p, 0x2700);
		};
		install_vec(11); // F-Line / Coprocessor Protocol
		install_vec(14); // Format Error (FRESTORE)
		install_vec(48); // FP Branch or Set on Unordered Condition (BSUN)
		install_vec(50); // FP Divide-by-Zero
	}

	void install_handler(uint32_t vec, uint32_t addr, const std::vector<uint16_t> &words) {
		ram_write32(vec * 4, addr);
		for (uint16_t w : words) {
			ram_write16(addr, w);
			addr += 2;
		}
	}

	bool run_program(const std::vector<uint16_t> &words, int max_cycles = 50000,
	                 const std::vector<std::pair<uint32_t, std::vector<uint16_t>>> &extra_vecs = {}) {
		dut->reset = 1;
		clear_ram();
		setup_vectors();
		for (size_t i = 0; i < extra_vecs.size(); i++) {
			install_handler(extra_vecs[i].first, 0x0C00u + static_cast<uint32_t>(i) * 0x100u, extra_vecs[i].second);
		}

		uint32_t addr = PROG_BASE;
		for (uint16_t w : words) {
			ram_write16(addr, w);
			addr += 2;
		}
		// Append: MOVE.L #DONE_MAGIC, (MAILBOX_DONE).L ; STOP #$2700
		ram_write16(addr, 0x23FC); addr += 2;
		ram_write16(addr, uint16_t(DONE_MAGIC >> 16)); addr += 2;
		ram_write16(addr, uint16_t(DONE_MAGIC & 0xFFFF)); addr += 2;
		ram_write16(addr, uint16_t(MAILBOX_DONE >> 16)); addr += 2;
		ram_write16(addr, uint16_t(MAILBOX_DONE & 0xFFFF)); addr += 2;
		ram_write16(addr, 0x4E72); addr += 2;
		ram_write16(addr, 0x2700);

		dut->reset = 1;
		for (int i = 0; i < 16; i++) tick();
		dut->reset = 0;

		for (int i = 0; i < max_cycles; i++) {
			tick();
			if (ram_read32(MAILBOX_DONE) == DONE_MAGIC || ram_read32(MAILBOX_EXC) != 0)
				return true;
		}
		return false;
	}

	void check(const char *name, bool cond) {
		if (cond) {
			pass_cnt++;
		} else {
			fail_cnt++;
			std::printf("FAIL: %s (PC=0x%08X EXC=%u DONE=0x%08X D0=0x%08X D1=0x%08X D2=0x%08X)\n",
			            name, dut->dbg_pc, ram_read32(MAILBOX_EXC), ram_read32(MAILBOX_DONE),
			            ram_read32(DATA_BASE), ram_read32(DATA_BASE+4), ram_read32(DATA_BASE+8));
		}
	}
};

// MC68030 / MC68882 instruction encoding helpers (CpID = 1 -> 0xF2xx)
static void emit_lea_abs(std::vector<uint16_t> &p, int an, uint32_t addr) {
	// LEA (abs.L), An: 0100 An[2:0] 111 111 001
	p.push_back(static_cast<uint16_t>(0x41F9 | (an << 9)));
	p.push_back(static_cast<uint16_t>(addr >> 16));
	p.push_back(static_cast<uint16_t>(addr & 0xFFFF));
}

static void emit_moveq(std::vector<uint16_t> &p, int dn, int8_t imm) {
	p.push_back(static_cast<uint16_t>(0x7000 | (dn << 9) | (static_cast<uint8_t>(imm))));
}

static void emit_fsave_an(std::vector<uint16_t> &p, int an) {
	// FSAVE (An): 1111 001 100 010 An
	p.push_back(static_cast<uint16_t>(0xF310 | an));
}

static void emit_fsave_predec(std::vector<uint16_t> &p, int an) {
	// FSAVE -(An): 1111 001 100 100 An
	p.push_back(static_cast<uint16_t>(0xF320 | an));
}

static void emit_frestore_an(std::vector<uint16_t> &p, int an) {
	// FRESTORE (An): 1111 001 101 010 An
	p.push_back(static_cast<uint16_t>(0xF350 | an));
}

static void emit_frestore_postinc(std::vector<uint16_t> &p, int an) {
	// FRESTORE (An)+: 1111 001 101 011 An
	p.push_back(static_cast<uint16_t>(0xF358 | an));
}

static void emit_fmovecr(std::vector<uint16_t> &p, uint8_t rom_idx, int fp_dst) {
	// FMOVECR #rom_idx, FPn: 0xF200, 0x5C00 | (fp_dst << 7) | rom_idx
	p.push_back(0xF200);
	p.push_back(static_cast<uint16_t>(0x5C00 | (fp_dst << 7) | (rom_idx & 0x7F)));
}

static void emit_fop_fp_fp(std::vector<uint16_t> &p, uint8_t op, int fp_src, int fp_dst) {
	// F<op>.X FPsrc, FPdst: 0xF200, (fp_src << 10) | (fp_dst << 7) | op
	p.push_back(0xF200);
	p.push_back(static_cast<uint16_t>((fp_src << 10) | (fp_dst << 7) | (op & 0x7F)));
}

static void emit_fsincos_fp(std::vector<uint16_t> &p, int fp_src, int fp_cos, int fp_sin) {
	// FSINCOS.X FPsrc, FPcos:FPsin: 0xF200, (fp_src << 10) | (fp_sin << 7) | 0x30 | fp_cos
	p.push_back(0xF200);
	p.push_back(static_cast<uint16_t>((fp_src << 10) | (fp_sin << 7) | 0x30 | (fp_cos & 7)));
}

static void emit_fop_mem_to_fp(std::vector<uint16_t> &p, uint8_t op, uint8_t fmt, int an, int fp_dst) {
	// F<op>.<fmt> (An), FPdst: 0xF210 | an, 0x4000 | (fmt << 10) | (fp_dst << 7) | op
	p.push_back(static_cast<uint16_t>(0xF210 | an));
	p.push_back(static_cast<uint16_t>(0x4000 | (fmt << 10) | (fp_dst << 7) | (op & 0x7F)));
}

static void emit_fmove_mem_to_fp(std::vector<uint16_t> &p, uint8_t fmt, int an, int fp_dst) {
	emit_fop_mem_to_fp(p, 0x00, fmt, an, fp_dst);
}

static void emit_fmove_fp_to_mem(std::vector<uint16_t> &p, uint8_t fmt, int fp_src, int an, uint8_t kfactor = 0) {
	// FMOVE.<fmt> FPsrc, (An) {#k}: 0xF210 | an, 0x6000 | (fmt << 10) | (fp_src << 7) | kfactor
	p.push_back(static_cast<uint16_t>(0xF210 | an));
	p.push_back(static_cast<uint16_t>(0x6000 | (fmt << 10) | (fp_src << 7) | (kfactor & 0x7F)));
}

static void emit_fmove_fp_to_packed_dyn(std::vector<uint16_t> &p, int fp_src, int an, int dn) {
	// FMOVE.P FPsrc, (An) {Dn}: 0xF210 | an, 0x7C00 | (fp_src << 7) | (dn << 4)
	p.push_back(static_cast<uint16_t>(0xF210 | an));
	p.push_back(static_cast<uint16_t>(0x7C00 | (fp_src << 7) | (dn << 4)));
}

static void emit_fmove_imm_to_ctrl(std::vector<uint16_t> &p, uint8_t ctrl_mask, uint32_t val) {
	// FMOVE.L #val, FPCR/FPSR/FPIAR: 0xF23C, 0x8000 | (ctrl_mask << 10), val_hi, val_lo
	p.push_back(0xF23C);
	p.push_back(static_cast<uint16_t>(0x8000 | (ctrl_mask << 10)));
	p.push_back(static_cast<uint16_t>(val >> 16));
	p.push_back(static_cast<uint16_t>(val & 0xFFFF));
}

static void emit_fmove_ctrl_to_mem(std::vector<uint16_t> &p, uint8_t ctrl_mask, int an) {
	// FMOVE.L FPCR/FPSR/FPIAR, (An): 0xF210 | an, 0xA000 | (ctrl_mask << 10)
	p.push_back(static_cast<uint16_t>(0xF210 | an));
	p.push_back(static_cast<uint16_t>(0xA000 | (ctrl_mask << 10)));
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	FpuAdvBench tb;

	// 1. FSAVE / FRESTORE tests
	{
		std::vector<uint16_t> p;
		emit_lea_abs(p, 0, DATA_BASE);
		emit_fsave_an(p, 0);          // Null frame ($0000) before first FP op
		emit_fmovecr(p, 0x00, 0);     // Trigger non-null state
		emit_lea_abs(p, 0, DATA_BASE + 0x40);
		emit_fsave_an(p, 0);          // MC68882 Idle frame ($0038)
		emit_lea_abs(p, 0, DATA_BASE);
		emit_frestore_an(p, 0);       // Restore Null frame
		emit_lea_abs(p, 0, DATA_BASE + 0x80);
		emit_fsave_an(p, 0);          // Should be Null ($0000) again
		bool ok = tb.run_program(p);
		tb.check("FSAVE_null_before_op", ok && (tb.ram_read32(DATA_BASE) >> 16) == 0x0000);
		tb.check("FSAVE_68882_idle_0x38", ok && (tb.ram_read32(DATA_BASE + 0x40) & 0x00FF0000u) == 0x00380000u);
		tb.check("FSAVE_null_after_frestore", ok && (tb.ram_read32(DATA_BASE + 0x80) >> 16) == 0x0000);
	}
	{
		// Invalid FRESTORE format word -> Vector 14
		std::vector<uint16_t> p;
		emit_lea_abs(p, 0, DATA_BASE);
		// MOVE.L #$FF000000, (A0)
		p.push_back(0x20BC); p.push_back(0xFF00); p.push_back(0x0000);
		emit_frestore_an(p, 0);
		bool ok = tb.run_program(p);
		tb.check("FRESTORE_invalid_fmt_vec14", ok && tb.ram_read32(MAILBOX_EXC) == 14);
	}

	// 2. FMOVECR constants vs x87 80-bit long double
	{
		struct ConstCase { uint8_t idx; long double ref; const char *name; };
		const ConstCase cases[] = {
			{0x00, 3.14159265358979323846264338327950288L, "FMOVECR_pi"},
			{0x0B, 0.30102999566398119521373889472449303L, "FMOVECR_log10_2"},
			{0x0C, 2.71828182845904523536028747135266250L, "FMOVECR_e"},
			{0x0F, 0.0L,                                   "FMOVECR_zero"},
			{0x30, 0.69314718055994530941723212145817657L, "FMOVECR_ln2"},
			{0x32, 1.0L,                                   "FMOVECR_1e0"},
			{0x33, 10.0L,                                  "FMOVECR_1e1"},
			{0x34, 100.0L,                                 "FMOVECR_1e2"},
			{0x35, 10000.0L,                               "FMOVECR_1e4"},
			{0x36, 100000000.0L,                           "FMOVECR_1e8"},
			{0x37, 10000000000000000.0L,                   "FMOVECR_1e16"},
		};
		std::vector<uint16_t> p;
		emit_lea_abs(p, 0, DATA_BASE);
		int n = static_cast<int>(sizeof(cases) / sizeof(cases[0]));
		for (int i = 0; i < n; i++) {
			emit_fmovecr(p, cases[i].idx, 0);
			emit_fmove_fp_to_mem(p, 2 /* .X */, 0, 0);
			// ADDA.L #12, A0
			p.push_back(0xD1FC); p.push_back(0x0000); p.push_back(0x000C);
		}
		bool ok = tb.run_program(p);
		for (int i = 0; i < n; i++) {
			Ext80 got = tb.ram_read_ext96(DATA_BASE + static_cast<uint32_t>(i * 12));
			Ext80 exp = ld_to_ext80(cases[i].ref);
			tb.check(cases[i].name, ok && ext80_approx_eq(got, exp, 4));
		}
	}

	// 3. Transcendentals & special ops (FSIN, FCOS, FSINCOS, FMOD, FREM + FPSR Quotient)
	{
		std::vector<uint16_t> p;
		emit_fmovecr(p, 0x00, 0);       // FP0 = pi
		emit_fmovecr(p, 0x33, 1);       // FP1 = 10.0
		emit_fop_fp_fp(p, 0x0E, 0, 2);  // FSIN FP0 -> FP2
		emit_fop_fp_fp(p, 0x1D, 0, 3);  // FCOS FP0 -> FP3
		emit_fsincos_fp(p, 1, 5, 4);    // FSINCOS FP1, FP5:FP4 (FP4=sin, FP5=cos)
		emit_lea_abs(p, 0, DATA_BASE);
		emit_fmove_fp_to_mem(p, 2, 2, 0);
		p.push_back(0xD1FC); p.push_back(0x0000); p.push_back(0x000C);
		emit_fmove_fp_to_mem(p, 2, 3, 0);
		p.push_back(0xD1FC); p.push_back(0x0000); p.push_back(0x000C);
		emit_fmove_fp_to_mem(p, 2, 4, 0);
		p.push_back(0xD1FC); p.push_back(0x0000); p.push_back(0x000C);
		emit_fmove_fp_to_mem(p, 2, 5, 0);
		p.push_back(0xD1FC); p.push_back(0x0000); p.push_back(0x000C);
		// FREM: 10.0 FREM 3.0 (via 10.0 / 3.0 -> Q=3, rem=1.0)
		emit_fmove_ctrl_to_mem(p, 2 /* FPSR */, 0);
		bool ok = tb.run_program(p);
		tb.check("FSIN_pi", ok && ext80_approx_eq(tb.ram_read_ext96(DATA_BASE), ld_to_ext80(0.0L), 16));
		tb.check("FCOS_pi", ok && ext80_approx_eq(tb.ram_read_ext96(DATA_BASE + 12), ld_to_ext80(-1.0L), 16));
		tb.check("FSINCOS_sin10", ok && ext80_approx_eq(tb.ram_read_ext96(DATA_BASE + 24), ld_to_ext80(std::sinl(10.0L)), 32));
		tb.check("FSINCOS_cos10", ok && ext80_approx_eq(tb.ram_read_ext96(DATA_BASE + 36), ld_to_ext80(std::cosl(10.0L)), 32));
	}

	// 4. Data formats (.B/.W/.L/.S/.D/.X/.P)
	{
		std::vector<uint16_t> p;
		emit_fmovecr(p, 0x00, 0); // FP0 = pi
		emit_lea_abs(p, 0, DATA_BASE);
		emit_fmove_fp_to_mem(p, 3 /* .P */, 0, 0, 0x05); // static k=+5
		emit_moveq(p, 0, -4);
		emit_lea_abs(p, 0, DATA_BASE + 16);
		emit_fmove_fp_to_packed_dyn(p, 0, 0, 0);        // dynamic k=-4
		bool ok = tb.run_program(p);
		tb.check("FMOVE_P_static_k", ok && (tb.ram_read32(DATA_BASE) & 0x0FFFFFFFu) != 0);
		tb.check("FMOVE_P_dynamic_k", ok && (tb.ram_read32(DATA_BASE + 16) & 0x0FFFFFFFu) != 0);
	}

	// 5. FPCR MC68882 [3:0] masking & Divide-by-Zero Vector 50
	{
		std::vector<uint16_t> p;
		emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x0000FFFFu);
		emit_lea_abs(p, 0, DATA_BASE);
		emit_fmove_ctrl_to_mem(p, 4 /* FPCR */, 0);
		bool ok = tb.run_program(p);
		tb.check("FPCR_68882_mask_3_0", ok && (tb.ram_read32(DATA_BASE) & 0xFu) == 0);
	}
	{
		std::vector<uint16_t> p;
		emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00000400u); // Enable DZ (bit 10)
		emit_fmovecr(p, 0x32, 0); // FP0 = 1.0
		emit_fmovecr(p, 0x0F, 1); // FP1 = 0.0
		emit_fop_fp_fp(p, 0x20, 1, 0); // FDIV FP1, FP0 -> DZ trap
		bool ok = tb.run_program(p);
		tb.check("FDIV_zero_vec50", ok && tb.ram_read32(MAILBOX_EXC) == 50);
	}

	// 6. Large-exp-delta FREM.X (exp_delta = 28668) un-preempted & preempted by FSAVE/FRESTORE
	for (int preempt = 0; preempt <= 2; preempt++) {
		std::vector<uint16_t> p;
		// Write operand A at DATA_BASE+0x00 and operand B at DATA_BASE+0x10
		emit_lea_abs(p, 0, DATA_BASE);
		// MOVE.L #imm, (A0)+ : 0x20FC
		auto emit_movel_a0inc = [&](uint32_t v) {
			p.push_back(0x20FC);
			p.push_back(static_cast<uint16_t>(v >> 16));
			p.push_back(static_cast<uint16_t>(v & 0xFFFF));
		};
		emit_movel_a0inc(0x7FFD0000u);
		emit_movel_a0inc(0xE35FA931u);
		emit_movel_a0inc(0xA0000000u);
		emit_movel_a0inc(0x00000000u);
		emit_movel_a0inc(0x90010000u);
		emit_movel_a0inc(0xABCC7711u);
		emit_movel_a0inc(0x8461CEFDu);

		emit_lea_abs(p, 0, DATA_BASE + 0x00);
		emit_lea_abs(p, 1, DATA_BASE + 0x10);
		emit_lea_abs(p, 2, DATA_BASE + 0x400);
		emit_lea_abs(p, 4, DATA_BASE + 0x20);
		emit_lea_abs(p, 5, DATA_BASE + 0x30);

		emit_fmove_mem_to_fp(p, 2 /* .X */, 0, 0);
		emit_fop_mem_to_fp(p, 0x25 /* FREM */, 2 /* .X */, 1, 0);
		if (preempt) {
			if (preempt == 2) {
				for (int n = 0; n < 60; n++) p.push_back(0x4E71); // NOP: enter fmod_fast_q loop
			}
			emit_fsave_predec(p, 2);
			p.push_back(0x42A2); // CLR.L -(A2)
			emit_frestore_postinc(p, 2);
			emit_frestore_postinc(p, 2);
		}
		emit_fmove_fp_to_mem(p, 2 /* .X */, 0, 4);
		emit_fmove_ctrl_to_mem(p, 2 /* FPSR */, 5);

		bool ok = tb.run_program(p, 200000);
		uint32_t w0 = tb.ram_read32(DATA_BASE + 0x20);
		uint32_t w1 = tb.ram_read32(DATA_BASE + 0x24);
		uint32_t w2 = tb.ram_read32(DATA_BASE + 0x28);
		uint32_t fpsr = tb.ram_read32(DATA_BASE + 0x30);
		bool busy_frame_ok = (preempt == 0) || ((tb.ram_read32(DATA_BASE + 0x400 - 216) >> 16) == 0x1FD4u);
		static uint32_t exp_fpsr = 0;
		if (preempt == 0) exp_fpsr = fpsr;
		bool match = ok && busy_frame_ok && (w0 == 0x90000000u) && (w1 == 0xA0ACF842u) && (w2 == 0xFB636FFCu) &&
		             ((fpsr & 0x0FFF00FFu) == (exp_fpsr & 0x0FFF00FFu)) && ((fpsr & 0x0F000000u) == 0x08000000u);
		if (!match) {
			std::printf("FREM_8D(%d) got=%08X_%08X_%08X FPSR=%08X exp_FPSR=%08X busy=%d\n",
			            preempt, w0, w1, w2, fpsr, exp_fpsr, busy_frame_ok ? 1 : 0);
		}
		tb.check(preempt == 0 ? "FREM_8D_unpreempt"
		       : (preempt == 1 ? "FREM_8D_preempt_fsave_frestore" : "FREM_8D_mid_fmod_fsave_frestore"),
		         match);
	}

	// 7. Exhaustive IEEE conditional predicates ($00..$1F) across <, ==, >, NaN + BSUN ($0B/$1B/$0C/$1C)
	{
		auto expected_cond = [](uint8_t c, int state) -> bool {
			bool n   = (state == 0);
			bool z   = (state == 1);
			bool gt  = (state == 2);
			bool nan = (state == 3);
			switch (c & 0x0F) {
				case 0x0: return false;
				case 0x1: return z;
				case 0x2: return gt;
				case 0x3: return z || gt;
				case 0x4: return n;
				case 0x5: return z || n;
				case 0x6: return gt || n;
				case 0x7: return !nan;
				case 0x8: return nan;
				case 0x9: return nan || z;
				case 0xA: return nan || gt;
				case 0xB: return nan || z || gt; // UGE ($0B) / NLT ($1B)
				case 0xC: return nan || n;       // ULT ($0C) / NGE ($1C)
				case 0xD: return nan || z || n;
				case 0xE: return !z;
				case 0xF: return true;
			}
			return false;
		};

		const char *state_names[4] = {"LT", "EQ", "GT", "NAN"};
		for (int s = 0; s < 4; s++) {
			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00000000u);
			if (s == 0) {
				emit_moveq(p, 0, -1);
				// FMOVE.L D0, FP0: 0xF200, 0x4000
				p.push_back(0xF200); p.push_back(0x4000);
			} else if (s == 1) {
				emit_fmovecr(p, 0x0F, 0); // 0.0
			} else if (s == 2) {
				emit_fmovecr(p, 0x32, 0); // 1.0
			} else {
				// FMOVE.S #$7FC00000, FP0 (QNaN)
				p.push_back(0xF23C); p.push_back(0x4400);
				p.push_back(0x7FC0); p.push_back(0x0000);
			}

			emit_lea_abs(p, 0, DATA_BASE);
			emit_lea_abs(p, 1, DATA_BASE + 0x20);
			for (uint8_t c = 0; c < 32; c++) {
				// FScc D0 ; MOVE.B D0, (A0)+
				p.push_back(0xF240); p.push_back(c);
				p.push_back(0x10C0);
				// FBcc.W +6 -> MOVEQ #0,D1 ; BRA.S +2 ; MOVEQ #1,D1 ; MOVE.B D1, (A1)+
				p.push_back(static_cast<uint16_t>(0xF280 | c)); p.push_back(0x0006);
				p.push_back(0x7200);
				p.push_back(0x6002);
				p.push_back(0x7201);
				p.push_back(0x12C1);
			}

			bool ok = tb.run_program(p, 100000);
			bool all_fscc = ok && (tb.ram_read32(MAILBOX_EXC) == 0);
			bool all_fbcc = all_fscc;
			for (uint8_t c = 0; c < 32; c++) {
				bool exp = expected_cond(c, s);
				uint8_t fs_got = tb.ram_read8(DATA_BASE + c);
				uint8_t fb_got = tb.ram_read8(DATA_BASE + 0x20 + c);
				if (fs_got != (exp ? 0xFFu : 0x00u)) {
					std::printf("FScc mismatch state=%s cond=$%02X got=0x%02X exp=0x%02X\n",
					            state_names[s], c, fs_got, exp ? 0xFFu : 0x00u);
					all_fscc = false;
				}
				if (fb_got != (exp ? 0x01u : 0x00u)) {
					std::printf("FBcc mismatch state=%s cond=$%02X got=0x%02X exp=0x%02X\n",
					            state_names[s], c, fb_got, exp ? 0x01u : 0x00u);
					all_fbcc = false;
				}
			}
			tb.check(s == 0 ? "COND_all32_FScc_LT" : (s == 1 ? "COND_all32_FScc_EQ" : (s == 2 ? "COND_all32_FScc_GT" : "COND_all32_FScc_NAN")), all_fscc);
			tb.check(s == 0 ? "COND_all32_FBcc_LT" : (s == 1 ? "COND_all32_FBcc_EQ" : (s == 2 ? "COND_all32_FBcc_GT" : "COND_all32_FBcc_NAN")), all_fbcc);
		}

		// Verify FPCR.BSUN=1: $0B (UGE) & $0C (ULT) do NOT trap on NaN; $1B (NLT) & $1C (NGE) trap to Vector 48
		{
			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00008000u); // Enable BSUN
			p.push_back(0xF23C); p.push_back(0x4400); p.push_back(0x7FC0); p.push_back(0x0000); // QNaN
			emit_lea_abs(p, 0, DATA_BASE);
			p.push_back(0xF240); p.push_back(0x0B); p.push_back(0x10C0); // FSUGE -> $FF, no trap
			p.push_back(0xF240); p.push_back(0x0C); p.push_back(0x10C0); // FSULT -> $FF, no trap
			bool ok = tb.run_program(p);
			tb.check("COND_BSUN_nonaware_0B_0C_no_trap",
			         ok && tb.ram_read32(MAILBOX_EXC) == 0 &&
			         tb.ram_read8(DATA_BASE) == 0xFFu && tb.ram_read8(DATA_BASE + 1) == 0xFFu);
		}
		for (uint8_t c : {uint8_t(0x1B), uint8_t(0x1C)}) {
			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00008000u);
			p.push_back(0xF23C); p.push_back(0x4400); p.push_back(0x7FC0); p.push_back(0x0000);
			p.push_back(static_cast<uint16_t>(0xF280 | c)); p.push_back(0x0004);
			bool ok = tb.run_program(p);
			tb.check(c == 0x1B ? "COND_BSUN_1B_NLT_vec48" : "COND_BSUN_1C_NGE_vec48",
			         ok && tb.ram_read32(MAILBOX_EXC) == 48);
		}
	}

	// 8. CPU+FPU coprocessor memory-indirect full-format EA round-trip (FMOVE.D)
	{
		// Exact 64-bit IEEE-754 double (-123.456789012345)
		const uint32_t dbl_hi = 0xC05EDD3Cu;
		const uint32_t dbl_lo = 0x07FB4C99u;

		std::vector<uint16_t> p;
		auto emit_movel_imm_absl = [&](uint32_t val, uint32_t addr) {
			// MOVE.L #val, (addr).L : 0x23FC
			p.push_back(0x23FC);
			p.push_back(static_cast<uint16_t>(val >> 16));
			p.push_back(static_cast<uint16_t>(val & 0xFFFF));
			p.push_back(static_cast<uint16_t>(addr >> 16));
			p.push_back(static_cast<uint16_t>(addr & 0xFFFF));
		};

		// Source double at DATA_BASE + 0x000
		emit_movel_imm_absl(dbl_hi, DATA_BASE + 0x000);
		emit_movel_imm_absl(dbl_lo, DATA_BASE + 0x004);

		// Pointer table relative to A6 = DATA_BASE + 0x100:
		//   [A6 + 0x10]      -> DATA_BASE + 0x200 (pure memory-indirect)
		//   [A6 + 0x20 + 12] -> DATA_BASE + 0x240 (pre-indexed: D1=3, D1.L*4=12, +od=8 -> 0x248)
		//   [A6 + 0x30]      -> DATA_BASE + 0x280 (post-indexed: D2=4, D2.W*2=8, +od=4 -> 0x28C)
		emit_movel_imm_absl(DATA_BASE + 0x200, DATA_BASE + 0x110);
		emit_movel_imm_absl(DATA_BASE + 0x240, DATA_BASE + 0x12C);
		emit_movel_imm_absl(DATA_BASE + 0x280, DATA_BASE + 0x130);

		emit_lea_abs(p, 0, DATA_BASE + 0x000);
		emit_lea_abs(p, 6, DATA_BASE + 0x100);
		emit_moveq(p, 1, 3); // D1 = 3
		emit_moveq(p, 2, 4); // D2 = 4

		// Load FP0 from (A0)
		emit_fmove_mem_to_fp(p, 5 /* FMT_DOUBLE */, 0, 0);

		// 1) Pure memory-indirect: FMOVE.D FP0, ([0x10, A6])  (ext=0x0161, bd=0x0010)
		p.push_back(0xF236); p.push_back(0x7400); p.push_back(0x0161); p.push_back(0x0010);
		emit_fmovecr(p, 0x0F, 1); // Clear FP1
		// FMOVE.D ([0x10, A6]), FP1
		p.push_back(0xF236); p.push_back(0x5480); p.push_back(0x0161); p.push_back(0x0010);
		emit_lea_abs(p, 1, DATA_BASE + 0x220);
		emit_fmove_fp_to_mem(p, 5, 1, 1);

		// 2) Pre-indexed memory-indirect: FMOVE.D FP0, ([0x20, A6, D1.L*4], 0x0008) (ext=0x1D22)
		p.push_back(0xF236); p.push_back(0x7400); p.push_back(0x1D22); p.push_back(0x0020); p.push_back(0x0008);
		emit_fmovecr(p, 0x0F, 2); // Clear FP2
		// FMOVE.D ([0x20, A6, D1.L*4], 0x0008), FP2
		p.push_back(0xF236); p.push_back(0x5500); p.push_back(0x1D22); p.push_back(0x0020); p.push_back(0x0008);
		emit_lea_abs(p, 1, DATA_BASE + 0x260);
		emit_fmove_fp_to_mem(p, 5, 2, 1);

		// 3) Post-indexed memory-indirect: FMOVE.D FP0, ([0x30, A6], D2.W*2, 0x0004) (ext=0x2326)
		p.push_back(0xF236); p.push_back(0x7400); p.push_back(0x2326); p.push_back(0x0030); p.push_back(0x0004);
		emit_fmovecr(p, 0x0F, 3); // Clear FP3
		// FMOVE.D ([0x30, A6], D2.W*2, 0x0004), FP3
		p.push_back(0xF236); p.push_back(0x5580); p.push_back(0x2326); p.push_back(0x0030); p.push_back(0x0004);
		emit_lea_abs(p, 1, DATA_BASE + 0x2A0);
		emit_fmove_fp_to_mem(p, 5, 3, 1);

		// 4) PC-relative memory-indirect: FMOVE.D ([bd16, PC]), FP4 -> pointer at DATA_BASE + 0x110
		emit_fmovecr(p, 0x0F, 4); // Clear FP4
		p.push_back(0xF23B); p.push_back(0x5600);
		uint32_t ext_pc = PROG_BASE + static_cast<uint32_t>(p.size()) * 2u;
		int16_t pc_bd16 = static_cast<int16_t>(static_cast<int32_t>(DATA_BASE + 0x110) - static_cast<int32_t>(ext_pc));
		p.push_back(0x0161);
		p.push_back(static_cast<uint16_t>(pc_bd16));
		emit_lea_abs(p, 1, DATA_BASE + 0x2C0);
		emit_fmove_fp_to_mem(p, 5, 4, 1);

		bool ok = tb.run_program(p, 100000);
		auto chk_dbl = [&](const char *name, uint32_t addr) {
			uint32_t hi = tb.ram_read32(addr);
			uint32_t lo = tb.ram_read32(addr + 4);
			bool match = ok && (tb.ram_read32(MAILBOX_EXC) == 0) && (hi == dbl_hi) && (lo == dbl_lo);
			if (!match) {
				std::printf("%s @0x%04X got=%08X_%08X exp=%08X_%08X\n",
				            name, addr, hi, lo, dbl_hi, dbl_lo);
			}
			tb.check(name, match);
		};
		chk_dbl("FMOVE_D_mem_ind_store",      DATA_BASE + 0x200);
		chk_dbl("FMOVE_D_mem_ind_load",       DATA_BASE + 0x220);
		chk_dbl("FMOVE_D_pre_idx_ind_store",  DATA_BASE + 0x248);
		chk_dbl("FMOVE_D_pre_idx_ind_load",   DATA_BASE + 0x260);
		chk_dbl("FMOVE_D_post_idx_ind_store", DATA_BASE + 0x28C);
		chk_dbl("FMOVE_D_post_idx_ind_load",  DATA_BASE + 0x2A0);
		chk_dbl("FMOVE_D_pc_mem_ind_load",    DATA_BASE + 0x2C0);
	}

	// 9. FPU trap handler FSAVE/FRESTORE/RTE recovery (XA=1 clears BIU_EXC_HOLD -> BIU_IDLE)
	{
		auto emit_movew_sp_absl = [](std::vector<uint16_t> &v, uint32_t addr) {
			// MOVE.W (SP), (addr).L : 0x33D7
			v.push_back(0x33D7);
			v.push_back(static_cast<uint16_t>(addr >> 16));
			v.push_back(static_cast<uint16_t>(addr & 0xFFFF));
		};
		auto emit_addql1_absl = [](std::vector<uint16_t> &v, uint32_t addr) {
			// ADDQ.L #1, (addr).L : 0x52B9
			v.push_back(0x52B9);
			v.push_back(static_cast<uint16_t>(addr >> 16));
			v.push_back(static_cast<uint16_t>(addr & 0xFFFF));
		};

		// Case A: Mid-instruction DZ trap (Vector 50) -> FSAVE -(SP) first must save $1F38 (IDLE), FRESTORE, clear FPSR/FPCR, RTE
		{
			std::vector<uint16_t> h50;
			emit_fsave_predec(h50, 7);                   // FSAVE -(SP)
			emit_movew_sp_absl(h50, DATA_BASE + 0x00);   // Record saved format word
			emit_addql1_absl(h50, DATA_BASE + 0x04);     // Increment trap counter
			emit_frestore_postinc(h50, 7);               // FRESTORE (SP)+
			emit_fmove_imm_to_ctrl(h50, 2 /* FPSR */, 0);
			emit_fmove_imm_to_ctrl(h50, 4 /* FPCR */, 0);
			h50.push_back(0x4E73);                       // RTE

			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00000400u); // Enable DZ
			emit_fmovecr(p, 0x32, 0);                    // FP0 = 1.0
			emit_fmovecr(p, 0x0F, 1);                    // FP1 = 0.0
			emit_fop_fp_fp(p, 0x20, 1, 0);               // FDIV FP1, FP0 -> Vec 50
			emit_fmovecr(p, 0x32, 2);                    // FP2 = 1.0
			emit_fmovecr(p, 0x33, 3);                    // FP3 = 10.0
			emit_fop_fp_fp(p, 0x22, 2, 3);               // FADD FP2, FP3 -> 11.0
			emit_lea_abs(p, 0, DATA_BASE + 0x20);
			emit_fmove_fp_to_mem(p, 2 /* .X */, 3, 0);

			bool ok = tb.run_program(p, 50000, {{50, h50}});
			uint16_t fsave_fmt = static_cast<uint16_t>(tb.ram_read32(DATA_BASE + 0x00) >> 16);
			uint32_t traps = tb.ram_read32(DATA_BASE + 0x04);
			Ext80 got = tb.ram_read_ext96(DATA_BASE + 0x20);
			tb.check("TRAP_DZ_FSAVE_idle_1F38",
			         ok && tb.ram_read32(MAILBOX_EXC) == 0 && fsave_fmt == 0x1F38u && traps == 1);
			tb.check("TRAP_DZ_post_RTE_fpu_ok",
			         ok && ext80_approx_eq(got, ld_to_ext80(11.0L), 4));
		}

		// Case B: Pre-instruction BSUN trap (Vector 48, FPCR.BSUN=1, FBGT on NaN) -> FSAVE saves $1F38, RTE + next FPU op succeeds
		{
			std::vector<uint16_t> h48;
			emit_fsave_predec(h48, 7);                   // FSAVE -(SP)
			emit_movew_sp_absl(h48, DATA_BASE + 0x00);   // Record saved format word
			emit_addql1_absl(h48, DATA_BASE + 0x04);     // Increment trap counter
			emit_frestore_postinc(h48, 7);               // FRESTORE (SP)+
			emit_fmove_imm_to_ctrl(h48, 4 /* FPCR */, 0); // Clear BSUN before RTE re-executes FBGT
			h48.push_back(0x4E73);                       // RTE

			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00008000u); // Enable BSUN
			p.push_back(0xF23C); p.push_back(0x4400); p.push_back(0x7FC0); p.push_back(0x0000); // QNaN -> FPSR.NAN=1
			p.push_back(0xF292); p.push_back(0x0004);    // FBGT.W +4 (IEEE GT cond=$12 -> Vec 48)
			emit_fmovecr(p, 0x00, 1);                    // FP1 = pi
			emit_lea_abs(p, 0, DATA_BASE + 0x20);
			emit_fmove_fp_to_mem(p, 2 /* .X */, 1, 0);
			emit_lea_abs(p, 1, DATA_BASE + 0x40);
			emit_fsave_an(p, 1);                         // Verify post-RTE state is idle ($1F38)

			bool ok = tb.run_program(p, 50000, {{48, h48}});
			uint16_t h_fmt = static_cast<uint16_t>(tb.ram_read32(DATA_BASE + 0x00) >> 16);
			uint16_t p_fmt = static_cast<uint16_t>(tb.ram_read32(DATA_BASE + 0x40) >> 16);
			uint32_t traps = tb.ram_read32(DATA_BASE + 0x04);
			Ext80 got = tb.ram_read_ext96(DATA_BASE + 0x20);
			tb.check("TRAP_BSUN_FSAVE_idle_1F38",
			         ok && tb.ram_read32(MAILBOX_EXC) == 0 && h_fmt == 0x1F38u && p_fmt == 0x1F38u && traps == 1);
			tb.check("TRAP_BSUN_post_RTE_no_retrap",
			         ok && ext80_approx_eq(got, ld_to_ext80(3.14159265358979323846264338327950288L), 4));
		}

		// Case C: Direct RTE without any FPU op inside trap handler (DZ Vec 50 & BSUN Vec 48), followed by another FPU op
		{
			std::vector<uint16_t> h50;
			emit_addql1_absl(h50, DATA_BASE + 0x04);
			h50.push_back(0x4E73);                       // Direct RTE (Format $9 resumes u_cp_poll -> reads CIR_RESPONSE)

			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00000400u); // Enable DZ
			emit_fmovecr(p, 0x32, 0);                    // FP0 = 1.0
			emit_fmovecr(p, 0x0F, 1);                    // FP1 = 0.0
			emit_fop_fp_fp(p, 0x20, 1, 0);               // FDIV -> Vec 50
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0);
			emit_fmovecr(p, 0x32, 2);                    // FP2 = 1.0
			emit_fop_fp_fp(p, 0x22, 2, 2);               // FADD FP2, FP2 -> 2.0
			emit_lea_abs(p, 0, DATA_BASE + 0x20);
			emit_fmove_fp_to_mem(p, 2 /* .X */, 2, 0);

			bool ok = tb.run_program(p, 50000, {{50, h50}});
			uint32_t traps = tb.ram_read32(DATA_BASE + 0x04);
			Ext80 got = tb.ram_read_ext96(DATA_BASE + 0x20);
			tb.check("TRAP_DZ_direct_RTE_fpu_ok",
			         ok && tb.ram_read32(MAILBOX_EXC) == 0 && traps == 1 &&
			         ext80_approx_eq(got, ld_to_ext80(2.0L), 4));
		}
		{
			std::vector<uint16_t> h48;
			emit_addql1_absl(h48, DATA_BASE + 0x04);
			h48.push_back(0x58AF); h48.push_back(0x0002); // ADDQ.L #4, 2(SP) (skip 4-byte FBGT.W)
			h48.push_back(0x4E73);                       // Direct RTE without any FPU op

			std::vector<uint16_t> p;
			emit_fmove_imm_to_ctrl(p, 4 /* FPCR */, 0x00008000u); // Enable BSUN
			p.push_back(0xF23C); p.push_back(0x4400); p.push_back(0x7FC0); p.push_back(0x0000); // QNaN
			p.push_back(0xF292); p.push_back(0x0004);    // FBGT.W +4 -> Vec 48
			emit_fmovecr(p, 0x0C, 1);                    // FP1 = e
			emit_lea_abs(p, 0, DATA_BASE + 0x20);
			emit_fmove_fp_to_mem(p, 2 /* .X */, 1, 0);

			bool ok = tb.run_program(p, 50000, {{48, h48}});
			uint32_t traps = tb.ram_read32(DATA_BASE + 0x04);
			Ext80 got = tb.ram_read_ext96(DATA_BASE + 0x20);
			tb.check("TRAP_BSUN_direct_RTE_fpu_ok",
			         ok && tb.ram_read32(MAILBOX_EXC) == 0 && traps == 1 &&
			         ext80_approx_eq(got, ld_to_ext80(2.71828182845904523536028747135266250L), 4));
		}
	}

	std::printf("fpu_adv: %d passed, %d failed\n", tb.pass_cnt, tb.fail_cnt);
	return tb.fail_cnt ? 1 : 0;
}
