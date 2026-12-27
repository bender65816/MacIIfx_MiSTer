// Mid-instruction Format $A/$B /BERR & 2-level 4 KB-page PMMU RTE Torture Suite.
// Reference: Motorola MC68030UM/AD Sections 7, 8, 9.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vtb_cpu_fault_adv.h"
#include "verilated.h"

namespace {

constexpr uint32_t RAM_BYTES     = 256u * 1024u;
constexpr uint32_t DONE_MAILBOX  = 0x00FFFFF0u;
constexpr uint32_t DONE_OK       = 0xCAFE0001u;
constexpr uint32_t DONE_FAIL     = 0xDEAD0000u;

// Fault injector & programmable wait-state registers ($2000_0000..$2000_0027)
constexpr uint32_t INJ_ARM_REG      = 0x20000000u;
constexpr uint32_t INJ_MODE_REG     = 0x20000004u;
constexpr uint32_t INJ_FCNT_REG     = 0x20000008u;
constexpr uint32_t INJ_OCNT_REG     = 0x2000000Cu;
constexpr uint32_t INJ_FADDR_REG    = 0x20000010u;
constexpr uint32_t INJ_FINFO_REG    = 0x20000014u;
constexpr uint32_t SLOW_IF_ADDR_REG = 0x20000018u;
constexpr uint32_t SLOW_IF_MASK_REG = 0x2000001Cu;
constexpr uint32_t SLOW_IF_WAIT_REG = 0x20000020u;
constexpr uint32_t BERR_DELAY_REG   = 0x20000024u;

// Memory map
constexpr uint32_t CODE_BASE      = 0x00001000u;
constexpr uint32_t VEC2_LOG_BASE  = 0x00000C00u; // [0]=count, [4]=fmt_vec, [8]=ssw, [12]=fa
constexpr uint32_t GOLD_SAVE_BASE = 0x00000D00u; // saved D0..D7, A0..A6, SR
constexpr uint32_t TEST_SAVE_BASE = 0x00000D80u;
constexpr uint32_t MMU_TBL_SUPV_A = 0x00018000u; // SRP Level A (64 x 4B = 256B)
constexpr uint32_t MMU_TBL_SUPV_B = 0x00018100u; // SRP Level B RAM (64 x 4B = 256B)
constexpr uint32_t MMU_TBL_SUPV_IO= 0x00018200u; // SRP Level B I/O ($00FC_0000..$00FF_FFFF)
constexpr uint32_t MMU_TBL_USER_A = 0x00018400u; // CRP Level A
constexpr uint32_t MMU_TBL_USER_B = 0x00018500u; // CRP Level B RAM
constexpr uint32_t MMU_TBL_USER_IO= 0x00018600u; // CRP Level B I/O
constexpr uint32_t MMU_SCRATCH    = 0x00018800u; // TC/CRP/SRP/TT0/MMUSR storage
constexpr uint32_t INJ_DATA_BASE  = 0x00020000u; // 4 KB test scratch ($20000..$20FFF)
constexpr uint32_t USP_TOP        = 0x0000E800u;
constexpr uint32_t ISP_TOP        = 0x0000FC00u;

struct Asm68k {
	uint32_t base;
	std::vector<uint8_t> bytes;

	explicit Asm68k(uint32_t b = CODE_BASE) : base(b) {}
	uint32_t pc() const { return base + static_cast<uint32_t>(bytes.size()); }

	void w16(uint16_t v) {
		bytes.push_back(static_cast<uint8_t>(v >> 8));
		bytes.push_back(static_cast<uint8_t>(v & 0xFF));
	}
	void w32(uint32_t v) {
		w16(static_cast<uint16_t>(v >> 16));
		w16(static_cast<uint16_t>(v & 0xFFFF));
	}

	size_t bcc_w_patch(uint8_t cc) {
		w16(static_cast<uint16_t>(0x6000 | ((cc & 0xF) << 8)));
		size_t off = bytes.size();
		w16(0);
		return off;
	}
	void patch_b16(size_t off, uint32_t target_pc) {
		int32_t disp = static_cast<int32_t>(target_pc) - static_cast<int32_t>(base + off);
		bytes[off]     = static_cast<uint8_t>((disp >> 8) & 0xFF);
		bytes[off + 1] = static_cast<uint8_t>(disp & 0xFF);
	}

	void nop() { w16(0x4E71); }
	void rte() { w16(0x4E73); }
	void rts() { w16(0x4E75); }
	void trap(int n) { w16(static_cast<uint16_t>(0x4E40 | (n & 15))); }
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
	void move_w_imm_sr(uint16_t sr) { w16(0x46FC); w16(sr); }
	void cmp_l_imm_dn(int dn, uint32_t imm) {
		w16(static_cast<uint16_t>(0x0C80 | (dn & 7)));
		w32(imm);
	}
	void addq_l_absl(int imm1_8, uint32_t addr) {
		w16(static_cast<uint16_t>(0x50B9 | ((imm1_8 & 7) << 9)));
		w32(addr);
	}
	void bra_w(int16_t disp) { w16(0x6000); w16(static_cast<uint16_t>(disp)); }
	void jmp_absl(uint32_t addr) { w16(0x4EF9); w32(addr); }
	void jsr_absl(uint32_t addr) { w16(0x4EB9); w32(addr); }

	// PMMU instructions (MC68030UM Section 9.7)
	void pmove_absl_to_reg(uint32_t addr, uint16_t ext) {
		w16(0xF039u);
		w16(ext);
		w32(addr);
	}
	void pmove_mmusr_to_absl(uint32_t addr) {
		w16(0xF039u);
		w16(0x6200u);
		w32(addr);
	}
	void pflusha() {
		w16(0xF000u);
		w16(0x2400u);
	}
	void ptest_absl(bool is_read, uint8_t fc5, uint32_t addr, int lvl, int an) {
		w16(0xF039u);
		w16(static_cast<uint16_t>(
			(4u << 13) | ((lvl & 7) << 10) | ((is_read ? 1u : 0u) << 9) |
			(1u << 8) | ((an & 7) << 5) | (fc5 & 0x1Fu)));
		w32(addr);
	}

	void assert_dn_eq_u32(int dn, uint32_t expected, uint32_t err_tag) {
		cmp_l_imm_dn(dn, expected);
		size_t skip = bcc_w_patch(0x7u);
		move_l_imm_absl(DONE_FAIL | (err_tag & 0xFFFFu), DONE_MAILBOX);
		bra_w(-2);
		patch_b16(skip, pc());
	}

	void assert_mem_eq_u32(uint32_t addr, uint32_t expected, int tmp_dn, uint32_t err_tag) {
		move_l_absl_dn(addr, tmp_dn);
		assert_dn_eq_u32(tmp_dn, expected, err_tag);
	}

	void finish_ok() {
		move_l_imm_absl(DONE_OK, DONE_MAILBOX);
		bra_w(-2);
	}
};

class FaultHarness {
public:
	Vtb_cpu_fault_adv *top;
	uint64_t ticks = 0;

	FaultHarness() {
		top = new Vtb_cpu_fault_adv;
		top->clk_80 = 0;
		top->clk_40 = 0;
		top->reset = 1;
		top->mem_ext_we = 0;
		top->mem_ext_addr = 0;
		top->mem_ext_wdata = 0;
		top->eval();
	}

	~FaultHarness() { delete top; }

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
		top->mem_ext_addr = (addr >> 2) & 0xFFFFu;
		top->mem_ext_wdata = val;
		step_clk40();
		top->mem_ext_we = 0;
	}

	uint32_t rd32(uint32_t addr) {
		top->mem_ext_we = 0;
		top->mem_ext_addr = (addr >> 2) & 0xFFFFu;
		top->eval();
		return top->mem_ext_rdata;
	}

	void clear_ram() {
		top->reset = 1;
		for (uint32_t a = 0; a < RAM_BYTES; a += 4) wr32(a, 0);
	}

	void load_code(const Asm68k &cb) {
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

	bool run_until_done(uint64_t max_cycles = 5000000ull) {
		for (uint64_t c = 0; c < max_cycles; c++) {
			step_clk40();
			if (top->dbg_halted) {
				std::fprintf(stderr, "CPU HALTED at PC=0x%08X\n", top->dbg_pc);
				return false;
			}
			if (top->done_flag) {
				if (top->done_code != DONE_OK) {
					std::fprintf(stderr,
						"DONE MAILBOX FAIL: 0x%08X (v2_cnt=%u fmt=0x%04X fa=0x%08X)\n",
						top->done_code, rd32(VEC2_LOG_BASE + 0x00u),
						rd32(VEC2_LOG_BASE + 0x04u), rd32(VEC2_LOG_BASE + 0x0Cu));
					return false;
				}
				return true;
			}
		}
		std::fprintf(stderr, "TIMEOUT after %llu cycles (PC=0x%08X)\n",
			static_cast<unsigned long long>(max_cycles), top->dbg_pc);
		return false;
	}
};

// Save D0..D7, A0..A6, CCR (16 longwords) to save_base without disturbing D0..D7/A0..A6/CCR
void emit_save_regs(Asm68k &cb, uint32_t save_base) {
	// Save SR/CCR first via MOVE.W SR, -(A7) then pop into (save_base + 60)
	cb.w16(0x40E7u);                         // MOVE.W SR, -(A7)
	cb.w16(0x48F9u); cb.w16(0x7FFFu);        // MOVEM.L D0-D7/A0-A6, (save_base).L
	cb.w32(save_base);
	cb.w16(0x301Fu);                         // MOVE.W (A7)+, D0
	cb.w16(0x0280u); cb.w32(0x0000001Fu);    // ANDI.L #$1F, D0 (CCR only)
	cb.move_l_dn_absl(0, save_base + 60u);
}

// Install Vector 2 Bus Error handler for Part 1 (/BERR fault-injection sweep):
// Logs count, Format/Vector ($6(A7)), SSW ($A(A7)), FA ($10(A7)), leaves DF=1, executes RTE.
void install_vec2_berr_logger(FaultHarness &h) {
	Asm68k v2(0x0400u);
	v2.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
	// Save A0/D0 temporarily on stack
	v2.w16(0x48E7u); v2.w16(0x8080u); // MOVEM.L D0/A0, -(A7) (pushed 8 bytes -> frame offset +8!)
	// Format/Vector at 8+6 = 14(A7)
	v2.w16(0x302Fu); v2.w16(14u);     // MOVE.W 14(A7), D0
	v2.w16(0x0280u); v2.w32(0xFFFFu);
	v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x04u);
	// SSW at 8+10 = 18(A7)
	v2.w16(0x302Fu); v2.w16(18u);
	v2.w16(0x0280u); v2.w32(0xFFFFu);
	v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x08u);
	// FA at 8+16 = 24(A7)
	v2.w16(0x202Fu); v2.w16(24u);
	v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x0Cu);
	v2.w16(0x4CDFu); v2.w16(0x0101u); // MOVEM.L (A7)+, D0/A0
	v2.rte();
	h.load_code(v2);
	h.wr32(2u * 4u, 0x0400u);
}

enum class FaultCaseId {
	MOVEM_LOAD = 0,
	MOVEM_STORE,
	UNALIGNED_READ,
	UNALIGNED_WRITE,
	MEM_INDIRECT,
	CAS_L,
	BFINS_5BYTE,
	POSTED_WR_HELD_RD,
	POSTED_WR_BOUNDARY,
	COUNT
};

struct FaultCaseSpec {
	FaultCaseId id;
	const char *name;
	uint16_t mid_fmt;
	uint16_t last_fmt;
};

const FaultCaseSpec kFaultCases[] = {
	{FaultCaseId::MOVEM_LOAD,         "MOVEM.L (A0)+, D0-D3",           0xB008u, 0xB008u},
	{FaultCaseId::MOVEM_STORE,        "MOVEM.L D0-D3, -(A0)",           0xB008u, 0xA008u},
	{FaultCaseId::UNALIGNED_READ,     "MOVE.L ($20101).L, D0 (unalign)",0xB008u, 0xB008u},
	{FaultCaseId::UNALIGNED_WRITE,    "MOVE.L D0, ($20201).L (unalign)",0xA008u, 0xA008u},
	{FaultCaseId::MEM_INDIRECT,       "MOVE.L ([bd,A0,D0.L*4],od), D1", 0xB008u, 0xB008u},
	{FaultCaseId::CAS_L,              "CAS.L D0, D1, (A0)",             0xB008u, 0xB008u},
	{FaultCaseId::BFINS_5BYTE,        "BFINS D0, (A0){3:32} (5B)",      0xB008u, 0xA008u},
	{FaultCaseId::POSTED_WR_HELD_RD,  "Posted MOVE.L wr + immediate rd",0xB008u, 0xB008u},
	{FaultCaseId::POSTED_WR_BOUNDARY, "Posted MOVE.L wr + NOP (Fmt $A)",0xA008u, 0xA008u},
};

void seed_fault_scratch(FaultHarness &h) {
	for (uint32_t i = 0; i < 256; i++) {
		h.wr32(INJ_DATA_BASE + i * 4u, 0x10000000u + i * 0x010101u);
	}
	// Pointer table for MEM_INDIRECT: INJ_DATA_BASE+$80 + 2*4 = INJ_DATA_BASE+$88 -> INJ_DATA_BASE+$100
	h.wr32(INJ_DATA_BASE + 0x88u, INJ_DATA_BASE + 0x100u);
	h.wr32(INJ_DATA_BASE + 0x108u, 0xCAFE55AAu);
	// CAS.L fixture at INJ_DATA_BASE+$200
	h.wr32(INJ_DATA_BASE + 0x200u, 0x12345678u);
}

// Clean Part 1 runner that records INJ_OCNT_REG into VEC2_LOG_BASE+$10 before finish_ok
bool run_part1_berr_sweep_clean(FaultHarness &h) {
	uint32_t total_sweeps = 0;

	auto build_and_run = [&](FaultCaseId id, uint32_t k_arm, uint32_t save_addr) -> bool {
		h.clear_ram();
		install_vec2_berr_logger(h);
		seed_fault_scratch(h);
		Asm68k cb(CODE_BASE);
		cb.move_l_imm_absl(0u, INJ_OCNT_REG);
		cb.move_l_imm_absl(k_arm, INJ_ARM_REG);
		cb.nop();

		switch (id) {
		case FaultCaseId::MOVEM_LOAD:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x00u);
			cb.moveq(0, 0); cb.moveq(1, 0); cb.moveq(2, 0); cb.moveq(3, 0);
			cb.w16(0x4CD8u); cb.w16(0x000Fu);
			break;
		case FaultCaseId::MOVEM_STORE:
			cb.move_l_imm_dn(0, 0xA1A2A3A4u);
			cb.move_l_imm_dn(1, 0xB1B2B3B4u);
			cb.move_l_imm_dn(2, 0xC1C2C3C4u);
			cb.move_l_imm_dn(3, 0xD1D2D3D4u);
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x40u);
			cb.w16(0x48E0u); cb.w16(0xF000u);
			break;
		case FaultCaseId::UNALIGNED_READ:
			cb.moveq(0, 0);
			cb.move_l_absl_dn(INJ_DATA_BASE + 0x101u, 0);
			break;
		case FaultCaseId::UNALIGNED_WRITE:
			cb.move_l_imm_dn(0, 0x89ABCDEFu);
			cb.move_l_dn_absl(0, INJ_DATA_BASE + 0x201u);
			break;
		case FaultCaseId::MEM_INDIRECT:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x80u);
			cb.moveq(0, 2);
			cb.w16(0x2230u);
			cb.w16(static_cast<uint16_t>((0 << 15) | (0 << 12) | (1 << 11) | (2 << 9) | (1 << 8) | (1 << 4) | 2));
			cb.w16(0x0008u);
			break;
		case FaultCaseId::CAS_L:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x200u);
			cb.move_l_imm_dn(0, 0x12345678u);
			cb.move_l_imm_dn(1, 0x99887766u);
			cb.w16(0x0ED0u); cb.w16(static_cast<uint16_t>((1 << 6) | 0));
			break;
		case FaultCaseId::BFINS_5BYTE:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x240u);
			cb.move_l_imm_dn(0, 0xDEADBEEFu);
			cb.w16(0xEFD0u); cb.w16(static_cast<uint16_t>((0 << 12) | (3 << 6) | 0));
			break;
		case FaultCaseId::POSTED_WR_HELD_RD:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x280u);
			cb.movea_l_imm(1, INJ_DATA_BASE + 0x04u);
			cb.move_l_imm_dn(0, 0xFACEB00Cu);
			cb.moveq(1, 0);
			cb.w16(0x2080u); // MOVE.L D0, (A0)
			cb.w16(0x2211u); // MOVE.L (A1), D1
			break;
		case FaultCaseId::POSTED_WR_BOUNDARY:
			cb.movea_l_imm(0, INJ_DATA_BASE + 0x2C0u);
			cb.move_l_imm_dn(0, 0x11223344u);
			cb.w16(0x2080u); // MOVE.L D0, (A0)
			cb.nop();        // Boundary sync -> Format $A
			cb.moveq(2, 7);
			break;
		default:
			break;
		}

		cb.nop();
		emit_save_regs(cb, save_addr);
		cb.move_l_absl_dn(INJ_OCNT_REG, 0);
		cb.move_l_dn_absl(0, VEC2_LOG_BASE + 0x10u);
		cb.move_l_absl_dn(INJ_FADDR_REG, 0);
		cb.move_l_dn_absl(0, VEC2_LOG_BASE + 0x14u);
		cb.finish_ok();

		h.load_code(cb);
		h.reset_cpu(CODE_BASE);
		return h.run_until_done();
	};

	for (const auto &spec : kFaultCases) {
		if (!build_and_run(spec.id, 0u, GOLD_SAVE_BASE)) {
			std::fprintf(stderr, "FAIL golden run: %s\n", spec.name);
			return false;
		}
		uint32_t m_cycles = h.rd32(VEC2_LOG_BASE + 0x10u);
		if (m_cycles == 0u) {
			std::fprintf(stderr, "FAIL: 0 bus cycles observed for %s\n", spec.name);
			return false;
		}
		uint32_t gold_regs[16];
		for (int i = 0; i < 16; i++) gold_regs[i] = h.rd32(GOLD_SAVE_BASE + i * 4u);
		std::vector<uint32_t> gold_mem(256);
		for (uint32_t i = 0; i < 256; i++) gold_mem[i] = h.rd32(INJ_DATA_BASE + i * 4u);

		// For POSTED_WR_BOUNDARY, K=1 is the posted write; M=1.
		for (uint32_t k = 1; k <= m_cycles; k++) {
			if (!build_and_run(spec.id, k, TEST_SAVE_BASE)) {
				std::fprintf(stderr, "FAIL fault run (%s, K=%u/%u)\n", spec.name, k, m_cycles);
				return false;
			}
			uint32_t v2_cnt  = h.rd32(VEC2_LOG_BASE + 0x00u);
			uint32_t v2_fmt  = h.rd32(VEC2_LOG_BASE + 0x04u);
			uint32_t v2_fa   = h.rd32(VEC2_LOG_BASE + 0x0Cu);
			uint32_t inj_fa  = h.rd32(VEC2_LOG_BASE + 0x14u);

			if (v2_cnt != 1u) {
				std::fprintf(stderr, "FAIL (%s K=%u): Vector 2 count=%u (expected 1)\n",
					spec.name, k, v2_cnt);
				return false;
			}
			uint16_t exp_fmt = (k == m_cycles) ? spec.last_fmt : spec.mid_fmt;
			if (v2_fmt != exp_fmt) {
				std::fprintf(stderr, "FAIL (%s K=%u): Format/Vec=0x%04X (expected 0x%04X)\n",
					spec.name, k, v2_fmt, exp_fmt);
				return false;
			}
			if (v2_fa != inj_fa) {
				std::fprintf(stderr, "FAIL (%s K=%u): frame FA=0x%08X != injected FA=0x%08X\n",
					spec.name, k, v2_fa, inj_fa);
				return false;
			}
			for (int i = 0; i < 16; i++) {
				uint32_t tv = h.rd32(TEST_SAVE_BASE + i * 4u);
				if (tv != gold_regs[i]) {
					std::fprintf(stderr,
						"FAIL (%s K=%u): reg[%d] = 0x%08X != golden 0x%08X\n",
						spec.name, k, i, tv, gold_regs[i]);
					return false;
				}
			}
			for (uint32_t i = 0; i < 256; i++) {
				uint32_t tm = h.rd32(INJ_DATA_BASE + i * 4u);
				if (tm != gold_mem[i]) {
					std::fprintf(stderr,
						"FAIL (%s K=%u): mem[0x%08X] = 0x%08X != golden 0x%08X\n",
						spec.name, k, INJ_DATA_BASE + i * 4u, tm, gold_mem[i]);
					return false;
				}
			}
			total_sweeps++;
		}
		std::printf("  PASS [berr-sweep] %-32s : %u/%u bus cycles faulted & RTE-recovered\n",
			spec.name, m_cycles, m_cycles);
	}

	std::printf("PASS [part1-berr]: %u total mid-instruction & posted-write /BERR sweeps verified\n",
		total_sweeps);
	return true;
}

// -----------------------------------------------------------------------------
// Part 2: 2-Level 4 KB-Page TC/CRP/SRP PMMU Demand-Paging Torture Test
// -----------------------------------------------------------------------------
bool run_part2_pmmu_demand_paging(FaultHarness &h) {
	h.clear_ram();

	// 1) Populate 2-level 4 KB-page tables (IS=8, PS=12, TIA=6, TIB=6 -> TC=$82C8_6600)
	// Supervisor tables (SRP):
	//   Level A[0] -> MMU_TBL_SUPV_B ($18102, DT=2)
	//   Level A[63] -> MMU_TBL_SUPV_IO ($18202, DT=2)
	h.wr32(MMU_TBL_SUPV_A + 0u * 4u,  MMU_TBL_SUPV_B | 0x2u);
	h.wr32(MMU_TBL_SUPV_A + 63u * 4u, MMU_TBL_SUPV_IO | 0x2u);
	//   Level B: pages 0..15 mapped 1:1 (DT=1)
	for (uint32_t p = 0; p < 16; p++) {
		h.wr32(MMU_TBL_SUPV_B + p * 4u, (p << 12) | 0x1u);
	}
	//   Page 16 ($0001_0000): DT=0 (Invalid!)
	h.wr32(MMU_TBL_SUPV_B + 16u * 4u, 0x00000000u);
	//   Page 17 ($0001_1000): DT=1 (1:1)
	h.wr32(MMU_TBL_SUPV_B + 17u * 4u, 0x00011001u);
	//   Page 18 ($0001_2000): DT=0 (Invalid! Mid-MOVEM crosses 17 -> 18)
	h.wr32(MMU_TBL_SUPV_B + 18u * 4u, 0x00000000u);
	//   Page 19 ($0001_3000): DT=1, WP=1 (Write-Protected, M=0, U=0 -> $0001_3005)
	h.wr32(MMU_TBL_SUPV_B + 19u * 4u, 0x00013005u);
	//   Pages 20..63 ($0001_4000..$0003_FFFF): mapped 1:1 (DT=1)
	for (uint32_t p = 20; p < 64; p++) {
		h.wr32(MMU_TBL_SUPV_B + p * 4u, (p << 12) | 0x1u);
	}
	//   I/O Page $00FF_F000 (index 63 in Level B_IO): CI=1, DT=1
	h.wr32(MMU_TBL_SUPV_IO + 63u * 4u, 0x00FFF041u);

	// User tables (CRP): same 0..15, 21..63, I/O; Page 20 ($0001_4000) maps to PA $0002_4000!
	h.wr32(MMU_TBL_USER_A + 0u * 4u,  MMU_TBL_USER_B | 0x2u);
	h.wr32(MMU_TBL_USER_A + 63u * 4u, MMU_TBL_USER_IO | 0x2u);
	for (uint32_t p = 0; p < 64; p++) {
		uint32_t pa = (p == 20u) ? 0x00024000u : (p << 12);
		h.wr32(MMU_TBL_USER_B + p * 4u, pa | 0x1u);
	}
	h.wr32(MMU_TBL_USER_IO + 63u * 4u, 0x00FFF041u);

	// MMU register initialization images at MMU_SCRATCH
	h.wr32(MMU_SCRATCH + 0x00u, 0x20008507u); // TT0: $20xx_xxxx untranslated, CI=1, RWM=1, FC=*
	h.wr32(MMU_SCRATCH + 0x04u, 0x7FFF0002u); // SRP hi: LU=0, LIMIT=$7FFF, DT=2
	h.wr32(MMU_SCRATCH + 0x08u, MMU_TBL_SUPV_A);
	h.wr32(MMU_SCRATCH + 0x0Cu, 0x7FFF0002u); // CRP hi
	h.wr32(MMU_SCRATCH + 0x10u, MMU_TBL_USER_A);
	h.wr32(MMU_SCRATCH + 0x14u, 0x82C86600u); // TC: E=1, SRE=1, PS=12, IS=8, TIA=6, TIB=6

	// Data fixtures in physical RAM
	h.wr32(0x00010000u, 0xCAFE1001u); // Page 16 physical target
	h.wr32(0x00011FF8u, 0x11111111u); // Page 17 end
	h.wr32(0x00011FFCu, 0x22222222u);
	h.wr32(0x00022000u, 0x33333333u); // Physical $22000 (mapped into Page 18 on demand!)
	h.wr32(0x00022004u, 0x44444444u);
	h.wr32(0x00013000u, 0x778899AAu); // Page 19 initially WP=1
	h.wr32(0x00014000u, 0xBBBB2222u); // Supervisor Page 20
	h.wr32(0x00024000u, 0xAAAA1111u); // User Page 20

	// 2) Vector 2 Demand-Pager Handler at $0500:
	//    - Counts invocations at VEC2_LOG_BASE + 0
	//    - Reads FA = $10(A7), extracts page index (FA >> 12) & 0x3F
	//    - If page == 16: maps Level B[16] = $00010001
	//    - If page == 18: maps Level B[18] = $00022001 (remapped!)
	//    - If page == 19: clears WP bit in Level B[19] ($00013001)
	//    - Executes PFLUSHA and RTE!
	{
		Asm68k v2(0x0500u);
		v2.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
		v2.w16(0x48E7u); v2.w16(0xC080u); // MOVEM.L D0-D1/A0, -(A7) (12 bytes pushed)
		// FA at 12+16 = 28(A7)
		v2.w16(0x202Fu); v2.w16(28u);     // MOVE.L 28(A7), D0
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x0Cu);
		// Format/Vector at 12+6 = 18(A7)
		v2.w16(0x322Fu); v2.w16(18u);
		v2.w16(0x0281u); v2.w32(0xFFFFu);
		v2.move_l_dn_absl(1, VEC2_LOG_BASE + 0x04u);

		// D0 = (FA >> 12) & 0x3F
		v2.moveq(1, 12);
		v2.w16(0xE2A8u);                  // LSR.L D1, D0
		v2.w16(0x0280u); v2.w32(0x3Fu);   // ANDI.L #$3F, D0

		// Check page == 16
		v2.cmp_l_imm_dn(0, 16u);
		size_t n16 = v2.bcc_w_patch(0x6u); // BNE
		v2.move_l_imm_absl(0x00010001u, MMU_TBL_SUPV_B + 16u * 4u);
		size_t d16 = v2.bcc_w_patch(0x0u); // BRA done
		v2.patch_b16(n16, v2.pc());

		// Check page == 18
		v2.cmp_l_imm_dn(0, 18u);
		size_t n18 = v2.bcc_w_patch(0x6u);
		v2.move_l_imm_absl(0x00022001u, MMU_TBL_SUPV_B + 18u * 4u);
		size_t d18 = v2.bcc_w_patch(0x0u);
		v2.patch_b16(n18, v2.pc());

		// Check page == 19
		v2.cmp_l_imm_dn(0, 19u);
		size_t n19 = v2.bcc_w_patch(0x6u);
		// Clear WP bit (bit 2) preserving U bit: ANDI.L #~$4, (MMU_TBL_SUPV_B + 19*4)
		v2.w16(0x02B9u); v2.w32(0xFFFFFFFBu); v2.w32(MMU_TBL_SUPV_B + 19u * 4u);
		v2.patch_b16(n19, v2.pc());

		v2.patch_b16(d16, v2.pc());
		v2.patch_b16(d18, v2.pc());
		v2.pflusha();
		v2.w16(0x4CDFu); v2.w16(0x0103u); // MOVEM.L (A7)+, D0-D1/A0
		v2.rte();
		h.load_code(v2);
		h.wr32(2u * 4u, 0x0500u);
	}

	// Vector 32 (TRAP #0) returns to Supervisor mode (sets S=1 on stacked SR)
	{
		Asm68k t0(0x0600u);
		t0.w16(0x0057u); t0.w16(0x2000u); // ORI.W #$2000, (A7)
		t0.rte();
		h.load_code(t0);
		h.wr32(32u * 4u, 0x0600u);
	}

	// 3) Main PMMU test program at CODE_BASE
	Asm68k cb(CODE_BASE);
	cb.movea_l_imm(0, USP_TOP);
	cb.w16(0x4E60u); // MOVE A0, USP

	// Load TT0, SRP, CRP, TC
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x00u, 0x0800u); // PMOVE TT0
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x04u, 0x4800u); // PMOVE SRP
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x0Cu, 0x4C00u); // PMOVE CRP
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x14u, 0x4000u); // PMOVE TC

	// 2a) Invalid Page 16 read -> demand-paged -> U=1 set in descriptor!
	cb.move_l_absl_dn(0x00010000u, 0);
	cb.assert_dn_eq_u32(0, 0xCAFE1001u, 0x1001u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 1u, 1, 0x1002u);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 16u * 4u, 0x00010009u, 1, 0x1003u); // DT=1, U=1

	// 2b) Mid-MOVEM page fault crossing Page 17 -> Page 18 ($11FF8..$12007)
	cb.movea_l_imm(0, 0x00011FF8u);
	cb.moveq(0, 0); cb.moveq(1, 0); cb.moveq(2, 0); cb.moveq(3, 0);
	cb.w16(0x4CD8u); cb.w16(0x000Fu); // MOVEM.L (A0)+, D0-D3
	cb.assert_dn_eq_u32(0, 0x11111111u, 0x1004u);
	cb.assert_dn_eq_u32(1, 0x22222222u, 0x1005u);
	cb.assert_dn_eq_u32(2, 0x33333333u, 0x1006u);
	cb.assert_dn_eq_u32(3, 0x44444444u, 0x1007u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 2u, 4, 0x1008u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, 0xB008u, 4, 0x1009u); // Format $B mid-MOVEM!
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x0Cu, 0x00012000u, 4, 0x100Au);

	// 2c) WP=1 Page 19: read succeeds (sets U=1, M=0), PTESTR sees W=1, write faults -> clears WP -> sets M=1, PTESTW sees M=1!
	cb.move_l_absl_dn(0x00013000u, 0);
	cb.assert_dn_eq_u32(0, 0x778899AAu, 0x100Bu);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 19u * 4u, 0x0001300Du, 1, 0x100Cu); // U=1, WP=1, M=0

	cb.ptest_absl(true, 0x15u, 0x00013000u, 7, 1); // PTESTR #5, ($13000).L, #7, A1
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x40u);
	cb.w16(0x3039u); cb.w32(MMU_SCRATCH + 0x40u);    // MOVE.W MMUSR, D0
	cb.w16(0x0280u); cb.w32(0xFFFFu);
	// Expect W=1 ($0800) + N=2 ($0002) -> $0802 (note M=0)
	cb.assert_dn_eq_u32(0, 0x00000802u, 0x100Du);
	// A1 must equal descriptor physical address (MMU_TBL_SUPV_B + 19*4)
	cb.w16(0x2009u); // MOVE.L A1, D0
	cb.assert_dn_eq_u32(0, MMU_TBL_SUPV_B + 19u * 4u, 0x100Eu);

	// Write to Page 19 -> WP fault -> Vector 2 clears WP -> RTE reruns write & hardware sets M=1!
	cb.move_l_imm_absl(0x55AA55AAu, 0x00013000u);
	cb.nop();
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 3u, 1, 0x100Fu);
	cb.assert_mem_eq_u32(0x00013000u, 0x55AA55AAu, 1, 0x1010u);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 19u * 4u, 0x00013019u, 1, 0x1011u); // U=1, M=1, WP=0!

	cb.ptest_absl(false, 0x15u, 0x00013000u, 7, 1); // PTESTW #5, ($13000).L, #7, A1
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x44u);
	cb.w16(0x3039u); cb.w32(MMU_SCRATCH + 0x44u);
	cb.w16(0x0280u); cb.w32(0xFFFFu);
	// Expect M=1 ($0200) + N=2 ($0002) -> $0202
	cb.assert_dn_eq_u32(0, 0x00000202u, 0x1012u);

	// 2d) SRP vs CRP separation across Supervisor vs User mode on LA $0001_4000
	cb.move_l_absl_dn(0x00014000u, 0);
	cb.assert_dn_eq_u32(0, 0xBBBB2222u, 0x1013u); // Supervisor uses SRP
	cb.move_w_imm_sr(0x0000u);                    // Drop to User mode (uses CRP!)
	cb.move_l_absl_dn(0x00014000u, 0);
	cb.trap(0);                                    // Back to Supervisor
	cb.assert_dn_eq_u32(0, 0xAAAA1111u, 0x1014u); // User read PA $24000 via CRP!

	// 2e) PMOVE TT0/TT1 FD=1 ($0900/$0D00) preserves ATC vs FD=0 ($0800/$0C00) flushes ATC
	cb.move_l_imm_absl(0x500F0107u, MMU_SCRATCH + 0x50u); // TT0 disabled (E=0)
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x50u, 0x0900u);   // PMOVE.L ($..50), TT0, FD (FD=1: keep ATC!)
	// Level-0 PTESTR #5, ($13000).L, #0 (no A-reg bit when lvl=0): ATC entry from 2c must still hit (M=1 -> $0200)!
	cb.w16(0xF039u); cb.w16(0x8215u); cb.w32(0x00013000u);
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x54u);
	cb.w16(0x3039u); cb.w32(MMU_SCRATCH + 0x54u);
	cb.w16(0x0280u); cb.w32(0xFFFFu);
	cb.assert_dn_eq_u32(0, 0x00000200u, 0x1015u);
	// Now PMOVE.L ($..50), TT0 with FD=0 ($0800) -> MUST flush ATC (Level-0 PTEST sees I=1 -> $0400)!
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x50u, 0x0800u);
	cb.w16(0xF039u); cb.w16(0x8215u); cb.w32(0x00013000u);
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x58u);
	cb.w16(0x3039u); cb.w32(MMU_SCRATCH + 0x58u);
	cb.w16(0x0280u); cb.w32(0xFFFFu);
	cb.assert_dn_eq_u32(0, 0x00000400u, 0x1016u);
	// Read back TT0 ($0A00) -> verify masked value ($500F_0107)
	cb.w16(0xF039u); cb.w16(0x0A00u); cb.w32(MMU_SCRATCH + 0x5Cu);
	cb.assert_mem_eq_u32(MMU_SCRATCH + 0x5Cu, 0x500F0107u, 0, 0x1017u);

	// 2f) 8-byte Long-Format (DT=3) root table with 256 KB early-termination & remapped LA->PA (stitched SIMM model)
	// Build 64-entry x 8-byte root table at $0003_8000 (TC=$82C8_6600: PS=12, IS=8, TIA=6, TIB=6 -> sum=32, 256 KB TIA segments):
	//   seg 0 ($0000_0000..$0003_FFFF) -> PA $0000_0000 (identity-maps all 256 KB physical RAM)
	//   seg 1 ($0004_0000..$0007_FFFF) -> PA $0000_0000 (remapped: LA $0006_4000 -> PA $0002_4000 = $AAAA_1111!)
	//   seg 0x3F ($00FC_0000..$00FF_FFFF) -> PA $00FC_0000 (DONE_MAILBOX $00FF_FFF0, CI=1)
	for (uint32_t s = 0; s < 64u; s++) {
		uint32_t ctrl = 0x7FFF0001u; // LU=0, LIMIT=$7FFF, DT=01 (early-termination page descriptor), U=0, M=0
		uint32_t addr = (s << 18);
		if (s == 1u)    addr = 0x00000FF0u; // non-zero page-offset bits [11:4] masked by PS=12 page_mask_24
		if (s == 2u || s == 3u) addr = 0x00000000u; // remap segs 2 & 3 -> PA $0000_0000 for nested full-ext ATC walk test
		if (s == 0x3Fu) ctrl = 0x7FFF0041u; // CI=1 for mailbox
		h.wr32(0x00038000u + s * 8u + 0u, ctrl);
		h.wr32(0x00038000u + s * 8u + 4u, addr);
	}
	cb.move_l_imm_absl(0x7FFF0003u, MMU_SCRATCH + 0x60u); // SRP hi: DT=3 (8-byte long descriptors!)
	cb.move_l_imm_absl(0x00038000u, MMU_SCRATCH + 0x64u); // SRP lo: $0003_8000
	cb.move_l_imm_absl(0x82C86600u, MMU_SCRATCH + 0x68u); // TC: E=1, SRE=1, PS=12, IS=8, TIA=6, TIB=6 (sum=32)
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x60u, 0x4800u);   // PMOVE.D ($..60), SRP
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x68u, 0x4000u);   // PMOVE.L ($..68), TC
	// Read remapped LA $0006_4000 -> must translate to PA $0002_4000 ($AAAA_1111) and set U=1 at word 0 ($38008)!
	cb.move_l_absl_dn(0x00064000u, 0);
	cb.assert_dn_eq_u32(0, 0xAAAA1111u, 0x1018u);
	// PTESTR #5, ($00064000).L, #7, A1 + PLOADW #5, ($00064000).L through long descriptor walk
	cb.ptest_absl(true, 0x15u, 0x00064000u, 7, 1);
	cb.w16(0x2009u); // MOVE.L A1, D0 -> descriptor physical address $0003_8008
	cb.assert_dn_eq_u32(0, 0x00038008u, 0x1019u);
	cb.w16(0xF039u); cb.w16(0x2015u); cb.w32(0x00064000u); // PLOADW #5, ($00064000).L -> sets U=1, M=1!
	cb.assert_mem_eq_u32(0x00038008u, 0x7FFF0019u, 1, 0x101Au);

	// 2g) Nested full-extension memory-indirect MOVE.L ([$0016.W, A0]), D0 triggering PMMU ATC walk inside u_ea_full_sub
	// PA $0002_5016 (LA $000A_5016 in seg 2) holds pointer LA $000E_4000 (seg 3 -> PA $0002_4000 = $AAAA_1111);
	// neither seg 2 nor seg 3 is in the ATC, exercising SEQ_CALL u_ea_full_sub + nested PMMU walk + pipe refill.
	cb.move_l_imm_absl(0x000E4000u, 0x00025016u);
	cb.w16(0x207Cu); cb.w32(0x000A5000u);                  // MOVEA.L #$000A5000, A0
	cb.w16(0x2030u); cb.w16(0x0161u); cb.w16(0x0016u);     // MOVE.L ([$0016.W, A0]), D0
	cb.assert_dn_eq_u32(0, 0xAAAA1111u, 0x101Bu);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 2 PMMU demand-paging test\n");
		return false;
	}

	std::printf("PASS [part2-pmmu]: 2-level 4 KB-page demand-paging (DT=0, mid-MOVEM, WP=1, U/M, PTEST, SRP/CRP) verified\n");
	return true;
}

// -----------------------------------------------------------------------------
// Part 3: Boundary Exception (T1 Trace) on MOVEC with Non-Zero VBR
// -----------------------------------------------------------------------------
bool run_part3_movec_vbr_trace(FaultHarness &h) {
	h.clear_ram();

	constexpr uint32_t TEST_VBR       = 0x00010000u;
	constexpr uint32_t TEST_CACR      = 0x00003000u; // WA=1, DBE=1 (within CACR_STORED_MASK)
	constexpr uint32_t TEST_USP       = 0x00014000u;
	constexpr uint32_t TEST_SFC       = 0x00000005u;
	constexpr uint32_t TEST_DFC       = 0x00000002u;
	constexpr uint32_t TRACE_HANDLER  = 0x00000700u;
	constexpr uint32_t DECOY_HANDLER  = 0x00000800u;

	// Decoy handler: fails immediately if exception vector fetched from wrong base
	{
		Asm68k fail_vec(DECOY_HANDLER);
		fail_vec.move_l_imm_absl(DONE_FAIL | 0x3001u, DONE_MAILBOX);
		fail_vec.bra_w(-2);
		h.load_code(fail_vec);
	}
	h.wr32(0x0000000Cu, DECOY_HANDLER);
	h.wr32(0x00000024u, DECOY_HANDLER);
	h.wr32(TEST_CACR + 0x24u, DECOY_HANDLER);
	h.wr32(TEST_USP  + 0x24u, DECOY_HANDLER);
	h.wr32(TEST_VBR  + 0x0Cu, DECOY_HANDLER);

	// Trace handler at VBR + $24 (Vector 9): logs count and Format/Vector, clears T1, RTE
	{
		Asm68k tr(TRACE_HANDLER);
		tr.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
		tr.w16(0x48E7u); tr.w16(0x8000u);     // MOVEM.L D0, -(A7) (pushed 4 bytes)
		tr.w16(0x302Fu); tr.w16(4u + 6u);     // MOVE.W 10(A7), D0 (Format/Vector)
		tr.w16(0x0280u); tr.w32(0xFFFFu);
		tr.move_l_dn_absl(0, VEC2_LOG_BASE + 0x04u);
		tr.w16(0x4CDFu); tr.w16(0x0001u);     // MOVEM.L (A7)+, D0
		tr.w16(0x0257u); tr.w16(0x7FFFu);     // ANDI.W #$7FFF, (A7) (clear T1)
		tr.rte();
		h.load_code(tr);
		h.wr32(TEST_VBR + 0x24u, TRACE_HANDLER);
	}

	Asm68k cb(CODE_BASE);
	cb.movea_l_imm(0, TEST_VBR);
	cb.w16(0x4E7Bu); cb.w16(0x8801u); // MOVEC A0, VBR

	// 1) Trace boundary exception right after MOVEC D0, CACR
	cb.move_l_imm_dn(0, TEST_CACR);
	cb.move_w_imm_sr(0xA700u);        // T1=1 takes effect on next instruction (MOVEC)
	cb.w16(0x4E7Bu); cb.w16(0x0002u); // MOVEC D0, CACR
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 1u, 1, 0x3010u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, 0x2024u, 1, 0x3011u);
	cb.w16(0x4E7Au); cb.w16(0x1002u); // MOVEC CACR, D1
	cb.assert_dn_eq_u32(1, TEST_CACR, 0x3012u);

	// 2) Trace boundary exception right after MOVEC A0, USP
	cb.movea_l_imm(0, TEST_USP);
	cb.move_w_imm_sr(0xA700u);
	cb.w16(0x4E7Bu); cb.w16(0x8800u); // MOVEC A0, USP
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 2u, 1, 0x3020u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, 0x2024u, 1, 0x3021u);
	cb.w16(0x4E7Au); cb.w16(0x9800u); // MOVEC USP, A1
	cb.w16(0x2209u);                  // MOVE.L A1, D1
	cb.assert_dn_eq_u32(1, TEST_USP, 0x3022u);

	// 3) Trace boundary exception right after MOVEC D0, SFC
	cb.move_l_imm_dn(0, TEST_SFC);
	cb.move_w_imm_sr(0xA700u);
	cb.w16(0x4E7Bu); cb.w16(0x0000u); // MOVEC D0, SFC
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 3u, 1, 0x3030u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, 0x2024u, 1, 0x3031u);
	cb.w16(0x4E7Au); cb.w16(0x1000u); // MOVEC SFC, D1
	cb.assert_dn_eq_u32(1, TEST_SFC, 0x3032u);

	// 4) Trace boundary exception right after MOVEC D0, DFC
	cb.move_l_imm_dn(0, TEST_DFC);
	cb.move_w_imm_sr(0xA700u);
	cb.w16(0x4E7Bu); cb.w16(0x0001u); // MOVEC D0, DFC
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 4u, 1, 0x3040u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, 0x2024u, 1, 0x3041u);
	cb.w16(0x4E7Au); cb.w16(0x1001u); // MOVEC DFC, D1
	cb.assert_dn_eq_u32(1, TEST_DFC, 0x3042u);

	// Verify VBR remained intact
	cb.w16(0x4E7Au); cb.w16(0x1801u); // MOVEC VBR, D1
	cb.assert_dn_eq_u32(1, TEST_VBR, 0x3050u);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 3 MOVEC boundary exception with non-zero VBR\n");
		return false;
	}

	std::printf("PASS [part3-movec-vbr]: Trace boundary exceptions after MOVEC (CACR/USP/SFC/DFC) fetched from VBR+$24\n");
	return true;
}

// -----------------------------------------------------------------------------
// Part 4: Nested Format $B & Format $A RTE DF00 Fault & Replay
// -----------------------------------------------------------------------------
bool run_part4_nested_rte_df00_fault(FaultHarness &h) {
	h.clear_ram();

	constexpr uint32_t LOG_SLOT_STRIDE = 0x20u; // Per-fault log at VEC2_LOG_BASE + count * 0x20
	constexpr uint32_t PAGE33_VA       = 0x00021000u;
	constexpr uint32_t PAGE34_VA       = 0x00022000u;

	// Populate 2-level 4 KB-page tables (IS=8, PS=12, TIA=6, TIB=6 -> TC=$82C8_6600)
	h.wr32(MMU_TBL_SUPV_A + 0u * 4u,  MMU_TBL_SUPV_B | 0x2u);
	h.wr32(MMU_TBL_SUPV_A + 63u * 4u, MMU_TBL_SUPV_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_SUPV_B + p * 4u, (p << 12) | 0x1u);
	}
	h.wr32(MMU_TBL_SUPV_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_TBL_USER_A + 0u * 4u,  MMU_TBL_USER_B | 0x2u);
	h.wr32(MMU_TBL_USER_A + 63u * 4u, MMU_TBL_USER_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_USER_B + p * 4u, (p << 12) | 0x1u);
	}
	h.wr32(MMU_TBL_USER_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_SCRATCH + 0x00u, 0x20008507u); // TT0: $20xx_xxxx untranslated, CI=1, RWM=1, FC=*
	h.wr32(MMU_SCRATCH + 0x04u, 0x7FFF0002u); // SRP hi
	h.wr32(MMU_SCRATCH + 0x08u, MMU_TBL_SUPV_A);
	h.wr32(MMU_SCRATCH + 0x0Cu, 0x7FFF0002u); // CRP hi
	h.wr32(MMU_SCRATCH + 0x10u, MMU_TBL_USER_A);
	h.wr32(MMU_SCRATCH + 0x14u, 0x82C86600u); // TC

	// Vector 2 Bus Error handler at $0500:
	//   Invocation 1 (outer Format $B /BERR on Page 33): marks User Page 33 WP=1 so RTE DF00 faults
	//   Invocation 2 (inner DF00 WP=1 on Page 33): repairs User Page 33 WP=0 and returns via RTE
	//   Invocation 3 (outer Format $A /BERR on Page 34): marks User Page 34 WP=1 so RTE DF00 faults
	//   Invocation 4 (inner DF00 WP=1 on Page 34): repairs User Page 34 WP=0 and returns via RTE
	{
		Asm68k v2(0x0500u);
		v2.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
		v2.w16(0x48E7u); v2.w16(0xE080u); // MOVEM.L D0-D2/A0, -(A7) (16 bytes pushed)

		// Compute slot pointer A0 = VEC2_LOG_BASE + count * 0x20
		v2.move_l_absl_dn(VEC2_LOG_BASE + 0x00u, 0);
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x04u);
		v2.w16(0x2200u);                  // MOVE.L D0, D1 (save count in D1)
		v2.w16(0xE988u);                  // LSL.L #4, D0
		v2.w16(0xE388u);                  // LSL.L #1, D0
		v2.movea_l_imm(0, VEC2_LOG_BASE);
		v2.w16(0xD1C0u);                  // ADDA.L D0, A0

		// Log fmt_vec (16+6=22(A7)), ssw (16+10=26(A7)), fa (16+16=32(A7)), frame_sp (A7+16)
		v2.w16(0x342Fu); v2.w16(22u);
		v2.w16(0x0282u); v2.w32(0xFFFFu);
		v2.w16(0x2082u);                  // MOVE.L D2, (A0)
		v2.w16(0x342Fu); v2.w16(26u);
		v2.w16(0x0282u); v2.w32(0xFFFFu);
		v2.w16(0x2142u); v2.w16(4u);      // MOVE.L D2, 4(A0)
		v2.w16(0x242Fu); v2.w16(32u);
		v2.w16(0x2142u); v2.w16(8u);      // MOVE.L D2, 8(A0)
		v2.w16(0x240Fu);                  // MOVE.L A7, D2
		v2.w16(0x0682u); v2.w32(16u);     // ADDI.L #16, D2
		v2.w16(0x2142u); v2.w16(12u);     // MOVE.L D2, 12(A0)

		// Also mirror last fmt/fa into VEC2_LOG_BASE+$04/$0C for failure diagnostics
		v2.w16(0x2428u); v2.w16(0u);
		v2.move_l_dn_absl(2, VEC2_LOG_BASE + 0x04u);
		v2.w16(0x2428u); v2.w16(8u);
		v2.move_l_dn_absl(2, VEC2_LOG_BASE + 0x0Cu);

		// Case 1: set User Page 33 WP=1
		v2.cmp_l_imm_dn(1, 1u);
		size_t n1 = v2.bcc_w_patch(0x6u);
		v2.move_l_imm_absl(0x00021005u, MMU_TBL_USER_B + 33u * 4u);
		size_t d1 = v2.bcc_w_patch(0x0u);
		v2.patch_b16(n1, v2.pc());

		// Case 2: repair User Page 33 WP=0
		v2.cmp_l_imm_dn(1, 2u);
		size_t n2 = v2.bcc_w_patch(0x6u);
		v2.move_l_imm_absl(0x00021001u, MMU_TBL_USER_B + 33u * 4u);
		size_t d2 = v2.bcc_w_patch(0x0u);
		v2.patch_b16(n2, v2.pc());

		// Case 3: set User Page 34 WP=1
		v2.cmp_l_imm_dn(1, 3u);
		size_t n3 = v2.bcc_w_patch(0x6u);
		v2.move_l_imm_absl(0x00022005u, MMU_TBL_USER_B + 34u * 4u);
		size_t d3 = v2.bcc_w_patch(0x0u);
		v2.patch_b16(n3, v2.pc());

		// Case 4: repair User Page 34 WP=0
		v2.cmp_l_imm_dn(1, 4u);
		size_t n4 = v2.bcc_w_patch(0x6u);
		v2.move_l_imm_absl(0x00022001u, MMU_TBL_USER_B + 34u * 4u);
		size_t d4 = v2.bcc_w_patch(0x0u);
		v2.patch_b16(n4, v2.pc());

		// Unexpected re-entry guard (prevents looping if RTE fails)
		v2.move_l_imm_absl(DONE_FAIL | 0x40FFu, DONE_MAILBOX);
		v2.bra_w(-2);

		v2.patch_b16(d1, v2.pc());
		v2.patch_b16(d2, v2.pc());
		v2.patch_b16(d3, v2.pc());
		v2.patch_b16(d4, v2.pc());
		v2.pflusha();
		v2.w16(0x4CDFu); v2.w16(0x0107u); // MOVEM.L (A7)+, D0-D2/A0
		v2.rte();
		h.load_code(v2);
		h.wr32(2u * 4u, 0x0500u);
	}

	// TRAP #0 returns to Supervisor mode
	{
		Asm68k t0(0x0600u);
		t0.w16(0x0057u); t0.w16(0x2000u); // ORI.W #$2000, (A7)
		t0.rte();
		h.load_code(t0);
		h.wr32(32u * 4u, 0x0600u);
	}

	Asm68k cb(CODE_BASE);
	cb.movea_l_imm(0, USP_TOP);
	cb.w16(0x4E60u); // MOVE A0, USP

	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x00u, 0x0800u); // PMOVE TT0
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x04u, 0x4800u); // PMOVE SRP
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x0Cu, 0x4C00u); // PMOVE CRP
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x14u, 0x4000u); // PMOVE TC

	// 4a) Format $B outer /BERR on user-space MOVEM.L D0-D3, (A0) -> nested DF00 WP=1 fault
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(2u, INJ_ARM_REG);
	cb.move_l_imm_dn(0, 0x11223344u);
	cb.move_l_imm_dn(1, 0x55667788u);
	cb.move_l_imm_dn(2, 0x99AABBCCu);
	cb.move_l_imm_dn(3, 0xDDEEFF00u);
	cb.move_l_imm_dn(4, 0xA55A1234u);
	cb.move_l_imm_dn(5, 0x77778888u);
	cb.movea_l_imm(0, PAGE33_VA);
	cb.move_w_imm_sr(0x0000u);        // User mode (CRP)
	cb.w16(0x48D0u); cb.w16(0x000Fu); // MOVEM.L D0-D3, (A0)
	cb.w16(0x5285u);                  // ADDQ.L #1, D5
	cb.trap(0);

	cb.assert_dn_eq_u32(0, 0x11223344u, 0x4001u);
	cb.assert_dn_eq_u32(1, 0x55667788u, 0x4002u);
	cb.assert_dn_eq_u32(2, 0x99AABBCCu, 0x4003u);
	cb.assert_dn_eq_u32(3, 0xDDEEFF00u, 0x4004u);
	cb.assert_dn_eq_u32(4, 0xA55A1234u, 0x4005u);
	cb.assert_dn_eq_u32(5, 0x77778889u, 0x4006u);
	cb.w16(0x2C08u); // MOVE.L A0, D6
	cb.assert_dn_eq_u32(6, PAGE33_VA, 0x4007u);
	cb.w16(0x2C0Fu); // MOVE.L A7, D6
	cb.assert_dn_eq_u32(6, ISP_TOP, 0x4008u);

	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 2u, 6, 0x4010u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 1u * LOG_SLOT_STRIDE + 0u, 0xB008u, 6, 0x4011u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 1u * LOG_SLOT_STRIDE + 8u, PAGE33_VA + 4u, 6, 0x4012u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 1u * LOG_SLOT_STRIDE + 12u, ISP_TOP - 0x5Cu, 6, 0x4013u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 2u * LOG_SLOT_STRIDE + 0u, 0xB008u, 6, 0x4014u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 2u * LOG_SLOT_STRIDE + 8u, PAGE33_VA + 4u, 6, 0x4015u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 2u * LOG_SLOT_STRIDE + 12u, ISP_TOP - 0xB8u, 6, 0x4016u);
	// SSW check on both outer and inner frames: DF=1 ($0100), RW=0, FC=1 ($0001)
	cb.move_l_absl_dn(VEC2_LOG_BASE + 1u * LOG_SLOT_STRIDE + 4u, 6);
	cb.w16(0x0286u); cb.w32(0x01FFu);
	cb.assert_dn_eq_u32(6, 0x0101u, 0x4017u);
	cb.move_l_absl_dn(VEC2_LOG_BASE + 2u * LOG_SLOT_STRIDE + 4u, 6);
	cb.w16(0x0286u); cb.w32(0x01FFu);
	cb.assert_dn_eq_u32(6, 0x0101u, 0x4018u);

	cb.assert_mem_eq_u32(PAGE33_VA + 0x00u, 0x11223344u, 6, 0x4020u);
	cb.assert_mem_eq_u32(PAGE33_VA + 0x04u, 0x55667788u, 6, 0x4021u);
	cb.assert_mem_eq_u32(PAGE33_VA + 0x08u, 0x99AABBCCu, 6, 0x4022u);
	cb.assert_mem_eq_u32(PAGE33_VA + 0x0Cu, 0xDDEEFF00u, 6, 0x4023u);
	cb.assert_mem_eq_u32(MMU_TBL_USER_B + 33u * 4u, 0x00021019u, 6, 0x4024u); // U=1, M=1, WP=0

	// 4b) Format $A outer /BERR on user-space MOVE.L D4, (abs).L + NOP -> nested DF00 WP=1 fault
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(1u, INJ_ARM_REG);
	cb.move_l_imm_dn(4, 0xCAFEBABEu);
	cb.move_l_imm_dn(5, 0x13572468u);
	cb.move_w_imm_sr(0x0000u);        // User mode (CRP)
	cb.move_l_dn_absl(4, PAGE34_VA);
	cb.nop();
	cb.w16(0x5285u);                  // ADDQ.L #1, D5
	cb.trap(0);

	cb.assert_dn_eq_u32(4, 0xCAFEBABEu, 0x4030u);
	cb.assert_dn_eq_u32(5, 0x13572469u, 0x4031u);
	cb.w16(0x2C0Fu); // MOVE.L A7, D6
	cb.assert_dn_eq_u32(6, ISP_TOP, 0x4032u);

	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 4u, 6, 0x4040u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 3u * LOG_SLOT_STRIDE + 0u, 0xA008u, 6, 0x4041u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 3u * LOG_SLOT_STRIDE + 8u, PAGE34_VA, 6, 0x4042u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 3u * LOG_SLOT_STRIDE + 12u, ISP_TOP - 0x20u, 6, 0x4043u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 4u * LOG_SLOT_STRIDE + 0u, 0xB008u, 6, 0x4044u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 4u * LOG_SLOT_STRIDE + 8u, PAGE34_VA, 6, 0x4045u);
	cb.assert_mem_eq_u32(VEC2_LOG_BASE + 4u * LOG_SLOT_STRIDE + 12u, ISP_TOP - 0x7Cu, 6, 0x4046u);
	cb.move_l_absl_dn(VEC2_LOG_BASE + 3u * LOG_SLOT_STRIDE + 4u, 6);
	cb.w16(0x0286u); cb.w32(0x01FFu);
	cb.assert_dn_eq_u32(6, 0x0101u, 0x4047u);
	cb.move_l_absl_dn(VEC2_LOG_BASE + 4u * LOG_SLOT_STRIDE + 4u, 6);
	cb.w16(0x0286u); cb.w32(0x01FFu);
	cb.assert_dn_eq_u32(6, 0x0101u, 0x4048u);

	cb.assert_mem_eq_u32(PAGE34_VA, 0xCAFEBABEu, 6, 0x4050u);
	cb.assert_mem_eq_u32(MMU_TBL_USER_B + 34u * 4u, 0x00022019u, 6, 0x4051u); // U=1, M=1, WP=0

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 4 nested Format $B/$A RTE DF00 fault & replay test\n");
		return false;
	}

	std::printf("PASS [part4-nested-df00]: Nested Format $B & Format $A RTE DF00 PMMU WP=1 fault & replay verified\n");
	return true;
}

// -----------------------------------------------------------------------------
// Part 5: Slow-Memory Instruction Fetch + Data PMMU Walk + Delayed /BERR SSW=0x0155
// -----------------------------------------------------------------------------
bool run_part5_slow_ssw(FaultHarness &h) {
	h.clear_ram();

	constexpr uint32_t IO_FAULT_VA   = 0x00FF0000u;
	constexpr uint32_t IO_REPAIR_PA  = 0x00025000u;
	constexpr uint32_t TEST_SEQ_BASE = 0x00001404u;

	// 2-level 4 KB-page tables (IS=8, PS=12, TIA=6, TIB=6 -> TC=$82C8_6600)
	h.wr32(MMU_TBL_SUPV_A + 0u * 4u,  MMU_TBL_SUPV_B | 0x2u);
	h.wr32(MMU_TBL_SUPV_A + 63u * 4u, MMU_TBL_SUPV_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_SUPV_B + p * 4u, (p << 12) | 0x1u);
	}
	// I/O page 48 ($00FF_0000): CI=1, DT=1 -> initially unmapped in harness (/BERR)
	h.wr32(MMU_TBL_SUPV_IO + 48u * 4u, IO_FAULT_VA | 0x41u);
	// I/O page 63 ($00FF_F000): CI=1, DT=1 -> DONE_MAILBOX
	h.wr32(MMU_TBL_SUPV_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_TBL_USER_A + 0u * 4u,  MMU_TBL_USER_B | 0x2u);
	h.wr32(MMU_TBL_USER_A + 63u * 4u, MMU_TBL_USER_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_USER_B + p * 4u, (p << 12) | 0x1u);
	}
	h.wr32(MMU_TBL_USER_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_SCRATCH + 0x00u, 0x20008507u); // TT0: $20xx_xxxx untranslated, CI=1
	h.wr32(MMU_SCRATCH + 0x04u, 0x7FFF0002u); // SRP hi
	h.wr32(MMU_SCRATCH + 0x08u, MMU_TBL_SUPV_A);
	h.wr32(MMU_SCRATCH + 0x0Cu, 0x7FFF0002u); // CRP hi
	h.wr32(MMU_SCRATCH + 0x10u, MMU_TBL_USER_A);
	h.wr32(MMU_SCRATCH + 0x14u, 0x82C86600u); // TC

	// Repair target byte for RTE DF=1 rerun of MOVE.B (A1), D0
	h.wr32(IO_REPAIR_PA, 0x5A112233u);

	// Vector 2 Bus Error handler at $0500: logs fmt/ssw/fa, remaps page 48 -> IO_REPAIR_PA, PFLUSHA, RTE
	{
		Asm68k v2(0x0500u);
		v2.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
		v2.move_l_absl_dn(VEC2_LOG_BASE + 0x00u, 0);
		v2.cmp_l_imm_dn(0, 1u);
		size_t ok_cnt = v2.bcc_w_patch(0x7u); // BEQ
		v2.move_l_imm_absl(DONE_FAIL | 0x50FFu, DONE_MAILBOX);
		v2.bra_w(-2);
		v2.patch_b16(ok_cnt, v2.pc());

		v2.w16(0x48E7u); v2.w16(0x8080u); // MOVEM.L D0/A0, -(A7) (pushed 8 bytes)
		v2.w16(0x302Fu); v2.w16(14u);     // Format/Vector at 8+6 = 14(A7)
		v2.w16(0x0280u); v2.w32(0xFFFFu);
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x04u);
		v2.w16(0x302Fu); v2.w16(18u);     // SSW at 8+10 = 18(A7)
		v2.w16(0x0280u); v2.w32(0xFFFFu);
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x08u);
		v2.w16(0x202Fu); v2.w16(24u);     // FA at 8+16 = 24(A7)
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x0Cu);

		v2.move_l_imm_absl(IO_REPAIR_PA | 0x41u, MMU_TBL_SUPV_IO + 48u * 4u);
		v2.pflusha();
		v2.w16(0x4CDFu); v2.w16(0x0101u); // MOVEM.L (A7)+, D0/A0
		v2.rte();
		h.load_code(v2);
		h.wr32(2u * 4u, 0x0500u);
	}

	// Setup at CODE_BASE: enable 2-level PMMU, arm pw=16 on 0x...C and dw=8 /BERR, CACR=$2101, jump to TEST_SEQ_BASE
	{
		Asm68k cb(CODE_BASE);
		cb.pmove_absl_to_reg(MMU_SCRATCH + 0x00u, 0x0800u); // PMOVE TT0
		cb.pmove_absl_to_reg(MMU_SCRATCH + 0x04u, 0x4800u); // PMOVE SRP
		cb.pmove_absl_to_reg(MMU_SCRATCH + 0x0Cu, 0x4C00u); // PMOVE CRP
		cb.pmove_absl_to_reg(MMU_SCRATCH + 0x14u, 0x4000u); // PMOVE TC
		cb.pflusha();

		cb.move_l_imm_absl(TEST_SEQ_BASE + 8u, SLOW_IF_ADDR_REG); // 0x0000_140C (PC+2/PC+4 of MOVE.B)
		cb.move_l_imm_absl(0u, SLOW_IF_MASK_REG);
		cb.move_l_imm_absl(16u, SLOW_IF_WAIT_REG);
		cb.move_l_imm_absl(8u, BERR_DELAY_REG);

		cb.movea_l_imm(1, IO_FAULT_VA);
		cb.moveq(0, 0);
		cb.moveq(2, 0);
		cb.move_l_imm_dn(1, 0x00002109u); // Clear I-cache + EI=1, ED=1, DBE=1, IBE=0
		cb.w16(0x4E7Bu); cb.w16(0x1002u); // MOVEC D1, CACR
		cb.move_l_imm_dn(1, 0x00002101u); // CACR = $2101 (EI=1, IBE=0)
		cb.w16(0x4E7Bu); cb.w16(0x1002u); // MOVEC D1, CACR
		cb.jmp_absl(TEST_SEQ_BASE);
		h.load_code(cb);
	}

	// Test sequence at 0x0000_1404: prior WPB write keeps 0x140C IF_BUS_REQ queued until MOVE.B PMMU walk
	{
		Asm68k seq(TEST_SEQ_BASE);
		seq.nop();        // 0x1404: NOP
		seq.w16(0x42A7u); // 0x1406: CLR.L -(SP) (posts to WPB, holding off 0x140C IF_BUS_REQ)
		seq.w16(0x42A7u); // 0x1408: CLR.L -(SP)
		seq.w16(0x1011u); // 0x140A: MOVE.B (A1), D0  (triggers data PMMU walk + delayed /BERR)
		seq.w16(0x2E89u); // 0x140C: MOVE.L A1, (SP)  (PC+2)
		seq.w16(0x5202u); // 0x140E: ADDQ.B #1, D2    (PC+4)

		// Verify MOVE.B rerun, MOVE.L A1, (SP), ADDQ.B #1, D2, and stack pointer integrity
		seq.w16(0x0280u); seq.w32(0xFFu);
		seq.assert_dn_eq_u32(0, 0x0000005Au, 0x5001u);
		seq.w16(0x221Fu); // MOVE.L (SP)+, D1
		seq.assert_dn_eq_u32(1, IO_FAULT_VA, 0x5002u);
		seq.w16(0x588Fu); // ADDQ.L #4, A7 (pop 0x1406 CLR.L -(SP))
		seq.w16(0x0282u); seq.w32(0xFFu);
		seq.assert_dn_eq_u32(2, 0x00000001u, 0x5003u);
		seq.w16(0x2C0Fu); // MOVE.L A7, D6
		seq.assert_dn_eq_u32(6, ISP_TOP, 0x5004u);

		// Verify Vector 2 frame metadata: count=1, FA=IO_FAULT_VA, SSW=$0155 (RC=0, RB=0, FC=0, FB=0, DF=1, RW=1)
		seq.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, 1u, 6, 0x5010u);
		seq.assert_mem_eq_u32(VEC2_LOG_BASE + 0x0Cu, IO_FAULT_VA, 6, 0x5011u);
		seq.move_l_absl_dn(VEC2_LOG_BASE + 0x08u, 6);
		seq.w16(0x0286u); seq.w32(0xF1C0u);
		seq.assert_dn_eq_u32(6, 0x0140u, 0x5012u);
		seq.assert_mem_eq_u32(VEC2_LOG_BASE + 0x08u, 0x0155u, 6, 0x5013u);

		seq.finish_ok();
		h.load_code(seq);
	}

	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 5 slow-memory data-PMMU-walk + /BERR SSW=0x0155 test\n");
		return false;
	}

	std::printf("PASS [part5-slow-ssw]: Slow IF (pw=16) + data PMMU walk + delayed /BERR (dw=8) SSW=0x%04X verified\n",
		h.rd32(VEC2_LOG_BASE + 0x08u));
	return true;
}

// -----------------------------------------------------------------------------
// Part 6: Cross-256B / Cross-4KB-Page Unaligned Split (d_two_part) Torture Suite
// -----------------------------------------------------------------------------
bool run_part6_cross_page_unaligned(FaultHarness &h) {
	h.clear_ram();

	// 2-level 4 KB-page tables (IS=8, PS=12, TIA=6, TIB=6 -> TC=$82C8_6600)
	h.wr32(MMU_TBL_SUPV_A + 0u * 4u,  MMU_TBL_SUPV_B | 0x2u);
	h.wr32(MMU_TBL_SUPV_A + 63u * 4u, MMU_TBL_SUPV_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_SUPV_B + p * 4u, (p << 12) | 0x1u);
	}
	h.wr32(MMU_TBL_SUPV_B + 18u * 4u, 0x00022001u); // VA $12000 -> PA $22000 (non-contiguous; PA $12000 is decoy)
	h.wr32(MMU_TBL_SUPV_B + 19u * 4u, 0x00013005u); // VA $13000 -> PA $13000, WP=1
	h.wr32(MMU_TBL_SUPV_B + 20u * 4u, 0x00000000u); // VA $14000 -> DT=0 (demand-paged to PA $24000)
	h.wr32(MMU_TBL_SUPV_B + 22u * 4u, 0x00000000u); // VA $16000 -> DT=0 (demand-paged to PA $26000)
	h.wr32(MMU_TBL_SUPV_B + 26u * 4u, 0x0002A005u); // VA $1A000 -> PA $2A000, WP=1 (CAS.L P2)
	h.wr32(MMU_TBL_SUPV_B + 27u * 4u, 0x0002C001u); // VA $1B000 -> PA $2C000, CI=0
	h.wr32(MMU_TBL_SUPV_B + 28u * 4u, 0x0002D041u); // VA $1C000 -> PA $2D000, CI=1
	h.wr32(MMU_TBL_SUPV_B + 29u * 4u, 0x0002E041u); // VA $1D000 -> PA $2E000, CI=1
	h.wr32(MMU_TBL_SUPV_B + 30u * 4u, 0x0002F001u); // VA $1E000 -> PA $2F000, CI=0
	h.wr32(MMU_TBL_SUPV_B + 32u * 4u, 0x00020041u); // VA $20000 -> PA $20000, CI=1 (in inj_win)
	h.wr32(MMU_TBL_SUPV_B + 33u * 4u, 0x0001A041u); // VA $21000 -> PA $1A000, CI=1, M=0 (outside inj_win)
	h.wr32(MMU_TBL_SUPV_B + 34u * 4u, 0x00028041u); // VA $22000 -> PA $28000, CI=1 (/BERR P1)
	h.wr32(MMU_TBL_SUPV_B + 35u * 4u, 0x00029041u); // VA $23000 -> PA $29000, CI=1 (/BERR P2)
	h.wr32(MMU_TBL_SUPV_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_TBL_USER_A + 0u * 4u,  MMU_TBL_USER_B | 0x2u);
	h.wr32(MMU_TBL_USER_A + 63u * 4u, MMU_TBL_USER_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		h.wr32(MMU_TBL_USER_B + p * 4u, (p << 12) | 0x1u);
	}
	h.wr32(MMU_TBL_USER_IO + 63u * 4u, 0x00FFF041u);

	h.wr32(MMU_SCRATCH + 0x00u, 0x20008507u); // TT0: $20xx_xxxx untranslated, CI=1 (inj regs)
	h.wr32(MMU_SCRATCH + 0x04u, 0x7FFF0002u);
	h.wr32(MMU_SCRATCH + 0x08u, MMU_TBL_SUPV_A);
	h.wr32(MMU_SCRATCH + 0x0Cu, 0x7FFF0002u);
	h.wr32(MMU_SCRATCH + 0x10u, MMU_TBL_USER_A);
	h.wr32(MMU_SCRATCH + 0x14u, 0x82C86600u); // TC: E=1, SRE=1, PS=12 (4 KB)

	// Physical RAM fixtures
	h.wr32(0x00011FFCu, 0x00144081u); // Page 17 end
	h.wr32(0x00022000u, 0xBBEA0028u); // Page 18 start (PA $22000)
	h.wr32(0x00012000u, 0x0000DEADu); // Decoy contiguous PA $12000 (must remain untouched)
	h.wr32(0x00022FFCu, 0x11223344u); // Page 18 end
	h.wr32(0x00013000u, 0x99AABBCCu); // Page 19 start (WP=1)
	h.wr32(0x00013FFCu, 0xAABBCCDDu); // Page 19 end
	h.wr32(0x00024000u, 0x55667788u); // Page 20 target (PA $24000)
	h.wr32(0x00015FFCu, 0x10203040u); // Page 21 end
	h.wr32(0x00026000u, 0x50607080u); // Page 22 target (PA $26000)
	h.wr32(0x00019FFCu, 0x11112222u); // CAS.L P1 (PA $19FFC)
	h.wr32(0x0002A000u, 0x33334444u); // CAS.L P2 (PA $2A000, WP=1)
	h.wr32(0x0002CFFCu, 0x11223344u); // Mixed CI=0 P1
	h.wr32(0x0002D000u, 0x55667788u); // Mixed CI=1 P2
	h.wr32(0x0002EFFCu, 0x99AABBCCu); // Mixed CI=1 P1
	h.wr32(0x0002F000u, 0xDDEEFF00u); // Mixed CI=0 P2
	h.wr32(0x00020FFCu, 0x11223344u); // P2-walk test P1 (PA $20FFC)
	h.wr32(0x0001A000u, 0x55667788u); // P2-walk test P2 (PA $1A000)
	h.wr32(0x00028FFCu, 0x10203040u); // /BERR test P1 (PA $28FFC)
	h.wr32(0x00029000u, 0x50607080u); // /BERR test P2 (PA $29000)

	// Vector 2 handler at $0500: logs fmt/ssw/fa/dob, repairs WP/DT=0 pages if faulted, PFLUSHA, RTE
	{
		Asm68k v2(0x0500u);
		v2.addq_l_absl(1, VEC2_LOG_BASE + 0x00u);
		v2.w16(0x48E7u); v2.w16(0xC080u); // MOVEM.L D0-D1/A0, -(A7) (12 bytes pushed)
		v2.w16(0x322Fu); v2.w16(18u);     // Format/Vector at 12+6 = 18(A7)
		v2.w16(0x0281u); v2.w32(0xFFFFu);
		v2.move_l_dn_absl(1, VEC2_LOG_BASE + 0x04u);
		v2.w16(0x322Fu); v2.w16(22u);     // SSW at 12+10 = 22(A7)
		v2.w16(0x0281u); v2.w32(0xFFFFu);
		v2.move_l_dn_absl(1, VEC2_LOG_BASE + 0x08u);
		v2.w16(0x202Fu); v2.w16(28u);     // FA at 12+16 = 28(A7)
		v2.move_l_dn_absl(0, VEC2_LOG_BASE + 0x0Cu);
		v2.w16(0x222Fu); v2.w16(36u);     // DOB at 12+24 = 36(A7)
		v2.move_l_dn_absl(1, VEC2_LOG_BASE + 0x10u);

		v2.moveq(1, 12);
		v2.w16(0xE2A8u);                  // LSR.L D1, D0
		v2.w16(0x0280u); v2.w32(0x3Fu);

		auto on_page = [&](uint32_t pg, uint32_t new_desc, bool clear_wp) {
			v2.cmp_l_imm_dn(0, pg);
			size_t skip = v2.bcc_w_patch(0x6u);
			if (clear_wp) {
				v2.w16(0x02B9u); v2.w32(0xFFFFFFFBu); v2.w32(MMU_TBL_SUPV_B + pg * 4u);
			} else {
				v2.move_l_imm_absl(new_desc, MMU_TBL_SUPV_B + pg * 4u);
			}
			v2.patch_b16(skip, v2.pc());
		};
		on_page(19u, 0u, true);
		on_page(20u, 0x00024001u, false);
		on_page(22u, 0x00026001u, false);
		on_page(26u, 0u, true);

		v2.pflusha();
		v2.w16(0x4CDFu); v2.w16(0x0103u); // MOVEM.L (A7)+, D0-D1/A0
		v2.rte();
		h.load_code(v2);
		h.wr32(2u * 4u, 0x0500u);
	}

	Asm68k cb(CODE_BASE);
	auto assert_vec2 = [&](uint32_t cnt, uint16_t fmt, uint16_t ssw_lo9, uint32_t fa, uint32_t dob, uint32_t err) {
		cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x00u, cnt, 5, err + 0u);
		cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x04u, fmt, 5, err + 1u);
		cb.move_l_absl_dn(VEC2_LOG_BASE + 0x08u, 5);
		cb.w16(0x0285u); cb.w32(0x01FFu);
		cb.assert_dn_eq_u32(5, ssw_lo9, err + 2u);
		cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x0Cu, fa, 5, err + 3u);
		cb.assert_mem_eq_u32(VEC2_LOG_BASE + 0x10u, dob, 5, err + 4u);
	};

	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x00u, 0x0800u);
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x04u, 0x4800u);
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x0Cu, 0x4C00u);
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x14u, 0x4000u);
	cb.pflusha();
	cb.move_l_imm_dn(1, 0x00003111u); // Enable I$ & D$ + bursts + WA
	cb.w16(0x4E7Bu); cb.w16(0x1002u); // MOVEC D1, CACR

	// 6a) Cold unaligned MOVE.L ($0001_1FFE), D0 -> crosses 4 KB boundary 17 -> 18 (PA $11FFC / $22000)
	cb.move_l_absl_dn(0x00011FFEu, 0);
	cb.assert_dn_eq_u32(0, 0x4081BBEAu, 0x6001u);

	// 6b) Cached P1 unaligned reads across all 3 split offsets ($11FFD 3+1, $11FFE 2+2, $11FFF 1+3)
	cb.move_l_absl_dn(0x00011FFEu, 0);
	cb.assert_dn_eq_u32(0, 0x4081BBEAu, 0x6002u);
	cb.move_l_absl_dn(0x00011FFDu, 0);
	cb.assert_dn_eq_u32(0, 0x144081BBu, 0x6003u);
	cb.move_l_absl_dn(0x00011FFFu, 0);
	cb.assert_dn_eq_u32(0, 0x81BBEA00u, 0x6004u);

	// 6c) Cross-page unaligned MOVE.L writes & readbacks across all 3 split offsets (D$ enabled)
	cb.move_l_imm_dn(2, 0xCAFEBABEu);
	cb.move_l_dn_absl(2, 0x00011FFEu);
	cb.assert_mem_eq_u32(0x00011FFCu, 0x0014CAFEu, 3, 0x6005u);
	cb.assert_mem_eq_u32(0x00012000u, 0xBABE0028u, 4, 0x6006u);
	cb.assert_mem_eq_u32(0x00011FFEu, 0xCAFEBABEu, 4, 0x6007u);

	cb.move_l_imm_dn(2, 0x12345678u);
	cb.move_l_dn_absl(2, 0x00011FFDu);
	cb.assert_mem_eq_u32(0x00011FFCu, 0x00123456u, 3, 0x6008u);
	cb.assert_mem_eq_u32(0x00012000u, 0x78BE0028u, 4, 0x6009u);
	cb.assert_mem_eq_u32(0x00011FFDu, 0x12345678u, 4, 0x600Au);

	cb.move_l_imm_dn(2, 0xA1B2C3D4u);
	cb.move_l_dn_absl(2, 0x00011FFFu);
	cb.assert_mem_eq_u32(0x00011FFCu, 0x001234A1u, 3, 0x600Bu);
	cb.assert_mem_eq_u32(0x00012000u, 0xB2C3D428u, 4, 0x600Cu);
	cb.assert_mem_eq_u32(0x00011FFFu, 0xA1B2C3D4u, 4, 0x600Du);

	// 6d) Cross-page ATC miss + hardware PMMU table walk on Portion 2 (LA_p2 not in ATC, M=0 -> 1); P1 NOT re-executed
	cb.pflusha();
	cb.move_l_absl_dn(0x00020000u, 0); // Preload only Page 32 into ATC; Page 33 ($21000) stays out of ATC
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_absl_dn(0x00020FFEu, 0); // P1=$20FFE (inj_win=1), P2=$21000 -> PA $1A000 (outside inj_win)
	cb.assert_dn_eq_u32(0, 0x33445566u, 0x6010u);
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 1u, 5, 0x6011u);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 33u * 4u, 0x0001A049u, 5, 0x6012u); // U=1, M=0, CI=1

	cb.pflusha();
	cb.move_l_absl_dn(0x00020000u, 0); // Preload only Page 32 into ATC; Page 33 stays out of ATC
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_dn(2, 0xDEAD9988u);
	cb.move_l_dn_absl(2, 0x00020FFEu);
	cb.nop();
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 1u, 5, 0x6013u);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 33u * 4u, 0x0001A059u, 5, 0x6014u); // U=1, M=1, CI=1
	cb.assert_mem_eq_u32(0x00020FFCu, 0x1122DEADu, 5, 0x6015u);
	cb.assert_mem_eq_u32(0x00021000u, 0x99887788u, 5, 0x6016u);
	cb.assert_mem_eq_u32(0x00020FFEu, 0xDEAD9988u, 5, 0x6017u);

	// 6e) Cross-page DT=0 demand-page read/write & WP=1 write faults on Portion 2 + RTE DF01 rerun
	cb.move_l_absl_dn(0x00013FFEu, 0); // DT=0 read Page 19 -> Page 20
	cb.assert_dn_eq_u32(0, 0xCCDD5566u, 0x6020u);
	assert_vec2(1u, 0xB008u, 0x0165u, 0x00014000u, 0x00000000u, 0x6021u);

	cb.move_l_imm_dn(2, 0x12345678u);
	cb.move_l_dn_absl(2, 0x00012FFEu); // WP=1 write Page 18 -> Page 19 (p2=2B)
	cb.nop();
	assert_vec2(2u, 0xB008u, 0x0125u, 0x00013000u, 0x00005678u, 0x6030u);
	cb.assert_mem_eq_u32(0x00012FFEu, 0x12345678u, 5, 0x6036u);
	cb.assert_mem_eq_u32(MMU_TBL_SUPV_B + 19u * 4u, 0x00013019u, 5, 0x6037u); // U=1, M=1, WP=0

	cb.move_l_imm_dn(2, 0xF1E2D3C4u);
	cb.move_l_dn_absl(2, 0x00015FFFu); // DT=0 write Page 21 -> Page 22 (p1=1B, p2=3B)
	cb.nop();
	assert_vec2(3u, 0xB008u, 0x0135u, 0x00016000u, 0x00E2D3C4u, 0x6040u);
	cb.assert_mem_eq_u32(0x00015FFCu, 0x102030F1u, 5, 0x6046u);
	cb.assert_mem_eq_u32(0x00016000u, 0xE2D3C480u, 5, 0x6047u);
	cb.assert_mem_eq_u32(0x00015FFFu, 0xF1E2D3C4u, 5, 0x6048u);

	// 6f) Mixed CI=0 / CI=1 pages across boundary (D$ enabled)
	cb.move_l_absl_dn(0x0001BFFEu, 0); // Warm CI=0 Page 27 into D$; CI=1 Page 28 stays uncached
	cb.assert_dn_eq_u32(0, 0x33445566u, 0x6050u);
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_absl_dn(0x0001BFFEu, 0); // P1 hits D$ (0 bus), P2 CI=1 (1 bus)
	cb.assert_dn_eq_u32(0, 0x33445566u, 0x6051u);
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 1u, 5, 0x6052u);

	cb.move_l_absl_dn(0x0001E000u, 0); // Warm CI=0 Page 30 into D$
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_absl_dn(0x0001DFFEu, 0); // P1 CI=1 (1 bus), P2 hits D$ (0 bus)
	cb.assert_dn_eq_u32(0, 0xBBCCDDEEu, 0x6053u);
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 1u, 5, 0x6054u);

	cb.move_l_imm_dn(2, 0x778899AAu);
	cb.move_l_dn_absl(2, 0x0001BFFEu); // Write across CI=0 -> CI=1
	cb.assert_mem_eq_u32(0x0001BFFEu, 0x778899AAu, 5, 0x6055u);

	// 6g) CAS.L RMW across boundary (WP=1 RMW fault on P2 -> DF01 mismatch -> clean match)
	cb.movea_l_imm(0, 0x00019FFEu);
	cb.move_l_imm_dn(0, 0x99999999u);
	cb.move_l_imm_dn(1, 0x55556666u);
	cb.w16(0x0ED0u); cb.w16(static_cast<uint16_t>((1 << 6) | 0)); // CAS.L mismatch hits P2 WP=1 on RMW read
	assert_vec2(4u, 0xB008u, 0x01E5u, 0x0001A000u, 0x00000000u, 0x6060u); // DF=1, RM=1, RW=1, SIZ=10, FC=5
	cb.assert_dn_eq_u32(0, 0x22223333u, 0x6065u);
	cb.assert_mem_eq_u32(0x00019FFEu, 0x22223333u, 5, 0x6066u);

	cb.move_l_imm_dn(0, 0x22223333u);
	cb.move_l_imm_dn(1, 0x55556666u);
	cb.w16(0x0ED0u); cb.w16(static_cast<uint16_t>((1 << 6) | 0)); // CAS.L match across boundary
	cb.assert_mem_eq_u32(0x00019FFCu, 0x11115555u, 5, 0x6067u);
	cb.assert_mem_eq_u32(0x0001A000u, 0x66664444u, 5, 0x6068u);
	cb.assert_mem_eq_u32(0x00019FFEu, 0x55556666u, 5, 0x6069u);

	// 6h) External /BERR on Portion 1 vs Portion 2 (read & write, SSW/FA/DOB/DF01, P1 not re-executed)
	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(1u, INJ_ARM_REG);
	cb.move_l_absl_dn(0x00022FFEu, 0); // P1 /BERR read
	cb.assert_dn_eq_u32(0, 0x30405060u, 0x6070u);
	assert_vec2(5u, 0xB008u, 0x0145u, 0x00022FFEu, 0x00000000u, 0x6071u);
	cb.assert_mem_eq_u32(INJ_FADDR_REG, 0x00028FFEu, 5, 0x6077u);

	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(2u, INJ_ARM_REG);
	cb.move_l_absl_dn(0x00022FFEu, 0); // P2 /BERR read -> DF01 reruns ONLY P2
	cb.assert_dn_eq_u32(0, 0x30405060u, 0x6080u);
	assert_vec2(6u, 0xB008u, 0x0165u, 0x00023000u, 0x00000000u, 0x6081u);
	cb.assert_mem_eq_u32(INJ_FADDR_REG, 0x00029000u, 5, 0x6087u);
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 3u, 5, 0x6088u);

	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(1u, INJ_ARM_REG);
	cb.move_l_imm_dn(2, 0xABCD1234u);
	cb.move_l_dn_absl(2, 0x00022FFEu); // P1 /BERR write
	cb.nop();
	assert_vec2(7u, 0xB008u, 0x0105u, 0x00022FFEu, 0xABCD1234u, 0x6090u);
	cb.assert_mem_eq_u32(INJ_FADDR_REG, 0x00028FFEu, 5, 0x6096u);
	cb.assert_mem_eq_u32(0x00022FFEu, 0xABCD1234u, 5, 0x6097u);

	cb.move_l_imm_absl(0u, INJ_OCNT_REG);
	cb.move_l_imm_absl(2u, INJ_ARM_REG);
	cb.move_l_imm_dn(2, 0x5678EF01u);
	cb.move_l_dn_absl(2, 0x00022FFEu); // P2 /BERR write -> WPB Format $A, DF01 reruns ONLY P2
	cb.nop();
	assert_vec2(8u, 0xA008u, 0x0125u, 0x00023000u, 0x0000EF01u, 0x60A0u);
	cb.assert_mem_eq_u32(INJ_FADDR_REG, 0x00029000u, 5, 0x60A6u);
	cb.assert_mem_eq_u32(INJ_OCNT_REG, 3u, 5, 0x60A7u);
	cb.assert_mem_eq_u32(0x00022FFEu, 0x5678EF01u, 5, 0x60A8u);

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 6 cross-page unaligned test (PA12000=0x%08X cnt=%u fmt=0x%04X ssw=0x%04X fa=0x%08X dob=0x%08X)\n",
			h.rd32(0x00012000u), h.rd32(VEC2_LOG_BASE + 0x00u),
			h.rd32(VEC2_LOG_BASE + 0x04u), h.rd32(VEC2_LOG_BASE + 0x08u),
			h.rd32(VEC2_LOG_BASE + 0x0Cu), h.rd32(VEC2_LOG_BASE + 0x10u));
		return false;
	}
	if (h.rd32(0x00012000u) != 0x0000DEADu) {
		std::fprintf(stderr, "FAIL: Part 6 clobbered decoy PA $00012000 = 0x%08X (expected 0x0000DEAD)\n",
			h.rd32(0x00012000u));
		return false;
	}

	std::printf("PASS [part6-cross-page]: Cross-page unaligned R/W, D$/CI mix, P2 walk, DT=0/WP=1, CAS.L, and P1/P2 /BERR verified\n");
	return true;
}

bool run_part7_silicon_accuracy(FaultHarness &h) {
	h.clear_ram();

	// Set up 1-level CRP ($7FFF_0002, base $0001_8000), TC ($00C0_8840, E=0), TT0 match-all ($00FF_8777)
	h.wr32(MMU_SCRATCH + 0x00u, 0x00C08840u); // TC (E=0, 4K geometry)
	h.wr32(MMU_SCRATCH + 0x04u, 0x00FF8777u); // TT0 enabled, match-all
	h.wr32(MMU_SCRATCH + 0x08u, 0x7FFF0002u); // CRP limit $7FFF, DT=2
	h.wr32(MMU_SCRATCH + 0x0Cu, 0x00018000u); // CRP base $0001_8000
	h.wr32(MMU_SCRATCH + 0x10u, 0xFFFF0000u); // MMUSR all-ones write probe
	h.wr32(0x00018000u, 0x00000001u);         // ROOT[0] early-termination identity page

	Asm68k cb(CODE_BASE);
	cb.move_w_imm_sr(0x2700u);
	cb.moveq(5, 5);
	cb.w16(0x4E7Bu); cb.w16(0x5000u); // MOVEC D5, SFC
	cb.w16(0x4E7Bu); cb.w16(0x5001u); // MOVEC D5, DFC

	// 1) MMUSR writable-bit mask ($EE47 on real MC68030 silicon)
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x10u, 0x6000u);
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x20u);

	// 2) PTEST #0 vs PTEST #7 with match-all TT0 enabled:
	//    PTEST #0 returns MMUSR = $0040 (T=1); PTEST #7 walks table ignoring TT0 -> MMUSR = $0001 (T=0, N=1)
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x00u, 0x4000u); // TC
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x04u, 0x0800u); // TT0
	cb.pmove_absl_to_reg(MMU_SCRATCH + 0x08u, 0x4C00u); // CRP
	cb.pflusha();
	cb.movea_l_imm(0, 0x00001800u);
	cb.w16(0xF010u); cb.w16(0x8215u);                   // PTESTR #5,(A0),#0
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x24u);
	cb.w16(0xF010u); cb.w16(0x9E15u);                   // PTESTR #5,(A0),#7
	cb.pmove_mmusr_to_absl(MMU_SCRATCH + 0x28u);

	// 3) DIVU.W $FFFFFFFF / $0002 overflow starting from CCR=$04 (Z=1) -> CCR=$0A (N=1, Z=0, V=1, C=0)
	cb.move_l_imm_dn(0, 0xFFFFFFFFu);
	cb.move_l_imm_dn(1, 0x00000002u);
	cb.w16(0x44FCu); cb.w16(0x0004u);                   // MOVE #4, CCR
	cb.w16(0x80C1u);                                    // DIVU.W D1, D0
	cb.w16(0x42F9u); cb.w32(MMU_SCRATCH + 0x2Cu);       // MOVE CCR, (abs).L

	// 4) DIVS.W $0000FFFF / $FFFF (+65535 / -1) overflow -> CCR=$02 (N=0, Z=0, V=1, C=0)
	cb.move_l_imm_dn(0, 0x0000FFFFu);
	cb.move_l_imm_dn(1, 0x0000FFFFu);
	cb.w16(0x44FCu); cb.w16(0x0004u);                   // MOVE #4, CCR
	cb.w16(0x81C1u);                                    // DIVS.W D1, D0
	cb.w16(0x42F9u); cb.w32(MMU_SCRATCH + 0x30u);       // MOVE CCR, (abs).L

	// 5) MOVEM.L D4-D6/A0-A2,-(A1) stores initial A1 - 4 on MC68030
	cb.movea_l_imm(0, 0x00001800u);
	cb.movea_l_imm(1, 0x00001820u);
	cb.movea_l_imm(2, 0x00001810u);
	cb.w16(0x48E1u); cb.w16(0x0EE0u);                   // MOVEM.L D4-D6/A0-A2,-(A1)

	cb.finish_ok();
	h.load_code(cb);
	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 7 silicon accuracy execution failed\n");
		return false;
	}

	uint16_t mmusr_mask = static_cast<uint16_t>(h.rd32(MMU_SCRATCH + 0x20u) >> 16);
	uint16_t mmusr_pt0  = static_cast<uint16_t>(h.rd32(MMU_SCRATCH + 0x24u) >> 16);
	uint16_t mmusr_pt7  = static_cast<uint16_t>(h.rd32(MMU_SCRATCH + 0x28u) >> 16);
	uint16_t ccr_divu   = static_cast<uint16_t>((h.rd32(MMU_SCRATCH + 0x2Cu) >> 16) & 0xFFu);
	uint16_t ccr_divs   = static_cast<uint16_t>((h.rd32(MMU_SCRATCH + 0x30u) >> 16) & 0xFFu);
	uint32_t movem_a1   = h.rd32(0x00001818u);

	if (mmusr_mask != 0xEE47u || mmusr_pt0 != 0x0040u || mmusr_pt7 != 0x0001u ||
	    ccr_divu != 0x000Au || ccr_divs != 0x0002u || movem_a1 != 0x0000181Cu) {
		std::fprintf(stderr,
			"FAIL: Part 7 mismatch: mmusr_mask=0x%04X(exp EE47) pt0=0x%04X(exp 0040) "
			"pt7=0x%04X(exp 0001) divu_ccr=0x%02X(exp 0A) divs_ccr=0x%02X(exp 02) movem_a1=0x%08X(exp 0000181C)\n",
			mmusr_mask, mmusr_pt0, mmusr_pt7, ccr_divu, ccr_divs, movem_a1);
		return false;
	}

	std::printf("PASS [part7-silicon]: MMUSR $EE47, PTEST #0 ($0040) vs #7 ($0001) TT0, DIVU.W/DIVS.W ovf CCR, MOVEM -(An) verified\n");
	return true;
}

// -----------------------------------------------------------------------------
// Part 8: Exact 1..5-Byte Memory Bitfield Sizing Against Unmapped Guard Page
//         & Unmapped-Page PMOVE -> JMP Prefetch Pipe Preservation (LC II / IIe Card)
// -----------------------------------------------------------------------------
bool run_part8_bf_sizing_and_pmove_pipe(FaultHarness &h) {
	h.clear_ram();

	// 2-level 4 KB-page tables (IS=8, PS=12, TIA=6, TIB=6 -> TC=$82C8_6600):
	// Map pages 0..3 ($0000..$3FFF), page 8 ($8000..$8FFF), and stack pages 15..16 ($F000..$10FFF),
	// plus mailbox page 63 ($00FF_F000). Leave page 4 ($4000..$4FFF, where PMOVE+JMP lives!)
	// and page 9 ($9000..$9FFF, immediately after $8FFF!) UNMAPPED (DT=0)!
	h.wr32(MMU_TBL_SUPV_A + 0u * 4u,  MMU_TBL_SUPV_B | 0x2u);
	h.wr32(MMU_TBL_SUPV_A + 63u * 4u, MMU_TBL_SUPV_IO | 0x2u);
	for (uint32_t p = 0; p < 64u; p++) {
		bool map_it = (p <= 3u) || (p == 8u) || (p >= 15u && p <= 32u);
		h.wr32(MMU_TBL_SUPV_B + p * 4u, map_it ? ((p << 12) | 0x1u) : 0x00000000u);
	}
	h.wr32(MMU_TBL_SUPV_IO + 63u * 4u, 0x00FFF041u);

	// Any Vector 2 Bus Error fails immediately (proving neither PMOVE->JMP nor 1..5B BF touches unmapped pages)
	{
		Asm68k v2(0x0500u);
		v2.move_l_imm_absl(DONE_FAIL | 0x80FFu, DONE_MAILBOX);
		v2.bra_w(-2);
		h.load_code(v2);
		h.wr32(2u * 4u, 0x0500u);
	}

	h.wr32(0x00008000u, 0x7FFF0002u); // SRP hi
	h.wr32(0x00008004u, MMU_TBL_SUPV_A);
	h.wr32(0x00008008u, 0x7FFF0002u); // CRP hi
	h.wr32(0x0000800Cu, MMU_TBL_SUPV_A);
	h.wr32(0x00008010u, 0x82C86600u); // TC (E=1, SRE=1, PS=4KB, IS=8, TIA=6, TIB=6)

	// Entry at $1000 (MMU initially OFF): load SRP/CRP, set A0=$8010 (&TC), A1=$2000, jump to $4000
	{
		Asm68k pre(CODE_BASE);
		pre.pmove_absl_to_reg(0x00008000u, 0x4800u); // PMOVE SRP
		pre.pmove_absl_to_reg(0x00008008u, 0x4C00u); // PMOVE CRP
		pre.movea_l_imm(0, 0x00008010u);
		pre.movea_l_imm(1, 0x00002000u);
		pre.jmp_absl(0x00004000u);
		h.load_code(pre);
	}

	// Unmapped bootstrap page $4000: PMOVE (A0), TC immediately followed by 2-word JMP (0,A1) in Stage C & Stage B!
	{
		Asm68k boot(0x00004000u);
		boot.w16(0xF010u); boot.w16(0x4000u); // PMOVE (A0), TC (enables MMU where $4000 is DT=0!)
		boot.w16(0x4EE9u); boot.w16(0x0000u); // JMP (0,A1) -> both words already in Stage C & B pipe, must NOT refetch!
		h.load_code(boot);
	}

	// Target at $2000 (mapped): run 1B, 2B, 3B, 4B, and 5B bitfield R/W right up against unmapped $9000!
	{
		Asm68k cb(0x00002000u);
		cb.movea_l_imm(4, 0x00008FF2u); // A4 = $8FF2 -> ($D,A4)=$8FFF, ($C,A4)=$8FFE, ($B,A4)=$8FFD, ($A,A4)=$8FFC, ($9,A4)=$8FFB

		// 1-byte: BFINS D0, ($D,A4){6:2} (IIe card driver pattern!) & BFEXTU ($D,A4){6:2}, D1
		cb.move_l_imm_absl(0x112233C0u, 0x00008FFCu);
		cb.moveq(0, 3);
		cb.w16(0xEFECu); cb.w16(0x0182u); cb.w16(0x000Du); // BFINS D0, ($D,A4){6:2}
		cb.w16(0xE9ECu); cb.w16(0x1182u); cb.w16(0x000Du); // BFEXTU ($D,A4){6:2}, D1
		cb.assert_dn_eq_u32(1, 0x00000003u, 0x8001u);
		cb.assert_mem_eq_u32(0x00008FFCu, 0x112233C3u, 6, 0x8002u);

		// 2-byte: BFINS D0, ($C,A4){7:2} ($8FFE..$8FFF) & BFEXTU ($C,A4){7:2}, D2
		cb.move_l_imm_absl(0x11223240u, 0x00008FFCu);
		cb.moveq(0, 3);
		cb.w16(0xEFECu); cb.w16(0x01C2u); cb.w16(0x000Cu); // BFINS D0, ($C,A4){7:2}
		cb.w16(0xE9ECu); cb.w16(0x21C2u); cb.w16(0x000Cu); // BFEXTU ($C,A4){7:2}, D2
		cb.assert_dn_eq_u32(2, 0x00000003u, 0x8003u);
		cb.assert_mem_eq_u32(0x00008FFCu, 0x112233C0u, 6, 0x8004u);

		// 3-byte: BFINS D0, ($B,A4){7:10} ($8FFD..$8FFF) & BFEXTU ($B,A4){7:10}, D3
		cb.move_l_imm_absl(0x11000000u, 0x00008FFCu);
		cb.move_l_imm_dn(0, 0x000003FFu);
		cb.w16(0xEFECu); cb.w16(0x01CAu); cb.w16(0x000Bu); // BFINS D0, ($B,A4){7:10}
		cb.w16(0xE9ECu); cb.w16(0x31CAu); cb.w16(0x000Bu); // BFEXTU ($B,A4){7:10}, D3
		cb.assert_dn_eq_u32(3, 0x000003FFu, 0x8005u);
		cb.assert_mem_eq_u32(0x00008FFCu, 0x1101FF80u, 6, 0x8006u);

		// 4-byte: BFINS D0, ($A,A4){0:32} ($8FFC..$8FFF)
		cb.move_l_imm_dn(0, 0xCAFEBABEu);
		cb.w16(0xEFECu); cb.w16(0x0000u); cb.w16(0x000Au); // BFINS D0, ($A,A4){0:32}
		cb.assert_mem_eq_u32(0x00008FFCu, 0xCAFEBABEu, 6, 0x8007u);

		// 5-byte: BFINS D0, ($9,A4){4:32} ($8FFB..$8FFF) & BFEXTU ($9,A4){4:32}, D5
		cb.move_l_imm_absl(0xAA5512A0u, 0x00008FF8u);
		cb.move_l_imm_absl(0x0000000Fu, 0x00008FFCu);
		cb.move_l_imm_dn(0, 0x12345678u);
		cb.w16(0xEFECu); cb.w16(0x0100u); cb.w16(0x0009u); // BFINS D0, ($9,A4){4:32}
		cb.w16(0xE9ECu); cb.w16(0x5100u); cb.w16(0x0009u); // BFEXTU ($9,A4){4:32}, D5
		cb.assert_dn_eq_u32(5, 0x12345678u, 0x8008u);
		cb.assert_mem_eq_u32(0x00008FF8u, 0xAA5512A1u, 6, 0x8009u);
		cb.assert_mem_eq_u32(0x00008FFCu, 0x2345678Fu, 6, 0x800Au);

		cb.finish_ok();
		h.load_code(cb);
	}

	h.reset_cpu(CODE_BASE);
	if (!h.run_until_done()) {
		std::fprintf(stderr, "FAIL: Part 8 exact 1..5B bitfield sizing & PMOVE->JMP pipe test\n");
		return false;
	}

	std::printf("PASS [part8-bf-pmove]: Exact 1..5B BF memory sizing against unmapped guard page & PMOVE->JMP pipe preserved\n");
	return true;
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	FaultHarness h;
	if (!run_part1_berr_sweep_clean(h)) return 1;
	if (!run_part2_pmmu_demand_paging(h)) return 1;
	if (!run_part3_movec_vbr_trace(h)) return 1;
	if (!run_part4_nested_rte_df00_fault(h)) return 1;
	if (!run_part5_slow_ssw(h)) return 1;
	if (!run_part6_cross_page_unaligned(h)) return 1;
	if (!run_part7_silicon_accuracy(h)) return 1;
	if (!run_part8_bf_sizing_and_pmove_pipe(h)) return 1;

	std::printf("\nPASS [cpu_fault_adv]: All Format $A/$B /BERR & PMMU RTE torture tests passed\n");
	return 0;
}
