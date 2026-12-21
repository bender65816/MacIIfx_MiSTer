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

// Fault injector registers ($2000_0000..$2000_001F)
constexpr uint32_t INJ_ARM_REG   = 0x20000000u;
constexpr uint32_t INJ_MODE_REG  = 0x20000004u;
constexpr uint32_t INJ_FCNT_REG  = 0x20000008u;
constexpr uint32_t INJ_OCNT_REG  = 0x2000000Cu;
constexpr uint32_t INJ_FADDR_REG = 0x20000010u;
constexpr uint32_t INJ_FINFO_REG = 0x20000014u;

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

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	FaultHarness h;
	if (!run_part1_berr_sweep_clean(h)) return 1;
	if (!run_part2_pmmu_demand_paging(h)) return 1;

	std::printf("\nPASS [cpu_fault_adv]: All Format $A/$B /BERR & PMMU RTE torture tests passed\n");
	return 0;
}
