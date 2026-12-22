// Differential lockstep & ISA self-check generator/runner for MC68030.
// Reference: Motorola MC68030UM/AD and M68000PM/AD.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "Vtb_cpu_lockstep.h"
#include "verilated.h"

namespace {

constexpr uint32_t RAM_BYTES     = 128u * 1024u;
constexpr uint32_t RAM_WORDS     = RAM_BYTES / 4u;
constexpr uint32_t DONE_MAILBOX  = 0x00FFFFF0u;
constexpr uint32_t CHKPT_MAILBOX = 0x00FFFFF4u;
constexpr uint32_t IRQ_CTRL_REG  = 0x00FFFFF8u;
constexpr uint32_t DONE_OK       = 0xCAFE0001u;
constexpr uint32_t DONE_FAIL     = 0xDEAD0000u;

// Memory map windows inside 128 KB RAM (all alias the same physical 128 KB):
//   $0000_0000..$0001_FFFF : 32-bit DSACK
//   $0010_0000..$0011_FFFF : 16-bit DSACK
//   $0020_0000..$0021_FFFF : 8-bit DSACK
//   $0030_0000..$0031_FFFF : 2-clock STERM + CBACK burst
constexpr uint32_t WIN_32  = 0x00000000u;
constexpr uint32_t WIN_16  = 0x00100000u;
constexpr uint32_t WIN_8   = 0x00200000u;
constexpr uint32_t WIN_SYN = 0x00300000u;

// Fixed data scratch & stack layout inside 128 KB RAM:
//   $0000_0000..$0000_03FF : Exception vector table (256 x 4B)
//   $0000_0400..$0000_0FFF : Exception handlers & status counters ($0E00..$0EFF)
//   $0000_1000..$0000_7FFF : Test program code
//   $0000_8000..$0000_DFFF : Read/write scratch data region
//   $0000_E000..$0000_EFFF : User Stack (USP top = $E800)
//   $0000_F000..$0000_FFFF : Master Stack (MSP top = $F800), Interrupt Stack (ISP top = $10000)
//   $0001_0000..$0001_FFFF : Extended scratch / fuzzer operand sandbox ($0001_0000..$0001_7FFF)

constexpr uint32_t EXC_STATUS_BASE = 0x00000E00u;
constexpr uint32_t CODE_BASE       = 0x00001000u;
constexpr uint32_t SCRATCH_BASE    = 0x00008000u;
constexpr uint32_t FUZZ_DATA_BASE  = 0x00010000u;
constexpr uint32_t USP_TOP         = 0x0000E800u;
constexpr uint32_t MSP_TOP         = 0x0000F800u;
constexpr uint32_t ISP_TOP         = 0x00010000u;

struct RetireRec {
	uint32_t pc;
	uint16_t ir;
	uint16_t sr;
	uint32_t regs[18]; // 0..7=D0..D7, 8..14=A0..A6, 15=USP, 16=ISP, 17=MSP
};

const char *reg_name(int i) {
	static const char *names[18] = {
		"D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7",
		"A0", "A1", "A2", "A3", "A4", "A5", "A6",
		"USP", "ISP", "MSP"
	};
	return (i >= 0 && i < 18) ? names[i] : "?";
}

uint32_t crc32_step(uint32_t crc, uint32_t w) {
	crc ^= w;
	for (int i = 0; i < 32; i++) {
		crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
	}
	return crc;
}

class Asm68k {
public:
	uint32_t base;
	std::vector<uint8_t> bytes;
	uint32_t fail_pc = 0;

	explicit Asm68k(uint32_t b = CODE_BASE) : base(b) {}
	uint32_t pc() const { return base + static_cast<uint32_t>(bytes.size()); }

	void w8(uint8_t v) { bytes.push_back(v); }
	void w16(uint16_t v) {
		bytes.push_back(static_cast<uint8_t>(v >> 8));
		bytes.push_back(static_cast<uint8_t>(v & 0xFF));
	}
	void w32(uint32_t v) {
		w16(static_cast<uint16_t>(v >> 16));
		w16(static_cast<uint16_t>(v & 0xFFFF));
	}

	static uint16_t ea_dn(int r)   { return static_cast<uint16_t>(0x00 | (r & 7)); }
	static uint16_t ea_an(int r)   { return static_cast<uint16_t>(0x08 | (r & 7)); }
	static uint16_t ea_ind(int r)  { return static_cast<uint16_t>(0x10 | (r & 7)); }
	static uint16_t ea_pi(int r)   { return static_cast<uint16_t>(0x18 | (r & 7)); }
	static uint16_t ea_pd(int r)   { return static_cast<uint16_t>(0x20 | (r & 7)); }
	static uint16_t ea_d16(int r)  { return static_cast<uint16_t>(0x28 | (r & 7)); }
	static uint16_t ea_idx(int r)  { return static_cast<uint16_t>(0x30 | (r & 7)); }
	static uint16_t ea_absw()      { return 0x38; }
	static uint16_t ea_absl()      { return 0x39; }
	static uint16_t ea_pcd()       { return 0x3A; }
	static uint16_t ea_pci()       { return 0x3B; }
	static uint16_t ea_imm()       { return 0x3C; }

	// Brief index extension word (MC68030UM Figure 2-1)
	static uint16_t ext_brief(bool is_an, int xn, bool is_long, int scale_log2, int8_t d8) {
		return static_cast<uint16_t>(
			((is_an ? 1 : 0) << 15) | ((xn & 7) << 12) | ((is_long ? 1 : 0) << 11) |
			((scale_log2 & 3) << 9) | static_cast<uint8_t>(d8));
	}

	// Full extension word (MC68030UM Figure 2-2)
	static uint16_t ext_full(bool is_an, int xn, bool is_long, int scale_log2,
	                         bool bs, bool is, int bd_sz, int iis) {
		return static_cast<uint16_t>(
			((is_an ? 1 : 0) << 15) | ((xn & 7) << 12) | ((is_long ? 1 : 0) << 11) |
			((scale_log2 & 3) << 9) | (1 << 8) | ((bs ? 1 : 0) << 7) |
			((is ? 1 : 0) << 6) | ((bd_sz & 3) << 4) | (iis & 7));
	}

	void nop() { w16(0x4E71); }
	void rts() { w16(0x4E75); }
	void rte() { w16(0x4E73); }
	void rtr() { w16(0x4E77); }
	void rtd(int16_t disp) { w16(0x4E74); w16(static_cast<uint16_t>(disp)); }
	void stop(uint16_t sr_val) { w16(0x4E72); w16(sr_val); }
	void trap(int n) { w16(static_cast<uint16_t>(0x4E40 | (n & 15))); }
	void trapv() { w16(0x4E76); }
	void illegal() { w16(0x4AFC); }

	void moveq(int dn, int8_t imm) {
		w16(static_cast<uint16_t>(0x7000 | ((dn & 7) << 9) | static_cast<uint8_t>(imm)));
	}
	void move_b_imm_dn(int dn, uint8_t imm) {
		w16(static_cast<uint16_t>(0x103C | ((dn & 7) << 9)));
		w16(imm);
	}
	void move_w_imm_dn(int dn, uint16_t imm) {
		w16(static_cast<uint16_t>(0x303C | ((dn & 7) << 9)));
		w16(imm);
	}
	void move_l_imm_dn(int dn, uint32_t imm) {
		w16(static_cast<uint16_t>(0x203C | ((dn & 7) << 9)));
		w32(imm);
	}
	void movea_l_imm(int an, uint32_t imm) {
		w16(static_cast<uint16_t>(0x207C | ((an & 7) << 9)));
		w32(imm);
	}
	void move_l_imm_absl(uint32_t imm, uint32_t addr) {
		w16(0x23FC);
		w32(imm);
		w32(addr);
	}
	void move_w_imm_absl(uint16_t imm, uint32_t addr) {
		w16(0x33FC);
		w16(imm);
		w32(addr);
	}
	void move_b_imm_absl(uint8_t imm, uint32_t addr) {
		w16(0x13FC);
		w16(imm);
		w32(addr);
	}
	void move_l_dn_absl(int dn, uint32_t addr) {
		w16(static_cast<uint16_t>(0x23C0 | (dn & 7)));
		w32(addr);
	}
	void move_l_absl_dn(uint32_t addr, int dn) {
		w16(static_cast<uint16_t>(0x2039 | ((dn & 7) << 9)));
		w32(addr);
	}
	void move_w_imm_sr(uint16_t sr) { w16(0x46FC); w16(sr); }
	void move_w_imm_ccr(uint8_t ccr) { w16(0x44FC); w16(ccr); }
	void move_sr_dn(int dn) { w16(static_cast<uint16_t>(0x40C0 | (dn & 7))); }
	void move_ccr_dn(int dn) { w16(static_cast<uint16_t>(0x42C0 | (dn & 7))); }
	void move_usp_an(int an) { w16(static_cast<uint16_t>(0x4E68 | (an & 7))); }
	void move_an_usp(int an) { w16(static_cast<uint16_t>(0x4E60 | (an & 7))); }

	void movec_to_rc(bool is_an, int rn, uint16_t rc) {
		w16(0x4E7B);
		w16(static_cast<uint16_t>(((is_an ? 1 : 0) << 15) | ((rn & 7) << 12) | (rc & 0xFFF)));
	}
	void movec_from_rc(uint16_t rc, bool is_an, int rn) {
		w16(0x4E7A);
		w16(static_cast<uint16_t>(((is_an ? 1 : 0) << 15) | ((rn & 7) << 12) | (rc & 0xFFF)));
	}

	void addq_l_absl(int imm1_8, uint32_t addr) {
		w16(static_cast<uint16_t>(0x50B9 | ((imm1_8 & 7) << 9)));
		w32(addr);
	}
	void cmp_l_imm_dn(int dn, uint32_t imm) {
		w16(static_cast<uint16_t>(0x0C80 | (dn & 7)));
		w32(imm);
	}
	void cmp_w_imm_dn(int dn, uint16_t imm) {
		w16(static_cast<uint16_t>(0x0C40 | (dn & 7)));
		w16(imm);
	}
	void cmp_b_imm_dn(int dn, uint8_t imm) {
		w16(static_cast<uint16_t>(0x0C00 | (dn & 7)));
		w16(imm);
	}
	void cmp_l_absl_dn(uint32_t addr, int dn) {
		w16(static_cast<uint16_t>(0xB0B9 | ((dn & 7) << 9)));
		w32(addr);
	}

	// Branches & jump
	void bcc_w(uint8_t cc, int16_t disp16) {
		w16(static_cast<uint16_t>(0x6000 | ((cc & 0xF) << 8)));
		w16(static_cast<uint16_t>(disp16));
	}
	void bcc_l(uint8_t cc, int32_t disp32) {
		w16(static_cast<uint16_t>(0x60FF | ((cc & 0xF) << 8)));
		w32(static_cast<uint32_t>(disp32));
	}
	void bra_w(int16_t disp16) { bcc_w(0x0, disp16); }
	void beq_w(int16_t disp16) { bcc_w(0x7, disp16); }
	void bne_w(int16_t disp16) { bcc_w(0x6, disp16); }
	void jmp_absl(uint32_t addr) { w16(0x4EF9); w32(addr); }
	void jsr_absl(uint32_t addr) { w16(0x4EB9); w32(addr); }

	// Patchable 16-bit branch displacement helper (base = branch_opcode_pc + 2)
	size_t bcc_w_patch(uint8_t cc) {
		w16(static_cast<uint16_t>(0x6000 | ((cc & 0xF) << 8)));
		size_t disp_off = bytes.size();
		w16(0);
		return disp_off;
	}
	void patch_b16(size_t disp_off, uint32_t target_pc) {
		int32_t disp = static_cast<int32_t>(target_pc) - static_cast<int32_t>(base + disp_off);
		bytes[disp_off]     = static_cast<uint8_t>((disp >> 8) & 0xFF);
		bytes[disp_off + 1] = static_cast<uint8_t>(disp & 0xFF);
	}

	void assert_dn_eq_u32(int dn, uint32_t expected, uint32_t err_tag) {
		cmp_l_imm_dn(dn, expected);
		size_t skip = bcc_w_patch(0x7u); // BEQ.W
		move_l_imm_absl(DONE_FAIL | (err_tag & 0xFFFFu), DONE_MAILBOX);
		bra_w(-2);
		patch_b16(skip, pc());
	}

	void assert_mem_eq_u32(uint32_t addr, uint32_t expected, int tmp_dn, uint32_t err_tag) {
		move_l_absl_dn(addr, tmp_dn);
		assert_dn_eq_u32(tmp_dn, expected, err_tag);
	}

	void assert_ccr_eq(uint8_t mask, uint8_t expected, int tmp_dn, uint32_t err_tag) {
		move_ccr_dn(tmp_dn);
		// ANDI.W #mask, Dn
		w16(static_cast<uint16_t>(0x0240 | (tmp_dn & 7)));
		w16(mask);
		cmp_w_imm_dn(tmp_dn, expected);
		size_t skip = bcc_w_patch(0x7u); // BEQ.W
		move_l_imm_absl(DONE_FAIL | (err_tag & 0xFFFFu), DONE_MAILBOX);
		bra_w(-2);
		patch_b16(skip, pc());
	}

	void checkpoint(uint32_t tag) {
		move_l_imm_absl(tag, CHKPT_MAILBOX);
	}

	void finish_ok() {
		move_l_imm_absl(DONE_OK, DONE_MAILBOX);
		bra_w(-2);
	}
};

struct CpuSideState {
	std::deque<RetireRec> q;
	std::vector<RetireRec> hist;
	uint64_t retired_count = 0;
	bool prev_done = false;
	bool prev_chkpt = false;
};

class LockstepHarness {
public:
	Vtb_cpu_lockstep *top;
	uint64_t ticks = 0;
	CpuSideState dut_s;
	CpuSideState ref_s;
	uint64_t compared_insts = 0;
	uint64_t checkpoints = 0;
	bool verbose = false;

	LockstepHarness() {
		top = new Vtb_cpu_lockstep;
		top->clk_80 = 0;
		top->clk_40 = 0;
		top->reset = 1;
		top->mem_ext_we = 0;
		top->mem_ext_addr = 0;
		top->mem_ext_wdata = 0;
		top->eval();
	}

	~LockstepHarness() { delete top; }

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

	uint32_t rd32_dut(uint32_t addr) {
		top->mem_ext_we = 0;
		top->mem_ext_addr = (addr >> 2) & 0x7FFFu;
		top->eval();
		return top->mem_ext_rdata_dut;
	}

	uint32_t rd32_ref(uint32_t addr) {
		top->mem_ext_we = 0;
		top->mem_ext_addr = (addr >> 2) & 0x7FFFu;
		top->eval();
		return top->mem_ext_rdata_ref;
	}

	void clear_ram() {
		top->reset = 1;
		for (uint32_t a = 0; a < RAM_BYTES; a += 4) {
			wr32(a, 0);
		}
	}

	void load_bytes(uint32_t addr, const std::vector<uint8_t> &bytes) {
		std::vector<uint8_t> padded = bytes;
		while ((padded.size() % 4u) != 0u) padded.push_back(0);
		for (size_t i = 0; i < padded.size(); i += 4) {
			uint32_t w = (static_cast<uint32_t>(padded[i]) << 24) |
			             (static_cast<uint32_t>(padded[i + 1]) << 16) |
			             (static_cast<uint32_t>(padded[i + 2]) << 8) |
			             static_cast<uint32_t>(padded[i + 3]);
			wr32(addr + static_cast<uint32_t>(i), w);
		}
	}

	static RetireRec extract_rec(uint32_t pc, uint16_t ir, uint16_t sr, const VlWide<18> &wide) {
		RetireRec r;
		r.pc = pc;
		r.ir = ir;
		r.sr = sr;
		for (int i = 0; i < 18; i++) {
			r.regs[i] = wide[i];
		}
		return r;
	}

	void reset_cpu(uint32_t entry_pc = CODE_BASE, uint32_t init_isp = ISP_TOP) {
		wr32(0u, init_isp);
		wr32(4u, entry_pc);
		dut_s = CpuSideState{};
		ref_s = CpuSideState{};
		top->reset = 1;
		for (int i = 0; i < 20; i++) step_clk40();
		top->reset = 0;
	}

	bool compare_head() {
		while (!dut_s.q.empty() && !ref_s.q.empty()) {
			const RetireRec &d = dut_s.q.front();
			const RetireRec &r = ref_s.q.front();
			bool ok = (d.pc == r.pc) && (d.ir == r.ir) && (d.sr == r.sr);
			for (int i = 0; i < 18 && ok; i++) {
				if (d.regs[i] != r.regs[i]) ok = false;
			}
			if (!ok) {
				std::fprintf(stderr,
					"LOCKSTEP MISMATCH at inst #%llu:\n"
					"  DUT: PC=%08X IR=%04X SR=%04X\n"
					"  REF: PC=%08X IR=%04X SR=%04X\n",
					static_cast<unsigned long long>(compared_insts),
					d.pc, d.ir, d.sr, r.pc, r.ir, r.sr);
				for (int i = 0; i < 18; i++) {
					if (d.regs[i] != r.regs[i]) {
						std::fprintf(stderr, "  %-3s: DUT=%08X REF=%08X\n",
							reg_name(i), d.regs[i], r.regs[i]);
					}
				}
				return false;
			}
			dut_s.hist.push_back(d);
			if (dut_s.hist.size() > 16) dut_s.hist.erase(dut_s.hist.begin());
			dut_s.q.pop_front();
			ref_s.q.pop_front();
			compared_insts++;
		}
		return true;
	}

	bool run_until_done(uint64_t max_cycles = 200000000ull) {
		for (uint64_t c = 0; c < max_cycles; c++) {
			step_clk40();

			if (top->dut_retire_valid) {
				dut_s.q.push_back(extract_rec(
					top->dut_retire_pc, top->dut_retire_ir,
					top->dut_retire_sr, top->dut_retire_regs));
				dut_s.retired_count++;
			}
			if (top->ref_retire_valid) {
				ref_s.q.push_back(extract_rec(
					top->ref_retire_pc, top->ref_retire_ir,
					top->ref_retire_sr, top->ref_retire_regs));
				ref_s.retired_count++;
			}

			if (!compare_head()) return false;

			if (top->dut_chkpt_flag && !dut_s.prev_chkpt) {
				checkpoints++;
				if (verbose) {
					std::printf("  [chkpt] DUT tag=0x%08X insts=%llu\n",
						top->dut_chkpt_code,
						static_cast<unsigned long long>(compared_insts));
				}
			}
			dut_s.prev_chkpt = top->dut_chkpt_flag;

			if (top->dut_halted || top->ref_halted) {
				std::fprintf(stderr,
					"CPU HALTED unexpectedly: dut_halted=%d (PC=%08X) ref_halted=%d (PC=%08X)\n",
					top->dut_halted, top->dut_dbg_pc, top->ref_halted, top->ref_dbg_pc);
				return false;
			}

			if (top->dut_done_flag && top->ref_done_flag) {
				if (!compare_head()) return false;
				if (top->dut_done_code != DONE_OK || top->ref_done_code != DONE_OK) {
					std::fprintf(stderr,
						"DONE MAILBOX FAIL: dut=0x%08X ref=0x%08X\n",
						top->dut_done_code, top->ref_done_code);
					for (const auto &hr : dut_s.hist) {
						std::fprintf(stderr,
							"  hist PC=%08X IR=%04X SR=%04X D0=%08X D1=%08X D2=%08X\n",
							hr.pc, hr.ir, hr.sr, hr.regs[0], hr.regs[1], hr.regs[2]);
					}
					return false;
				}
				// Compare full 128 KB RAM CRC32 between DUT and REF
				uint32_t crc_dut = 0xFFFFFFFFu;
				uint32_t crc_ref = 0xFFFFFFFFu;
				for (uint32_t w = 0; w < RAM_WORDS; w++) {
					uint32_t vd = rd32_dut(w * 4u);
					uint32_t vr = rd32_ref(w * 4u);
					if (vd != vr) {
						std::fprintf(stderr,
							"RAM MISMATCH at addr 0x%08X: DUT=0x%08X REF=0x%08X\n",
							w * 4u, vd, vr);
						return false;
					}
					crc_dut = crc32_step(crc_dut, vd);
					crc_ref = crc32_step(crc_ref, vr);
				}
				if (crc_dut != crc_ref) {
					std::fprintf(stderr, "RAM CRC mismatch\n");
					return false;
				}
				return true;
			}
		}
		std::fprintf(stderr,
			"TIMEOUT after %llu cycles: dut_done=%d ref_done=%d dut_pc=%08X ref_pc=%08X insts=%llu\n",
			static_cast<unsigned long long>(max_cycles),
			top->dut_done_flag, top->ref_done_flag,
			top->dut_dbg_pc, top->ref_dbg_pc,
			static_cast<unsigned long long>(compared_insts));
		return false;
	}
};

// Install standard exception handlers at $0400..$07FF and populate vector table
void install_vectors(LockstepHarness &h) {
	// Generic handler table:
	//   Vector 2 (Bus Error), 3 (Addr Err), 4 (Illegal), 5 (Zero Div), 6 (CHK/CHK2),
	//   7 (TRAPcc/TRAPV), 8 (Privilege), 9 (Trace), 10 (A-Line), 11 (F-Line),
	//   24..31 (Spurious / Autovectors 1..7), 32..47 (TRAP #0..#15)
	// Each vector records count at EXC_STATUS_BASE + vec*4, records last frame PC/fmt at $0C00,
	// and executes custom behavior where needed (e.g. privilege/trace/IRQ).

	// Default counter + RTE stub at $0400 + vec*0x18 (vectors 0..47 -> up to $0880)
	// Wait: for vectors needing special handling (Privilege, Trace, Autovec 3), we overwrite them.
	for (uint32_t v = 2; v < 48; v++) {
		uint32_t h_addr = 0x0400u + v * 0x18u;
		Asm68k stub(h_addr);
		// ADDQ.L #1, (EXC_STATUS_BASE + v*4)
		stub.addq_l_absl(1, EXC_STATUS_BASE + v * 4u);
		// For Vector 8 (Privilege): advance stacked PC by 2 to skip offending 2-byte op, or set S=1
		if (v == 8) {
			// ORI.W #$2000, (A7) -> return to supervisor mode!
			stub.w16(0x0057);
			stub.w16(0x2000);
			// ADDQ.L #2, 2(A7) -> skip trapped 2-byte instruction
			stub.w16(0x54AF);
			stub.w16(0x0002);
		}
		// For Vector 9 (Trace): clear T1/T0 bits in stacked SR so RTE doesn't re-trace handler return
		if (v == 9) {
			// ANDI.W #$3FFF, (A7)
			stub.w16(0x0257);
			stub.w16(0x3FFF);
		}
		// For Level 3 Autovector (Vector 27): record format word (6(A7)) to $0EFC and clear IRQ_CTRL_REG
		if (v == 27) {
			// MOVE.W 6(A7), ($0EFC).L
			stub.w16(0x33EF);
			stub.w16(0x0006);
			stub.w32(0x00000EFCu);
			// MOVE.L #0, (IRQ_CTRL_REG).L
			stub.move_l_imm_absl(0, IRQ_CTRL_REG);
		}
		stub.rte();
		h.load_bytes(h_addr, stub.bytes);
		h.wr32(v * 4u, h_addr);
	}
}

// -----------------------------------------------------------------------------
// Block 1: All 18 Addressing Modes & 8/16/32-bit DSACK + 2-clock STERM/CBACK
// -----------------------------------------------------------------------------
void emit_block1_ea_and_bus(Asm68k &a, LockstepHarness &h) {
	// Populate scratch fixtures in RAM ($8000..$8200)
	h.wr32(SCRATCH_BASE + 0x00u, 0x11223344u);
	h.wr32(SCRATCH_BASE + 0x04u, 0x55667788u);
	h.wr32(SCRATCH_BASE + 0x08u, 0x99AABBCCu);
	h.wr32(SCRATCH_BASE + 0x0Cu, 0xDDEEFF00u);
	// Indirect pointer at $8040 -> points to $8080 (which holds $CAFEBABE)
	h.wr32(SCRATCH_BASE + 0x40u, SCRATCH_BASE + 0x80u);
	h.wr32(SCRATCH_BASE + 0x44u, SCRATCH_BASE + 0x90u);
	h.wr32(SCRATCH_BASE + 0x80u, 0xCAFEBABEu);
	h.wr32(SCRATCH_BASE + 0x84u, 0x12345678u);
	h.wr32(SCRATCH_BASE + 0x90u, 0xA5A55A5Au);
	h.wr32(SCRATCH_BASE + 0x9Cu, 0xDEADC0DEu);

	// 1) Dn, An, (An), (An)+, -(An), (d16,An), (d8,An,Xn), (xxx).W, (xxx).L, #imm
	a.movea_l_imm(0, SCRATCH_BASE);
	a.move_l_imm_dn(1, 0x01020304u);
	a.move_l_imm_dn(2, 0x00000002u);

	// MOVE.L (A0)+, D0 -> $11223344, A0 = $8004
	a.w16(0x2018);
	a.assert_dn_eq_u32(0, 0x11223344u, 0x0101u);

	// MOVE.W (A0), D0 -> low word becomes $5566 (upper preserved: $11225566)
	a.w16(0x3010);
	a.assert_dn_eq_u32(0, 0x11225566u, 0x0102u);

	// MOVE.B 3(A0), D0 -> $88 -> $11225588
	a.w16(0x1028); a.w16(0x0003);
	a.assert_dn_eq_u32(0, 0x11225588u, 0x0103u);

	// MOVE.L -(A0), D3 -> A0 becomes $8000, D3 = $11223344
	a.w16(0x2620);
	a.assert_dn_eq_u32(3, 0x11223344u, 0x0104u);

	// Brief indexed scaled: MOVE.L (4, A0, D2.L*4), D3 -> $8000 + 4 + 2*4 = $800C -> $DDEEFF00
	a.w16(static_cast<uint16_t>(0x2600 | Asm68k::ea_idx(0)));
	a.w16(Asm68k::ext_brief(false, 2, true, 2, 4));
	a.assert_dn_eq_u32(3, 0xDDEEFF00u, 0x0105u);

	// (xxx).W sign-extended short absolute: write/read $7F00
	a.move_l_imm_dn(4, 0x76543210u);
	// MOVE.L D4, ($7F00).W
	a.w16(0x21C4u);
	a.w16(0x7F00u);
	// MOVE.L ($7F00).W, D5
	a.w16(0x2A38u); a.w16(0x7F00u);
	a.assert_dn_eq_u32(5, 0x76543210u, 0x0106u);

	// 2) Full memory-indirect pre-indexed: ([bd, A0, D2.L*2], od)
	// A0=$8000, D2=2 -> A0 + $3C + 2*2 = $8040 -> [$8040]=$8080, + od($4) = $8084 -> $12345678
	a.w16(static_cast<uint16_t>(0x2A00 | Asm68k::ea_idx(0))); // MOVE.L <ea>, D5
	a.w16(Asm68k::ext_full(false, 2, true, 1, false, false, 2 /*bd=word*/, 2 /*pre-ind, word od*/));
	a.w16(0x003Cu); // bd = $003C
	a.w16(0x0004u); // od = $0004
	a.assert_dn_eq_u32(5, 0x12345678u, 0x0107u);

	// 3) Full memory-indirect post-indexed: ([bd, A0], D2.L*4, od)
	// A0=$8000, bd=$44 -> [$8044]=$8090, + D2*4($8) + od($4) = $809C -> $DEADC0DE
	a.w16(static_cast<uint16_t>(0x2C00 | Asm68k::ea_idx(0))); // MOVE.L <ea>, D6
	a.w16(Asm68k::ext_full(false, 2, true, 2, false, false, 2 /*bd=word*/, 6 /*post-ind, word od*/));
	a.w16(0x0044u); // bd = $0044
	a.w16(0x0004u); // od = $0004
	a.assert_dn_eq_u32(6, 0xDEADC0DEu, 0x0108u);

	// 4) PC-relative (d16,PC), (d8,PC,Xn), and PC memory-indirect ([bd,PC,Xn],od)
	// Jump over inline PC-rel literal table
	size_t skip_lit = a.bcc_w_patch(0x0u);
	uint32_t pc_lit = a.pc();
	a.w32(0x31415926u);
	a.w32(SCRATCH_BASE + 0x80u);
	a.w32(0x27182818u);
	a.patch_b16(skip_lit, a.pc());

	// MOVE.L (d16, PC), D0
	uint32_t ext_pc1 = a.pc() + 2u;
	a.w16(static_cast<uint16_t>(0x2000 | Asm68k::ea_pcd()));
	a.w16(static_cast<uint16_t>(static_cast<int32_t>(pc_lit) - static_cast<int32_t>(ext_pc1)));
	a.assert_dn_eq_u32(0, 0x31415926u, 0x0109u);

	// MOVE.L (d8, PC, D2.L*4), D0 -> pc_lit + 8 -> $27182818
	uint32_t ext_pc2 = a.pc() + 2u;
	int8_t d8_pc = static_cast<int8_t>(static_cast<int32_t>(pc_lit) - static_cast<int32_t>(ext_pc2));
	a.w16(static_cast<uint16_t>(0x2000 | Asm68k::ea_pci()));
	a.w16(Asm68k::ext_brief(false, 2, true, 2, d8_pc));
	a.assert_dn_eq_u32(0, 0x27182818u, 0x010Au);

	// Full PC memory-indirect: ([bd, PC], D2.L*2, od) -> [pc_lit+4]=$8080 + 2*2 + 0 = $8084 -> $12345678
	uint32_t ext_pc3 = a.pc() + 2u;
	int32_t bd_pc = static_cast<int32_t>(pc_lit + 4u) - static_cast<int32_t>(ext_pc3);
	a.w16(static_cast<uint16_t>(0x2000 | Asm68k::ea_pci()));
	a.w16(Asm68k::ext_full(false, 2, true, 1, false, false, 3 /*bd=long*/, 5 /*post-ind, null od*/));
	a.w32(static_cast<uint32_t>(bd_pc));
	a.assert_dn_eq_u32(0, 0x12345678u, 0x010Bu);

	// 5) Dynamic bus sizing across 32-bit ($0000), 16-bit ($0010), 8-bit ($0020), STERM ($0030)
	// Write unaligned & aligned .B/.W/.L via 16-bit and 8-bit ports and read back via 32-bit/STERM!
	a.move_l_imm_absl(0xA1B2C3D4u, WIN_16 + SCRATCH_BASE + 0x100u);
	a.assert_mem_eq_u32(WIN_32 + SCRATCH_BASE + 0x100u, 0xA1B2C3D4u, 0, 0x010Cu);

	a.move_l_imm_absl(0x13572468u, WIN_8 + SCRATCH_BASE + 0x104u);
	a.assert_mem_eq_u32(WIN_SYN + SCRATCH_BASE + 0x104u, 0x13572468u, 0, 0x010Du);

	// Unaligned longword write at +1 on 8-bit port, read back via 16-bit port!
	a.move_l_imm_absl(0x00000000u, WIN_32 + SCRATCH_BASE + 0x108u);
	a.move_l_imm_absl(0x00000000u, WIN_32 + SCRATCH_BASE + 0x10Cu);
	a.move_l_imm_absl(0xFEDCBA98u, WIN_8 + SCRATCH_BASE + 0x109u);
	a.move_l_absl_dn(WIN_16 + SCRATCH_BASE + 0x109u, 1);
	a.assert_dn_eq_u32(1, 0xFEDCBA98u, 0x010Eu);

	// Unaligned word write at +3 via STERM port, read via 32-bit port ($10B='BE', $10C='EF' overwrites '98')
	a.move_w_imm_absl(0xBEEFu, WIN_SYN + SCRATCH_BASE + 0x10Bu);
	a.assert_mem_eq_u32(WIN_32 + SCRATCH_BASE + 0x108u, 0x00FEDCBEu, 0, 0x010Fu);
	a.assert_mem_eq_u32(WIN_32 + SCRATCH_BASE + 0x10Cu, 0xEF000000u, 0, 0x0110u);

	// Enable caches (CACR = EI + ED + WA = $0000_0101 -> EI=bit0, ED=bit8) and read burst in WIN_SYN
	a.move_l_imm_dn(0, 0x00000101u);
	a.movec_to_rc(false, 0, 0x002u); // CACR
	a.move_l_absl_dn(WIN_SYN + SCRATCH_BASE + 0x00u, 1);
	a.move_l_absl_dn(WIN_SYN + SCRATCH_BASE + 0x04u, 2);
	a.move_l_absl_dn(WIN_SYN + SCRATCH_BASE + 0x08u, 3);
	a.move_l_absl_dn(WIN_SYN + SCRATCH_BASE + 0x0Cu, 4);
	a.assert_dn_eq_u32(1, 0x11223344u, 0x0111u);
	a.assert_dn_eq_u32(4, 0xDDEEFF00u, 0x0112u);
	// Clear & disable caches for deterministic memory updates ahead
	a.move_l_imm_dn(0, 0x00000808u); // CI + CD
	a.movec_to_rc(false, 0, 0x002u);

	a.checkpoint(0x00010000u);
}

// -----------------------------------------------------------------------------
// Block 2: Integer Arithmetic / Logic / Shifts / CCR Edge Cases
// -----------------------------------------------------------------------------
void emit_block2_alu(Asm68k &a) {
	// ADD / ADDX / SUB / SUBX / NEG / NEGX / CMP / EXT / EXTB / SWAP
	a.move_l_imm_dn(0, 0x7FFFFFFFu);
	a.moveq(1, 1);
	// ADD.L D1, D0 -> $80000000, X=0, N=1, Z=0, V=1, C=0 ($0A)
	a.w16(0xD081u);
	a.assert_ccr_eq(0x1Fu, 0x0Au, 2, 0x0202u);
	a.assert_dn_eq_u32(0, 0x80000000u, 0x0201u);

	// NEG.L D0 ($80000000) -> $80000000, X=1, N=1, Z=0, V=1, C=1 ($1B)
	a.w16(0x4480u);
	a.assert_ccr_eq(0x1Fu, 0x1Bu, 2, 0x0204u);
	a.assert_dn_eq_u32(0, 0x80000000u, 0x0203u);

	// ADDX.L D0, D0 with Z=1 initially: $80000000 + $80000000 + X(1) = 1 -> Z must clear to 0!
	a.move_w_imm_ccr(0x14u); // X=1, Z=1
	a.w16(0xD180u); // ADDX.L D0, D0
	a.assert_ccr_eq(0x1Fu, 0x13u, 2, 0x0206u); // X=1, N=0, Z=0, V=1, C=1
	a.assert_dn_eq_u32(0, 0x00000001u, 0x0205u);

	// ADDX.L D2, D2 when D2=0, X=0, Z=1 -> Z stays 1!
	a.moveq(2, 0);
	a.move_w_imm_ccr(0x04u); // X=0, Z=1
	a.w16(0xD582u); // ADDX.L D2, D2
	a.assert_ccr_eq(0x1Fu, 0x04u, 3, 0x0207u);

	// SUBX.B / NEGX.W
	a.move_l_imm_dn(0, 0x12340000u);
	a.move_w_imm_ccr(0x14u); // X=1, Z=1
	a.w16(0x4040u); // NEGX.W D0 -> $1234FFFF, X=1, N=1, Z=0, V=0, C=1 ($19)
	a.assert_ccr_eq(0x1Fu, 0x19u, 3, 0x0209u);
	a.assert_dn_eq_u32(0, 0x1234FFFFu, 0x0208u);

	// EXTB.L, EXT.W, EXT.L, SWAP
	a.move_l_imm_dn(0, 0x11223380u);
	a.w16(0x49C0u); // EXTB.L D0 -> $FFFFFF80
	a.assert_dn_eq_u32(0, 0xFFFFFF80u, 0x020Au);
	a.w16(0x4840u); // SWAP D0 -> $FF80FFFF
	a.assert_dn_eq_u32(0, 0xFF80FFFFu, 0x020Bu);

	// Shifts & Rotates 0..63 (register count mod 64)
	// ASL.L D1, D0 with D1=32 on $00000001 -> result=0, X=1, N=0, Z=1, V=1, C=1 ($17)
	a.move_l_imm_dn(0, 0x00000001u);
	a.moveq(1, 32);
	a.w16(0xE3A0u); // ASL.L D1, D0 (dir=1 left, sz=10 .L, ir=1 reg, type=00 AS -> 1110_001_1_10_1_00_000 = $E3A0)
	a.assert_ccr_eq(0x1Fu, 0x17u, 2, 0x020Du); // X=1, N=0, Z=1, V=1, C=1
	a.assert_dn_eq_u32(0, 0x00000000u, 0x020Cu);

	// LSR.L D1, D0 with D1=63 on $80000000 -> 0, X=0, C=0 (shifted 63 -> bit 31 moved out on step 32, step 63 shifts 0)
	a.move_l_imm_dn(0, 0x80000000u);
	a.moveq(1, 63);
	a.w16(0xE2A8u); // LSR.L D1, D0
	a.assert_ccr_eq(0x1Fu, 0x04u, 2, 0x020Fu);
	a.assert_dn_eq_u32(0, 0x00000000u, 0x020Eu);

	// ROXL.L #0 / count=0 preserves X and sets C=X!
	a.move_l_imm_dn(0, 0x12345678u);
	a.moveq(1, 0);
	a.move_w_imm_ccr(0x10u); // X=1
	a.w16(0xE3B0u); // ROXL.L D1, D0
	a.assert_ccr_eq(0x1Fu, 0x11u, 2, 0x0211u); // X=1, C=1
	a.assert_dn_eq_u32(0, 0x12345678u, 0x0210u);

	// ROXR.W D1, D0 with D1=17 on $8001 and X=1 -> rotates through 17 bits -> identical value & C=X!
	a.move_l_imm_dn(0, 0xAAAA8001u);
	a.moveq(1, 17);
	a.move_w_imm_ccr(0x10u); // X=1
	a.w16(0xE270u); // ROXR.W D1, D0
	a.assert_dn_eq_u32(0, 0xAAAA8001u, 0x0212u);

	a.checkpoint(0x00020000u);
}

// -----------------------------------------------------------------------------
// Block 3: BCD (ABCD/SBCD/NBCD/PACK/UNPK), CHK/CHK2/CMP2, TAS, Bit Ops
// -----------------------------------------------------------------------------
void emit_block3_bcd_chk_bits(Asm68k &a) {
	// ABCD: $99 + $01 + X=0 -> $00, X=1, C=1, Z unchanged
	a.move_l_imm_dn(0, 0x00000099u);
	a.move_l_imm_dn(1, 0x00000001u);
	a.move_w_imm_ccr(0x04u); // Z=1, X=0
	a.w16(0xC300u); // ABCD D0, D1
	a.assert_ccr_eq(0x15u, 0x15u, 2, 0x0302u); // X=1, Z=1, C=1
	a.assert_dn_eq_u32(1, 0x00000000u, 0x0301u);

	// Non-BCD edge case for ABCD (undocumented flags / wrap): $FA + $06 + X=1 -> $67
	a.move_l_imm_dn(0, 0x000000FAu);
	a.move_l_imm_dn(1, 0x00000006u);
	a.move_w_imm_ccr(0x14u); // X=1, Z=1
	a.w16(0xC300u); // ABCD D0, D1
	a.assert_dn_eq_u32(1, 0x00000067u, 0x0303u);

	// SBCD: $00 - $01 - X=1 -> $98, X=1, C=1
	a.move_l_imm_dn(0, 0x00000001u);
	a.move_l_imm_dn(1, 0x00000000u);
	a.move_w_imm_ccr(0x14u);
	a.w16(0x8300u); // SBCD D0, D1
	a.assert_dn_eq_u32(1, 0x00000098u, 0x0304u);

	// NBCD D0 ($00000025 with X=0 -> $75, X=1, C=1)
	a.move_l_imm_dn(0, 0x00000025u);
	a.move_w_imm_ccr(0x04u);
	a.w16(0x4800u); // NBCD D0
	a.assert_dn_eq_u32(0, 0x00000075u, 0x0305u);

	// PACK D0, D1, #$0000 ($3539 -> $59) & UNPK D1, D2, #$3030 ($59 -> $3539)
	a.move_l_imm_dn(0, 0x00003539u);
	a.moveq(1, 0);
	a.w16(0x8340u); a.w16(0x0000u); // PACK D0, D1, #$0000
	a.assert_dn_eq_u32(1, 0x00000059u, 0x0306u);
	a.moveq(2, 0);
	a.w16(0x8581u); a.w16(0x3030u); // UNPK D1, D2, #$3030
	a.assert_dn_eq_u32(2, 0x00003539u, 0x0307u);

	// PACK/UNPK memory predecrement -(A0), -(A1)
	a.movea_l_imm(0, SCRATCH_BASE + 0x202u);
	a.movea_l_imm(1, SCRATCH_BASE + 0x211u);
	a.move_w_imm_absl(0x3734u, SCRATCH_BASE + 0x200u);
	a.w16(0x8348u); a.w16(0x0000u); // PACK -(A0), -(A1), #0
	a.move_l_absl_dn(SCRATCH_BASE + 0x210u, 3);
	// Low byte at $8210 = $74 (rest $00) -> $74000000
	a.assert_dn_eq_u32(3, 0x74000000u, 0x0308u);

	// CMP2.L bounds at SCRATCH_BASE+$220: [-10, +10]
	a.move_l_imm_absl(static_cast<uint32_t>(-10), SCRATCH_BASE + 0x220u);
	a.move_l_imm_absl(10u, SCRATCH_BASE + 0x224u);
	a.move_l_imm_dn(0, static_cast<uint32_t>(-10));
	a.w16(0x04F9u); a.w16(0x0000u); a.w32(SCRATCH_BASE + 0x220u); // CMP2.L ($8220).L, D0 (in-bounds, ==lower -> Z=1, C=0)
	a.assert_ccr_eq(0x05u, 0x04u, 2, 0x0309u);

	a.move_l_imm_dn(0, static_cast<uint32_t>(-11));
	a.w16(0x04F9u); a.w16(0x0000u); a.w32(SCRATCH_BASE + 0x220u); // out of bounds -> C=1, Z=0
	a.assert_ccr_eq(0x05u, 0x01u, 2, 0x030Au);

	// CHK2.L out of bounds -> Vector 6!
	a.w16(0x04F9u); a.w16(0x0800u); a.w32(SCRATCH_BASE + 0x220u); // CHK2.L ($8220).L, D0
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 6u * 4u, 1u, 2, 0x030Bu);

	// CHK.W / CHK.L trap
	a.move_l_imm_dn(0, static_cast<uint32_t>(-1));
	a.w16(0x41BCu); a.w16(0x0064u); // CHK.W #100, D0 -> Vector 6
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 6u * 4u, 2u, 2, 0x030Cu);

	// TAS (RMW) across 32-bit and 8-bit ports
	a.move_b_imm_absl(0x42u, SCRATCH_BASE + 0x230u);
	a.w16(0x4AF9u); a.w32(SCRATCH_BASE + 0x230u); // TAS ($8230).L -> N=0, Z=0, mem becomes $C2
	a.assert_ccr_eq(0x0Cu, 0x00u, 2, 0x030Du);
	a.w16(0x4AF9u); a.w32(WIN_8 + SCRATCH_BASE + 0x230u); // TAS on 8-bit port -> N=1, Z=0
	a.assert_ccr_eq(0x0Cu, 0x08u, 2, 0x030Eu);

	// BSET / BCLR / BCHG / BTST on Dn and (An)
	a.move_l_imm_dn(0, 0x00000000u);
	a.moveq(1, 35); // bit 3 mod 32
	a.w16(0x03C0u); // BSET D1, D0 -> Z=1 (was 0), D0=$00000008
	a.assert_dn_eq_u32(0, 0x00000008u, 0x030Fu);
	a.w16(0x0340u); // BCHG D1, D0 -> Z=0 (was 1), D0=0
	a.assert_dn_eq_u32(0, 0x00000000u, 0x0310u);

	a.checkpoint(0x00030000u);
}

// -----------------------------------------------------------------------------
// Block 4: All 8 Bitfields (BF*) across Register & Unaligned 5-byte Memory
// -----------------------------------------------------------------------------
void emit_block4_bitfields(Asm68k &a) {
	// Memory buffer at SCRATCH_BASE+$300: $12345678, $9ABCDEF0
	a.move_l_imm_absl(0x12345678u, SCRATCH_BASE + 0x300u);
	a.move_l_imm_absl(0x9ABCDEF0u, SCRATCH_BASE + 0x304u);
	a.movea_l_imm(0, SCRATCH_BASE + 0x300u);

	// Unaligned 5-byte crossing: offset=4, width=32 (encoded 0) at (A0) -> $23456789
	a.w16(0xE9D0u); // BFEXTU (A0){4:32}, D1
	a.w16(static_cast<uint16_t>((1 << 12) | (4 << 6) | 0));
	a.assert_dn_eq_u32(1, 0x23456789u, 0x0401u);

	// BFEXTS with negative dynamic offset in D2 (-12) & width 12 in D3 -> reads bits 20..31 of $2FC
	// Put $12345DC0 at $2FC -> bits 20..31 (last 12 bits) = $DC0 -> sext = $FFFFFDC0
	a.move_l_imm_absl(0x12345DC0u, SCRATCH_BASE + 0x2FCu);
	a.move_l_imm_dn(2, static_cast<uint32_t>(-12)); // offset = -12 bits from $300 -> $2FE bit 4
	a.moveq(3, 12);
	a.w16(0xEBD0u); // BFEXTS (A0){D2:D3}, D4
	a.w16(static_cast<uint16_t>((4 << 12) | (1 << 11) | (2 << 6) | (1 << 5) | 3));
	a.assert_dn_eq_u32(4, 0xFFFFFDC0u, 0x0402u);

	// BFFFO on register D5 = $0007FFFF -> offset=13, width=16 -> first 1 at bit 13!
	a.move_l_imm_dn(5, 0x0007FFFFu);
	a.w16(0xEDC5u); // BFFFO D5{8:16}, D6 -> bit 8..23 = $07FF -> first 1 at index 13!
	a.w16(static_cast<uint16_t>((6 << 12) | (8 << 6) | 16));
	a.assert_dn_eq_u32(6, 13u, 0x0403u);

	// BFINS across 5-byte memory boundary: offset=3, width=32 (0) of $DEADBEEF into (A0)
	a.move_l_imm_dn(7, 0xDEADBEEFu);
	a.w16(0xEFD0u); // BFINS D7, (A0){3:32}
	a.w16(static_cast<uint16_t>((7 << 12) | (3 << 6) | 0));
	a.w16(0xE9D0u); // BFEXTU (A0){3:32}, D1
	a.w16(static_cast<uint16_t>((1 << 12) | (3 << 6) | 0));
	a.assert_dn_eq_u32(1, 0xDEADBEEFu, 0x0404u);

	// BFCHG, BFCLR, BFSET, BFTST on D1
	a.move_l_imm_dn(1, 0xFF0000FFu);
	a.w16(0xEAC1u); a.w16(static_cast<uint16_t>((4 << 6) | 8));  // BFCHG D1{4:8} -> $F0F000FF
	a.assert_dn_eq_u32(1, 0xF0F000FFu, 0x0405u);
	a.w16(0xECC1u); a.w16(static_cast<uint16_t>((0 << 6) | 8));  // BFCLR D1{0:8} -> $00F000FF
	a.assert_dn_eq_u32(1, 0x00F000FFu, 0x0406u);
	a.w16(0xEEC1u); a.w16(static_cast<uint16_t>((24 << 6) | 4)); // BFSET D1{24:4} -> $00F000FF
	a.w16(0xE8C1u); a.w16(static_cast<uint16_t>((24 << 6) | 4)); // BFTST D1{24:4} -> N=1, Z=0
	a.assert_ccr_eq(0x0Cu, 0x08u, 2, 0x0407u);

	a.checkpoint(0x00040000u);
}

// -----------------------------------------------------------------------------
// Block 5: MUL/DIV (32b & 64b, ovf, /0), CAS/CAS2, MOVEM/MOVEP/MOVES/MOVEC, LINK
// -----------------------------------------------------------------------------
void emit_block5_mul_div_cas_sys(Asm68k &a) {
	// MULS.L 64-bit: -$10000000 * $00000010 = -$1_0000_0000 -> Dh=$FFFFFFFF, Dl=$00000000
	a.move_l_imm_dn(0, 0xF0000000u);
	a.move_l_imm_dn(1, 0x00000010u);
	a.w16(0x4C01u); // MULS.L D1, D2:D0
	a.w16(static_cast<uint16_t>((0 << 12) | (1 << 11) | (1 << 10) | 2));
	a.assert_dn_eq_u32(0, 0x00000000u, 0x0501u);
	a.assert_dn_eq_u32(2, 0xFFFFFFFFu, 0x0502u);

	// MULU.L 32-bit overflow: $10000000 * $20 -> V=1
	a.move_l_imm_dn(0, 0x10000000u);
	a.moveq(1, 0x20);
	a.w16(0x4C01u);
	a.w16(static_cast<uint16_t>((0 << 12) | (0 << 11) | (0 << 10) | 0));
	a.assert_ccr_eq(0x02u, 0x02u, 2, 0x0503u);

	// DIVSL.L 64/32 -> 32r:32q: (-1000000007) / 1000 = q=-1000000, r=-7
	a.move_l_imm_dn(2, 0xFFFFFFFFu); // high
	a.move_l_imm_dn(0, static_cast<uint32_t>(-1000000007)); // low
	a.move_l_imm_dn(1, 1000u);
	a.w16(0x4C41u); // DIVS.L D1, D2:D0
	a.w16(static_cast<uint16_t>((0 << 12) | (1 << 11) | (1 << 10) | 2));
	a.assert_dn_eq_u32(0, static_cast<uint32_t>(-1000000), 0x0504u);
	a.assert_dn_eq_u32(2, static_cast<uint32_t>(-7), 0x0505u);

	// DIVU.W overflow: $10000000 / $1 -> V=1, operand preserved
	a.move_l_imm_dn(0, 0x10000000u);
	a.moveq(1, 1);
	a.w16(0x80C1u); // DIVU.W D1, D0
	a.assert_ccr_eq(0x02u, 0x02u, 2, 0x0506u);
	a.assert_dn_eq_u32(0, 0x10000000u, 0x0507u);

	// DIVU.L divide by zero -> Vector 5
	a.moveq(1, 0);
	a.w16(0x4C41u);
	a.w16(static_cast<uint16_t>((0 << 12) | 0));
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 5u * 4u, 1u, 2, 0x0508u);

	// CAS.L & CAS2.L (match & mismatch)
	a.move_l_imm_absl(0x11112222u, SCRATCH_BASE + 0x400u);
	a.move_l_imm_absl(0x33334444u, SCRATCH_BASE + 0x404u);
	a.move_l_imm_dn(0, 0x11112222u); // Dc
	a.move_l_imm_dn(1, 0x55556666u); // Du
	a.w16(0x0EF9u); a.w16(static_cast<uint16_t>((1 << 6) | 0)); a.w32(SCRATCH_BASE + 0x400u); // CAS.L D0,D1,($8400)
	a.assert_ccr_eq(0x04u, 0x04u, 2, 0x0509u); // Z=1
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x400u, 0x55556666u, 2, 0x050Au);

	// CAS2.L match
	a.movea_l_imm(0, SCRATCH_BASE + 0x400u);
	a.movea_l_imm(1, SCRATCH_BASE + 0x404u);
	a.move_l_imm_dn(0, 0x55556666u); // Dc1
	a.move_l_imm_dn(1, 0x33334444u); // Dc2
	a.move_l_imm_dn(2, 0xAAAABBBBu); // Du1
	a.move_l_imm_dn(3, 0xCCCCDDDDu); // Du2
	a.w16(0x0EFCu);
	a.w16(static_cast<uint16_t>((1 << 15) | (0 << 12) | (2 << 6) | 0));
	a.w16(static_cast<uint16_t>((1 << 15) | (1 << 12) | (3 << 6) | 1));
	a.assert_ccr_eq(0x04u, 0x04u, 4, 0x050Bu);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x400u, 0xAAAABBBBu, 4, 0x050Cu);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x404u, 0xCCCCDDDDu, 4, 0x050Du);

	// CAS2.L mismatch on op2 (Dc2 wrong -> Dc1,Dc2 updated, mem untouched, Z=0!)
	a.move_l_imm_dn(0, 0xAAAABBBBu);
	a.move_l_imm_dn(1, 0x00000000u); // wrong Dc2
	a.w16(0x0EFCu);
	a.w16(static_cast<uint16_t>((1 << 15) | (0 << 12) | (2 << 6) | 0));
	a.w16(static_cast<uint16_t>((1 << 15) | (1 << 12) | (3 << 6) | 1));
	a.assert_ccr_eq(0x04u, 0x00u, 4, 0x050Eu);
	a.assert_dn_eq_u32(1, 0xCCCCDDDDu, 0x050Fu);

	// MOVEM.L reg-to-mem -(A0) & mem-to-reg (A0)+
	a.move_l_imm_dn(0, 0x10000000u);
	a.move_l_imm_dn(1, 0x20000001u);
	a.move_l_imm_dn(2, 0x30000002u);
	a.movea_l_imm(0, SCRATCH_BASE + 0x480u);
	// MOVEM.L D0-D2, -(A0) -> mask bit15=D0,14=D1,13=D2 -> $E000
	a.w16(0x48E0u); a.w16(0xE000u);
	a.moveq(0, 0); a.moveq(1, 0); a.moveq(2, 0);
	// MOVEM.L (A0)+, D0-D2 -> mask $0007
	a.w16(0x4CD8u); a.w16(0x0007u);
	a.assert_dn_eq_u32(0, 0x10000000u, 0x0510u);
	a.assert_dn_eq_u32(2, 0x30000002u, 0x0511u);

	// MOVEP.L D0, 0(A0) & MOVEP.L 0(A0), D3
	a.movea_l_imm(0, SCRATCH_BASE + 0x4A0u);
	a.move_l_imm_dn(0, 0x12345678u);
	a.w16(0x01C8u); a.w16(0x0000u); // MOVEP.L D0, 0(A0)
	a.moveq(3, 0);
	a.w16(0x0748u); a.w16(0x0000u); // MOVEP.L 0(A0), D3
	a.assert_dn_eq_u32(3, 0x12345678u, 0x0512u);

	// MOVEC + MOVES (write via DFC=1 user data, read via SFC=1)
	a.moveq(0, 1);
	a.movec_to_rc(false, 0, 0x000u); // SFC = 1
	a.movec_to_rc(false, 0, 0x001u); // DFC = 1
	a.move_l_imm_dn(1, 0x5A6B7C8Du);
	a.w16(0x0EB9u); a.w16(0x1800u); a.w32(SCRATCH_BASE + 0x4C0u); // MOVES.L D1, ($84C0).L
	a.w16(0x0EB9u); a.w16(0x2000u); a.w32(SCRATCH_BASE + 0x4C0u); // MOVES.L ($84C0).L, D2
	a.assert_dn_eq_u32(2, 0x5A6B7C8Du, 0x0513u);

	// LINK.L A6, #-16 & UNLK A6
	a.movea_l_imm(6, 0x11223344u);
	a.w16(0x480Eu); a.w32(0xFFFFFFF0u); // LINK.L A6, #-16
	a.w16(0x4E5Eu);                     // UNLK A6
	a.w16(0x200Eu);                     // MOVE.L A6, D0
	a.assert_dn_eq_u32(0, 0x11223344u, 0x0514u);

	a.checkpoint(0x00050000u);
}

// -----------------------------------------------------------------------------
// Block 6: Traps, Trace (T1 & T0), Privilege Violation, M-bit Throwaway Frame
// -----------------------------------------------------------------------------
void emit_block6_exceptions_trace_mbit(Asm68k &a) {
	// 1) TRAP #3, TRAPV, TRAPcc
	a.trap(3);
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 35u * 4u, 1u, 0, 0x0601u);
	a.move_w_imm_ccr(0x02u); // V=1
	a.trapv();
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 7u * 4u, 1u, 0, 0x0602u);
	a.w16(0x50FCu); // TRAPT (always traps!) -> Vector 7 count = 2
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 7u * 4u, 2u, 0, 0x0603u);

	// 2) T1 Trace single-step across 2 instructions (Vector 9 count increases by 2)
	a.move_w_imm_sr(0xA700u); // T1=1, T0=0, S=1, IPL=7 -> Vector 9 clears T1/T0 on RTE
	a.nop();                  // Traced #1
	a.move_w_imm_sr(0xA700u); // Re-arm T1=1
	a.bra_w(2);               // Traced #2 (branch)
	a.nop();
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 9u * 4u, 2u, 0, 0x0604u);

	// 3) T0 Trace change-of-flow only: NOP must NOT trace, BRA MUST trace!
	a.move_w_imm_sr(0x6700u); // T1=0, T0=1, S=1, IPL=7
	a.nop();                  // Not change-of-flow -> NO trace!
	a.moveq(0, 1);            // Not change-of-flow -> NO trace!
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 9u * 4u, 2u, 0, 0x0605u);
	a.bra_w(2);               // Change-of-flow -> Vector 9 trace! (count = 3)
	a.nop();
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 9u * 4u, 3u, 0, 0x0606u);

	// 4) User mode + Privilege Violation (Vector 8) + USP check
	a.movea_l_imm(0, USP_TOP);
	a.move_an_usp(0);
	a.move_w_imm_sr(0x0000u); // Drop to User mode!
	a.moveq(1, 7);
	a.w16(0x40C0u);           // MOVE SR, D0 -> Privilege violation! Handler sets S=1 & skips 2B op
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 8u * 4u, 1u, 0, 0x0607u);

	// 5) M-bit Master/Interrupt Throwaway Frame (MC68030UM 8.1.9)
	a.movea_l_imm(0, MSP_TOP);
	a.movec_to_rc(true, 0, 0x803u); // MSP = $F800
	a.movea_l_imm(0, ISP_TOP);
	a.movec_to_rc(true, 0, 0x804u); // ISP = $10000
	a.move_w_imm_sr(0x3700u);       // S=1, M=1, IPL=7
	a.move_l_imm_absl(3u, IRQ_CTRL_REG); // Arm Level 3 IRQ
	a.nop(); a.nop(); a.nop(); a.nop();  // Synchronize IPL pins
	a.stop(0x3000u);                // S=1, M=1, IPL=0 -> takes Vector 27 (Autovec 3) + Format $1 throwaway!
	a.assert_mem_eq_u32(EXC_STATUS_BASE + 27u * 4u, 1u, 0, 0x0608u);
	// Verify throwaway frame format word captured at $0EFC had format nibble $1 (Format $1)
	a.move_l_absl_dn(0x00000EFCu, 0);
	a.w16(0xE088u); // LSR.L #8, D0 -> top word shifted into D0[23:16], wait: MOVE.W 6(A7) wrote 16b at $EFC..$EFD
	a.move_l_absl_dn(0x00000EFCu, 0);
	a.w16(0xE088u); // LSR.L #8, D0
	// ($EFC).W = format word ($106C): read via MOVE.W ($EFC).L, D0 & check top nibble == $1
	a.moveq(0, 0);
	a.w16(0x3039u); a.w32(0x00000EFCu); // MOVE.W ($EFC).L, D0
	a.w16(0x0240u); a.w16(0xF000u);     // ANDI.W #$F000, D0
	a.assert_dn_eq_u32(0, 0x00001000u, 0x0609u);
	// Restore M=0 (ISP) for clean fuzzer stack
	a.move_w_imm_sr(0x2700u);

	a.checkpoint(0x00060000u);
}

// -----------------------------------------------------------------------------
// Block 7: MOVEM.{W,L} with Full-Format Indexed & Memory-Indirect EAs
// -----------------------------------------------------------------------------
void emit_block7_movem_full_ext(Asm68k &a) {
	// 1) MOVEM.L D2, (bd32, A6): mask=$0004 {D2}, full ext=$0170 (would decode as {D4,D5,D6,A0} if clobbered)
	a.movea_l_imm(6, SCRATCH_BASE + 0x580u);
	a.move_l_imm_absl(0xBBBBBBBBu, SCRATCH_BASE + 0x570u);
	a.move_l_imm_absl(0x11111111u, SCRATCH_BASE + 0x574u);
	a.move_l_imm_absl(0x33333333u, SCRATCH_BASE + 0x578u);
	a.move_l_imm_absl(0xAAAAAAAAu, SCRATCH_BASE + 0x57Cu);
	a.move_l_imm_absl(0x44444444u, SCRATCH_BASE + 0x580u); // old_A6 slot (+4 from -4(A6))
	a.move_l_imm_absl(0x55555555u, SCRATCH_BASE + 0x584u); // return PC slot (+8 from -4(A6))
	a.move_l_imm_absl(0x66666666u, SCRATCH_BASE + 0x588u);

	a.move_l_imm_dn(2, 0xCAFE1234u);
	a.move_l_imm_dn(4, 0xD4D4D4D4u);
	a.move_l_imm_dn(5, 0xD5D5D5D5u);
	a.move_l_imm_dn(6, 0xD6D6D6D6u);
	a.movea_l_imm(0, SCRATCH_BASE + 0x5F0u);

	a.w16(0x48F6u); a.w16(0x0004u); a.w16(0x0170u); a.w32(0xFFFFFFFCu); // MOVEM.L D2, (-4, A6)
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x57Cu, 0xCAFE1234u, 3, 0x0701u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x578u, 0x33333333u, 3, 0x0702u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x580u, 0x44444444u, 3, 0x0703u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x584u, 0x55555555u, 3, 0x0704u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x588u, 0x66666666u, 3, 0x0705u);

	a.w16(0x48F6u); a.w16(0x0004u); a.w16(0x0170u); a.w32(0xFFFFFFF0u); // MOVEM.L D2, (-16, A6)
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x570u, 0xCAFE1234u, 3, 0x0706u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x574u, 0x11111111u, 3, 0x0707u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x578u, 0x33333333u, 3, 0x0708u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x580u, 0x44444444u, 3, 0x0709u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x584u, 0x55555555u, 3, 0x070Au);

	// 2) MOVEM.L (bd32, A6), D2: mask=$0004, full ext=$0170; D4/D5/D6/A0 must stay intact
	a.move_l_imm_absl(0xBEEF5678u, SCRATCH_BASE + 0x57Cu);
	a.moveq(2, 0);
	a.w16(0x4CF6u); a.w16(0x0004u); a.w16(0x0170u); a.w32(0xFFFFFFFCu); // MOVEM.L (-4, A6), D2
	a.assert_dn_eq_u32(2, 0xBEEF5678u, 0x070Bu);
	a.assert_dn_eq_u32(4, 0xD4D4D4D4u, 0x070Cu);
	a.assert_dn_eq_u32(5, 0xD5D5D5D5u, 0x070Du);
	a.assert_dn_eq_u32(6, 0xD6D6D6D6u, 0x070Eu);
	a.w16(0x2608u); // MOVE.L A0, D3
	a.assert_dn_eq_u32(3, SCRATCH_BASE + 0x5F0u, 0x070Fu);

	// 3) MOVEM.W / MOVEM.L (bd32, PC) with full ext=$0170
	size_t skip_lit = a.bcc_w_patch(0x0u);
	uint32_t pc_lit = a.pc();
	a.w32(0x80018002u); // two negative 16-bit words for MOVEM.W sign-extension
	a.w32(0x12345678u);
	a.w32(0x9ABCDEF0u);
	a.patch_b16(skip_lit, a.pc());

	a.moveq(1, 0);
	a.moveq(2, 0);
	a.moveq(3, 0);
	uint32_t ext_pc_w = a.pc() + 4u;
	int32_t bd_pc_w = static_cast<int32_t>(pc_lit) - static_cast<int32_t>(ext_pc_w);
	a.w16(0x4CBBu); a.w16(0x000Au); a.w16(0x0170u); a.w32(static_cast<uint32_t>(bd_pc_w)); // MOVEM.W (bd32, PC), D1/D3
	a.assert_dn_eq_u32(1, 0xFFFF8001u, 0x0710u);
	a.assert_dn_eq_u32(3, 0xFFFF8002u, 0x0711u);
	a.assert_dn_eq_u32(4, 0xD4D4D4D4u, 0x0712u);
	a.assert_dn_eq_u32(5, 0xD5D5D5D5u, 0x0713u);
	a.assert_dn_eq_u32(6, 0xD6D6D6D6u, 0x0714u);
	a.w16(0x2608u); // MOVE.L A0, D3
	a.assert_dn_eq_u32(3, SCRATCH_BASE + 0x5F0u, 0x0715u);

	uint32_t ext_pc_l = a.pc() + 4u;
	int32_t bd_pc_l = static_cast<int32_t>(pc_lit + 4u) - static_cast<int32_t>(ext_pc_l);
	a.w16(0x4CFBu); a.w16(0x0004u); a.w16(0x0170u); a.w32(static_cast<uint32_t>(bd_pc_l)); // MOVEM.L (bd32, PC), D2
	a.assert_dn_eq_u32(2, 0x12345678u, 0x0716u);
	a.assert_dn_eq_u32(4, 0xD4D4D4D4u, 0x0717u);
	a.assert_dn_eq_u32(5, 0xD5D5D5D5u, 0x0718u);
	a.assert_dn_eq_u32(6, 0xD6D6D6D6u, 0x0719u);
	a.w16(0x2608u); // MOVE.L A0, D3
	a.assert_dn_eq_u32(3, SCRATCH_BASE + 0x5F0u, 0x071Au);

	// 4) MOVEM.{W,L} with ([bd, An], Xn, od) memory-indirect full-format EAs
	a.movea_l_imm(1, SCRATCH_BASE + 0x5A0u);
	a.moveq(7, 2);
	a.move_l_imm_absl(SCRATCH_BASE + 0x5C0u, SCRATCH_BASE + 0x5B0u); // [A1 + $10] -> $85C0 (+ D7*4 + 4 = $85CC)
	a.move_l_imm_absl(SCRATCH_BASE + 0x5E0u, SCRATCH_BASE + 0x5B8u); // [A1 + $14 + D7*2] -> $85E0 (+ 4 = $85E4)

	a.move_l_imm_absl(0x00000000u, SCRATCH_BASE + 0x5CCu);
	a.move_l_imm_absl(0x00000000u, SCRATCH_BASE + 0x5D0u);
	a.move_l_imm_absl(0x99887766u, SCRATCH_BASE + 0x5D4u);
	a.move_l_imm_dn(0, 0x10203040u);
	a.move_l_imm_dn(2, 0x50607080u);
	// MOVEM.L D0/D2, ([$10, A1], D7.L*4, $4) (ext=$7D26 != mask=$0005)
	a.w16(0x48F1u); a.w16(0x0005u);
	a.w16(Asm68k::ext_full(false, 7, true, 2, false, false, 2, 6));
	a.w16(0x0010u); a.w16(0x0004u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x5CCu, 0x10203040u, 3, 0x071Bu);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x5D0u, 0x50607080u, 3, 0x071Cu);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x5D4u, 0x99887766u, 3, 0x071Du);

	a.moveq(0, 0);
	a.moveq(2, 0);
	a.move_l_imm_dn(1, 0xD1D1D1D1u);
	a.move_l_imm_dn(5, 0xD5D5D5D5u);
	a.movea_l_imm(2, SCRATCH_BASE + 0x5F4u);
	// MOVEM.L ([$10, A1], D7.L*4, $4), D0/D2
	a.w16(0x4CF1u); a.w16(0x0005u);
	a.w16(Asm68k::ext_full(false, 7, true, 2, false, false, 2, 6));
	a.w16(0x0010u); a.w16(0x0004u);
	a.assert_dn_eq_u32(0, 0x10203040u, 0x071Eu);
	a.assert_dn_eq_u32(2, 0x50607080u, 0x071Fu);
	a.assert_dn_eq_u32(1, 0xD1D1D1D1u, 0x0720u);
	a.assert_dn_eq_u32(5, 0xD5D5D5D5u, 0x0721u);
	a.w16(0x260Au); // MOVE.L A2, D3
	a.assert_dn_eq_u32(3, SCRATCH_BASE + 0x5F4u, 0x0722u);

	// MOVEM.W with pre-indexed memory-indirect ([$14, A1, D7.L*2], $4) (ext=$7B22 != mask=$0005)
	a.move_l_imm_absl(0x00000000u, SCRATCH_BASE + 0x5E4u);
	a.move_l_imm_absl(0x77665544u, SCRATCH_BASE + 0x5E8u);
	a.move_l_imm_dn(0, 0x12348005u);
	a.move_l_imm_dn(2, 0x56780009u);
	a.w16(0x48B1u); a.w16(0x0005u);
	a.w16(Asm68k::ext_full(false, 7, true, 1, false, false, 2, 2));
	a.w16(0x0014u); a.w16(0x0004u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x5E4u, 0x80050009u, 3, 0x0723u);
	a.assert_mem_eq_u32(SCRATCH_BASE + 0x5E8u, 0x77665544u, 3, 0x0724u);

	a.moveq(0, 0);
	a.moveq(2, 0);
	a.w16(0x4CB1u); a.w16(0x0005u);
	a.w16(Asm68k::ext_full(false, 7, true, 1, false, false, 2, 2));
	a.w16(0x0014u); a.w16(0x0004u);
	a.assert_dn_eq_u32(0, 0xFFFF8005u, 0x0725u);
	a.assert_dn_eq_u32(2, 0x00000009u, 0x0726u);
	a.assert_dn_eq_u32(1, 0xD1D1D1D1u, 0x0727u);
	a.assert_dn_eq_u32(5, 0xD5D5D5D5u, 0x0728u);

	a.checkpoint(0x00070000u);
}

// -----------------------------------------------------------------------------
// Pseudo-random instruction stream generator (scales up to --instructions 10M)
// -----------------------------------------------------------------------------
class Xorshift32 {
public:
	uint32_t s;
	explicit Xorshift32(uint32_t seed) : s(seed ? seed : 0x13572468u) {}
	uint32_t next() {
		uint32_t x = s;
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		s = x;
		return x;
	}
};

void emit_random_block(Asm68k &a, LockstepHarness &h, uint32_t seed, uint32_t target_insts) {
	Xorshift32 rng(seed);
	// Seed registers & scratch data with deterministic non-trivial patterns
	for (int d = 0; d < 8; d++) a.move_l_imm_dn(d, rng.next());
	// A0..A3 point into safe aligned/unaligned FUZZ_DATA_BASE windows ($10000..$17FFF)
	for (int ar = 0; ar < 4; ar++) {
		a.movea_l_imm(ar, FUZZ_DATA_BASE + ar * 0x1000u + 0x200u);
	}
	for (uint32_t off = 0; off < 0x4000u; off += 4) {
		h.wr32(FUZZ_DATA_BASE + off, rng.next());
	}

	// Emit up to target_insts valid random 68030 instructions inside code buffer ($1000..$7800)
	uint32_t emitted = 0;
	while (emitted < target_insts && (a.pc() < 0x7400u)) {
		uint32_t kind = rng.next() % 12u;
		int ds = static_cast<int>(rng.next() & 7u);
		int dd = static_cast<int>(rng.next() & 7u);
		int sz = static_cast<int>(rng.next() % 3u); // 0=B, 1=W, 2=L

		switch (kind) {
		case 0: // ADD/SUB/AND/OR/EOR/CMP Dn, Dn
		{
			static const uint16_t ops[6] = {0xD000u, 0x9000u, 0xC000u, 0x8000u, 0xB100u, 0xB000u};
			uint16_t base_op = ops[rng.next() % 6u];
			if (base_op == 0xB100u) { // EOR Dn, Dn
				a.w16(static_cast<uint16_t>(0xB100u | (ds << 9) | (sz << 6) | dd));
			} else {
				a.w16(static_cast<uint16_t>(base_op | (dd << 9) | (sz << 6) | ds));
			}
			emitted++;
			break;
		}
		case 1: // MOVE.<sz> (d16, An), Dn  and  MOVE.<sz> Dn, (d16, An)
		{
			int an = static_cast<int>(rng.next() & 3u);
			int16_t d16 = static_cast<int16_t>(static_cast<int32_t>(rng.next() & 0xFFu) - 128);
			static const uint16_t mv_sz[3] = {0x1000u, 0x3000u, 0x2000u};
			if (rng.next() & 1u) {
				a.w16(static_cast<uint16_t>(mv_sz[sz] | (dd << 9) | Asm68k::ea_d16(an)));
			} else {
				a.w16(static_cast<uint16_t>(mv_sz[sz] | (an << 9) | (5 << 6) | ds));
			}
			a.w16(static_cast<uint16_t>(d16));
			emitted++;
			break;
		}
		case 2: // ADDX / SUBX / NEG / NEGX / NOT / CLR / TST
		{
			uint32_t sub = rng.next() % 5u;
			if (sub == 0) a.w16(static_cast<uint16_t>(0xD100u | (dd << 9) | (sz << 6) | ds));
			else if (sub == 1) a.w16(static_cast<uint16_t>(0x9100u | (dd << 9) | (sz << 6) | ds));
			else if (sub == 2) a.w16(static_cast<uint16_t>(0x4400u | (sz << 6) | dd));
			else if (sub == 3) a.w16(static_cast<uint16_t>(0x4000u | (sz << 6) | dd));
			else a.w16(static_cast<uint16_t>(0x4600u | (sz << 6) | dd));
			emitted++;
			break;
		}
		case 3: // Shifts & rotates by register D(ds)
		{
			uint16_t tp = static_cast<uint16_t>(rng.next() & 3u);
			uint16_t dir = static_cast<uint16_t>(rng.next() & 1u);
			a.w16(static_cast<uint16_t>(0xE020u | (ds << 9) | (dir << 8) | (sz << 6) | (tp << 3) | dd));
			emitted++;
			break;
		}
		case 4: // Bitfields on Dn: BFTST/BFEXTU/BFCHG/BFEXTS/BFCLR/BFFFO/BFSET/BFINS
		{
			uint16_t bfop = static_cast<uint16_t>(0xE8C0u | ((rng.next() & 7u) << 8) | dd);
			uint16_t off = static_cast<uint16_t>(rng.next() & 31u);
			uint16_t wid = static_cast<uint16_t>(rng.next() & 31u);
			a.w16(bfop);
			a.w16(static_cast<uint16_t>((ds << 12) | (off << 6) | wid));
			emitted++;
			break;
		}
		case 5: // MULU.W / MULS.W / MULU.L / MULS.L
		{
			if (rng.next() & 1u) {
				a.w16(static_cast<uint16_t>(((rng.next() & 1u) ? 0xC1C0u : 0xC0C0u) | (dd << 9) | ds));
			} else {
				a.w16(static_cast<uint16_t>(0x4C00u | ds));
				a.w16(static_cast<uint16_t>((dd << 12) | ((rng.next() & 1u) << 11)));
			}
			emitted++;
			break;
		}
		case 6: // DIVU.W / DIVS.W / DIVU.L / DIVS.L (avoid /0 by ORI #1 first)
		{
			int div_r = (ds == dd) ? ((dd + 1) & 7) : ds;
			a.w16(static_cast<uint16_t>(0x0080u | div_r));
			a.w32(1u); // ORI.L #1, D(div_r) -> guaranteed nonzero!
			if (rng.next() & 1u) {
				a.w16(static_cast<uint16_t>(((rng.next() & 1u) ? 0x81C0u : 0x80C0u) | (dd << 9) | div_r));
			} else {
				a.w16(static_cast<uint16_t>(0x4C40u | div_r));
				a.w16(static_cast<uint16_t>((dd << 12) | ((rng.next() & 1u) << 11)));
			}
			emitted += 2;
			break;
		}
		case 7: // ABCD / SBCD / NBCD / PACK / UNPK on Dn
		{
			uint32_t sub = rng.next() % 5u;
			if (sub == 0) a.w16(static_cast<uint16_t>(0xC100u | (dd << 9) | ds));
			else if (sub == 1) a.w16(static_cast<uint16_t>(0x8100u | (dd << 9) | ds));
			else if (sub == 2) a.w16(static_cast<uint16_t>(0x4800u | dd));
			else if (sub == 3) { a.w16(static_cast<uint16_t>(0x8140u | (dd << 9) | ds)); a.w16(0x0000u); }
			else { a.w16(static_cast<uint16_t>(0x8180u | (dd << 9) | ds)); a.w16(0x3030u); }
			emitted++;
			break;
		}
		case 8: // BSET / BCLR / BCHG / BTST on Dn
		{
			uint16_t bitop = static_cast<uint16_t>((rng.next() & 3u) << 6);
			a.w16(static_cast<uint16_t>(0x0100u | (ds << 9) | bitop | dd));
			emitted++;
			break;
		}
		case 9: // Brief indexed (d8, An, Xn*scale) read into Dn
		{
			int an = static_cast<int>(rng.next() & 3u);
			int xn = static_cast<int>(rng.next() & 7u);
			// Mask Xn & 0x3F so An + d8 + Xn*scale stays well within FUZZ_DATA_BASE
			a.w16(static_cast<uint16_t>(0x0280u | xn)); // ANDI.L #$3F, Xn
			a.w32(0x0000003Fu);
			a.w16(static_cast<uint16_t>(0x2000u | (dd << 9) | Asm68k::ea_idx(an)));
			a.w16(Asm68k::ext_brief(false, xn, true, static_cast<int>(rng.next() & 3u),
			                        static_cast<int8_t>((rng.next() & 0x3Fu) - 32)));
			emitted += 2;
			break;
		}
		case 10: // EXT.W / EXT.L / EXTB.L / SWAP / Scc
		{
			uint32_t sub = rng.next() % 5u;
			if (sub == 0) a.w16(static_cast<uint16_t>(0x4880u | dd));
			else if (sub == 1) a.w16(static_cast<uint16_t>(0x48C0u | dd));
			else if (sub == 2) a.w16(static_cast<uint16_t>(0x49C0u | dd));
			else if (sub == 3) a.w16(static_cast<uint16_t>(0x4840u | dd));
			else a.w16(static_cast<uint16_t>(0x50C0u | ((rng.next() & 0xFu) << 8) | dd));
			emitted++;
			break;
		}
		default: // CAS.L on (An) across 32/16/8/STERM windows
		{
			int an = static_cast<int>(rng.next() & 3u);
			int dc = ds;
			int du = (ds + 1) & 7;
			a.w16(static_cast<uint16_t>(0x0EC0u | Asm68k::ea_ind(an)));
			a.w16(static_cast<uint16_t>((du << 6) | dc));
			emitted++;
			break;
		}
		}
	}
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	uint64_t target_instructions = 50000ull;
	uint64_t max_blocks = 0; // 0 = auto from target_instructions
	uint32_t seed = 0x68030A11u;
	bool verbose = false;

	for (int i = 1; i < argc; i++) {
		std::string arg = argv[i];
		if (arg == "--instructions" && i + 1 < argc) {
			target_instructions = std::strtoull(argv[++i], nullptr, 0);
		} else if (arg == "--blocks" && i + 1 < argc) {
			max_blocks = std::strtoull(argv[++i], nullptr, 0);
		} else if (arg == "--seed" && i + 1 < argc) {
			seed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0));
		} else if (arg == "--verbose") {
			verbose = true;
		} else {
			std::fprintf(stderr, "Usage: %s [--instructions N] [--blocks N] [--seed S] [--verbose]\n", argv[0]);
			return 2;
		}
	}

	LockstepHarness h;
	h.verbose = verbose;

	// Phase 1: Directed ISA & exception self-checking lockstep suite
	h.clear_ram();
	install_vectors(h);
	{
		Asm68k cb(CODE_BASE);
		emit_block1_ea_and_bus(cb, h);
		emit_block2_alu(cb);
		emit_block3_bcd_chk_bits(cb);
		emit_block4_bitfields(cb);
		emit_block5_mul_div_cas_sys(cb);
		emit_block6_exceptions_trace_mbit(cb);
		emit_block7_movem_full_ext(cb);
		cb.finish_ok();

		h.load_bytes(cb.base, cb.bytes);
		h.reset_cpu(cb.base, ISP_TOP);
		if (!h.run_until_done()) {
			std::fprintf(stderr, "FAIL: Directed ISA lockstep suite\n");
			return 1;
		}
	}
	uint64_t directed_insts = h.compared_insts;
	std::printf("PASS [directed-isa]: %llu instructions verified in lockstep (%llu checkpoints)\n",
		static_cast<unsigned long long>(directed_insts),
		static_cast<unsigned long long>(h.checkpoints));

	// Phase 2: Pseudo-random lockstep fuzz blocks up to target_instructions / max_blocks
	uint64_t block_idx = 0;
	while ((max_blocks > 0) ? (block_idx < max_blocks) : (h.compared_insts < target_instructions)) {
		uint64_t remaining = (target_instructions > h.compared_insts)
			? (target_instructions - h.compared_insts) : 4000ull;
		uint32_t block_insts = (remaining > 6000ull || max_blocks > 0)
			? 6000u : static_cast<uint32_t>(remaining + 64u);

		// Build a tight loop around ~1000-inst block if block_insts > 1200 so code fits in 24 KB!
		uint32_t per_iter = (block_insts > 1200u) ? 1200u : block_insts;
		uint32_t loop_iters = (block_insts + per_iter - 1u) / per_iter;

		h.clear_ram();
		install_vectors(h);
		Asm68k cb(CODE_BASE);
		cb.move_l_imm_dn(7, loop_iters);
		cb.move_l_dn_absl(7, SCRATCH_BASE + 0x700u);
		uint32_t loop_top = cb.pc();
		emit_random_block(cb, h, seed ^ static_cast<uint32_t>(block_idx * 0x9E3779B9u), per_iter);
		// Decrement iteration counter in memory (so D7 is free inside random block!)
		// SUBQ.L #1, ($8700).L
		cb.w16(0x53B9u); cb.w32(SCRATCH_BASE + 0x700u);
		// BNE.L loop_top
		int32_t bne_disp = static_cast<int32_t>(loop_top) - static_cast<int32_t>(cb.pc() + 2u);
		cb.bcc_l(0x6u, bne_disp);
		cb.checkpoint(0x10000000u | static_cast<uint32_t>(block_idx));
		cb.finish_ok();

		h.load_bytes(cb.base, cb.bytes);
		h.reset_cpu(cb.base, ISP_TOP);
		if (!h.run_until_done()) {
			std::fprintf(stderr, "FAIL: Random lockstep block %llu\n",
				static_cast<unsigned long long>(block_idx));
			return 1;
		}
		block_idx++;
	}

	std::printf("PASS [cpu_lockstep]: %llu total instructions compared across %llu random blocks + directed ISA suite (0 mismatches)\n",
		static_cast<unsigned long long>(h.compared_insts),
		static_cast<unsigned long long>(block_idx));
	return 0;
}
