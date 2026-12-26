// Unit testbench for mc68030_ucode_rom & mc68030_pipe_au:
//   1. Reset microcode sequence (SSP @ $0, PC @ $4, odd-PC double-fault HALT, even-PC dispatch)
//   2. Exhaustive 65,536-opcode x 3-model (196,608-case) M10K decode sweep & all 16 lines ($0..$F)
//   3. 2-level micro-subroutine stack (u_ea_full_sub at depth 1 + nested PMMU walk at depth 2 + RTE restore)
//   4. Automatic PMMU table-walk micro-interrupt (pmmu_walk_req) & retry return without recursion
//   5. 3-stage instruction pipe (aligned +0, unaligned +2 branch entry, Format $A/$B pipe_restore)
//   6. Deferred per-word prefetch fault tags (branch-flush cancellation vs Stage C/B/D triggers)
//   7. All Autonomous Address Unit (AU) modes (incl. A7 .B stride-2 rule & *1/*2/*4/*8 scaled index)

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "Vtb_cpu_seq.h"
#include "verilated.h"

namespace {

// Package constants matching mc68030_pkg.sv
constexpr uint16_t UPC_RESET_ENTRY     = 0x000;
constexpr uint16_t UPC_IDLE_DISPATCH   = 0x00F;
constexpr uint16_t UPC_ILLEGAL_TRAP    = 0x010;
constexpr uint16_t UPC_LINEA_TRAP      = 0x018;
constexpr uint16_t UPC_LINEF_TRAP      = 0x020;
constexpr uint16_t UPC_BUS_ERR_LONG    = 0x070;
constexpr uint16_t UPC_PMMU_WALK_ENTRY = 0x0A0;

constexpr uint8_t SZ_BYTE = 0;
constexpr uint8_t SZ_WORD = 1;
constexpr uint8_t SZ_LONG = 2;

constexpr uint8_t AU_NOP           = 0;
constexpr uint8_t AU_ADVANCE_IR    = 1;
constexpr uint8_t AU_CONSUME_EXT16 = 2;
constexpr uint8_t AU_CONSUME_EXT32 = 3;
constexpr uint8_t AU_POSTINC       = 4;
constexpr uint8_t AU_PREDEC        = 5;
constexpr uint8_t AU_DISP16        = 6;
constexpr uint8_t AU_PC_DISP16     = 7;
constexpr uint8_t AU_BRIEF_IDX     = 8;
constexpr uint8_t AU_ADD_DISP      = 9;
constexpr uint8_t AU_ADD_INDEX     = 10;
constexpr uint8_t AU_LOAD_MAR_A    = 11;
constexpr uint8_t AU_INC_MAR       = 12;
constexpr uint8_t AU_DEC_MAR       = 13;
constexpr uint8_t AU_LOAD_PC_A     = 14;

constexpr uint8_t MEM_RD_DATA       = 1;
constexpr uint8_t MEM_RD_SUPV_DATA  = 4;
constexpr uint8_t MEM_PMMU_RD       = 14;
constexpr uint8_t MEM_PMMU_RMW_WR   = 15;

constexpr uint8_t PMMU_WALK_INIT    = 7;
constexpr uint8_t PMMU_WALK_STEP    = 8;
constexpr uint8_t PMMU_ATC_LOAD     = 9;

constexpr uint8_t SEQ_CALL          = 1;
constexpr uint8_t SEQ_RET           = 2;
constexpr uint8_t SEQ_DISPATCH_EXEC = 3;
constexpr uint8_t SEQ_END_INST      = 4;
constexpr uint8_t SEQ_FAULT_FRAME   = 6;
constexpr uint8_t SEQ_SPECIAL       = 7;

struct DecUnpacked {
	uint16_t ea_uaddr;
	uint16_t exec_uaddr;
	uint8_t  op_size;
	bool     use_ea_sub;
	bool     ea_read_val;
	bool     ea_is_rmw;
	bool     priv_inst;
	bool     chg_of_flow;
	bool     is_illegal;
	bool     is_linea;
	bool     is_linef;
	uint8_t  sub_mode;
};

DecUnpacked unpack_dec(uint64_t raw) {
	DecUnpacked d;
	d.ea_uaddr    = static_cast<uint16_t>((raw >> 25) & 0x7FFu);
	d.exec_uaddr  = static_cast<uint16_t>((raw >> 14) & 0x7FFu);
	d.op_size     = static_cast<uint8_t>((raw >> 12) & 0x3u);
	d.use_ea_sub  = ((raw >> 11) & 1u) != 0;
	d.ea_read_val = ((raw >> 10) & 1u) != 0;
	d.ea_is_rmw   = ((raw >> 9) & 1u) != 0;
	d.priv_inst   = ((raw >> 8) & 1u) != 0;
	d.chg_of_flow = ((raw >> 7) & 1u) != 0;
	d.is_illegal  = ((raw >> 6) & 1u) != 0;
	d.is_linea    = ((raw >> 5) & 1u) != 0;
	d.is_linef    = ((raw >> 4) & 1u) != 0;
	d.sub_mode    = static_cast<uint8_t>(raw & 0xFu);
	return d;
}

struct UwordUnpacked {
	uint8_t  a_sel;
	uint8_t  b_sel;
	uint8_t  d_dst;
	uint8_t  op_size;
	uint8_t  eu_op;
	uint8_t  cc_mode;
	uint8_t  au_op;
	uint8_t  mem_op;
	uint8_t  pmmu_op;
	uint8_t  seq_op;
	uint8_t  cond_sel;
	uint16_t target_upc;
	uint16_t imm16;
	bool     wait_mem_eu;
	bool     latch_mdr;
	bool     priv_req;
};

UwordUnpacked unpack_uword(const VlWide<3> &w) {
	const uint64_t lo = (static_cast<uint64_t>(w[1]) << 32) | static_cast<uint64_t>(w[0]);
	const uint64_t hi = static_cast<uint64_t>(w[2]) & 0xFFFFu;
	UwordUnpacked u;
	u.priv_req    = (lo & 1u) != 0;
	u.latch_mdr   = ((lo >> 1) & 1u) != 0;
	u.wait_mem_eu = ((lo >> 2) & 1u) != 0;
	u.imm16       = static_cast<uint16_t>((lo >> 3) & 0xFFFFu);
	u.target_upc  = static_cast<uint16_t>((lo >> 19) & 0x7FFu);
	u.cond_sel    = static_cast<uint8_t>((lo >> 30) & 0x1Fu);
	u.seq_op      = static_cast<uint8_t>((lo >> 35) & 0x7u);
	u.pmmu_op     = static_cast<uint8_t>((lo >> 38) & 0xFu);
	u.mem_op      = static_cast<uint8_t>((lo >> 42) & 0xFu);
	u.au_op       = static_cast<uint8_t>((lo >> 46) & 0xFu);
	u.cc_mode     = static_cast<uint8_t>((lo >> 50) & 0xFu);
	u.eu_op       = static_cast<uint8_t>((lo >> 54) & 0x3Fu);
	u.op_size     = static_cast<uint8_t>((lo >> 60) & 0x3u);
	const uint64_t top18 = (hi << 2) | ((lo >> 62) & 0x3u);
	u.d_dst       = static_cast<uint8_t>(top18 & 0x3Fu);
	u.b_sel       = static_cast<uint8_t>((top18 >> 6) & 0x3Fu);
	u.a_sel       = static_cast<uint8_t>((top18 >> 12) & 0x3Fu);
	return u;
}

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const char *msg) {
	if (ok) {
		++g_pass;
	} else {
		++g_fail;
		std::fprintf(stderr, "[FAIL] %s\n", msg);
	}
}

void tick(Vtb_cpu_seq &dut) {
	dut.clk = 0;
	dut.eval();
	dut.clk = 1;
	dut.eval();
	dut.clk = 0;
	dut.eval();
}

void reset_all(Vtb_cpu_seq &dut) {
	dut.ce                  = 1;
	dut.reset               = 1;
	dut.ir_in               = 0x4E71;
	dut.ir_valid            = 0;
	dut.decode_latch_en     = 0;
	dut.stall               = 0;
	dut.cond_true           = 0;
	dut.dispatch_next_ir    = 0;
	dut.pmmu_walk_req       = 0;
	dut.fault_inject_req    = 0;
	dut.fault_target_upc    = 0;
	dut.rte_upc_load_en     = 0;
	dut.rte_upc_state       = 0;
	dut.sr_s                = 1;
	dut.ifetch_ready        = 0;
	dut.ifetch_rdata        = 0;
	dut.ifetch_berr         = 0;
	dut.ifetch_mmu_fault    = 0;
	dut.au_op_raw           = AU_NOP;
	dut.op_size_raw         = SZ_LONG;
	dut.an_is_a7            = 0;
	dut.au_base             = 0;
	dut.au_index            = 0;
	dut.au_scale            = 0;
	dut.au_disp             = 0;
	dut.pc_load_en          = 0;
	dut.pc_load_val         = 0;
	dut.pipe_restore_en     = 0;
	dut.pipe_restore_b      = 0;
	dut.pipe_restore_c      = 0;
	dut.pipe_restore_b_addr = 0;
	tick(dut);
	tick(dut);
	dut.reset = 0;
	dut.eval();
}

// 1. Reset Microprogram Sequence Test
void test_reset_sequence(Vtb_cpu_seq &dut) {
	reset_all(dut);
	check(dut.upc_cur == UPC_RESET_ENTRY, "reset: initial upc_cur == UPC_RESET_ENTRY (0x000)");
	auto uw0 = unpack_uword(dut.uword_raw);
	check(uw0.mem_op == MEM_RD_SUPV_DATA && uw0.wait_mem_eu && uw0.latch_mdr,
	      "reset[0]: reads initial SSP @ $0000_0000 via MEM_RD_SUPV_DATA");

	// Verify stall and ce=0 hold upc_cur
	dut.stall = 1;
	tick(dut);
	check(dut.upc_cur == 0x000, "reset: stall=1 holds upc_cur at 0x000");
	dut.stall = 0;
	dut.ce    = 0;
	tick(dut);
	check(dut.upc_cur == 0x000, "reset: ce=0 holds upc_cur at 0x000");
	dut.ce = 1;

	// Step 0 -> 1: write MDR -> ISP, increment MAR to $0000_0004
	tick(dut);
	auto uw1 = unpack_uword(dut.uword_raw);
	check(dut.upc_cur == 0x001 && uw1.au_op == AU_INC_MAR, "reset[1]: writes ISP & increments MAR to $4");

	// Step 1 -> 2: read initial PC @ $0000_0004
	tick(dut);
	auto uw2 = unpack_uword(dut.uword_raw);
	check(dut.upc_cur == 0x002 && uw2.mem_op == MEM_RD_SUPV_DATA, "reset[2]: reads initial PC @ $4");

	// Step 2 -> 3 -> 4 (even PC: cond_true = 0 -> AU_LOAD_PC_A -> SEQ_END_INST)
	tick(dut); // 0x003 odd-bit test
	tick(dut); // 0x004 branch if odd
	dut.cond_true = 0;
	tick(dut); // 0x005 AU_LOAD_PC_A
	auto uw5 = unpack_uword(dut.uword_raw);
	check(uw5.au_op == AU_LOAD_PC_A, "reset[5]: even initial PC issues AU_LOAD_PC_A");
	tick(dut); // 0x006 SEQ_END_INST
	auto uw6 = unpack_uword(dut.uword_raw);
	check(uw6.seq_op == SEQ_END_INST, "reset[6]: finishes reset sequence at SEQ_END_INST");

	// Also verify odd initial PC enters double-fault HALT loop
	reset_all(dut);
	tick(dut); // 0x001
	tick(dut); // 0x002
	tick(dut); // 0x003
	tick(dut); // 0x004
	dut.cond_true = 1; // odd PC detected
	tick(dut);
	auto uwh = unpack_uword(dut.uword_raw);
	check(uwh.seq_op == SEQ_SPECIAL && uwh.imm16 == 0x0004,
	      "reset odd PC: enters SEQ_SPECIAL double-fault HALT");
	const uint16_t halt_upc = dut.upc_cur;
	tick(dut);
	check(dut.upc_cur == halt_upc, "reset odd PC: stays halted in self-loop");
}

// 2. Exhaustive 65,536-Opcode x 3-Model Decode M10K Sweep + Spot Checks
void test_decode_all_lines_and_models(Vtb_cpu_seq &dut) {
	reset_all(dut);
	dut.decode_latch_en = 1;
	dut.ir_valid        = 1;

	struct Counts {
		int legal   = 0;
		int illegal = 0;
		int linea   = 0;
		int linef   = 0;
		int priv    = 0;
	} c020, cec, c030;

	auto tally = [](Counts &c, const DecUnpacked &d) {
		if (d.is_linea) {
			++c.linea;
		} else if (d.is_linef) {
			++c.linef;
		} else if (d.is_illegal) {
			++c.illegal;
		} else {
			++c.legal;
			if (d.priv_inst) {
				++c.priv;
			}
		}
	};

	for (uint32_t ir = 0; ir <= 0xFFFFu; ++ir) {
		dut.ir_in = static_cast<uint16_t>(ir);
		tick(dut);
		const auto d0 = unpack_dec(dut.dec_raw_020);
		const auto d1 = unpack_dec(dut.dec_raw_ec030);
		const auto d2 = unpack_dec(dut.dec_raw_030);
		tally(c020, d0);
		tally(cec, d1);
		tally(c030, d2);
	}

	check(c020.legal == 47742 && c020.priv == 323 && c020.illegal == 9925 &&
	          c020.linea == 4096 && c020.linef == 3773,
	      "64K sweep CPU_MODEL=0 (MC68020): exact legal/priv/illegal/linea/linef counts");
	check(cec.legal == 47698 && cec.priv == 323 && cec.illegal == 9969 &&
	          cec.linea == 4096 && cec.linef == 3773,
	      "64K sweep CPU_MODEL=1 (MC68EC030): exact legal/priv/illegal/linea/linef counts");
	check(c030.legal == 47762 && c030.priv == 387 && c030.illegal == 9969 &&
	          c030.linea == 4096 && c030.linef == 3709,
	      "64K sweep CPU_MODEL=2 (MC68030): exact legal/priv/illegal/linea/linef counts");

	auto lookup = [&](uint16_t opcode, DecUnpacked &d0, DecUnpacked &d1, DecUnpacked &d2) {
		dut.ir_in = opcode;
		tick(dut);
		d0 = unpack_dec(dut.dec_raw_020);
		d1 = unpack_dec(dut.dec_raw_ec030);
		d2 = unpack_dec(dut.dec_raw_030);
	};

	DecUnpacked d0, d1, d2;

	// Line $0: CALLM ($06D0) & RTM ($06C0) legal on 68020, illegal on 68EC030/68030
	lookup(0x06D0, d0, d1, d2);
	check(!d0.is_illegal && d0.use_ea_sub && d0.chg_of_flow && d1.is_illegal && d2.is_illegal,
	      "Line $0: CALLM (A0) ($06D0) legal on 68020 only");
	lookup(0x06C0, d0, d1, d2);
	check(!d0.is_illegal && d1.is_illegal && d2.is_illegal,
	      "Line $0: RTM D0 ($06C0) legal on 68020 only");

	// Line $0: BTST Dn,#imm ($013C) legal vs BTST #n,#imm ($083C) illegal; CAS.L ($0ED0) RMW; MOVES ($0E90) priv
	lookup(0x013C, d0, d1, d2);
	check(!d2.is_illegal && d2.use_ea_sub && d2.ea_read_val, "Line $0: BTST D0,#imm ($013C) legal");
	lookup(0x083C, d0, d1, d2);
	check(d2.is_illegal, "Line $0: BTST #n,#imm ($083C) illegal");
	lookup(0x0ED0, d0, d1, d2);
	check(!d2.is_illegal && d2.ea_is_rmw && d2.op_size == SZ_LONG, "Line $0: CAS.L ($0ED0) RMW");
	lookup(0x0E90, d0, d1, d2);
	check(!d2.is_illegal && d2.priv_inst, "Line $0: MOVES.L ($0E90) privileged");

	// Lines $1/$2/$3: MOVE.B An illegal ($1008), MOVEA.B illegal ($1040), MOVE.L (d16,A0),D0 ($2028) legal
	lookup(0x1008, d0, d1, d2);
	check(d2.is_illegal, "Line $1: MOVE.B A0,D0 ($1008) illegal");
	lookup(0x1040, d0, d1, d2);
	check(d2.is_illegal, "Line $1: MOVEA.B D0,A0 ($1040) illegal");
	lookup(0x2028, d0, d1, d2);
	check(!d2.is_illegal && d2.use_ea_sub && d2.ea_read_val && d2.op_size == SZ_LONG,
	      "Line $2: MOVE.L (d16,A0),D0 ($2028) legal");
	lookup(0x3040, d0, d1, d2);
	check(!d2.is_illegal && !d2.use_ea_sub && d2.op_size == SZ_WORD,
	      "Line $3: MOVEA.W D0,A0 ($3040) legal");

	// Line $4: EXTB.L D0 ($49C0) legal, $41C0 illegal, LEA (A0),A4 ($49D0) legal, ILLEGAL ($4AFC), RTE ($4E73) priv
	lookup(0x49C0, d0, d1, d2);
	check(!d2.is_illegal && !d2.use_ea_sub && d2.op_size == SZ_LONG, "Line $4: EXTB.L D0 ($49C0) legal");
	lookup(0x41C0, d0, d1, d2);
	check(d2.is_illegal, "Line $4: LEA D0,A0 ($41C0) illegal");
	lookup(0x49D0, d0, d1, d2);
	check(!d2.is_illegal && d2.use_ea_sub && !d2.ea_read_val, "Line $4: LEA (A0),A4 ($49D0) legal");
	lookup(0x4AFC, d0, d1, d2);
	check(d2.is_illegal, "Line $4: ILLEGAL ($4AFC) traps Vector 4");
	lookup(0x4E73, d0, d1, d2);
	check(!d2.is_illegal && d2.priv_inst && d2.chg_of_flow, "Line $4: RTE ($4E73) priv & chg_of_flow");

	// Line $5..$E spot checks
	lookup(0x5208, d0, d1, d2);
	check(d2.is_illegal, "Line $5: ADDQ.B #1,A0 ($5208) illegal");
	lookup(0x5248, d0, d1, d2);
	check(!d2.is_illegal && d2.op_size == SZ_LONG, "Line $5: ADDQ.W #1,A0 ($5248) legal 32-bit");
	lookup(0x60FF, d0, d1, d2);
	check(!d2.is_illegal && d2.chg_of_flow && d2.op_size == SZ_LONG, "Line $6: BRA.L ($60FF) legal");
	lookup(0x702A, d0, d1, d2);
	check(!d2.is_illegal && !d2.use_ea_sub, "Line $7: MOVEQ #42,D0 ($702A) legal");
	lookup(0x712A, d0, d1, d2);
	check(d2.is_illegal, "Line $7: $712A (bit 8=1) illegal");
	lookup(0x8140, d0, d1, d2);
	check(!d2.is_illegal, "Line $8: PACK D0,D0,#adj ($8140) legal");
	lookup(0x9080, d0, d1, d2);
	check(!d2.is_illegal && d2.op_size == SZ_LONG, "Line $9: SUB.L D0,D0 ($9080) legal");
	lookup(0xA9F4, d0, d1, d2);
	check(d2.is_linea && !d2.is_illegal, "Line $A: _ExitToShell ($A9F4) is_linea");
	lookup(0xB108, d0, d1, d2);
	check(!d2.is_illegal && d2.op_size == SZ_BYTE, "Line $B: CMPM.B (A0)+,(A0)+ ($B108) legal");
	lookup(0xC188, d0, d1, d2);
	check(!d2.is_illegal, "Line $C: EXG D0,A0 ($C188) legal");
	lookup(0xD190, d0, d1, d2);
	check(!d2.is_illegal && d2.ea_is_rmw, "Line $D: ADD.L D0,(A0) ($D190) RMW legal");
	lookup(0xEFC0, d0, d1, d2);
	check(!d2.is_illegal && d2.sub_mode == 7, "Line $E: BFINS D0,D0{o:w} ($EFC0) legal");
	lookup(0xEFD0, d0, d1, d2);
	check(!d2.is_illegal && d2.use_ea_sub && d2.ea_is_rmw, "Line $E: BFINS D0,(A0){o:w} ($EFD0) mem RMW");

	// Line $F: CpID=0 PMMU ($F010) priv on 68030 vs Line-F on 68020/68EC030; CpID=1 FBcc ($F2BF); CpID=2 ($F400) Line-F
	lookup(0xF010, d0, d1, d2);
	check(d0.is_linef && d1.is_linef && !d2.is_linef && d2.priv_inst,
	      "Line $F: PMMU ($F010) legal+priv on 68030, Line-F on 68020 & 68EC030");
	lookup(0xF2BF, d0, d1, d2);
	check(!d2.is_linef && !d2.is_illegal && d2.chg_of_flow,
	      "Line $F: CpID=1 FBcc.W predicate 63 ($F2BF) legal CIR");
	lookup(0xF327, d0, d1, d2);
	check(!d2.is_linef && d2.priv_inst, "Line $F: FSAVE -(A7) ($F327) privileged");
	lookup(0xF400, d0, d1, d2);
	check(d2.is_linef, "Line $F: CpID=2 ($F400) is_linef");

	// Verify trap vector dispatch in sequencer (Line-A, Line-F, Illegal)
	dut.decode_latch_en  = 0;
	dut.ir_in            = 0xA000;
	tick(dut); // prime dec_rom
	dut.dispatch_next_ir = 1;
	tick(dut);
	dut.dispatch_next_ir = 0;
	check(dut.upc_cur == UPC_LINEA_TRAP, "dispatch Line-A -> UPC_LINEA_TRAP (0x018)");

	dut.ir_in = 0xF400;
	tick(dut);
	dut.dispatch_next_ir = 1;
	tick(dut);
	dut.dispatch_next_ir = 0;
	check(dut.upc_cur == UPC_LINEF_TRAP, "dispatch Line-F -> UPC_LINEF_TRAP (0x020)");

	dut.ir_in = 0x4AFC;
	tick(dut);
	dut.dispatch_next_ir = 1;
	tick(dut);
	dut.dispatch_next_ir = 0;
	check(dut.upc_cur == UPC_ILLEGAL_TRAP, "dispatch $4AFC -> UPC_ILLEGAL_TRAP (0x010)");
}

// 3. 2-Level Micro-Subroutine Stack (SEQ_CALL -> depth 1 + nested PMMU walk -> depth 2 + RTE restore)
void test_two_level_call_ret_and_rte_restore(Vtb_cpu_seq &dut) {
	reset_all(dut);
	dut.ir_valid = 1;
	// MOVE.L (bd,A0,Xn),D1 ($2230): use_ea_sub=1 dispatches to ea_val_idx at depth 0 (exec_uaddr stays in dec_latched_q)
	dut.ir_in = 0x2230;
	tick(dut); // prime dec_rom
	const auto dec = unpack_dec(dut.dec_raw_030);
	check(dec.use_ea_sub && dec.ea_read_val, "2-level stack: $2230 uses ea_val_idx subroutine");

	dut.dispatch_next_ir = 1;
	tick(dut);
	dut.dispatch_next_ir = 0;
	const uint8_t dispatch_depth = static_cast<uint8_t>((dut.upc_save_state >> 33) & 0x3u);
	check(dut.upc_cur == dec.ea_uaddr && dispatch_depth == 0,
	      "2-level stack: dispatched to ea_val_idx at depth=0");

	// Cycle 0 of ea_val_idx checks COND_EXT_FULL; set cond_true=1 to branch to ea_val_idx_full
	dut.cond_true = 1;
	tick(dut);
	auto uw_call = unpack_uword(dut.uword_raw);
	check(uw_call.seq_op == SEQ_CALL, "2-level stack: ea_val_idx_full issues SEQ_CALL u_ea_full_sub");
	const uint16_t caller_resume_upc = static_cast<uint16_t>(dut.upc_cur + 1u);

	// Execute SEQ_CALL -> uret_depth becomes 1 (uret0 = caller_resume_upc), leaving 1 slot free for a PMMU walk
	tick(dut);
	const uint8_t  depth_after_call = static_cast<uint8_t>((dut.upc_save_state >> 33) & 0x3u);
	const uint16_t uret0_after_call = static_cast<uint16_t>((dut.upc_save_state >> 11) & 0x7FFu);
	check(depth_after_call == 1 && dut.upc_cur == uw_call.target_upc &&
	          uret0_after_call == caller_resume_upc,
	      "2-level stack: SEQ_CALL enters u_ea_full_sub at depth=1");

	// Step through u_ea_full_sub (0xC804 multi-way entry +7 -> u_ea_full_slow) with cond_true=0 to reach indirect pointer MEM_RD_DATA
	const auto uw_ef_entry = unpack_uword(dut.uword_raw);
	if (uw_ef_entry.seq_op == SEQ_FAULT_FRAME && uw_ef_entry.imm16 == 0xC804u) {
		dut.fault_target_upc = static_cast<uint16_t>(uw_ef_entry.target_upc + 7u);
	}
	dut.cond_true = 0;
	int guard = 0;
	while (unpack_uword(dut.uword_raw).mem_op != MEM_RD_DATA && guard < 32) {
		tick(dut);
		dut.fault_target_upc = 0;
		++guard;
	}
	const uint16_t mem_ind_upc = dut.upc_cur;
	check(unpack_uword(dut.uword_raw).mem_op == MEM_RD_DATA,
	      "2-level stack: reached indirect MEM_RD_DATA inside u_ea_full_sub");

	// Trigger nested PMMU walk at depth 1 -> reaches depth 2 (uret0 = mem_ind_upc, uret1 = caller_resume_upc)
	dut.pmmu_walk_req = 1;
	tick(dut);
	dut.pmmu_walk_req = 0;
	const uint64_t saved_mid_state = dut.upc_save_state;
	const uint16_t saved_mid_upc   = dut.upc_cur;
	const uint8_t  saved_depth     = static_cast<uint8_t>((saved_mid_state >> 33) & 0x3u);
	const uint16_t saved_uret0     = static_cast<uint16_t>((saved_mid_state >> 11) & 0x7FFu);
	const uint16_t saved_uret1     = static_cast<uint16_t>((saved_mid_state >> 22) & 0x7FFu);
	check(saved_depth == 2 && saved_mid_upc == UPC_PMMU_WALK_ENTRY &&
	          saved_uret0 == mem_ind_upc && saved_uret1 == caller_resume_upc,
	      "2-level stack: nested PMMU walk inside u_ea_full_sub reaches depth=2");

	// Complete PMMU walk via COND_PMMU_DONE -> SEQ_RET pops depth 2 -> 1 back to mem_ind_upc
	tick(dut); // 0x0A0 PMMU_WALK_INIT -> 0x0A1 COND_PMMU_FAULT
	tick(dut); // 0x0A1 COND_PMMU_FAULT (false) -> 0x0A2 COND_PMMU_DONE
	dut.cond_true = 1;
	tick(dut); // 0x0A2 COND_PMMU_DONE (true -> u_pmmu_walk_done)
	guard = 0;
	while (unpack_uword(dut.uword_raw).seq_op != SEQ_RET && guard < 8) {
		tick(dut);
		++guard;
	}
	check(unpack_uword(dut.uword_raw).seq_op == SEQ_RET,
	      "2-level stack: PMMU walk reached SEQ_RET");
	tick(dut);
	const uint8_t depth_after_walk = static_cast<uint8_t>((dut.upc_save_state >> 33) & 0x3u);
	check(dut.upc_cur == mem_ind_upc && depth_after_walk == 1,
	      "2-level stack: PMMU walk SEQ_RET pops back to u_ea_full_sub at depth=1");

	// Finish u_ea_full_sub (cond_true=1) to u_ea_full_done SEQ_RET
	guard = 0;
	while (unpack_uword(dut.uword_raw).seq_op != SEQ_RET && guard < 32) {
		tick(dut);
		++guard;
	}
	check(unpack_uword(dut.uword_raw).seq_op == SEQ_RET, "2-level stack: reached SEQ_RET at u_ea_full_done");

	// Pop level 1 -> returns to caller_resume_upc in ea_val_idx_full (depth becomes 0)
	tick(dut);
	const uint8_t depth_after_sub = static_cast<uint8_t>((dut.upc_save_state >> 33) & 0x3u);
	check(dut.upc_cur == caller_resume_upc && depth_after_sub == 0,
	      "2-level stack: u_ea_full_sub SEQ_RET pops back to ea_val_idx_full + 1 at depth=0");

	// Step to SEQ_DISPATCH_EXEC at end of ea_val_idx_full -> transitions to dec.exec_uaddr (depth 0)
	guard = 0;
	while (unpack_uword(dut.uword_raw).seq_op != SEQ_DISPATCH_EXEC && guard < 8) {
		tick(dut);
		++guard;
	}
	check(unpack_uword(dut.uword_raw).seq_op == SEQ_DISPATCH_EXEC,
	      "2-level stack: reached SEQ_DISPATCH_EXEC");
	tick(dut);
	const uint8_t final_depth = static_cast<uint8_t>((dut.upc_save_state >> 33) & 0x3u);
	check(dut.upc_cur == dec.exec_uaddr && final_depth == 0,
	      "2-level stack: SEQ_DISPATCH_EXEC enters exec_uaddr with stack depth 0");

	// Inject fault and then restore mid-subroutine 2-level state via rte_upc_load_en
	dut.fault_inject_req = 1;
	dut.fault_target_upc = UPC_BUS_ERR_LONG;
	tick(dut);
	dut.fault_inject_req = 0;
	check(dut.upc_cur == UPC_BUS_ERR_LONG, "fault_inject_req vectors to UPC_BUS_ERR_LONG");

	dut.rte_upc_load_en = 1;
	dut.rte_upc_state   = saved_mid_state;
	tick(dut);
	dut.rte_upc_load_en = 0;
	check(dut.upc_cur == saved_mid_upc && dut.upc_save_state == saved_mid_state,
	      "rte_upc_load_en restores exact 48-bit {op_size, exec_uaddr, depth, uret1, uret0, upc}");
}

// 4. PMMU Automatic Table-Walk Micro-Interrupt & Retry Return
void test_pmmu_walk_interrupt_and_retry(Vtb_cpu_seq &dut) {
	reset_all(dut);
	dut.ir_valid = 1;
	// MOVE.L (A0),D0 ($2010): ea_val_ind loads MAR on step 0, then issues MEM_RD_DATA on step 1
	dut.ir_in = 0x2010;
	tick(dut);
	dut.dispatch_next_ir = 1;
	tick(dut);
	dut.dispatch_next_ir = 0;
	check(unpack_uword(dut.uword_raw).au_op == AU_LOAD_MAR_A, "pmmu walk: ea_val_ind loads MAR before MEM_RD_DATA");
	tick(dut);

	const uint16_t mem_inst_upc = dut.upc_cur;
	auto uw_mem = unpack_uword(dut.uword_raw);
	check(uw_mem.mem_op == MEM_RD_DATA, "pmmu walk: at MEM_RD_DATA microinstruction before walk");

	// Assert pmmu_walk_req (ATC miss) even while stall=1; must push mem_inst_upc and vector to 0x0A0
	dut.pmmu_walk_req = 1;
	dut.stall         = 1;
	tick(dut);
	dut.stall = 0;
	check(dut.upc_cur == UPC_PMMU_WALK_ENTRY,
	      "pmmu walk: vectors to UPC_PMMU_WALK_ENTRY (0x0A0) preempting stall");
	check(unpack_uword(dut.uword_raw).pmmu_op == PMMU_WALK_INIT,
	      "pmmu walk: executes PMMU_WALK_INIT at 0x0A0");

	// Keep pmmu_walk_req=1 during walk to verify in_pmmu_walk_q + MEM_PMMU_RD mask prevents recursion!
	dut.cond_true = 0;
	tick(dut); // 0x0A1 COND_PMMU_FAULT (false)
	tick(dut); // 0x0A2 COND_PMMU_DONE  (false)
	tick(dut); // 0x0A3 load root PA into MAR
	tick(dut); // 0x0A4 u_pmmu_walk_loop: MEM_PMMU_RD
	check(unpack_uword(dut.uword_raw).mem_op == MEM_PMMU_RD && dut.upc_cur != UPC_PMMU_WALK_ENTRY,
	      "pmmu walk: MEM_PMMU_RD runs without recursive pmmu_walk_req re-entry");

	tick(dut); // 0x0A5: store MDR -> MMU2
	tick(dut); // 0x0A6: COND_PMMU_LONG_DESC
	dut.cond_true = 1;
	tick(dut); // branch to u_pmmu_walk_long (AU_INC_MAR)
	dut.cond_true = 0;
	tick(dut); // 2nd MEM_PMMU_RD
	tick(dut); // store MDR -> MMU3
	tick(dut); // u_pmmu_walk_eval: PMMU_WALK_STEP
	check(unpack_uword(dut.uword_raw).pmmu_op == PMMU_WALK_STEP, "pmmu walk: executes PMMU_WALK_STEP");

	tick(dut); // COND_PMMU_FAULT (false)
	tick(dut); // COND_PMMU_NEED_UM
	dut.cond_true = 1; // take COND_PMMU_NEED_UM -> u_pmmu_walk_um
	tick(dut);
	dut.cond_true = 0;
	tick(dut); // step from AU_LOAD_MAR_A to MEM_PMMU_RMW_WR
	check(unpack_uword(dut.uword_raw).mem_op == MEM_PMMU_RMW_WR,
	      "pmmu walk: executes locked MEM_PMMU_RMW_WR for U/M descriptor update");
	tick(dut); // jumps back to u_pmmu_walk_after_um (COND_PMMU_DONE)

	// COND_PMMU_DONE = 1 -> jumps to u_pmmu_walk_done (PMMU_ATC_LOAD -> SEQ_RET)
	dut.pmmu_walk_req = 0;
	dut.cond_true     = 1;
	tick(dut);
	check(unpack_uword(dut.uword_raw).pmmu_op == PMMU_ATC_LOAD,
	      "pmmu walk: executes PMMU_ATC_LOAD on leaf descriptor");
	tick(dut);
	check(unpack_uword(dut.uword_raw).seq_op == SEQ_RET, "pmmu walk: reaches SEQ_RET");
	tick(dut);
	check(dut.upc_cur == mem_inst_upc,
	      "pmmu walk: SEQ_RET returns to exact faulted MEM_RD_DATA microinstruction for retry");
}

// 5. 3-Stage Pipe: Aligned +0, Unaligned +2 Branch Entry, and Format $A/$B RTE Pipe Restore
void test_pipe_aligned_unaligned_and_restore(Vtb_cpu_seq &dut) {
	reset_all(dut);

	// Check FC=2 (user program) vs FC=6 (supervisor program)
	dut.sr_s = 0;
	dut.eval();
	check(dut.ifetch_fc == 2, "pipe: sr_s=0 drives FC=2 (User Program)");
	dut.sr_s = 1;
	dut.eval();
	check(dut.ifetch_fc == 6, "pipe: sr_s=1 drives FC=6 (Supervisor Program)");

	// Redirect to aligned 0x0000_1000 and feed two 32-bit longwords
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00001000u;
	tick(dut);
	dut.pc_load_en = 0;
	dut.eval();
	check(dut.ifetch_req && dut.ifetch_la == 0x00001000u && !dut.pipe_ir_valid,
	      "pipe aligned: requests 0x0000_1000 after flush");

	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x203C1234u; // @1000 = $203C (MOVE.L #imm,D0), @1002 = $1234
	tick(dut);
	check(dut.pipe_ir_valid && dut.pipe_ir == 0x203Cu && dut.pipe_ir_pc == 0x00001000u &&
	          dut.pipe_ext16_valid && dut.pipe_ext16 == 0x1234u,
	      "pipe aligned: fills Stage D ($203C @ 0x1000) and Stage C ($1234 @ 0x1002)");

	dut.ifetch_rdata = 0x56784E71u; // @1004 = $5678, @1006 = $4E71 (NOP)
	tick(dut);
	dut.ifetch_ready = 0;
	dut.eval();
	check(dut.pipe_ext32_valid && dut.pipe_ext32 == 0x12345678u &&
	          dut.pipe_stage_c == 0x1234u && dut.pipe_stage_b == 0x5678u &&
	          dut.pipe_stage_b_addr == 0x00001004u,
	      "pipe aligned: Stage C:B forms 32b imm $1234_5678, stage_b_addr == 0x1004");

	// Consume 32-bit extension while Stage D stays locked on $203C @ 0x1000
	dut.au_op_raw = AU_CONSUME_EXT32;
	dut.eval();
	check(dut.au_out == 0x12345678u, "pipe: AU_CONSUME_EXT32 outputs 0x1234_5678 on au_out");
	tick(dut);
	dut.au_op_raw = AU_NOP;
	dut.eval();
	check(dut.pipe_ir == 0x203Cu && dut.pipe_ir_pc == 0x00001000u &&
	          dut.pipe_ext16_valid && dut.pipe_ext16 == 0x4E71u,
	      "pipe: AU_CONSUME_EXT32 preserves Stage D and shifts $4E71 (@0x1006) into Stage C");

	// Advance IR -> $4E71 enters Stage D @ 0x1006
	dut.au_op_raw = AU_ADVANCE_IR;
	tick(dut);
	dut.au_op_raw = AU_NOP;
	dut.eval();
	check(dut.pipe_ir_valid && dut.pipe_ir == 0x4E71u && dut.pipe_ir_pc == 0x00001006u,
	      "pipe: AU_ADVANCE_IR shifts $4E71 into Stage D @ 0x1006");

	// Unaligned +2 branch target (0x0002_0002): must fetch aligned 0x0002_0000 and discard upper 16b!
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00020002u;
	tick(dut);
	dut.pc_load_en = 0;
	dut.eval();
	check(dut.ifetch_req && dut.ifetch_la == 0x00020000u,
	      "pipe +2 branch: requests 32b-aligned 0x0002_0000 for target 0x0002_0002");

	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0xDEAD7009u; // upper $DEAD @20000 must be discarded; lower $7009 @20002 kept!
	tick(dut);
	check(dut.pipe_ir_valid && dut.pipe_ir == 0x7009u && dut.pipe_ir_pc == 0x00020002u &&
	          !dut.pipe_ext16_valid,
	      "pipe +2 branch: discards upper word $DEAD and loads $7009 @ 0x0002_0002 into Stage D");

	dut.ifetch_rdata = 0x303C9999u; // @20004 = $303C, @20006 = $9999
	tick(dut);
	dut.ifetch_ready = 0;
	dut.eval();
	check(dut.pipe_ext16_valid && dut.pipe_stage_c == 0x303Cu &&
	          dut.pipe_stage_b == 0x9999u && dut.pipe_stage_b_addr == 0x00020006u,
	      "pipe +2 branch: next fetch seamlessly populates Stage C (@0x20004) & Stage B (@0x20006)");

	// Format $A/$B RTE pipe restoration
	dut.pipe_restore_en     = 1;
	dut.pipe_restore_c      = 0xABCDu;
	dut.pipe_restore_b      = 0xEF01u;
	dut.pipe_restore_b_addr = 0x0004000Au;
	tick(dut);
	dut.pipe_restore_en = 0;
	dut.eval();
	check(dut.pipe_stage_c == 0xABCDu && dut.pipe_stage_b == 0xEF01u &&
	          dut.pipe_stage_b_addr == 0x0004000Au && dut.ifetch_la == 0x0004000Cu,
	      "pipe RTE restore: restores Stage C/B/addr and resumes prefetch at b_addr + 2 (0x4000C)");
}

// 6. Deferred Prefetch Fault Tagging & Branch-Flush Cancellation
void test_deferred_prefetch_faults(Vtb_cpu_seq &dut) {
	reset_all(dut);

	// 6A. Speculative fault in Stage C/B cancelled by branch flush without ever trapping!
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00001FFEu; // +2 before page boundary 0x2000
	tick(dut);
	dut.pc_load_en = 0;

	// Deliver BRA.B ($6010) at 0x1FFE
	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x00006010u;
	tick(dut);
	dut.ifetch_ready = 0;
	dut.eval();
	check(dut.pipe_ir_valid && dut.pipe_ir == 0x6010u && !dut.pipe_ir_fault && !dut.pipe_ext_fault,
	      "fault cancel: BRA.B @ 0x1FFE in Stage D with 0 faults");

	// Next speculative fetch @ 0x2000 hits MMU page fault!
	check(dut.ifetch_req && dut.ifetch_la == 0x00002000u, "fault cancel: prefetches across page 0x2000");
	dut.ifetch_mmu_fault = 1;
	tick(dut);
	dut.ifetch_mmu_fault = 0;
	dut.eval();

	check(!dut.ifetch_req, "fault cancel: speculative prefetch halts after faulted word");
	check(!dut.pipe_ir_fault && !dut.pipe_ext_fault,
	      "fault cancel: faulted Stage C/B NEVER asserts pipe_ir_fault or pipe_ext_fault early");

	// Redirect PC via AU_LOAD_PC_A -> flushes faulted Stage C/B cleanly!
	dut.au_op_raw = AU_LOAD_PC_A;
	dut.au_base   = 0x00003000u;
	tick(dut);
	dut.au_op_raw = AU_NOP;
	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x4E714E75u;
	tick(dut);
	dut.ifetch_ready = 0;
	dut.eval();
	check(dut.pipe_ir_valid && dut.pipe_ir == 0x4E71u && !dut.pipe_ir_fault && !dut.pipe_ext_fault,
	      "fault cancel: branch flush completely cancels speculative prefetch fault");

	// 6B. Consuming a faulted Stage C word via AU_CONSUME_EXT16 asserts pipe_ext_fault!
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00005FFEu;
	tick(dut);
	dut.pc_load_en   = 0;
	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x0000303Cu; // MOVE.W #imm,D0 @ 0x5FFE
	tick(dut);
	dut.ifetch_ready = 0;
	dut.ifetch_berr  = 1; // bus error @ 0x6000 (extension word!)
	tick(dut);
	dut.ifetch_berr = 0;
	dut.eval();
	check(!dut.pipe_ir_fault && !dut.pipe_ext_fault,
	      "ext fault: still 0 before AU_CONSUME_EXT16 consumes faulted Stage C");

	dut.au_op_raw = AU_CONSUME_EXT16;
	dut.eval();
	check(dut.pipe_ext_fault && !dut.pipe_ir_fault,
	      "ext fault: pipe_ext_fault asserts immediately when AU_CONSUME_EXT16 consumes Stage C");
	tick(dut);
	dut.au_op_raw = AU_NOP;
	dut.eval();
	check(dut.pipe_ext_fault, "ext fault: pipe_ext_fault remains latched for exception handler");

	// 6C. Advancing a faulted Stage C word into Stage D asserts pipe_ir_fault!
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00007FFEu;
	tick(dut);
	dut.pc_load_en   = 0;
	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x00004E71u; // NOP @ 0x7FFE
	tick(dut);
	dut.ifetch_ready     = 0;
	dut.ifetch_mmu_fault = 1; // MMU fault on next opcode @ 0x8000
	tick(dut);
	dut.ifetch_mmu_fault = 0;
	dut.eval();
	check(!dut.pipe_ir_fault, "ir fault: 0 while NOP @ 0x7FFE is in Stage D");

	dut.au_op_raw = AU_ADVANCE_IR;
	tick(dut);
	dut.au_op_raw = AU_NOP;
	dut.eval();
	check(dut.pipe_ir_valid && dut.pipe_ir_pc == 0x00008000u && dut.pipe_ir_fault,
	      "ir fault: pipe_ir_fault asserts when faulted word @ 0x8000 enters Stage D");
}

// 7. Autonomous Address Unit (AU) All Addressing Modes & A7 .B Stride-2 Rule
void test_au_all_modes(Vtb_cpu_seq &dut) {
	reset_all(dut);

	// Load pipe with extension words for AU_DISP16, AU_PC_DISP16, AU_BRIEF_IDX
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00010000u;
	tick(dut);
	dut.pc_load_en   = 0;
	dut.ifetch_ready = 1;
	// @10000 = opcode $4E71, @10002 = d16 (-16 = 0xFFF0)
	dut.ifetch_rdata = 0x4E71FFF0u;
	tick(dut);
	// @10004 = pc_d16 (+0x0024), @10006 = brief ext (scale *4, d8 = -8 = 0xF8 -> 0x04F8)
	dut.ifetch_rdata = 0x002404F8u;
	tick(dut);
	dut.ifetch_ready = 0;

	// 7A. AU_POSTINC & AU_PREDEC (.B/+1, .W/+2, .L/+4, and A7 .B stride-2!)
	dut.au_base     = 0x00100010u;
	dut.an_is_a7    = 0;
	dut.op_size_raw = SZ_BYTE;
	dut.au_op_raw   = AU_POSTINC;
	dut.eval();
	check(dut.au_out == 0x00100011u, "AU_POSTINC .B (A0)+: au_out == base + 1");
	tick(dut);
	check(dut.mar_out == 0x00100010u, "AU_POSTINC .B (A0)+: mar_out == base");

	// A7 .B minimum stride 2 on POSTINC and PREDEC
	dut.an_is_a7    = 1;
	dut.op_size_raw = SZ_BYTE;
	dut.au_op_raw   = AU_POSTINC;
	dut.eval();
	check(dut.au_out == 0x00100012u, "AU_POSTINC .B (A7)+: minimum stride 2 -> base + 2");
	tick(dut);
	check(dut.mar_out == 0x00100010u, "AU_POSTINC .B (A7)+: mar_out == base");

	dut.au_op_raw = AU_PREDEC;
	dut.eval();
	check(dut.au_out == 0x0010000Eu, "AU_PREDEC .B -(A7): minimum stride 2 -> base - 2");
	tick(dut);
	check(dut.mar_out == 0x0010000Eu, "AU_PREDEC .B -(A7): mar_out == base - 2");

	dut.an_is_a7    = 0;
	dut.op_size_raw = SZ_WORD;
	dut.au_op_raw   = AU_PREDEC;
	tick(dut);
	check(dut.mar_out == 0x0010000Eu, "AU_PREDEC .W: mar_out == base - 2");

	dut.op_size_raw = SZ_LONG;
	dut.au_op_raw   = AU_POSTINC;
	dut.eval();
	check(dut.au_out == 0x00100014u, "AU_POSTINC .L: au_out == base + 4");
	tick(dut);
	check(dut.mar_out == 0x00100010u, "AU_POSTINC .L: mar_out == base");

	// 7B. AU_DISP16 (consumes 0xFFF0 = -16 from Stage C)
	dut.au_base   = 0x00200100u;
	dut.au_op_raw = AU_DISP16;
	dut.eval();
	check(dut.au_out == 0x002000F0u, "AU_DISP16: base + sext(0xFFF0) == 0x0020_00F0");
	tick(dut);
	check(dut.mar_out == 0x002000F0u && dut.pipe_ext16 == 0x0024u,
	      "AU_DISP16: latches MAR and consumes ext16 so 0x0024 enters Stage C");

	// 7C. AU_PC_DISP16 (Stage C is @ 0x0001_0004 with word 0x0024 -> 0x0001_0028)
	dut.au_op_raw = AU_PC_DISP16;
	dut.eval();
	check(dut.au_out == 0x00010028u, "AU_PC_DISP16: ext_pc(0x10004) + 0x0024 == 0x0001_0028");
	tick(dut);
	check(dut.mar_out == 0x00010028u && dut.pipe_ext16 == 0x04F8u,
	      "AU_PC_DISP16: latches MAR and consumes ext16 so 0x04F8 enters Stage C");

	// 7D. AU_BRIEF_IDX (Stage C = 0x04F8 -> d8 = -8, scale = *4, index = 0x10 -> +0x40 - 8 = +0x38)
	dut.au_base   = 0x00300000u;
	dut.au_index  = 0x00000010u;
	dut.au_scale  = 2; // *4
	dut.au_op_raw = AU_BRIEF_IDX;
	dut.eval();
	check(dut.au_out == 0x00300038u, "AU_BRIEF_IDX (*4, d8=-8): 0x300000 + (0x10<<2) - 8 == 0x300038");
	tick(dut);
	check(dut.mar_out == 0x00300038u, "AU_BRIEF_IDX: latches MAR");

	// 7E. AU_ADD_INDEX across *1, *2, *4, *8 + AU_ADD_DISP + AU_LOAD_MAR_A + AU_INC_MAR + AU_DEC_MAR
	const uint32_t expected_idx[4] = {0x10000005u, 0x1000000Au, 0x10000014u, 0x10000028u};
	for (uint8_t sc = 0; sc < 4; ++sc) {
		dut.au_base   = 0x10000000u;
		dut.au_index  = 0x00000005u;
		dut.au_scale  = sc;
		dut.au_op_raw = AU_ADD_INDEX;
		dut.eval();
		check(dut.au_out == expected_idx[sc], "AU_ADD_INDEX scale *1/*2/*4/*8 exact");
	}

	dut.au_base   = 0x40000000u;
	dut.au_disp   = 0xFFFFFF80u; // -128
	dut.au_op_raw = AU_ADD_DISP;
	tick(dut);
	check(dut.mar_out == 0x3FFFFF80u, "AU_ADD_DISP: 0x4000_0000 + (-128) == 0x3FFF_FF80");

	dut.au_base   = 0x50000100u;
	dut.au_op_raw = AU_LOAD_MAR_A;
	tick(dut);
	check(dut.mar_out == 0x50000100u, "AU_LOAD_MAR_A: mar_out == 0x5000_0100");

	dut.op_size_raw = SZ_LONG;
	dut.au_op_raw   = AU_INC_MAR;
	tick(dut);
	check(dut.mar_out == 0x50000104u, "AU_INC_MAR (.L): mar_out == 0x5000_0104");

	dut.op_size_raw = SZ_WORD;
	dut.au_op_raw   = AU_DEC_MAR;
	tick(dut);
	check(dut.mar_out == 0x50000102u, "AU_DEC_MAR (.W): mar_out == 0x5000_0102");
}

// 8. Closed-Loop Pipe <-> Microsequencer Multi-Instruction Stream Test
void test_closed_loop_pipe_and_sequencer(Vtb_cpu_seq &dut) {
	reset_all(dut);

	// Program at 0x0000_4000:
	//   0x4000: $702A (MOVEQ #42,D0)
	//   0x4002: $5080 (ADDQ.L #8,D0)
	//   0x4004: $4E71 (NOP)
	//   0x4006: $49C0 (EXTB.L D0)
	dut.pc_load_en  = 1;
	dut.pc_load_val = 0x00004000u;
	tick(dut);
	dut.pc_load_en   = 0;
	dut.ifetch_ready = 1;
	dut.ifetch_rdata = 0x702A5080u;
	tick(dut);
	dut.ifetch_rdata = 0x4E7149C0u;
	tick(dut);
	dut.ifetch_ready = 0;

	// Connect pipe_ir / pipe_ir_valid to u_rom_030 and dispatch instruction 0 ($702A)
	dut.ir_in    = dut.pipe_ir;
	dut.ir_valid = dut.pipe_ir_valid;
	tick(dut); // prime dec_rom for $702A

	dut.dispatch_next_ir = 1;
	tick(dut); // dispatches u_moveq
	dut.dispatch_next_ir = 0;

	uint16_t retired_pcs[4] = {0, 0, 0, 0};
	uint16_t retired_irs[4] = {0, 0, 0, 0};
	int      retired_cnt    = 0;

	for (int cyc = 0; cyc < 32 && retired_cnt < 4; ++cyc) {
		dut.ir_in    = dut.pipe_ir;
		dut.ir_valid = dut.pipe_ir_valid;
		const auto uw = unpack_uword(dut.uword_raw);
		dut.au_op_raw = uw.au_op;
		dut.eval();
		if (uw.seq_op == SEQ_END_INST) {
			retired_pcs[retired_cnt] = static_cast<uint16_t>(dut.pipe_ir_pc);
			retired_irs[retired_cnt] = dut.pipe_ir;
			++retired_cnt;
		}
		tick(dut);
	}

	check(retired_cnt == 4, "closed-loop: retired all 4 sequential instructions without double-fire");
	check(retired_pcs[0] == 0x4000u && retired_irs[0] == 0x702Au,
	      "closed-loop[0]: retired MOVEQ #42,D0 @ 0x4000");
	check(retired_pcs[1] == 0x4002u && retired_irs[1] == 0x5080u,
	      "closed-loop[1]: retired ADDQ.L #8,D0 @ 0x4002");
	check(retired_pcs[2] == 0x4004u && retired_irs[2] == 0x4E71u,
	      "closed-loop[2]: retired NOP @ 0x4004");
	check(retired_pcs[3] == 0x4006u && retired_irs[3] == 0x49C0u,
	      "closed-loop[3]: retired EXTB.L D0 @ 0x4006");
}

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	Vtb_cpu_seq dut;

	test_reset_sequence(dut);
	test_decode_all_lines_and_models(dut);
	test_two_level_call_ret_and_rte_restore(dut);
	test_pmmu_walk_interrupt_and_retry(dut);
	test_pipe_aligned_unaligned_and_restore(dut);
	test_deferred_prefetch_faults(dut);
	test_au_all_modes(dut);
	test_closed_loop_pipe_and_sequencer(dut);

	std::printf("[tb_cpu_seq] %d/%d checks passed (%d failed)\n",
	            g_pass, g_pass + g_fail, g_fail);
	return (g_fail == 0) ? 0 : 1;
}
