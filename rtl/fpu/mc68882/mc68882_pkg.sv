// Clean-sheet Motorola MC68881/MC68882 FPU shared package.
// Defines architectural constants, unified 128x80b M10K storage indices,
// horizontal microword layout, and CIR BIU <-> APU/Sequencer contracts
// per Motorola MC68881/MC68882 Floating-Point Coprocessor User's Manual (MC68881UM/AD).

package mc68882_pkg;
/* verilator lint_off UNUSEDPARAM */

	// CIR byte offsets (MC68881UM Section 7.2, Figure 7-1)
	localparam logic [4:0]
		CIR_RESPONSE  = 5'h00, // 16-bit R
		CIR_CONTROL   = 5'h02, // 16-bit W
		CIR_SAVE      = 5'h04, // 16-bit R
		CIR_RESTORE   = 5'h06, // 16-bit R/W
		CIR_OPWORD    = 5'h08, // 16-bit W
		CIR_COMMAND   = 5'h0A, // 16-bit W
		CIR_CONDITION = 5'h0E, // 16-bit W
		CIR_OPERAND   = 5'h10, // 32-bit R/W
		CIR_REGSELECT = 5'h14, // 16-bit R
		CIR_INSTADDR  = 5'h18, // 32-bit R/W (FPIAR)
		CIR_OPADDR    = 5'h1C; // 32-bit R/W

	// State frame format words (MC68881UM Section 6.4.2)
	localparam logic [15:0]
		FMT_NULL      = 16'h0000,
		FMT_NOT_READY = 16'h0100,
		FMT_ERR       = 16'h0200,
		FMT_IDLE_881  = 16'h1F18, // 28 bytes  =  7 longwords
		FMT_BUSY_881  = 16'h1FB4, // 180 bytes = 45 longwords
		FMT_IDLE_882  = 16'h1F38, // 56 bytes  = 14 longwords
		FMT_BUSY_882  = 16'h1FD4; // 212 bytes = 53 longwords

	localparam logic [31:0] BUSY_MAGIC_882 = 32'h6888_2B59;
	localparam logic [79:0] FP_RESET_NAN   = 80'h7FFF_FFFF_FFFF_FFFF_FFFF;

	// External operand data formats (command word bits [12:10])
	localparam logic [2:0]
		FMT_LONG   = 3'd0, // .L (32-bit signed integer)
		FMT_SINGLE = 3'd1, // .S (32-bit IEEE single)
		FMT_EXT    = 3'd2, // .X (96-bit extended in memory -> 80-bit internal)
		FMT_PACKED = 3'd3, // .P{#k} (96-bit packed decimal BCD, static k)
		FMT_WORD   = 3'd4, // .W (16-bit signed integer)
		FMT_DOUBLE = 3'd5, // .D (64-bit IEEE double)
		FMT_BYTE   = 3'd6, // .B (8-bit signed integer)
		FMT_PACKDY = 3'd7; // .P{Dn} (96-bit packed decimal BCD, dynamic k)

	// Unified 128 x 80-bit M10K storage address map:
	//   0..7   : FP0..FP7 architectural floating-point data registers
	//   8..31  : T0..T23 microcode scratch registers
	//   32..53 : FMOVECR documented + undocumented silicon ROM constants
	//   54..95 : 76-bit circular & hyperbolic CORDIC angle tables + pi/ln2/log constants
	//   96..127: Binary/BCD powers-of-10 scaling constants
	localparam logic [6:0]
		RF_BASE_FP      = 7'd0,
		RF_BASE_SCRATCH = 7'd8,
		RF_BASE_FMOVECR = 7'd32,
		RF_BASE_CORDIC  = 7'd54,
		RF_BASE_POW10   = 7'd96;

	// CIR BIU -> APU/Sequencer high-level command kind
	typedef enum logic [2:0] {
		FPU_CMD_NONE       = 3'd0,
		FPU_CMD_REG_OP     = 3'd1, // FPm, FPn (or monadic FPn) arithmetic / transcendental
		FPU_CMD_MEM_OP     = 3'd2, // <ea> -> unpack/convert -> arithmetic/FMOVE into FPn
		FPU_CMD_FMOVECR    = 3'd3, // FMOVECR #rom_offset, FPn (rounded to FPCR mode/prec)
		FPU_CMD_REG_TO_MEM = 3'd4, // FMOVE.<fmt> FPn, <ea> (incl. static/dynamic .P BCD)
		FPU_CMD_FTST_MEM   = 3'd5  // FTST.<fmt> <ea> (sets FPSR CC/EXC without modifying FPn)
	} fpu_cmd_kind_e;

	// FPCR rounding mode (FPCR[5:4]) & precision (FPCR[7:6])
	localparam logic [1:0]
		RND_NEAR = 2'b00,
		RND_ZERO = 2'b01,
		RND_MINF = 2'b10,
		RND_PINF = 2'b11;

	localparam logic [1:0]
		PREC_EXT = 2'b00,
		PREC_SGL = 2'b01,
		PREC_DBL = 2'b10,
		PREC_RSV = 2'b11;

	// FPSR exception status byte bit indices (FPSR[15:8] & FPCR[15:8])
	localparam int
		EXC_INEX1 = 0, // Decimal input inexact
		EXC_INEX2 = 1, // Floating-point rounding inexact
		EXC_DZ    = 2, // Divide by zero
		EXC_UNFL  = 3, // Underflow
		EXC_OVFL  = 4, // Overflow
		EXC_OPERR = 5, // Operand error
		EXC_SNAN  = 6, // Signaling NaN
		EXC_BSUN  = 7; // Branch/Set on Unordered

	// FPSR accrued exception byte bit indices (FPSR[7:3])
	localparam int
		AEXC_INEX = 0,
		AEXC_DZ   = 1,
		AEXC_UNFL = 2,
		AEXC_OVFL = 3,
		AEXC_IOP  = 4;

	// Microsequencer flow-control opcodes
	typedef enum logic [2:0] {
		FSEQ_NEXT    = 3'd0,
		FSEQ_JMP     = 3'd1,
		FSEQ_CALL    = 3'd2,
		FSEQ_RET     = 3'd3,
		FSEQ_BR_COND = 3'd4,
		FSEQ_LOOP    = 3'd5,
		FSEQ_DONE    = 3'd6,
		FSEQ_DISPATCH= 3'd7
	} fseq_op_e;

	// 72-bit horizontal MicroROM word (9 x M10K blocks at 1024 depth)
	typedef struct packed {
		fseq_op_e    seq_op;     // [71:69] Sequencer operation
		logic  [3:0] cond_sel;   // [68:65] Branch/loop condition selector
		logic  [9:0] next_upc;   // [64:55] Branch/call/loop target uPC (0..1023)
		logic  [6:0] a_sel;      // [54:48] Unified 128x80b M10K port-A read selector / dynamic mux
		logic  [6:0] b_sel;      // [47:41] Unified 128x80b M10K port-B read selector / dynamic mux
		logic  [6:0] d_sel;      // [40:34] Unified 128x80b M10K write destination selector
		logic        d_we;       // [33]    Write enable to unified 128x80b M10K
		logic  [5:0] apu_op;     // [32:27] Primary 76-bit mantissa / mul / div / sqrt / BCD micro-op
		logic  [3:0] shft_op;    // [26:23] 76-bit barrel / CORDIC shift & LZC control
		logic  [3:0] exp_op;     // [22:19] 17-bit signed exponent ALU control
		logic  [2:0] rnd_op;     // [18:16] IEEE-754 S/D/X rounding & subnormal pack control
		logic  [3:0] flag_op;    // [15:12] FPSR CC / QUOT / EXC / AEXC update control
		logic [11:0] imm12;      // [11:0]  Micro-immediate / loop count / constant offset
	} fpu_uword_t;

/* verilator lint_on UNUSEDPARAM */
endpackage
