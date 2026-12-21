// Clean-sheet MC68882 microcoded 76-bit Arithmetic Processing Unit (APU) & Sequencer.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_apu
	import mc68882_pkg::*;
(
	input  logic                clk,          // 40 MHz FPU core clock (posedge only)
	input  logic                reset,
	input  logic                abort,        // Pulses on FRESTORE Null/Idle to abort active op

	// Command launch from CIR BIU
	input  logic                cmd_valid,
	input  fpu_cmd_kind_e       cmd_kind,
	input  logic          [6:0] cmd_opmode,   // Command word bits [6:0] (or FMOVECR offset)
	input  logic          [2:0] cmd_fmt,      // External operand format [12:10]
	input  logic          [2:0] cmd_src_fp,   // Source FPm [12:10] when R/M == 0
	input  logic          [2:0] cmd_dst_fp,   // Primary destination FPn [9:7]
	input  logic          [2:0] cmd_cos_fp,   // Secondary cosine FPc [2:0] for FSINCOS
	input  logic                cmd_is_fsincos,
	input  logic signed   [6:0] cmd_k_factor, // Static/dynamic k-factor for .P BCD
	input  logic         [95:0] cmd_mem_raw,  // Raw external operand buffer (.B/.W/.L/.S/.D/.X/.P)
	input  logic          [1:0] fpcr_rnd_mode,
	input  logic          [1:0] fpcr_rnd_prec,

	// Execution status & concurrency hazard mask
	output logic                apu_busy,
	output logic                apu_done,
	output logic          [7:0] apu_dst_mask, // Bitmask of FP0..FP7 registers read/written by active op

	// Converted memory result & FPSR status updates
	output logic         [95:0] res_mem_raw,
	output logic          [3:0] res_cc,
	output logic                res_cc_we,
	output logic          [7:0] res_quot,
	output logic                res_quot_we,
	output logic          [7:0] res_exc,
	output logic          [4:0] res_aexc,

	// Unified 128 x 80-bit M10K storage & 1024 x 72-bit MicroROM ports
	output logic          [6:0] apu_raddr_a,
	output logic          [6:0] apu_raddr_b,
	input  logic         [79:0] apu_rdata_a,
	input  logic         [79:0] apu_rdata_b,
	output logic                apu_we,
	output logic          [6:0] apu_waddr,
	output logic         [79:0] apu_wdata,
	output logic          [9:0] urom_addr,
	input  fpu_uword_t          urom_word,

	// $1FD4 Busy FSAVE / FRESTORE 32 x 32-bit indexed state snapshot bus
	input  logic                snap_freeze,  // Holds APU/sequencer frozen while BIU snapshots state
	input  logic          [4:0] snap_idx,     // Word index 0..31 inside Busy frame APU region
	output logic         [31:0] snap_rdata,
	input  logic                snap_we,
	input  logic         [31:0] snap_wdata,
	input  logic                snap_resume   // Pulses at end of FRESTORE Busy to resume execution
);

	assign apu_busy     = 1'b0;
	assign apu_done     = 1'b0;
	assign apu_dst_mask = 8'h00;
	assign res_mem_raw  = 96'd0;
	assign res_cc       = 4'd0;
	assign res_cc_we    = 1'b0;
	assign res_quot     = 8'd0;
	assign res_quot_we  = 1'b0;
	assign res_exc      = 8'd0;
	assign res_aexc     = 5'd0;
	assign apu_raddr_a  = 7'd0;
	assign apu_raddr_b  = 7'd0;
	assign apu_we       = 1'b0;
	assign apu_waddr    = 7'd0;
	assign apu_wdata    = 80'd0;
	assign urom_addr    = 10'd0;
	assign snap_rdata   = 32'd0;

	wire _unused_ok = &{1'b0, clk, reset, abort, cmd_valid, cmd_kind, cmd_opmode, cmd_fmt,
		cmd_src_fp, cmd_dst_fp, cmd_cos_fp, cmd_is_fsincos, cmd_k_factor, cmd_mem_raw,
		fpcr_rnd_mode, fpcr_rnd_prec, apu_rdata_a, apu_rdata_b, urom_word,
		snap_freeze, snap_idx, snap_we, snap_wdata, snap_resume};

endmodule
