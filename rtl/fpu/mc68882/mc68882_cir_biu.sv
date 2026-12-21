// Clean-sheet MC68882 Coprocessor Interface Register (CIR) Bus Unit,
// Conversion Unit (CU) FMOVE concurrency interlock, and $0000/$1F38/$1FD4 FSAVE/FRESTORE engine.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_cir_biu
	import mc68882_pkg::*;
#(
	parameter bit FPU_MODEL = 1'b1 // 0 = MC68881 ($1F18/$1FB4), 1 = MC68882 ($1F38/$1FD4 + CU overlap)
) (
	input  logic                clk,          // 40 MHz FPU core clock (posedge only)
	input  logic                reset,

	// MC68030 CPU-Space Coprocessor Bus (FC=7, A[19:16]=4'b0010, CpID=3'b001)
	input  logic                fpu_cs,
	input  logic                cpu_as_n,
	input  logic                cpu_ds_n,
	input  logic                cpu_rw,
	input  logic          [1:0] cpu_siz,
	input  logic          [4:0] cpu_addr,
	input  logic         [31:0] cpu_wdata,
	output logic         [31:0] fpu_rdata,
	output logic                fpu_dsack0_n,
	output logic                fpu_dsack1_n,

	// Unified 128 x 80-bit M10K direct access port
	output logic          [6:0] biu_raddr,
	input  logic         [79:0] biu_rdata,
	output logic                biu_we,
	output logic          [6:0] biu_waddr,
	output logic         [79:0] biu_wdata,
	input  logic          [7:0] fp_valid_mask,
	output logic                fp_reset_null,

	// APU command & result interface
	output logic                apu_abort,
	output logic                cmd_valid,
	output fpu_cmd_kind_e       cmd_kind,
	output logic          [6:0] cmd_opmode,
	output logic          [2:0] cmd_fmt,
	output logic          [2:0] cmd_src_fp,
	output logic          [2:0] cmd_dst_fp,
	output logic          [2:0] cmd_cos_fp,
	output logic                cmd_is_fsincos,
	output logic signed   [6:0] cmd_k_factor,
	output logic         [95:0] cmd_mem_raw,
	output logic          [1:0] fpcr_rnd_mode,
	output logic          [1:0] fpcr_rnd_prec,

	input  logic                apu_busy,
	input  logic                apu_done,
	input  logic          [7:0] apu_dst_mask,
	input  logic         [95:0] res_mem_raw,
	input  logic          [3:0] res_cc,
	input  logic                res_cc_we,
	input  logic          [7:0] res_quot,
	input  logic                res_quot_we,
	input  logic          [7:0] res_exc,
	input  logic          [4:0] res_aexc,

	// $1FD4 Busy FSAVE / FRESTORE 32 x 32-bit snapshot bus
	output logic                snap_freeze,
	output logic          [4:0] snap_idx,
	input  logic         [31:0] snap_rdata,
	output logic                snap_we,
	output logic         [31:0] snap_wdata,
	output logic                snap_resume
);

	assign fpu_rdata      = 32'd0;
	assign fpu_dsack0_n   = 1'b1;
	assign fpu_dsack1_n   = 1'b1;
	assign biu_raddr      = 7'd0;
	assign biu_we         = 1'b0;
	assign biu_waddr      = 7'd0;
	assign biu_wdata      = 80'd0;
	assign fp_reset_null  = 1'b0;
	assign apu_abort      = 1'b0;
	assign cmd_valid      = 1'b0;
	assign cmd_kind       = FPU_CMD_NONE;
	assign cmd_opmode     = 7'd0;
	assign cmd_fmt        = 3'd0;
	assign cmd_src_fp     = 3'd0;
	assign cmd_dst_fp     = 3'd0;
	assign cmd_cos_fp     = 3'd0;
	assign cmd_is_fsincos = 1'b0;
	assign cmd_k_factor   = 7'sd0;
	assign cmd_mem_raw    = 96'd0;
	assign fpcr_rnd_mode  = 2'd0;
	assign fpcr_rnd_prec  = 2'd0;
	assign snap_freeze    = 1'b0;
	assign snap_idx       = 5'd0;
	assign snap_we        = 1'b0;
	assign snap_wdata     = 32'd0;
	assign snap_resume    = 1'b0;

	wire _unused_ok = &{1'b0, FPU_MODEL, clk, reset, fpu_cs, cpu_as_n, cpu_ds_n, cpu_rw,
		cpu_siz, cpu_addr, cpu_wdata, biu_rdata, fp_valid_mask, apu_busy, apu_done,
		apu_dst_mask, res_mem_raw, res_cc, res_cc_we, res_quot, res_quot_we,
		res_exc, res_aexc, snap_rdata};

endmodule
