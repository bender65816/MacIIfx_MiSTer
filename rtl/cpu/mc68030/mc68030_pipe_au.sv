// Motorola MC68030 3-Stage Instruction Pipe (Stages B, C, D) & Autonomous Address Unit (AU).
// Reference: MC68030UM/AD Sections 1.2, 2.2, 8.2, 11.1.

module mc68030_pipe_au
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,
	input  wire               sr_s,

	// Prefetch interface to mc68030_cache_biu
	output logic              ifetch_req,
	output logic       [31:0] ifetch_la,
	output logic        [2:0] ifetch_fc,
	input  wire               ifetch_ready,
	input  wire        [31:0] ifetch_rdata,
	input  wire               ifetch_berr,
	input  wire               ifetch_mmu_fault,

	// Stage D / C / B outputs to decoder, sequencer, and fault framing
	output logic              pipe_ir_valid,
	output logic       [15:0] pipe_ir,
	output logic       [31:0] pipe_ir_pc,
	output logic              pipe_ir_fault,
	output logic              pipe_ext16_valid,
	output logic       [15:0] pipe_ext16,
	output logic              pipe_ext32_valid,
	output logic       [31:0] pipe_ext32,
	output logic              pipe_ext_fault,
	output logic       [15:0] pipe_stage_b,
	output logic       [15:0] pipe_stage_c,
	output logic       [31:0] pipe_stage_b_addr,

	// Autonomous Address Unit & pipe control
	input  au_op_t            au_op,
	input  op_size_t          op_size,
	input  wire               an_is_a7,
	input  wire        [31:0] au_base,
	input  wire        [31:0] au_index,
	input  wire         [1:0] au_scale,
	input  wire        [31:0] au_disp,

	// Branch / exception redirect & Format $A/$B RTE pipe restoration
	input  wire               pc_load_en,
	input  wire        [31:0] pc_load_val,
	input  wire               pipe_restore_en,
	input  wire        [15:0] pipe_restore_b,
	input  wire        [15:0] pipe_restore_c,
	input  wire        [31:0] pipe_restore_b_addr,

	// Computed effective address & Memory Address Register
	output logic       [31:0] au_out,
	output logic       [31:0] mar_out
);

	always_comb begin
		ifetch_req        = 1'b0;
		ifetch_la         = 32'd0;
		ifetch_fc         = {1'b0, sr_s, 1'b0} | 3'b010;
		pipe_ir_valid     = 1'b0;
		pipe_ir           = 16'd0;
		pipe_ir_pc        = 32'd0;
		pipe_ir_fault     = 1'b0;
		pipe_ext16_valid  = 1'b0;
		pipe_ext16        = 16'd0;
		pipe_ext32_valid  = 1'b0;
		pipe_ext32        = 32'd0;
		pipe_ext_fault    = 1'b0;
		pipe_stage_b      = 16'd0;
		pipe_stage_c      = 16'd0;
		pipe_stage_b_addr = 32'd0;
		au_out            = 32'd0;
		mar_out           = 32'd0;
	end

	wire _unused_ok = &{1'b0, clk, ce, reset, ifetch_ready, ifetch_rdata, ifetch_berr,
		ifetch_mmu_fault, au_op, op_size, an_is_a7, au_base, au_index, au_scale, au_disp,
		pc_load_en, pc_load_val, pipe_restore_en, pipe_restore_b, pipe_restore_c,
		pipe_restore_b_addr};

endmodule
