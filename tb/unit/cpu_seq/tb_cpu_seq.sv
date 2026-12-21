// Unit testbench wrapper instantiating mc68030_ucode_rom (across CPU_MODEL=0,1,2)
// and mc68030_pipe_au for cycle-accurate sequencer, decode, pipe, and AU verification.

module tb_cpu_seq
	import mc68030_pkg::*;
(
	input  wire        clk,
	input  wire        ce,
	input  wire        reset,

	// Shared decode / sequencer stimulus (active DUT is CPU_MODEL=2; 0 & 1 share decode sweep)
	input  wire [15:0] ir_in,
	input  wire        ir_valid,
	input  wire        decode_latch_en,
	input  wire        stall,
	input  wire        cond_true,
	input  wire        dispatch_next_ir,
	input  wire        pmmu_walk_req,
	input  wire        fault_inject_req,
	input  wire [10:0] fault_target_upc,
	input  wire        rte_upc_load_en,
	input  wire [47:0] rte_upc_state,

	// Decode outputs across CPU_MODEL = 0 (68020), 1 (68EC030), 2 (68030)
	output wire [35:0] dec_raw_020,
	output wire [35:0] dec_raw_ec030,
	output wire [35:0] dec_raw_030,

	// Sequencer outputs from CPU_MODEL = 2 instance
	output wire [79:0] uword_raw,
	output wire [10:0] upc_cur,
	output wire [47:0] upc_save_state,

	// mc68030_pipe_au stimulus & outputs
	input  wire        sr_s,
	output wire        ifetch_req,
	output wire [31:0] ifetch_la,
	output wire  [2:0] ifetch_fc,
	input  wire        ifetch_ready,
	input  wire [31:0] ifetch_rdata,
	input  wire        ifetch_berr,
	input  wire        ifetch_mmu_fault,

	output wire        pipe_ir_valid,
	output wire [15:0] pipe_ir,
	output wire [31:0] pipe_ir_pc,
	output wire        pipe_ir_fault,
	output wire        pipe_ext16_valid,
	output wire [15:0] pipe_ext16,
	output wire        pipe_ext32_valid,
	output wire [31:0] pipe_ext32,
	output wire        pipe_ext_fault,
	output wire [15:0] pipe_stage_b,
	output wire [15:0] pipe_stage_c,
	output wire [31:0] pipe_stage_b_addr,

	input  wire  [3:0] au_op_raw,
	input  wire  [1:0] op_size_raw,
	input  wire        an_is_a7,
	input  wire [31:0] au_base,
	input  wire [31:0] au_index,
	input  wire  [1:0] au_scale,
	input  wire [31:0] au_disp,

	input  wire        pc_load_en,
	input  wire [31:0] pc_load_val,
	input  wire        pipe_restore_en,
	input  wire [15:0] pipe_restore_b,
	input  wire [15:0] pipe_restore_c,
	input  wire [31:0] pipe_restore_b_addr,

	output wire [31:0] au_out,
	output wire [31:0] mar_out
);

	localparam DECODE_PATH = "../../../rtl/cpu/mc68030/rom/mc68030_decode.memh";
	localparam UCODE_PATH  = "../../../rtl/cpu/mc68030/rom/mc68030_ucode.memh";

	dec_entry_t dec_020, dec_ec030, dec_030;
	uword_t     uw_020,  uw_ec030,  uw_030;
	wire [10:0] upc_020, upc_ec030;
	wire [47:0] save_020, save_ec030;
	wire        w_020, p_020, r_020, w_ec030, p_ec030, r_ec030, w_030, p_030, r_030;
	wire  [1:0] d_020, d_ec030, d_030;

	assign dec_raw_020   = dec_020;
	assign dec_raw_ec030 = dec_ec030;
	assign dec_raw_030   = dec_030;
	assign uword_raw     = uw_030;

	mc68030_ucode_rom #(
		.CPU_MODEL  (MODEL_MC68020),
		.DECODE_HEX (DECODE_PATH),
		.UCODE_HEX  (UCODE_PATH)
	) u_rom_020 (
		.clk              (clk),
		.ce               (ce),
		.reset            (reset),
		.ir_in            (ir_in),
		.ir_valid         (ir_valid),
		.decode_latch_en  (decode_latch_en),
		.stall            (1'b0),
		.cond_true        (1'b0),
		.dispatch_next_ir (1'b0),
		.pmmu_walk_req    (1'b0),
		.fault_inject_req (1'b0),
		.fault_target_upc (11'd0),
		.rte_upc_load_en  (1'b0),
		.rte_upc_state    (48'd0),
		.dec_entry        (dec_020),
		.uword            (uw_020),
		.upc_cur          (upc_020),
		.upc_save_state   (save_020),
		.in_pmmu_walk     (w_020),
		.pending_dispatch (p_020),
		.dec_ready        (r_020),
		.walk_ret_depth   (d_020)
	);

	mc68030_ucode_rom #(
		.CPU_MODEL  (MODEL_MC68EC030),
		.DECODE_HEX (DECODE_PATH),
		.UCODE_HEX  (UCODE_PATH)
	) u_rom_ec030 (
		.clk              (clk),
		.ce               (ce),
		.reset            (reset),
		.ir_in            (ir_in),
		.ir_valid         (ir_valid),
		.decode_latch_en  (decode_latch_en),
		.stall            (1'b0),
		.cond_true        (1'b0),
		.dispatch_next_ir (1'b0),
		.pmmu_walk_req    (1'b0),
		.fault_inject_req (1'b0),
		.fault_target_upc (11'd0),
		.rte_upc_load_en  (1'b0),
		.rte_upc_state    (48'd0),
		.dec_entry        (dec_ec030),
		.uword            (uw_ec030),
		.upc_cur          (upc_ec030),
		.upc_save_state   (save_ec030),
		.in_pmmu_walk     (w_ec030),
		.pending_dispatch (p_ec030),
		.dec_ready        (r_ec030),
		.walk_ret_depth   (d_ec030)
	);

	mc68030_ucode_rom #(
		.CPU_MODEL  (MODEL_MC68030),
		.DECODE_HEX (DECODE_PATH),
		.UCODE_HEX  (UCODE_PATH)
	) u_rom_030 (
		.clk              (clk),
		.ce               (ce),
		.reset            (reset),
		.ir_in            (ir_in),
		.ir_valid         (ir_valid),
		.decode_latch_en  (decode_latch_en),
		.stall            (stall),
		.cond_true        (cond_true),
		.dispatch_next_ir (dispatch_next_ir),
		.pmmu_walk_req    (pmmu_walk_req),
		.fault_inject_req (fault_inject_req),
		.fault_target_upc (fault_target_upc),
		.rte_upc_load_en  (rte_upc_load_en),
		.rte_upc_state    (rte_upc_state),
		.dec_entry        (dec_030),
		.uword            (uw_030),
		.upc_cur          (upc_cur),
		.upc_save_state   (upc_save_state),
		.in_pmmu_walk     (w_030),
		.pending_dispatch (p_030),
		.dec_ready        (r_030),
		.walk_ret_depth   (d_030)
	);

	wire [31:0] u_next_pc;
	wire        u_sc_flt, u_sb_flt, u_ext_flt_lat;

	mc68030_pipe_au u_pipe_au (
		.clk                 (clk),
		.ce                  (ce),
		.reset               (reset),
		.sr_s                (sr_s),
		.ifetch_req          (ifetch_req),
		.ifetch_la           (ifetch_la),
		.ifetch_fc           (ifetch_fc),
		.ifetch_ready        (ifetch_ready),
		.ifetch_rdata        (ifetch_rdata),
		.ifetch_berr         (ifetch_berr),
		.ifetch_mmu_fault    (ifetch_mmu_fault),
		.pipe_ir_valid       (pipe_ir_valid),
		.pipe_ir             (pipe_ir),
		.pipe_ir_pc          (pipe_ir_pc),
		.pipe_ir_fault       (pipe_ir_fault),
		.pipe_ext16_valid    (pipe_ext16_valid),
		.pipe_ext16          (pipe_ext16),
		.pipe_ext32_valid    (pipe_ext32_valid),
		.pipe_ext32          (pipe_ext32),
		.pipe_ext_fault      (pipe_ext_fault),
		.pipe_stage_b        (pipe_stage_b),
		.pipe_stage_c        (pipe_stage_c),
		.pipe_stage_b_addr   (pipe_stage_b_addr),
		.au_op               (au_op_t'(au_op_raw)),
		.au_mar_we           (1'b1),
		.op_size             (op_size_t'(op_size_raw)),
		.an_is_a7            (an_is_a7),
		.au_base             (au_base),
		.au_index            (au_index),
		.au_scale            (au_scale),
		.au_disp             (au_disp),
		.ifetch_suppress     (pc_load_en || (au_op_t'(au_op_raw) == AU_LOAD_PC_A) || pipe_restore_en),
		.pc_load_en          (pc_load_en),
		.pc_load_val         (pc_load_val),
		.pipe_restore_en     (pipe_restore_en),
		.pipe_restore_b      (pipe_restore_b),
		.pipe_restore_c      (pipe_restore_c),
		.pipe_restore_b_addr (pipe_restore_b_addr),
		.au_out              (au_out),
		.mar_out             (mar_out),
		.pipe_next_pc        (u_next_pc),
		.pipe_stage_c_fault  (u_sc_flt),
		.pipe_stage_b_fault  (u_sb_flt),
		.pipe_ext_flt_latched(u_ext_flt_lat)
	);

	wire _unused_ok = &{1'b0, u_next_pc, u_sc_flt, u_sb_flt, u_ext_flt_lat, uw_020, uw_ec030, upc_020, upc_ec030, save_020, save_ec030,
		w_020, p_020, r_020, d_020, w_ec030, p_ec030, r_ec030, d_ec030, w_030, p_030, r_030, d_030};

endmodule
