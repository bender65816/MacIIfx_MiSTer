// Unit test wrapper instantiating mc68030_regfile and mc68030_eu.

module tb_cpu_eu
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Regfile ports
	input  wire               rf_sr_s,
	input  wire               rf_sr_m,
	input  wire         [4:0] rf_a_addr,
	input  wire               rf_a_raw_sp,
	output wire        [31:0] rf_a_rdata,
	input  wire         [4:0] rf_b_addr,
	input  wire               rf_b_raw_sp,
	output wire        [31:0] rf_b_rdata,
	input  wire               rf_d_we,
	input  wire         [4:0] rf_d_addr,
	input  wire               rf_d_raw_sp,
	input  wire         [1:0] rf_d_size,
	input  wire               rf_d_is_areg,
	input  wire        [31:0] rf_d_wdata,
	output wire [18*32-1:0]   rf_dbg_arch_regs,

	// EU ports
	input  wire         [5:0] eu_op,
	input  wire         [1:0] eu_op_size,
	input  wire         [3:0] eu_cc_mode,
	input  wire        [31:0] eu_op_a,
	input  wire        [31:0] eu_op_b,
	input  wire        [31:0] eu_op_hi,
	input  wire         [4:0] eu_bf_offset,
	input  wire         [4:0] eu_bf_width,
	input  wire               eu_muldiv_signed,
	input  wire               eu_muldiv_64,
	input  wire               eu_movem_predec_dir,
	input  wire         [4:0] eu_ccr_in,
	input  wire         [3:0] eu_ir_cc_cond,
	output wire        [31:0] eu_res_lo,
	output wire        [31:0] eu_res_hi,
	output wire         [4:0] eu_ccr_out,
	output wire         [3:0] eu_movem_reg_idx,
	output wire               eu_movem_mask_nz,
	output wire               eu_busy,
	output wire               eu_div_zero,
	output wire               eu_div_ovf,
	output wire               eu_chk_trap,
	output wire               eu_ir_cc_true
);

	wire [5:0] u_sh_dn_lo6;
	wire [2:0] u_fc_dn_lo3;
	mc68030_regfile u_dut_rf (
		.clk           (clk),
		.ce            (ce),
		.reset         (reset),
		.sr_s          (rf_sr_s),
		.sr_m          (rf_sr_m),
		.a_addr        (rf_a_addr),
		.a_raw_sp      (rf_a_raw_sp),
		.a_rdata       (rf_a_rdata),
		.b_addr        (rf_b_addr),
		.b_raw_sp      (rf_b_raw_sp),
		.b_rdata       (rf_b_rdata),
		.d_we          (rf_d_we),
		.d_addr        (rf_d_addr),
		.d_raw_sp      (rf_d_raw_sp),
		.d_size        (op_size_t'(rf_d_size)),
		.d_is_areg     (rf_d_is_areg),
		.d_wdata       (rf_d_wdata),
		.sh_dn_idx     (3'd0),
		.sh_dn_lo6     (u_sh_dn_lo6),
		.fc_dn_idx     (3'd0),
		.fc_dn_lo3     (u_fc_dn_lo3),
		.dbg_arch_regs (rf_dbg_arch_regs)
	);

	wire [3:0] u_raw_nzvc;
	wire [7:0] u_div_quot8;
	wire       u_div_u16_ovf;

	mc68030_eu u_dut_eu (
		.clk              (clk),
		.ce               (ce),
		.reset            (reset),
		.eu_op            (eu_op_t'(eu_op)),
		.op_size          (op_size_t'(eu_op_size)),
		.cc_mode          (cc_mode_t'(eu_cc_mode)),
		.op_a             (eu_op_a),
		.op_b             (eu_op_b),
		.op_hi            (eu_op_hi),
		.shift_cnt_in     (eu_op_b[5:0]),
		.bf_offset        (eu_bf_offset),
		.bf_width         (eu_bf_width),
		.muldiv_signed    (eu_muldiv_signed),
		.muldiv_64        (eu_muldiv_64),
		.movem_predec_dir (eu_movem_predec_dir),
		.ccr_in           (eu_ccr_in),
		.ir_cc_cond       (eu_ir_cc_cond),
		.res_lo           (eu_res_lo),
		.res_hi           (eu_res_hi),
		.ccr_out          (eu_ccr_out),
		.movem_reg_idx    (eu_movem_reg_idx),
		.movem_mask_nz    (eu_movem_mask_nz),
		.eu_busy          (eu_busy),
		.eu_div_zero      (eu_div_zero),
		.eu_div_ovf       (eu_div_ovf),
		.eu_chk_trap      (eu_chk_trap),
		.ir_cc_true       (eu_ir_cc_true),
		.raw_nzvc_out     (u_raw_nzvc),
		.div_quot8_out    (u_div_quot8),
		.div_u16_ovf_out  (u_div_u16_ovf)
	);
	wire _unused_eu_tb = &{1'b0, u_raw_nzvc, u_div_quot8, u_div_u16_ovf, u_sh_dn_lo6, u_fc_dn_lo3};

endmodule
