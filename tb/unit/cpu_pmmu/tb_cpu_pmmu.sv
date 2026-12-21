// Unit testbench wrapper instantiating mc68030_pmmu with ENABLE_PMMU=1 and ENABLE_PMMU=0.

module tb_cpu_pmmu
	import mc68030_pkg::*;
(
	input  wire        clk,
	input  wire        ce,
	input  wire        reset,
	input  wire        mmudis_n,

	input  wire        lu_req,
	input  wire [31:0] lu_la,
	input  wire  [2:0] lu_fc,
	input  wire        lu_rw,
	input  wire        lu_rmw,

	input  wire  [3:0] pmmu_op,
	input  wire  [2:0] pmmu_reg_sel,
	input  wire [31:0] pmmu_din_lo,
	input  wire [31:0] pmmu_din_hi,
	input  wire  [2:0] pmmu_fc_arg,
	input  wire  [2:0] pmmu_mask_arg,
	input  wire  [2:0] pmmu_ptest_level,
	input  wire        pmmu_ptest_rw,
	input  wire        pmmu_walk_berr,

	// ENABLE_PMMU = 1 outputs
	output wire        lu_hit,
	output wire [31:0] lu_pa,
	output wire        lu_ci,
	output wire        lu_fault_berr,
	output wire        lu_fault_wp,
	output wire        lu_need_walk,
	output wire [31:0] pmmu_dout_lo,
	output wire [31:0] pmmu_dout_hi,
	output wire        pmmu_cfg_err,
	output wire        pmmu_walk_done,
	output wire        pmmu_walk_fault,
	output wire        pmmu_walk_long_desc,
	output wire        pmmu_walk_need_um,
	output wire        pmmu_tc_enable,

	// ENABLE_PMMU = 0 outputs
	output wire        off_lu_hit,
	output wire [31:0] off_lu_pa,
	output wire        off_lu_ci,
	output wire        off_lu_fault_berr,
	output wire        off_lu_fault_wp,
	output wire        off_lu_need_walk,
	output wire [31:0] off_pmmu_dout_lo,
	output wire [31:0] off_pmmu_dout_hi,
	output wire        off_pmmu_cfg_err,
	output wire        off_pmmu_walk_done,
	output wire        off_pmmu_walk_fault,
	output wire        off_pmmu_walk_long_desc,
	output wire        off_pmmu_walk_need_um,
	output wire        off_pmmu_tc_enable
);

	mc68030_pmmu #(
		.ENABLE_PMMU (1'b1)
	) u_pmmu (
		.clk                 (clk),
		.ce                  (ce),
		.reset               (reset),
		.mmudis_n            (mmudis_n),
		.lu_req              (lu_req),
		.lu_la               (lu_la),
		.lu_fc               (lu_fc),
		.lu_rw               (lu_rw),
		.lu_rmw              (lu_rmw),
		.lu_hit              (lu_hit),
		.lu_pa               (lu_pa),
		.lu_ci               (lu_ci),
		.lu_fault_berr       (lu_fault_berr),
		.lu_fault_wp         (lu_fault_wp),
		.lu_need_walk        (lu_need_walk),
		.pmmu_op             (pmmu_op_t'(pmmu_op)),
		.pmmu_reg_sel        (pmmu_reg_sel),
		.pmmu_din_lo         (pmmu_din_lo),
		.pmmu_din_hi         (pmmu_din_hi),
		.pmmu_walk_lo        (pmmu_din_lo),
		.pmmu_fc_arg         (pmmu_fc_arg),
		.pmmu_mask_arg       (pmmu_mask_arg),
		.pmmu_ptest_level    (pmmu_ptest_level),
		.pmmu_ptest_rw       (pmmu_ptest_rw),
		.pmmu_walk_berr      (pmmu_walk_berr),
		.pmmu_dout_lo        (pmmu_dout_lo),
		.pmmu_dout_hi        (pmmu_dout_hi),
		.pmmu_cfg_err        (pmmu_cfg_err),
		.pmmu_walk_done      (pmmu_walk_done),
		.pmmu_walk_fault     (pmmu_walk_fault),
		.pmmu_walk_long_desc (pmmu_walk_long_desc),
		.pmmu_walk_need_um   (pmmu_walk_need_um),
		.pmmu_tc_enable      (pmmu_tc_enable)
	);

	mc68030_pmmu #(
		.ENABLE_PMMU (1'b0)
	) u_pmmu_off (
		.clk                 (clk),
		.ce                  (ce),
		.reset               (reset),
		.mmudis_n            (mmudis_n),
		.lu_req              (lu_req),
		.lu_la               (lu_la),
		.lu_fc               (lu_fc),
		.lu_rw               (lu_rw),
		.lu_rmw              (lu_rmw),
		.lu_hit              (off_lu_hit),
		.lu_pa               (off_lu_pa),
		.lu_ci               (off_lu_ci),
		.lu_fault_berr       (off_lu_fault_berr),
		.lu_fault_wp         (off_lu_fault_wp),
		.lu_need_walk        (off_lu_need_walk),
		.pmmu_op             (pmmu_op_t'(pmmu_op)),
		.pmmu_reg_sel        (pmmu_reg_sel),
		.pmmu_din_lo         (pmmu_din_lo),
		.pmmu_din_hi         (pmmu_din_hi),
		.pmmu_walk_lo        (pmmu_din_lo),
		.pmmu_fc_arg         (pmmu_fc_arg),
		.pmmu_mask_arg       (pmmu_mask_arg),
		.pmmu_ptest_level    (pmmu_ptest_level),
		.pmmu_ptest_rw       (pmmu_ptest_rw),
		.pmmu_walk_berr      (pmmu_walk_berr),
		.pmmu_dout_lo        (off_pmmu_dout_lo),
		.pmmu_dout_hi        (off_pmmu_dout_hi),
		.pmmu_cfg_err        (off_pmmu_cfg_err),
		.pmmu_walk_done      (off_pmmu_walk_done),
		.pmmu_walk_fault     (off_pmmu_walk_fault),
		.pmmu_walk_long_desc (off_pmmu_walk_long_desc),
		.pmmu_walk_need_um   (off_pmmu_walk_need_um),
		.pmmu_tc_enable      (off_pmmu_tc_enable)
	);

endmodule
