// Differential lockstep harness pairing DUT (mc68030_top or oracle self-test ap030_top)
// with reference ap030_top, each with independent 128 KB physical RAM and 8/16/32-bit
// DSACK + 2-clock STERM/CBACK burst apertures (MC68030UM/AD Section 7).

module tb_cpu_lockstep (
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               reset,

	// Backdoor RAM load / read (writes load both DUT and REF identically)
	input  wire               mem_ext_we,
	input  wire        [14:0] mem_ext_addr,
	input  wire        [31:0] mem_ext_wdata,
	output wire        [31:0] mem_ext_rdata_dut,
	output wire        [31:0] mem_ext_rdata_ref,

	// Retirement ports (post-instruction state in {MSP, ISP, USP, A6..A0, D7..D0} order)
	output reg                dut_retire_valid,
	output reg         [31:0] dut_retire_pc,
	output reg         [15:0] dut_retire_ir,
	output reg         [15:0] dut_retire_sr,
	output reg  [18*32-1:0]   dut_retire_regs,

	output reg                ref_retire_valid,
	output reg         [31:0] ref_retire_pc,
	output reg         [15:0] ref_retire_ir,
	output reg         [15:0] ref_retire_sr,
	output reg  [18*32-1:0]   ref_retire_regs,

	// Status & mailboxes
	output wire        [31:0] dut_dbg_pc,
	output wire        [31:0] ref_dbg_pc,
	output wire               dut_halted,
	output wire               ref_halted,
	output wire               dut_done_flag,
	output wire        [31:0] dut_done_code,
	output wire               ref_done_flag,
	output wire        [31:0] ref_done_code,
	output wire               dut_chkpt_flag,
	output wire        [31:0] dut_chkpt_code,
	output wire               ref_chkpt_flag,
	output wire        [31:0] ref_chkpt_code
);

	// -------------------------------------------------------------------------
	// Reference CPU (ap030_top) + Bus + 128 KB RAM
	// -------------------------------------------------------------------------
	wire [31:0] ref_a, ref_do, ref_di;
	wire  [2:0] ref_fc, ref_ipl_n;
	wire  [1:0] ref_siz;
	wire        ref_rw, ref_as_n, ref_ds_n, ref_ecs_n, ref_cbreq_n;
	wire        ref_dsack0_n, ref_dsack1_n, ref_sterm_n, ref_berr_n, ref_avec_n, ref_cback_n;
	wire        ref_dbg_inst;
	wire [15:0] ref_dbg_sr, ref_tm_ir;

	wire        ref_u_rmc_n, ref_u_dben_n, ref_u_ocs_n, ref_u_ciout_n;
	wire        ref_u_bus_oe, ref_u_d_oe, ref_u_bg_n, ref_u_ipend_n, ref_u_rst_oe;
	wire        ref_u_refill_n, ref_u_status_n;
	wire        ref_u_fast_req, ref_u_fast_rw, ref_u_fast_ci, ref_u_fast_burst;
	wire [31:0] ref_u_fast_addr, ref_u_fast_wdata, ref_u_tm_scan, ref_u_dbg_vbr, ref_u_dbg_cacr;
	wire  [2:0] ref_u_fast_fc, ref_u_tm_qn;
	wire  [3:0] ref_u_fast_be;
	wire  [7:0] ref_u_dbg_state;
	wire        ref_u_tm_flush, ref_u_dbg_cclr;
	wire  [1:0] ref_u_tm_pop, ref_u_tm_md;
	wire [95:0] ref_u_tm_q;

	cpu_lockstep_bus u_ref_bus (
		.clk_40       (clk_40),
		.reset        (reset),
		.ext_we       (mem_ext_we),
		.ext_addr     (mem_ext_addr),
		.ext_wdata    (mem_ext_wdata),
		.ext_rdata    (mem_ext_rdata_ref),
		.cpu_a        (ref_a),
		.cpu_fc       (ref_fc),
		.cpu_siz      (ref_siz),
		.cpu_rw       (ref_rw),
		.cpu_as_n     (ref_as_n),
		.cpu_ds_n     (ref_ds_n),
		.cpu_ecs_n    (ref_ecs_n),
		.cpu_cbreq_n  (ref_cbreq_n),
		.cpu_do       (ref_do),
		.cpu_di       (ref_di),
		.cpu_dsack0_n (ref_dsack0_n),
		.cpu_dsack1_n (ref_dsack1_n),
		.cpu_sterm_n  (ref_sterm_n),
		.cpu_berr_n   (ref_berr_n),
		.cpu_avec_n   (ref_avec_n),
		.cpu_cback_n  (ref_cback_n),
		.cpu_ipl_n    (ref_ipl_n),
		.done_flag    (ref_done_flag),
		.done_code    (ref_done_code),
		.chkpt_flag   (ref_chkpt_flag),
		.chkpt_code   (ref_chkpt_code)
	);

	ap030_top #(
		.PCREL_PROGRAM_SPACE (1),
		.FAST_PORT           (0),
		.USE_CE              (0)
	) u_ref (
		.clk             (clk_40),
		.ce              (1'b1),
		.a               (ref_a),
		.fc              (ref_fc),
		.siz             (ref_siz),
		.rw              (ref_rw),
		.rmc_n           (ref_u_rmc_n),
		.as_n            (ref_as_n),
		.ds_n            (ref_ds_n),
		.dben_n          (ref_u_dben_n),
		.ecs_n           (ref_ecs_n),
		.ocs_n           (ref_u_ocs_n),
		.ciout_n         (ref_u_ciout_n),
		.cbreq_n         (ref_cbreq_n),
		.bus_oe          (ref_u_bus_oe),
		.d_o             (ref_do),
		.d_oe            (ref_u_d_oe),
		.d_i             (ref_di),
		.dsack0_n        (ref_dsack0_n),
		.dsack1_n        (ref_dsack1_n),
		.sterm_n         (ref_sterm_n),
		.berr_n          (ref_berr_n),
		.halt_n          (1'b1),
		.avec_n          (ref_avec_n),
		.ciin_n          (1'b1),
		.cback_n         (ref_cback_n),
		.br_n            (1'b1),
		.bg_n            (ref_u_bg_n),
		.bgack_n         (1'b1),
		.ipl_n           (ref_ipl_n),
		.ipend_n         (ref_u_ipend_n),
		.reset_n_i       (~reset),
		.reset_n_oe      (ref_u_rst_oe),
		.cdis_n          (1'b1),
		.mmudis_n        (1'b1),
		.refill_n        (ref_u_refill_n),
		.status_n        (ref_u_status_n),
		.fast_req        (ref_u_fast_req),
		.fast_addr       (ref_u_fast_addr),
		.fast_fc         (ref_u_fast_fc),
		.fast_rw         (ref_u_fast_rw),
		.fast_ci         (ref_u_fast_ci),
		.fast_burst      (ref_u_fast_burst),
		.fast_be         (ref_u_fast_be),
		.fast_wdata      (ref_u_fast_wdata),
		.fast_match      (1'b0),
		.fast_ready      (1'b0),
		.fast_valid      (1'b0),
		.fast_last       (1'b0),
		.fast_word       (2'b00),
		.fast_rdata      (32'h0),
		.dbg_pc          (ref_dbg_pc),
		.dbg_sr          (ref_dbg_sr),
		.dbg_state       (ref_u_dbg_state),
		.dbg_inst        (ref_dbg_inst),
		.tm_pop          (ref_u_tm_pop),
		.tm_md           (ref_u_tm_md),
		.tm_ir           (ref_tm_ir),
		.tm_q            (ref_u_tm_q),
		.tm_qn           (ref_u_tm_qn),
		.tm_scan         (ref_u_tm_scan),
		.tm_flush        (ref_u_tm_flush),
		.fetch_stop_v    (1'b0),
		.fetch_stop      (32'h0),
		.fetch_scan_v    (1'b0),
		.fetch_scan_to   (32'h0),
		.dbg_halted      (ref_halted),
		.dbg_vbr         (ref_u_dbg_vbr),
		.dbg_cacr        (ref_u_dbg_cacr),
		.dbg_cache_clear (ref_u_dbg_cclr),
		.snoop_we        (1'b0),
		.snoop_addr      (32'h0),
		.nmi_vec_nocache (1'b0),
		.fetch_lazy      (1'b0)
	);

	// Capture architectural snapshot with pending register-file bypass on ap030_top
	wire [18*32-1:0] ref_snap_regs;
	genvar ri;
	generate
		for (ri = 0; ri < 15; ri = ri + 1) begin : g_ref_rf
			wire [31:0] rval = (u_ref.core.rf_we && (u_ref.core.rf_waddr == ri[3:0]))
			                   ? u_ref.core.rf_wdata : u_ref.core.rf.r[ri];
			assign ref_snap_regs[ri*32 +: 32] = rval;
		end
	endgenerate
	assign ref_snap_regs[15*32 +: 32] = u_ref.core.rf.usp_f;
	assign ref_snap_regs[16*32 +: 32] = u_ref.core.rf.isp_f;
	assign ref_snap_regs[17*32 +: 32] = u_ref.core.rf.msp_f;

	reg        ref_prev_valid;
	reg [31:0] ref_prev_pc;
	reg [15:0] ref_prev_ir;

	always @(posedge clk_40) begin
		if (reset) begin
			ref_prev_valid   <= 1'b0;
			ref_prev_pc      <= 32'd0;
			ref_prev_ir      <= 16'd0;
			ref_retire_valid <= 1'b0;
			ref_retire_pc    <= 32'd0;
			ref_retire_ir    <= 16'd0;
			ref_retire_sr    <= 16'd0;
			ref_retire_regs  <= '0;
		end else begin
			ref_retire_valid <= 1'b0;
			if (ref_dbg_inst) begin
				if (ref_prev_valid) begin
					ref_retire_valid <= 1'b1;
					ref_retire_pc    <= ref_prev_pc;
					ref_retire_ir    <= ref_prev_ir;
					ref_retire_sr    <= ref_dbg_sr;
					ref_retire_regs  <= ref_snap_regs;
				end
				ref_prev_valid <= 1'b1;
				ref_prev_pc    <= ref_dbg_pc;
				ref_prev_ir    <= ref_tm_ir;
			end
		end
	end

	// -------------------------------------------------------------------------
	// DUT CPU (mc68030_top by default, or ap030_top under ORACLE_SELF_TEST)
	// -------------------------------------------------------------------------
	wire [31:0] dut_a, dut_do, dut_di;
	wire  [2:0] dut_fc, dut_ipl_n;
	wire  [1:0] dut_siz;
	wire        dut_rw, dut_as_n, dut_ds_n, dut_ecs_n, dut_cbreq_n;
	wire        dut_dsack0_n, dut_dsack1_n, dut_sterm_n, dut_berr_n, dut_avec_n, dut_cback_n;

	cpu_lockstep_bus u_dut_bus (
		.clk_40       (clk_40),
		.reset        (reset),
		.ext_we       (mem_ext_we),
		.ext_addr     (mem_ext_addr),
		.ext_wdata    (mem_ext_wdata),
		.ext_rdata    (mem_ext_rdata_dut),
		.cpu_a        (dut_a),
		.cpu_fc       (dut_fc),
		.cpu_siz      (dut_siz),
		.cpu_rw       (dut_rw),
		.cpu_as_n     (dut_as_n),
		.cpu_ds_n     (dut_ds_n),
		.cpu_ecs_n    (dut_ecs_n),
		.cpu_cbreq_n  (dut_cbreq_n),
		.cpu_do       (dut_do),
		.cpu_di       (dut_di),
		.cpu_dsack0_n (dut_dsack0_n),
		.cpu_dsack1_n (dut_dsack1_n),
		.cpu_sterm_n  (dut_sterm_n),
		.cpu_berr_n   (dut_berr_n),
		.cpu_avec_n   (dut_avec_n),
		.cpu_cback_n  (dut_cback_n),
		.cpu_ipl_n    (dut_ipl_n),
		.done_flag    (dut_done_flag),
		.done_code    (dut_done_code),
		.chkpt_flag   (dut_chkpt_flag),
		.chkpt_code   (dut_chkpt_code)
	);

`ifdef ORACLE_SELF_TEST
	// Self-test mode: second ap030_top with fetch_lazy=1 to verify cycle-skew retirement comparison
	wire        dut_dbg_inst;
	wire [15:0] dut_dbg_sr, dut_tm_ir;
	wire        dut_u_rmc_n, dut_u_dben_n, dut_u_ocs_n, dut_u_ciout_n;
	wire        dut_u_bus_oe, dut_u_d_oe, dut_u_bg_n, dut_u_ipend_n, dut_u_rst_oe;
	wire        dut_u_refill_n, dut_u_status_n;
	wire        dut_u_fast_req, dut_u_fast_rw, dut_u_fast_ci, dut_u_fast_burst;
	wire [31:0] dut_u_fast_addr, dut_u_fast_wdata, dut_u_tm_scan, dut_u_dbg_vbr, dut_u_dbg_cacr;
	wire  [2:0] dut_u_fast_fc, dut_u_tm_qn;
	wire  [3:0] dut_u_fast_be;
	wire  [7:0] dut_u_dbg_state;
	wire        dut_u_tm_flush, dut_u_dbg_cclr;
	wire  [1:0] dut_u_tm_pop, dut_u_tm_md;
	wire [95:0] dut_u_tm_q;

	ap030_top #(
		.PCREL_PROGRAM_SPACE (1),
		.FAST_PORT           (0),
		.USE_CE              (0)
	) u_dut (
		.clk             (clk_40),
		.ce              (1'b1),
		.a               (dut_a),
		.fc              (dut_fc),
		.siz             (dut_siz),
		.rw              (dut_rw),
		.rmc_n           (dut_u_rmc_n),
		.as_n            (dut_as_n),
		.ds_n            (dut_ds_n),
		.dben_n          (dut_u_dben_n),
		.ecs_n           (dut_ecs_n),
		.ocs_n           (dut_u_ocs_n),
		.ciout_n         (dut_u_ciout_n),
		.cbreq_n         (dut_cbreq_n),
		.bus_oe          (dut_u_bus_oe),
		.d_o             (dut_do),
		.d_oe            (dut_u_d_oe),
		.d_i             (dut_di),
		.dsack0_n        (dut_dsack0_n),
		.dsack1_n        (dut_dsack1_n),
		.sterm_n         (dut_sterm_n),
		.berr_n          (dut_berr_n),
		.halt_n          (1'b1),
		.avec_n          (dut_avec_n),
		.ciin_n          (1'b1),
		.cback_n         (dut_cback_n),
		.br_n            (1'b1),
		.bg_n            (dut_u_bg_n),
		.bgack_n         (1'b1),
		.ipl_n           (dut_ipl_n),
		.ipend_n         (dut_u_ipend_n),
		.reset_n_i       (~reset),
		.reset_n_oe      (dut_u_rst_oe),
		.cdis_n          (1'b1),
		.mmudis_n        (1'b1),
		.refill_n        (dut_u_refill_n),
		.status_n        (dut_u_status_n),
		.fast_req        (dut_u_fast_req),
		.fast_addr       (dut_u_fast_addr),
		.fast_fc         (dut_u_fast_fc),
		.fast_rw         (dut_u_fast_rw),
		.fast_ci         (dut_u_fast_ci),
		.fast_burst      (dut_u_fast_burst),
		.fast_be         (dut_u_fast_be),
		.fast_wdata      (dut_u_fast_wdata),
		.fast_match      (1'b0),
		.fast_ready      (1'b0),
		.fast_valid      (1'b0),
		.fast_last       (1'b0),
		.fast_word       (2'b00),
		.fast_rdata      (32'h0),
		.dbg_pc          (dut_dbg_pc),
		.dbg_sr          (dut_dbg_sr),
		.dbg_state       (dut_u_dbg_state),
		.dbg_inst        (dut_dbg_inst),
		.tm_pop          (dut_u_tm_pop),
		.tm_md           (dut_u_tm_md),
		.tm_ir           (dut_tm_ir),
		.tm_q            (dut_u_tm_q),
		.tm_qn           (dut_u_tm_qn),
		.tm_scan         (dut_u_tm_scan),
		.tm_flush        (dut_u_tm_flush),
		.fetch_stop_v    (1'b0),
		.fetch_stop      (32'h0),
		.fetch_scan_v    (1'b0),
		.fetch_scan_to   (32'h0),
		.dbg_halted      (dut_halted),
		.dbg_vbr         (dut_u_dbg_vbr),
		.dbg_cacr        (dut_u_dbg_cacr),
		.dbg_cache_clear (dut_u_dbg_cclr),
		.snoop_we        (1'b0),
		.snoop_addr      (32'h0),
		.nmi_vec_nocache (1'b0),
		.fetch_lazy      (1'b1)
	);

	wire [18*32-1:0] dut_snap_regs;
	genvar di;
	generate
		for (di = 0; di < 15; di = di + 1) begin : g_dut_rf
			wire [31:0] dval = (u_dut.core.rf_we && (u_dut.core.rf_waddr == di[3:0]))
			                   ? u_dut.core.rf_wdata : u_dut.core.rf.r[di];
			assign dut_snap_regs[di*32 +: 32] = dval;
		end
	endgenerate
	assign dut_snap_regs[15*32 +: 32] = u_dut.core.rf.usp_f;
	assign dut_snap_regs[16*32 +: 32] = u_dut.core.rf.isp_f;
	assign dut_snap_regs[17*32 +: 32] = u_dut.core.rf.msp_f;

	reg        dut_prev_valid;
	reg [31:0] dut_prev_pc;
	reg [15:0] dut_prev_ir;

	always @(posedge clk_40) begin
		if (reset) begin
			dut_prev_valid   <= 1'b0;
			dut_prev_pc      <= 32'd0;
			dut_prev_ir      <= 16'd0;
			dut_retire_valid <= 1'b0;
			dut_retire_pc    <= 32'd0;
			dut_retire_ir    <= 16'd0;
			dut_retire_sr    <= 16'd0;
			dut_retire_regs  <= '0;
		end else begin
			dut_retire_valid <= 1'b0;
			if (dut_dbg_inst) begin
				if (dut_prev_valid) begin
					dut_retire_valid <= 1'b1;
					dut_retire_pc    <= dut_prev_pc;
					dut_retire_ir    <= dut_prev_ir;
					dut_retire_sr    <= dut_dbg_sr;
					dut_retire_regs  <= dut_snap_regs;
				end
				dut_prev_valid <= 1'b1;
				dut_prev_pc    <= dut_dbg_pc;
				dut_prev_ir    <= dut_tm_ir;
			end
		end
	end
	wire _unused_dut_ok = &{1'b0, clk_80, dut_u_rmc_n, dut_u_dben_n, dut_u_ocs_n, dut_u_ciout_n,
		dut_u_bus_oe, dut_u_d_oe, dut_u_bg_n, dut_u_ipend_n, dut_u_rst_oe,
		dut_u_refill_n, dut_u_status_n, dut_u_fast_req, dut_u_fast_rw, dut_u_fast_ci,
		dut_u_fast_burst, dut_u_fast_addr, dut_u_fast_wdata, dut_u_fast_fc,
		dut_u_fast_be, dut_u_dbg_state, dut_u_tm_pop, dut_u_tm_md, dut_u_tm_q,
		dut_u_tm_qn, dut_u_tm_scan, dut_u_tm_flush, dut_u_dbg_vbr, dut_u_dbg_cacr,
		dut_u_dbg_cclr};
`else
	wire        dut_u_rmc_n, dut_u_dben_n, dut_u_ocs_n, dut_u_ciout_n;
	wire        dut_u_bus_oe, dut_u_d_oe, dut_u_bg_n, dut_u_ipend_n, dut_u_rst_oe;
	wire        dut_u_refill_n, dut_u_status_n;
	wire [15:0] dut_u_dbg_sr;
	wire        dut_ret_v;
	wire [31:0] dut_ret_pc;
	wire [15:0] dut_ret_ir, dut_ret_sr;
	wire [18*32-1:0] dut_ret_regs;

	mc68030_top #(
		.CPU_MODEL           (2),
		.ENABLE_PMMU         (1'b1),
		.ENABLE_DCACHE       (1'b1),
		.PCREL_PROGRAM_SPACE (1'b1)
	) u_dut (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.ce           (1'b1),
		.reset_n_i    (~reset),
		.reset_n_oe   (dut_u_rst_oe),
		.a            (dut_a),
		.fc           (dut_fc),
		.siz          (dut_siz),
		.rw           (dut_rw),
		.rmc_n        (dut_u_rmc_n),
		.as_n         (dut_as_n),
		.ds_n         (dut_ds_n),
		.dben_n       (dut_u_dben_n),
		.ecs_n        (dut_ecs_n),
		.ocs_n        (dut_u_ocs_n),
		.ciout_n      (dut_u_ciout_n),
		.cbreq_n      (dut_cbreq_n),
		.bus_oe       (dut_u_bus_oe),
		.d_o          (dut_do),
		.d_oe         (dut_u_d_oe),
		.d_i          (dut_di),
		.dsack0_n     (dut_dsack0_n),
		.dsack1_n     (dut_dsack1_n),
		.sterm_n      (dut_sterm_n),
		.berr_n       (dut_berr_n),
		.halt_n       (1'b1),
		.avec_n       (dut_avec_n),
		.ciin_n       (1'b1),
		.cback_n      (dut_cback_n),
		.br_n         (1'b1),
		.bg_n         (dut_u_bg_n),
		.bgack_n      (1'b1),
		.ipl_n        (dut_ipl_n),
		.ipend_n      (dut_u_ipend_n),
		.cdis_n       (1'b1),
		.mmudis_n     (1'b1),
		.refill_n     (dut_u_refill_n),
		.status_n     (dut_u_status_n),
		.snoop_we     (1'b0),
		.snoop_addr   (32'h0),
		.dbg_pc       (dut_dbg_pc),
		.dbg_sr       (dut_u_dbg_sr),
		.dbg_halted   (dut_halted),
		.retire_valid (dut_ret_v),
		.retire_pc    (dut_ret_pc),
		.retire_ir    (dut_ret_ir),
		.retire_sr    (dut_ret_sr),
		.retire_regs  (dut_ret_regs)
	);

	always @(posedge clk_40) begin
		if (reset) begin
			dut_retire_valid <= 1'b0;
			dut_retire_pc    <= 32'd0;
			dut_retire_ir    <= 16'd0;
			dut_retire_sr    <= 16'd0;
			dut_retire_regs  <= '0;
		end else begin
			dut_retire_valid <= dut_ret_v;
			dut_retire_pc    <= dut_ret_pc;
			dut_retire_ir    <= dut_ret_ir;
			dut_retire_sr    <= dut_ret_sr;
			dut_retire_regs  <= dut_ret_regs;
		end
	end

	wire _unused_dut_ok = &{1'b0, dut_u_rmc_n, dut_u_dben_n, dut_u_ocs_n, dut_u_ciout_n,
		dut_u_bus_oe, dut_u_d_oe, dut_u_bg_n, dut_u_ipend_n, dut_u_rst_oe,
		dut_u_refill_n, dut_u_status_n, dut_u_dbg_sr};
`endif

	wire _unused_ref_ok = &{1'b0, ref_u_rmc_n, ref_u_dben_n, ref_u_ocs_n, ref_u_ciout_n,
		ref_u_bus_oe, ref_u_d_oe, ref_u_bg_n, ref_u_ipend_n, ref_u_rst_oe,
		ref_u_refill_n, ref_u_status_n, ref_u_fast_req, ref_u_fast_rw, ref_u_fast_ci,
		ref_u_fast_burst, ref_u_fast_addr, ref_u_fast_wdata, ref_u_fast_fc,
		ref_u_fast_be, ref_u_dbg_state, ref_u_tm_pop, ref_u_tm_md, ref_u_tm_q,
		ref_u_tm_qn, ref_u_tm_scan, ref_u_tm_flush, ref_u_dbg_vbr, ref_u_dbg_cacr,
		ref_u_dbg_cclr};

endmodule
