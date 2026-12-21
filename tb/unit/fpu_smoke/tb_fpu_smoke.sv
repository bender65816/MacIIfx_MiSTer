// Unit testbench harness pairing MC68030 (mc68030_top, or ap030_top under USE_ORACLE_CPU=1)
// + MC68882 (mc68882_top) + 64 KB 32-bit RAM.
module tb_fpu_smoke (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,
	input  wire  [2:0] ext_ipl_n,

	// Backdoor memory access for C++ program loader & result checker
	input  wire        mem_ext_we,
	input  wire [13:0] mem_ext_addr,
	input  wire [31:0] mem_ext_wdata,
	output wire [31:0] mem_ext_rdata,

	// Observation & completion mailbox ($00FF_FFF0)
	output wire [31:0] dbg_pc,
	output wire        dbg_halted,
	output reg         done_flag,
	output reg  [31:0] done_code,
	output wire        fpu_busy_mon
);

	wire [31:0] cpu_a;
	wire  [2:0] cpu_fc;
	wire  [1:0] cpu_siz;
	wire        cpu_rw;
	wire        cpu_as_n;
	wire        cpu_ds_n;
	wire [31:0] cpu_do;
	wire [31:0] cpu_di;
	wire        cpu_dsack0_n;
	wire        cpu_dsack1_n;
	wire        cpu_berr_n;
	wire        cpu_avec_n;

	wire        u_rmc_n, u_dben_n, u_ecs_n, u_ocs_n, u_ciout_n, u_cbreq_n;
	wire        u_bus_oe, u_d_oe, u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n;
	wire [15:0] u_dbg_sr;

	wire        is_cpu_space = (cpu_fc == 3'b111);
	wire        is_iack      = is_cpu_space && (cpu_a[19:16] == 4'b1111);
	wire        fpu_cs       = is_cpu_space && (cpu_a[19:16] == 4'b0010) && (cpu_a[15:13] == 3'b001);
	wire        bad_cp       = is_cpu_space && !is_iack && !fpu_cs;
	wire        mem_cs       = !is_cpu_space;

	wire [31:0] fpu_rdata;
	wire        fpu_dsack0_n;
	wire        fpu_dsack1_n;

`ifdef USE_ORACLE_CPU
	wire        u_fast_req, u_fast_rw, u_fast_ci, u_fast_burst;
	wire [31:0] u_fast_addr, u_fast_wdata, u_tm_scan, u_dbg_vbr, u_dbg_cacr;
	wire  [2:0] u_fast_fc, u_tm_qn;
	wire  [3:0] u_fast_be;
	wire [15:0] u_tm_ir;
	wire  [7:0] u_dbg_state;
	wire        u_dbg_inst, u_tm_flush, u_dbg_cclr;
	wire  [1:0] u_tm_pop, u_tm_md;
	wire [95:0] u_tm_q;

	ap030_top #(
		.PCREL_PROGRAM_SPACE(1),
		.FAST_PORT(0),
		.USE_CE(0)
	) u_cpu (
		.clk             (clk_40),
		.ce              (1'b1),
		.a               (cpu_a),
		.fc              (cpu_fc),
		.siz             (cpu_siz),
		.rw              (cpu_rw),
		.rmc_n           (u_rmc_n),
		.as_n            (cpu_as_n),
		.ds_n            (cpu_ds_n),
		.dben_n          (u_dben_n),
		.ecs_n           (u_ecs_n),
		.ocs_n           (u_ocs_n),
		.ciout_n         (u_ciout_n),
		.cbreq_n         (u_cbreq_n),
		.bus_oe          (u_bus_oe),
		.d_o             (cpu_do),
		.d_oe            (u_d_oe),
		.d_i             (cpu_di),
		.dsack0_n        (cpu_dsack0_n),
		.dsack1_n        (cpu_dsack1_n),
		.sterm_n         (1'b1),
		.berr_n          (cpu_berr_n),
		.halt_n          (1'b1),
		.avec_n          (cpu_avec_n),
		.ciin_n          (1'b1),
		.cback_n         (1'b1),
		.br_n            (1'b1),
		.bg_n            (u_bg_n),
		.bgack_n         (1'b1),
		.ipl_n           (ext_ipl_n),
		.ipend_n         (u_ipend_n),
		.reset_n_i       (~reset),
		.reset_n_oe      (u_rst_oe),
		.cdis_n          (1'b1),
		.mmudis_n        (1'b1),
		.refill_n        (u_refill_n),
		.status_n        (u_status_n),
		.fast_req        (u_fast_req),
		.fast_addr       (u_fast_addr),
		.fast_fc         (u_fast_fc),
		.fast_rw         (u_fast_rw),
		.fast_ci         (u_fast_ci),
		.fast_burst      (u_fast_burst),
		.fast_be         (u_fast_be),
		.fast_wdata      (u_fast_wdata),
		.fast_match      (1'b0),
		.fast_ready      (1'b0),
		.fast_valid      (1'b0),
		.fast_last       (1'b0),
		.fast_word       (2'b00),
		.fast_rdata      (32'h0),
		.dbg_pc          (dbg_pc),
		.dbg_sr          (u_dbg_sr),
		.dbg_state       (u_dbg_state),
		.dbg_inst        (u_dbg_inst),
		.tm_pop          (u_tm_pop),
		.tm_md           (u_tm_md),
		.tm_ir           (u_tm_ir),
		.tm_q            (u_tm_q),
		.tm_qn           (u_tm_qn),
		.tm_scan         (u_tm_scan),
		.tm_flush        (u_tm_flush),
		.fetch_stop_v    (1'b0),
		.fetch_stop      (32'h0),
		.fetch_scan_v    (1'b0),
		.fetch_scan_to   (32'h0),
		.dbg_halted      (dbg_halted),
		.dbg_vbr         (u_dbg_vbr),
		.dbg_cacr        (u_dbg_cacr),
		.dbg_cache_clear (u_dbg_cclr),
		.snoop_we        (1'b0),
		.snoop_addr      (32'h0),
		.nmi_vec_nocache (1'b0),
		.fetch_lazy      (1'b0)
	);

	wire _unused_cpu_ok = &{1'b0, u_fast_req, u_fast_rw, u_fast_ci, u_fast_burst,
		u_fast_addr, u_fast_wdata, u_fast_fc, u_fast_be, u_dbg_state, u_dbg_inst,
		u_tm_pop, u_tm_md, u_tm_ir, u_tm_q, u_tm_qn, u_tm_scan, u_tm_flush,
		u_dbg_vbr, u_dbg_cacr, u_dbg_cclr};
`else
	wire             u_ret_v;
	wire      [31:0] u_ret_pc;
	wire      [15:0] u_ret_ir, u_ret_sr;
	wire [18*32-1:0] u_ret_regs;

	mc68030_top #(
		.CPU_MODEL           (2),
		.ENABLE_PMMU         (1'b1),
		.ENABLE_DCACHE       (1'b1),
		.PCREL_PROGRAM_SPACE (1'b1)
	) u_cpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.ce           (1'b1),
		.reset_n_i    (~reset),
		.reset_n_oe   (u_rst_oe),
		.a            (cpu_a),
		.fc           (cpu_fc),
		.siz          (cpu_siz),
		.rw           (cpu_rw),
		.rmc_n        (u_rmc_n),
		.as_n         (cpu_as_n),
		.ds_n         (cpu_ds_n),
		.dben_n       (u_dben_n),
		.ecs_n        (u_ecs_n),
		.ocs_n        (u_ocs_n),
		.ciout_n      (u_ciout_n),
		.cbreq_n      (u_cbreq_n),
		.bus_oe       (u_bus_oe),
		.d_o          (cpu_do),
		.d_oe         (u_d_oe),
		.d_i          (cpu_di),
		.dsack0_n     (cpu_dsack0_n),
		.dsack1_n     (cpu_dsack1_n),
		.sterm_n      (1'b1),
		.berr_n       (cpu_berr_n),
		.halt_n       (1'b1),
		.avec_n       (cpu_avec_n),
		.ciin_n       (1'b1),
		.cback_n      (1'b1),
		.br_n         (1'b1),
		.bg_n         (u_bg_n),
		.bgack_n      (1'b1),
		.ipl_n        (ext_ipl_n),
		.ipend_n      (u_ipend_n),
		.cdis_n       (1'b1),
		.mmudis_n     (1'b1),
		.refill_n     (u_refill_n),
		.status_n     (u_status_n),
		.snoop_we     (1'b0),
		.snoop_addr   (32'h0),
		.dbg_pc       (dbg_pc),
		.dbg_sr       (u_dbg_sr),
		.dbg_halted   (dbg_halted),
		.retire_valid (u_ret_v),
		.retire_pc    (u_ret_pc),
		.retire_ir    (u_ret_ir),
		.retire_sr    (u_ret_sr),
		.retire_regs  (u_ret_regs)
	);

	wire _unused_cpu_ok = &{1'b0, u_ret_v, u_ret_pc, u_ret_ir, u_ret_sr, u_ret_regs};
`endif

	mc68882_top u_fpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (reset),
		.fpu_cs       (fpu_cs),
		.cpu_as_n     (cpu_as_n),
		.cpu_ds_n     (cpu_ds_n),
		.cpu_rw       (cpu_rw),
		.cpu_siz      (cpu_siz),
		.cpu_addr     (cpu_a[4:0]),
		.cpu_wdata    (cpu_do),
		.fpu_rdata    (fpu_rdata),
		.fpu_dsack0_n (fpu_dsack0_n),
		.fpu_dsack1_n (fpu_dsack1_n)
	);

	assign fpu_busy_mon = (u_fpu.biu_state == 5'd11); // BIU_EXEC_EXT

	// 64 KB Behavioral 32-bit RAM ($0000_0000..$0000_FFFF)
	reg [31:0] ram [0:16383];
	assign mem_ext_rdata = ram[mem_ext_addr];

	wire [2:0] req_bytes = (cpu_siz == 2'b00) ? 3'd4 : {1'b0, cpu_siz};
	wire [1:0] addr_off  = cpu_a[1:0];
	wire [3:0] mem_be    = {
		(addr_off == 2'd0),
		(addr_off <= 2'd1) && (({1'b0, addr_off} + req_bytes) >= 3'd2),
		(addr_off <= 2'd2) && (({1'b0, addr_off} + req_bytes) >= 3'd3),
		(({1'b0, addr_off} + req_bytes) >= 3'd4)
	};

	reg        mem_ack;
	reg [31:0] mem_rdata;

	always @(posedge clk_40) begin
		if (mem_ext_we) begin
			ram[mem_ext_addr] <= mem_ext_wdata;
		end

		if (reset) begin
			mem_ack   <= 1'b0;
			mem_rdata <= 32'd0;
			done_flag <= 1'b0;
			done_code <= 32'd0;
		end else begin
			if (cpu_as_n || !mem_cs) begin
				mem_ack <= 1'b0;
			end else if (!cpu_ds_n && !mem_ack) begin
				mem_ack <= 1'b1;
				if (cpu_rw) begin
					mem_rdata <= ram[cpu_a[15:2]];
				end else if (cpu_a == 32'h00FF_FFF0) begin
					done_flag <= 1'b1;
					done_code <= cpu_do;
				end else if (cpu_a[31:16] == 16'h0000) begin
					if (mem_be[3]) ram[cpu_a[15:2]][31:24] <= cpu_do[31:24];
					if (mem_be[2]) ram[cpu_a[15:2]][23:16] <= cpu_do[23:16];
					if (mem_be[1]) ram[cpu_a[15:2]][15:8]  <= cpu_do[15:8];
					if (mem_be[0]) ram[cpu_a[15:2]][7:0]   <= cpu_do[7:0];
				end
			end
		end
	end

	wire mem_dsack_n = !(mem_cs && !cpu_as_n && mem_ack);

	assign cpu_di       = fpu_cs ? fpu_rdata : mem_rdata;
	assign cpu_dsack0_n = fpu_cs ? fpu_dsack0_n : mem_dsack_n;
	assign cpu_dsack1_n = fpu_cs ? fpu_dsack1_n : mem_dsack_n;
	assign cpu_berr_n   = !(bad_cp && !cpu_as_n);
	assign cpu_avec_n   = !(is_iack && !cpu_as_n);

	wire _unused_tb_ok = &{1'b0, cpu_a[31:20], cpu_a[12:5], u_rmc_n, u_dben_n, u_ecs_n, u_ocs_n,
		u_ciout_n, u_cbreq_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n,
		u_dbg_sr};

endmodule
