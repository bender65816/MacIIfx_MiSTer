// MC68030UM Chapter 11 cycle-accuracy bus harness with hardware BCLK counter ($1000_0000),
// 2-clock synchronous STERM RAM, and optional 5-BCLK CBACK 4-longword burst fill.

module tb_cpu_cycle (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// Backdoor RAM loader / reader (128 KB)
	input  wire        mem_ext_we,
	input  wire [14:0] mem_ext_addr,
	input  wire [31:0] mem_ext_wdata,
	output wire [31:0] mem_ext_rdata,

	// Status & mailboxes
	output wire [31:0] dbg_pc,
	output wire        dbg_halted,
	output reg         done_flag,
	output reg  [31:0] done_code
);

	wire [31:0] cpu_a, cpu_do, cpu_di;
	wire  [2:0] cpu_fc;
	wire  [1:0] cpu_siz;
	wire        cpu_rw, cpu_as_n, cpu_ds_n, cpu_ecs_n, cpu_cbreq_n;
	wire        cpu_dsack0_n, cpu_dsack1_n, cpu_sterm_n, cpu_berr_n, cpu_avec_n, cpu_cback_n;
	wire        cpu_ciin_n;

`ifdef DUT_CPU_ORACLE
	wire        u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n;
	wire        u_rst_oe, u_refill_n, u_status_n;
	wire        u_fast_req, u_fast_rw, u_fast_ci, u_fast_burst;
	wire [31:0] u_fast_addr, u_fast_wdata, u_tm_scan, u_dbg_vbr, u_dbg_cacr;
	wire  [2:0] u_fast_fc, u_tm_qn;
	wire  [3:0] u_fast_be;
	wire [15:0] u_dbg_sr, u_tm_ir;
	wire  [7:0] u_dbg_state;
	wire        u_dbg_inst, u_tm_flush, u_dbg_cclr;
	wire  [1:0] u_tm_pop, u_tm_md;
	wire [95:0] u_tm_q;

	ap030_top #(
		.PCREL_PROGRAM_SPACE (1),
		.FAST_PORT           (0),
		.USE_CE              (0)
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
		.ecs_n           (cpu_ecs_n),
		.ocs_n           (u_ocs_n),
		.ciout_n         (u_ciout_n),
		.cbreq_n         (cpu_cbreq_n),
		.bus_oe          (u_bus_oe),
		.d_o             (cpu_do),
		.d_oe            (u_d_oe),
		.d_i             (cpu_di),
		.dsack0_n        (cpu_dsack0_n),
		.dsack1_n        (cpu_dsack1_n),
		.sterm_n         (cpu_sterm_n),
		.berr_n          (cpu_berr_n),
		.halt_n          (1'b1),
		.avec_n          (cpu_avec_n),
		.ciin_n          (cpu_ciin_n),
		.cback_n         (cpu_cback_n),
		.br_n            (1'b1),
		.bg_n            (u_bg_n),
		.bgack_n         (1'b1),
		.ipl_n           (3'b111),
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

	wire _unused_ok = &{1'b0, clk_80, u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe,
		u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n, u_fast_req, u_fast_rw, u_fast_ci,
		u_fast_burst, u_fast_addr, u_fast_wdata, u_fast_fc, u_fast_be, u_dbg_sr, u_dbg_state,
		u_dbg_inst, u_tm_pop, u_tm_md, u_tm_ir, u_tm_q, u_tm_qn, u_tm_scan, u_tm_flush,
		u_dbg_vbr, u_dbg_cacr, u_dbg_cclr};
`else
	wire        u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n;
	wire        u_rst_oe, u_refill_n, u_status_n, u_ret_v;
	wire [15:0] u_dbg_sr, u_ret_ir, u_ret_sr;
	wire [31:0] u_ret_pc;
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
		.ecs_n        (cpu_ecs_n),
		.ocs_n        (u_ocs_n),
		.ciout_n      (u_ciout_n),
		.cbreq_n      (cpu_cbreq_n),
		.bus_oe       (u_bus_oe),
		.d_o          (cpu_do),
		.d_oe         (u_d_oe),
		.d_i          (cpu_di),
		.dsack0_n     (cpu_dsack0_n),
		.dsack1_n     (cpu_dsack1_n),
		.sterm_n      (cpu_sterm_n),
		.berr_n       (cpu_berr_n),
		.halt_n       (1'b1),
		.avec_n       (cpu_avec_n),
		.ciin_n       (cpu_ciin_n),
		.cback_n      (cpu_cback_n),
		.br_n         (1'b1),
		.bg_n         (u_bg_n),
		.bgack_n      (1'b1),
		.ipl_n        (3'b111),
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

	wire _unused_ok = &{1'b0, u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe,
		u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n, u_dbg_sr,
		u_ret_v, u_ret_pc, u_ret_ir, u_ret_sr, u_ret_regs};
`endif

	// 128 KB physical RAM (32,768 x 32-bit words)
	reg [31:0] ram [0:32767];
	assign mem_ext_rdata = ram[mem_ext_addr];

	// Address decode:
	//   $0000_0000..$0001_FFFF : 2-clock STERM RAM (CBACK controlled by cback_en_q)
	//   $1000_0000             : Hardware BCLK cycle counter (RO, cache-inhibited)
	//   $1000_0004             : CBACK enable register (bit 0: 1=enable 4-LW burst)
	//   $1000_0010             : Last single STERM bus transfer BCLK duration
	//   $1000_0014             : Last 4-LW CBACK burst fill BCLK duration
	//   $1000_0018             : Total 4-LW bursts observed
	//   $00FF_FFF0             : Done mailbox
	wire is_cpu_space = (cpu_fc == 3'b111);
	wire is_iack      = is_cpu_space && (cpu_a[19:16] == 4'hF);
	wire is_bad_cpu   = is_cpu_space && !is_iack;
	wire is_ram       = !is_cpu_space && (cpu_a[31:17] == 15'h0000);
	wire is_bclk_reg  = !is_cpu_space && (cpu_a == 32'h1000_0000);
	wire is_cback_ctl = !is_cpu_space && (cpu_a == 32'h1000_0004);
	wire is_stat_sng  = !is_cpu_space && (cpu_a == 32'h1000_0010);
	wire is_stat_bst  = !is_cpu_space && (cpu_a == 32'h1000_0014);
	wire is_stat_bcnt = !is_cpu_space && (cpu_a == 32'h1000_0018);
	wire is_done      = !is_cpu_space && (cpu_a == 32'h00FF_FFF0);
	wire is_io_reg    = is_bclk_reg || is_cback_ctl || is_stat_sng || is_stat_bst || is_stat_bcnt || is_done;
	wire is_sterm_cs  = is_ram || is_io_reg;
	wire is_unmapped  = !is_cpu_space && !is_sterm_cs;

	wire [2:0] req_bytes = (cpu_siz == 2'b00) ? 3'd4 : {1'b0, cpu_siz};
	wire [1:0] addr_off  = cpu_a[1:0];
	wire [3:0] be32 = {
		(addr_off == 2'd0),
		(addr_off <= 2'd1) && (({1'b0, addr_off} + req_bytes) >= 3'd2),
		(addr_off <= 2'd2) && (({1'b0, addr_off} + req_bytes) >= 3'd3),
		(({1'b0, addr_off} + req_bytes) >= 3'd4)
	};

	reg [31:0] bclk_cnt;
	reg        cback_en_q;
	reg        sterm_wr_done;
	reg  [1:0] burst_off;
	reg        burst_active;

	// Pin-level bus cycle duration monitor (counts BCLKs from ECS=0 / S0 to end of cycle)
	reg        mon_in_cyc;
	reg        mon_is_burst;
	reg  [7:0] mon_bclk;
	reg [31:0] last_single_bclk;
	reg [31:0] last_burst_bclk;
	reg [31:0] burst_total_cnt;

	wire [14:0] ram_idx = {cpu_a[16:4], (cpu_a[3:2] + burst_off)};
	wire [31:0] rdata_io =
		is_bclk_reg  ? bclk_cnt :
		is_cback_ctl ? {31'd0, cback_en_q} :
		is_stat_sng  ? last_single_bclk :
		is_stat_bst  ? last_burst_bclk :
		is_stat_bcnt ? burst_total_cnt : 32'd0;
	wire [31:0] rdata_mux = is_ram ? ram[ram_idx] : rdata_io;

	always @(negedge clk_40) begin
		if (reset) begin
			burst_off    <= 2'd0;
			burst_active <= 1'b0;
		end else if (cpu_as_n || !is_ram || !cpu_rw || !cback_en_q) begin
			burst_off    <= 2'd0;
			burst_active <= 1'b0;
		end else if (!cpu_cbreq_n) begin
			burst_off    <= burst_off + 2'd1;
			burst_active <= 1'b1;
		end else if (burst_active) begin
			burst_off    <= burst_off + 2'd1;
		end
	end

	always @(posedge clk_40) begin
		if (mem_ext_we) begin
			ram[mem_ext_addr] <= mem_ext_wdata;
		end

		if (reset) begin
			bclk_cnt         <= 32'd0;
			cback_en_q       <= 1'b0;
			sterm_wr_done    <= 1'b0;
			done_flag        <= 1'b0;
			done_code        <= 32'd0;
			mon_in_cyc       <= 1'b0;
			mon_is_burst     <= 1'b0;
			mon_bclk         <= 8'd0;
			last_single_bclk <= 32'd0;
			last_burst_bclk  <= 32'd0;
			burst_total_cnt  <= 32'd0;
		end else begin
			bclk_cnt <= bclk_cnt + 32'd1;

			// Pin-level cycle duration tracker: S0-S1 = BCLK 1, S2 posedge sees !cpu_as_n (BCLK 2)
			if (!mon_in_cyc) begin
				if (!cpu_as_n) begin
					mon_in_cyc   <= 1'b1;
					mon_is_burst <= !cpu_cbreq_n && cback_en_q && is_ram && cpu_rw;
					mon_bclk     <= 8'd2;
				end
			end else begin
				if (cpu_as_n) begin
					mon_in_cyc <= 1'b0;
					if (mon_is_burst) begin
						last_burst_bclk <= {24'd0, mon_bclk};
						burst_total_cnt <= burst_total_cnt + 32'd1;
					end else begin
						last_single_bclk <= {24'd0, mon_bclk};
					end
				end else begin
					mon_bclk <= mon_bclk + 8'd1;
				end
			end

			if (cpu_as_n) begin
				sterm_wr_done <= 1'b0;
			end else if (is_sterm_cs && !cpu_rw && !sterm_wr_done) begin
				sterm_wr_done <= 1'b1;
				if (is_done) begin
					done_flag <= 1'b1;
					done_code <= cpu_do;
				end else if (is_cback_ctl) begin
					cback_en_q <= cpu_do[0];
				end else if (is_ram) begin
					if (be32[3]) ram[cpu_a[16:2]][31:24] <= cpu_do[31:24];
					if (be32[2]) ram[cpu_a[16:2]][23:16] <= cpu_do[23:16];
					if (be32[1]) ram[cpu_a[16:2]][15:8]  <= cpu_do[15:8];
					if (be32[0]) ram[cpu_a[16:2]][7:0]   <= cpu_do[7:0];
				end
			end
		end
	end

	assign cpu_dsack0_n = 1'b1;
	assign cpu_dsack1_n = 1'b1;
	assign cpu_sterm_n  = !(is_sterm_cs && !cpu_as_n);
	assign cpu_cback_n  = !(is_ram && !cpu_as_n && cpu_rw && !cpu_cbreq_n && cback_en_q);
	assign cpu_ciin_n   = !is_io_reg;
	assign cpu_di       = rdata_mux;
	assign cpu_berr_n   = !((is_bad_cpu || is_unmapped) && !cpu_as_n);
	assign cpu_avec_n   = !(is_iack && !cpu_as_n);

	wire _unused_ds_ok = &{1'b0, cpu_ds_n, cpu_ecs_n};

endmodule
