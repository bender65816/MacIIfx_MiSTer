// Mid-instruction Format $A/$B /BERR fault-injection & PMMU demand-paging harness.
// Reference: MC68030UM/AD Sections 7, 8, 9.

module tb_cpu_fault_adv (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// Backdoor RAM loader / reader (256 KB: $0000_0000..$0003_FFFF)
	input  wire        mem_ext_we,
	input  wire [15:0] mem_ext_addr,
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
	wire        cpu_dsack0_n, cpu_dsack1_n, cpu_berr_n, cpu_avec_n;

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
		.sterm_n         (1'b1),
		.berr_n          (cpu_berr_n),
		.halt_n          (1'b1),
		.avec_n          (cpu_avec_n),
		.ciin_n          (1'b1),
		.cback_n         (1'b1),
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

	wire _unused_ok = &{1'b0, clk_80, cpu_ecs_n, cpu_cbreq_n, u_rmc_n, u_dben_n, u_ocs_n,
		u_ciout_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n,
		u_fast_req, u_fast_rw, u_fast_ci, u_fast_burst, u_fast_addr, u_fast_wdata, u_fast_fc,
		u_fast_be, u_dbg_sr, u_dbg_state, u_dbg_inst, u_tm_pop, u_tm_md, u_tm_ir, u_tm_q,
		u_tm_qn, u_tm_scan, u_tm_flush, u_dbg_vbr, u_dbg_cacr, u_dbg_cclr};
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
		.sterm_n      (1'b1),
		.berr_n       (cpu_berr_n),
		.halt_n       (1'b1),
		.avec_n       (cpu_avec_n),
		.ciin_n       (1'b1),
		.cback_n      (1'b1),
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

	wire _unused_ok = &{1'b0, cpu_ecs_n, cpu_cbreq_n, u_rmc_n, u_dben_n, u_ocs_n,
		u_ciout_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n,
		u_dbg_sr, u_ret_v, u_ret_pc, u_ret_ir, u_ret_sr, u_ret_regs};
`endif

	// 256 KB physical RAM (65,536 x 32-bit words: $0000_0000..$0003_FFFF)
	reg [31:0] ram [0:65535];
	assign mem_ext_rdata = ram[mem_ext_addr];

	// Address map:
	//   $0000_0000..$0003_FFFF : 32-bit DSACK RAM (target window for fault injector = $0002_0000..$0003_FFFF)
	//   $2000_0000             : Nth-Bus-Cycle /BERR Injector Arm Register (W: K>0 arms, 0 disarms; R: armed)
	//   $2000_0004             : Injector mode (bit 0 = 1 includes program fetches in $0003_xxxx, default 0 = $0002..$0003)
	//   $2000_0008             : Fault fired flag / count
	//   $2000_000C             : Observed target-window bus cycle counter (W: reset to 0; R: count)
	//   $2000_0010             : Last injected fault address
	//   $2000_0014             : Last injected fault info ({rw, fc})
	//   $2000_0018             : Slow instruction-fetch target address (default 0)
	//   $2000_001C             : Slow instruction-fetch address mask (0 -> word mask $FFFF_FFFC)
	//   $2000_0020             : Slow instruction-fetch wait cycles in BCLKs (default 0)
	//   $2000_0024             : Delayed /BERR wait cycles in BCLKs on unmapped/inj_berr (default 0)
	//   $00FF_FFF0             : Done mailbox
	wire is_cpu_space = (cpu_fc == 3'b111);
	wire is_iack      = is_cpu_space && (cpu_a[19:16] == 4'hF);
	wire is_bad_cpu   = is_cpu_space && !is_iack;
	wire is_prog_fc   = (cpu_fc == 3'b010) || (cpu_fc == 3'b110);

	wire is_ram       = !is_cpu_space && (cpu_a[31:18] == 14'h0000);
	wire is_inj_win   = !is_cpu_space && (cpu_a[31:17] == 15'h0001); // $0002_0000..$0003_FFFF
	wire is_inj_arm   = !is_cpu_space && (cpu_a == 32'h2000_0000);
	wire is_inj_mode  = !is_cpu_space && (cpu_a == 32'h2000_0004);
	wire is_inj_fcnt  = !is_cpu_space && (cpu_a == 32'h2000_0008);
	wire is_inj_ocnt  = !is_cpu_space && (cpu_a == 32'h2000_000C);
	wire is_inj_faddr = !is_cpu_space && (cpu_a == 32'h2000_0010);
	wire is_inj_finfo = !is_cpu_space && (cpu_a == 32'h2000_0014);
	wire is_slow_addr = !is_cpu_space && (cpu_a == 32'h2000_0018);
	wire is_slow_mask = !is_cpu_space && (cpu_a == 32'h2000_001C);
	wire is_slow_wait = !is_cpu_space && (cpu_a == 32'h2000_0020);
	wire is_berr_wait = !is_cpu_space && (cpu_a == 32'h2000_0024);
	wire is_done      = !is_cpu_space && (cpu_a == 32'h00FF_FFF0);

	wire is_inj_reg   = is_inj_arm || is_inj_mode || is_inj_fcnt || is_inj_ocnt || is_inj_faddr || is_inj_finfo ||
	                    is_slow_addr || is_slow_mask || is_slow_wait || is_berr_wait;
	wire is_valid_cs  = is_ram || is_inj_reg || is_done;
	wire is_unmapped  = !is_cpu_space && !is_valid_cs;

	wire [2:0] req_bytes = (cpu_siz == 2'b00) ? 3'd4 : {1'b0, cpu_siz};
	wire [1:0] addr_off  = cpu_a[1:0];
	wire [3:0] be32 = {
		(addr_off == 2'd0),
		(addr_off <= 2'd1) && (({1'b0, addr_off} + req_bytes) >= 3'd2),
		(addr_off <= 2'd2) && (({1'b0, addr_off} + req_bytes) >= 3'd3),
		(({1'b0, addr_off} + req_bytes) >= 3'd4)
	};

	reg        mem_ack;
	reg [31:0] mem_rdata;

	// Fault injector & programmable wait-state state
	reg        inj_armed;
	reg [31:0] inj_target_k;
	reg [31:0] inj_mode;
	reg [31:0] inj_obs_cnt;
	reg [31:0] inj_fault_cnt;
	reg [31:0] inj_last_addr;
	reg [31:0] inj_last_info;
	reg [31:0] slow_if_addr;
	reg [31:0] slow_if_mask;
	reg [31:0] slow_if_wait;
	reg [31:0] berr_delay_wait;
	reg [31:0] cyc_wait_cnt;
	reg        inj_in_cyc;
	reg        inj_berr_active;

	wire        inj_match      = is_inj_win && (inj_mode[0] ? 1'b1 : !is_prog_fc);
	wire [31:0] eff_slow_mask  = (slow_if_mask == 32'd0) ? 32'hFFFF_FFFC : slow_if_mask;
	wire        slow_if_match  = (slow_if_wait != 32'd0) && is_prog_fc &&
	                             ((cpu_a & eff_slow_mask) == (slow_if_addr & eff_slow_mask));
	wire        if_wait_ok     = !slow_if_match || (cyc_wait_cnt >= slow_if_wait);
	wire        berr_delay_ok  = (cyc_wait_cnt >= berr_delay_wait);

	always @(posedge clk_40) begin
		if (mem_ext_we) begin
			ram[mem_ext_addr] <= mem_ext_wdata;
		end

		if (reset) begin
			mem_ack         <= 1'b0;
			mem_rdata       <= 32'd0;
			done_flag       <= 1'b0;
			done_code       <= 32'd0;
			inj_armed       <= 1'b0;
			inj_target_k    <= 32'd0;
			inj_mode        <= 32'd0;
			inj_obs_cnt     <= 32'd0;
			inj_fault_cnt   <= 32'd0;
			inj_last_addr   <= 32'd0;
			inj_last_info   <= 32'd0;
			slow_if_addr    <= 32'd0;
			slow_if_mask    <= 32'd0;
			slow_if_wait    <= 32'd0;
			berr_delay_wait <= 32'd0;
			cyc_wait_cnt    <= 32'd0;
			inj_in_cyc      <= 1'b0;
			inj_berr_active <= 1'b0;
		end else begin
			if (cpu_as_n) begin
				mem_ack         <= 1'b0;
				cyc_wait_cnt    <= 32'd0;
				inj_in_cyc      <= 1'b0;
				inj_berr_active <= 1'b0;
			end else begin
				if (cyc_wait_cnt != 32'hFFFF_FFFF) begin
					cyc_wait_cnt <= cyc_wait_cnt + 32'd1;
				end

				// Detect start of bus cycle for Nth-cycle fault injector
				if (!inj_in_cyc) begin
					inj_in_cyc <= 1'b1;
					if (inj_match) begin
						inj_obs_cnt <= inj_obs_cnt + 32'd1;
						if (inj_armed) begin
							if (inj_target_k <= 32'd1) begin
								inj_armed       <= 1'b0;
								inj_berr_active <= 1'b1;
								inj_fault_cnt   <= inj_fault_cnt + 32'd1;
								inj_last_addr   <= cpu_a;
								inj_last_info   <= {28'd0, cpu_rw, cpu_fc};
							end else begin
								inj_target_k <= inj_target_k - 32'd1;
							end
						end
					end
				end

				// Normal DSACK completion when not injecting BERR on this cycle
				if (is_valid_cs && !cpu_ds_n && !mem_ack && !inj_berr_active && if_wait_ok) begin
					mem_ack <= 1'b1;
					if (cpu_rw) begin
						if (is_ram) mem_rdata <= ram[cpu_a[17:2]];
						else if (is_inj_arm)   mem_rdata <= {31'd0, inj_armed};
						else if (is_inj_mode)  mem_rdata <= inj_mode;
						else if (is_inj_fcnt)  mem_rdata <= inj_fault_cnt;
						else if (is_inj_ocnt)  mem_rdata <= inj_obs_cnt;
						else if (is_inj_faddr) mem_rdata <= inj_last_addr;
						else if (is_inj_finfo) mem_rdata <= inj_last_info;
						else if (is_slow_addr) mem_rdata <= slow_if_addr;
						else if (is_slow_mask) mem_rdata <= slow_if_mask;
						else if (is_slow_wait) mem_rdata <= slow_if_wait;
						else if (is_berr_wait) mem_rdata <= berr_delay_wait;
						else mem_rdata <= 32'd0;
					end else begin
						if (is_done) begin
							done_flag <= 1'b1;
							done_code <= cpu_do;
						end else if (is_inj_arm) begin
							inj_armed    <= (cpu_do != 32'd0);
							inj_target_k <= cpu_do;
						end else if (is_inj_mode) begin
							inj_mode <= cpu_do;
						end else if (is_inj_ocnt) begin
							inj_obs_cnt <= cpu_do;
						end else if (is_slow_addr) begin
							slow_if_addr <= cpu_do;
						end else if (is_slow_mask) begin
							slow_if_mask <= cpu_do;
						end else if (is_slow_wait) begin
							slow_if_wait <= cpu_do;
						end else if (is_berr_wait) begin
							berr_delay_wait <= cpu_do;
						end else if (is_ram) begin
							if (be32[3]) ram[cpu_a[17:2]][31:24] <= cpu_do[31:24];
							if (be32[2]) ram[cpu_a[17:2]][23:16] <= cpu_do[23:16];
							if (be32[1]) ram[cpu_a[17:2]][15:8]  <= cpu_do[15:8];
							if (be32[0]) ram[cpu_a[17:2]][7:0]   <= cpu_do[7:0];
						end
					end
				end
			end
		end
	end

	wire dsack_fire = is_valid_cs && !cpu_as_n && mem_ack && !inj_berr_active;
	assign cpu_di       = mem_rdata;
	assign cpu_dsack0_n = !dsack_fire;
	assign cpu_dsack1_n = !dsack_fire;
	assign cpu_berr_n   = !(!cpu_as_n && (is_bad_cpu || ((is_unmapped || inj_berr_active) && berr_delay_ok)));
	assign cpu_avec_n   = !(is_iack && !cpu_as_n);

endmodule
