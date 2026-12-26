// MC68881UM/AD Section 8 MC68882 Cycle-Accuracy Harness (MC68030 + MC68882 + 2-BCLK STERM RAM).

module tb_fpu_cycle (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// Backdoor RAM loader / reader (128 KB)
	input  wire        mem_ext_we,
	input  wire [14:0] mem_ext_addr,
	input  wire [31:0] mem_ext_wdata,
	output wire [31:0] mem_ext_rdata,

	// Status, retire trace & FPU idle monitor
	output wire [31:0] dbg_pc,
	output wire        dbg_halted,
	output wire        retire_valid,
	output wire [31:0] retire_pc,
	output wire        fpu_idle,
	output wire [31:0] bclk_now,
	output reg         done_flag,
	output reg  [31:0] done_code
);

	wire [31:0] cpu_a, cpu_do, cpu_di;
	wire  [2:0] cpu_fc;
	wire  [1:0] cpu_siz;
	wire        cpu_rw, cpu_as_n, cpu_ds_n, cpu_ecs_n, cpu_cbreq_n;
	wire        cpu_dsack0_n, cpu_dsack1_n, cpu_sterm_n, cpu_berr_n, cpu_avec_n, cpu_cback_n;
	wire        cpu_ciin_n;

	wire        u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe, u_bg_n, u_ipend_n;
	wire        u_rst_oe, u_refill_n, u_status_n;
	wire [15:0] u_dbg_sr, u_ret_ir, u_ret_sr;
	wire [18*32-1:0] u_ret_regs;

	wire is_cpu_space = (cpu_fc == 3'b111);
	wire is_iack      = is_cpu_space && (cpu_a[19:16] == 4'hF);
	wire fpu_cs       = is_cpu_space && (cpu_a[19:16] == 4'b0010) && (cpu_a[15:13] == 3'b001);
	wire is_bad_cpu   = is_cpu_space && !is_iack && !fpu_cs;

	wire [31:0] fpu_rdata;
	wire        fpu_dsack0_n;
	wire        fpu_dsack1_n;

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
		.retire_valid (retire_valid),
		.retire_pc    (retire_pc),
		.retire_ir    (u_ret_ir),
		.retire_sr    (u_ret_sr),
		.retire_regs  (u_ret_regs)
	);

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

	assign fpu_idle = !u_fpu.apu_busy && !u_fpu.apu_done &&
	                  !u_fpu.u_cir_biu.cmd_valid_q &&
	                  !u_fpu.u_cir_biu.cu_buf_valid_q &&
	                  (u_fpu.u_cir_biu.op_pop_cnt_q == 3'd0) &&
	                  (u_fpu.u_cir_biu.commit_state_q == 3'd0) &&
	                  (u_fpu.u_cir_biu.biu_state_q == 4'd0);

	reg [31:0] ram [0:32767];
	assign mem_ext_rdata = ram[mem_ext_addr];

	wire is_ram       = !is_cpu_space && (cpu_a[31:17] == 15'h0000);
	wire is_bclk_reg  = !is_cpu_space && (cpu_a == 32'h1000_0000);
	wire is_cback_ctl = !is_cpu_space && (cpu_a == 32'h1000_0004);
	wire is_done      = !is_cpu_space && (cpu_a == 32'h00FF_FFF0);
	wire is_io_reg    = is_bclk_reg || is_cback_ctl || is_done;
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

	assign bclk_now = bclk_cnt;

	wire [14:0] ram_idx   = {cpu_a[16:4], (cpu_a[3:2] + burst_off)};
	wire [31:0] rdata_io  = is_bclk_reg ? bclk_cnt : (is_cback_ctl ? {31'd0, cback_en_q} : 32'd0);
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
			bclk_cnt      <= 32'd0;
			cback_en_q    <= 1'b1;
			sterm_wr_done <= 1'b0;
			done_flag     <= 1'b0;
			done_code     <= 32'd0;
		end else begin
			bclk_cnt <= bclk_cnt + 32'd1;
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

	assign cpu_dsack0_n = fpu_cs ? fpu_dsack0_n : 1'b1;
	assign cpu_dsack1_n = fpu_cs ? fpu_dsack1_n : 1'b1;
	assign cpu_sterm_n  = !(is_sterm_cs && !cpu_as_n);
	assign cpu_cback_n  = !(is_ram && !cpu_as_n && cpu_rw && !cpu_cbreq_n && cback_en_q);
	assign cpu_ciin_n   = !is_io_reg;
	assign cpu_di       = fpu_cs ? fpu_rdata : rdata_mux;
	assign cpu_berr_n   = !((is_bad_cpu || is_unmapped) && !cpu_as_n);
	assign cpu_avec_n   = !(is_iack && !cpu_as_n);

	wire _unused_ok = &{1'b0, u_rmc_n, u_dben_n, u_ocs_n, u_ciout_n, u_bus_oe, u_d_oe,
		u_bg_n, u_ipend_n, u_rst_oe, u_refill_n, u_status_n, u_dbg_sr,
		u_ret_ir, u_ret_sr, u_ret_regs, cpu_ecs_n};

endmodule
