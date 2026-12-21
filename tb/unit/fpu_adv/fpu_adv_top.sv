`timescale 1ns/1ps

module fpu_adv_top (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// Host 64 KB RAM backdoor (32-bit big-endian words)
	input  wire        ram_wr_en,
	input  wire [13:0] ram_wr_addr,
	input  wire [31:0] ram_wr_data,
	input  wire [13:0] ram_rd_addr,
	output wire [31:0] ram_rd_data,

	// CPU observation
	output wire [31:0] dbg_pc,
	output wire [15:0] dbg_sr,
	output wire  [7:0] dbg_state,
	output wire        dbg_inst
);
	wire [31:0] a;
	wire  [2:0] fc;
	wire  [1:0] siz;
	wire        rw;
	wire        as_n;
	wire        ds_n;
	wire [31:0] d_o;
	wire        d_oe;

	wire        fpu_cs = !as_n && (fc == 3'b111) && (a[19:16] == 4'b0010) && (a[15:13] == 3'b001);
	wire [31:0] fpu_rdata;
	wire        fpu_dsack0_n;
	wire        fpu_dsack1_n;

	reg  [31:0] ram [0:16383];
	assign ram_rd_data = ram[ram_rd_addr];

	// Byte-lane write enables for MC68030 big-endian 32-bit port
	reg [3:0] be;
	always @(*) begin
		be = 4'b0000;
		case (siz)
			2'b01: begin // Byte
				case (a[1:0])
					2'b00: be = 4'b1000;
					2'b01: be = 4'b0100;
					2'b10: be = 4'b0010;
					2'b11: be = 4'b0001;
				endcase
			end
			2'b10: begin // Word
				case (a[1:0])
					2'b00: be = 4'b1100;
					2'b01: be = 4'b0110;
					2'b10: be = 4'b0011;
					2'b11: be = 4'b0001;
				endcase
			end
			2'b11: begin // 3-byte
				case (a[1:0])
					2'b00: be = 4'b1110;
					2'b01: be = 4'b0111;
					2'b10: be = 4'b0011;
					2'b11: be = 4'b0001;
				endcase
			end
			2'b00: begin // Long
				case (a[1:0])
					2'b00: be = 4'b1111;
					2'b01: be = 4'b0111;
					2'b10: be = 4'b0011;
					2'b11: be = 4'b0001;
				endcase
			end
		endcase
	end

	reg         ram_ack;
	reg  [31:0] ram_bus_rdata;

	always @(posedge clk_40) begin
		if (ram_wr_en) begin
			ram[ram_wr_addr] <= ram_wr_data;
		end
		if (reset || as_n || (fc == 3'b111)) begin
			ram_ack <= 1'b0;
		end else if (!ds_n && !ram_ack) begin
			ram_ack <= 1'b1;
			if (rw) begin
				ram_bus_rdata <= ram[a[15:2]];
			end else begin
				if (be[3]) ram[a[15:2]][31:24] <= d_o[31:24];
				if (be[2]) ram[a[15:2]][23:16] <= d_o[23:16];
				if (be[1]) ram[a[15:2]][15:8]  <= d_o[15:8];
				if (be[0]) ram[a[15:2]][7:0]   <= d_o[7:0];
			end
		end
	end

	wire        ram_sel = !as_n && (fc != 3'b111) && ram_ack;
	wire        cpu_space_unmapped = !as_n && (fc == 3'b111) && !fpu_cs;

	wire [31:0] d_i = fpu_cs ? fpu_rdata : (ram_sel ? ram_bus_rdata : 32'h0);
	wire        dsack0_n = fpu_cs ? fpu_dsack0_n : (ram_sel ? 1'b0 : 1'b1);
	wire        dsack1_n = fpu_cs ? fpu_dsack1_n : (ram_sel ? 1'b0 : 1'b1);
	wire        berr_n   = cpu_space_unmapped ? 1'b0 : 1'b1;

`ifdef USE_ORACLE_CPU
	ap030_top #(
		.PCREL_PROGRAM_SPACE(1),
		.FAST_PORT(0),
		.USE_CE(0)
	) u_cpu (
		.clk        (clk_40),
		.ce         (1'b1),
		.a          (a),
		.fc         (fc),
		.siz        (siz),
		.rw         (rw),
		.rmc_n      (),
		.as_n       (as_n),
		.ds_n       (ds_n),
		.dben_n     (),
		.ecs_n      (),
		.ocs_n      (),
		.ciout_n    (),
		.cbreq_n    (),
		.bus_oe     (),
		.d_o        (d_o),
		.d_oe       (d_oe),
		.d_i        (d_i),
		.dsack0_n   (dsack0_n),
		.dsack1_n   (dsack1_n),
		.sterm_n    (1'b1),
		.berr_n     (berr_n),
		.halt_n     (1'b1),
		.avec_n     (1'b1),
		.ciin_n     (1'b1),
		.cback_n    (1'b1),
		.br_n       (1'b1),
		.bg_n       (),
		.bgack_n    (1'b1),
		.ipl_n      (3'b111),
		.ipend_n    (),
		.reset_n_i  (~reset),
		.reset_n_oe (),
		.cdis_n     (1'b1),
		.mmudis_n   (1'b1),
		.refill_n   (),
		.status_n   (),
		.fast_req   (),
		.fast_addr  (),
		.fast_fc    (),
		.fast_rw    (),
		.fast_ci    (),
		.fast_burst (),
		.fast_be    (),
		.fast_wdata (),
		.fast_match (1'b0),
		.fast_ready (1'b0),
		.fast_valid (1'b0),
		.fast_last  (1'b0),
		.fast_word  (2'b00),
		.fast_rdata (32'h0),
		.dbg_pc     (dbg_pc),
		.dbg_sr     (dbg_sr),
		.dbg_state  (dbg_state),
		.dbg_inst   (dbg_inst),
		.dbg_halted (),
		.dbg_vbr    (),
		.dbg_cacr   (),
		.dbg_cache_clear (),
		.snoop_we   (1'b0),
		.snoop_addr (32'h0),
		.nmi_vec_nocache (1'b0),
		.tm_pop     (),
		.tm_md      (),
		.tm_ir      (),
		.tm_q       (),
		.tm_qn      (),
		.tm_scan    (),
		.tm_flush   (),
		.fetch_lazy   (1'b0),
		.fetch_stop_v (1'b0),
		.fetch_stop   (32'h0),
		.fetch_scan_v (1'b0),
		.fetch_scan_to(32'h0)
	);
`else
	assign dbg_state = 8'd0;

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
		.reset_n_oe   (),
		.a            (a),
		.fc           (fc),
		.siz          (siz),
		.rw           (rw),
		.rmc_n        (),
		.as_n         (as_n),
		.ds_n         (ds_n),
		.dben_n       (),
		.ecs_n        (),
		.ocs_n        (),
		.ciout_n      (),
		.cbreq_n      (),
		.bus_oe       (),
		.d_o          (d_o),
		.d_oe         (d_oe),
		.d_i          (d_i),
		.dsack0_n     (dsack0_n),
		.dsack1_n     (dsack1_n),
		.sterm_n      (1'b1),
		.berr_n       (berr_n),
		.halt_n       (1'b1),
		.avec_n       (1'b1),
		.ciin_n       (1'b1),
		.cback_n      (1'b1),
		.br_n         (1'b1),
		.bg_n         (),
		.bgack_n      (1'b1),
		.ipl_n        (3'b111),
		.ipend_n      (),
		.cdis_n       (1'b1),
		.mmudis_n     (1'b1),
		.refill_n     (),
		.status_n     (),
		.snoop_we     (1'b0),
		.snoop_addr   (32'h0),
		.dbg_pc       (dbg_pc),
		.dbg_sr       (dbg_sr),
		.dbg_halted   (),
		.retire_valid (dbg_inst),
		.retire_pc    (),
		.retire_ir    (),
		.retire_sr    (),
		.retire_regs  ()
	);
`endif

	mc68882_top u_fpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (reset),
		.fpu_cs       (fpu_cs),
		.cpu_as_n     (as_n),
		.cpu_ds_n     (ds_n),
		.cpu_rw       (rw),
		.cpu_siz      (siz),
		.cpu_addr     (a[4:0]),
		.cpu_wdata    (d_o),
		.fpu_rdata    (fpu_rdata),
		.fpu_dsack0_n (fpu_dsack0_n),
		.fpu_dsack1_n (fpu_dsack1_n)
	);
endmodule
