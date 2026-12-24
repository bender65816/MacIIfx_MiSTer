// Unit smoke harness integrating a minimal MC68030 synchronous bus BFM,
// iifx_fmc, iifx_rpu, iifx_sdram (dual-rank 128 MB SDRAM model), and iifx_ddram_arb.
module tb_mem_smoke
	import iifx_pkg::*;
(
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        clk_ram_ph,
	input  wire        reset,
	input  wire        cold_reset,

	// Configuration
	input  wire  [2:0] cfg_ram_size_sel,
	input  wire        rom_overlay_map0,
	input  wire  [2:0] rom_wait_cfg,
	input  wire        rpu_enable,

	// FMC I/O port ($50F1_C000)
	input  wire        fmc_io_cs,
	input  wire        fmc_io_we,
	input  wire  [4:0] fmc_io_addr,
	input  wire        fmc_io_din_d24,
	output wire        fmc_io_dout_d24,
	output wire        fmc_parity_en,

	// RPU I/O port ($50F1_E000)
	input  wire        rpu_io_cs,
	input  wire        rpu_io_we,
	input  wire  [4:0] rpu_io_addr,
	input  wire        rpu_io_din_d24,
	output wire        rpu_io_dout_d24,
	output wire        rpu_irq,

	// MC68030 synchronous bus BFM stimulus
	input  wire        cpu_req,
	input  wire [31:0] cpu_req_addr,
	input  wire  [2:0] cpu_req_nbytes,
	input  wire  [2:0] cpu_req_total,
	input  wire        cpu_req_rw,
	input  wire        cpu_req_ciout,
	input  wire        cpu_req_cbreq,
	input  wire        cpu_req_cache,
	input  wire [31:0] cpu_req_wdata,
	output wire        cpu_req_ack,
	output wire        cpu_busy,
	output wire        cpu_done,
	output wire [31:0] cpu_rd_data,
	output wire        cpu_res_berr,
	output wire        cpu_fill_stb,
	output wire [31:2] cpu_fill_addr,
	output wire [31:0] cpu_fill_data,

	// Observed MC68030 fast-bus pins for cycle-exact timing checks
	output wire        obs_as_n,
	output wire        obs_sterm_n,
	output wire        obs_cback_n,
	output wire        obs_berr_n,
	output wire        obs_halt_n,

	// SCSI Bus-Master DMA stimulus
	input  wire        dma_req,
	input  wire        dma_we,
	input  wire [31:0] dma_addr,
	input  wire  [3:0] dma_be,
	input  wire [31:0] dma_wdata,
	output wire [31:0] dma_rdata,
	output wire        dma_ack,
	output wire        dma_berr,

	// HPS DDR3 Avalon-MM slave responder pins (driven from C++)
	output wire        DDRAM_CLK,
	input  wire        DDRAM_BUSY,
	output wire  [7:0] DDRAM_BURSTCNT,
	output wire [28:0] DDRAM_ADDR,
	input  wire [63:0] DDRAM_DOUT,
	input  wire        DDRAM_DOUT_READY,
	output wire        DDRAM_RD,
	output wire [63:0] DDRAM_DIN,
	output wire  [7:0] DDRAM_BE,
	output wire        DDRAM_WE,

	// Additional DDR3 arbiter ports for 4-port concurrency test
	input  wire        vscan_rd_req,
	input  wire [16:0] vscan_word_addr,
	input  wire  [3:0] vscan_burst_len,
	output wire        vscan_rd_ack,
	output wire        vscan_rd_valid,
	output wire [63:0] vscan_rd_data,

	input  wire        rom_wr_req,
	input  wire [15:0] rom_wr_word_addr,
	input  wire  [7:0] rom_wr_be,
	input  wire [63:0] rom_wr_data,
	output wire        rom_wr_ack,

	input  wire        vcpu_req,
	input  wire        vcpu_we,
	input  wire [16:0] vcpu_word_addr,
	input  wire  [7:0] vcpu_be,
	input  wire [63:0] vcpu_wdata,
	output wire        vcpu_ack,
	output wire        vcpu_rvalid,
	output wire [63:0] vcpu_rdata,

	input  wire        flp_req,
	input  wire        flp_we,
	input  wire [18:0] flp_word_addr,
	input  wire  [7:0] flp_be,
	input  wire [63:0] flp_wdata,
	output wire        flp_ack,
	output wire        flp_rvalid,
	output wire [63:0] flp_rdata,

	// SDRAM status & protocol verification outputs
	output wire        sdram_ready,
	output wire [31:0] sdram_proto_errors
);

	// MC68030 synchronous bus BFM signals
	logic [31:0] cpu_a;
	logic  [2:0] cpu_fc;
	logic  [1:0] cpu_siz;
	logic        cpu_rw;
	logic        cpu_as_n;
	logic        cpu_ds_n;
	logic        cpu_cbreq_n;
	logic        cpu_ciout_n;
	logic [31:0] cpu_wdata;
	wire  [31:0] cpu_rdata;
	wire         cpu_sterm_n;
	wire         cpu_cback_n;
	wire         cpu_berr_n;
	wire         cpu_halt_n;

	wire cpu_mem_sel = !reset && (cpu_fc != 3'b111) &&
	                   ((cpu_a[31:30] == 2'b00) || (cpu_a[31:28] == 4'h4));

	assign obs_as_n    = cpu_as_n;
	assign obs_sterm_n = cpu_sterm_n;
	assign obs_cback_n = cpu_cback_n;
	assign obs_berr_n  = cpu_berr_n;
	assign obs_halt_n  = cpu_halt_n;

	// Clean-sheet MC68030 synchronous bus master BFM (/STERM + /CBACK + /BERR+/HALT retry)
	typedef enum logic [1:0] {
		BFM_IDLE      = 2'd0,
		BFM_WAIT      = 2'd1,
		BFM_RETRY     = 2'd2,
		BFM_DONE_HOLD = 2'd3
	} bfm_state_t;

	bfm_state_t  bfm_state;
	logic [31:0] lat_addr, lat_wdata, rdata_q, bfm_rd_data;
	logic  [2:0] lat_nbytes;
	logic        lat_rw, lat_ciout, lat_cbreq;
	logic  [1:0] burst_beat;
	logic        bfm_busy_q, bfm_done_q, bfm_berr_q, bfm_fill_stb_q;
	logic [31:2] bfm_fill_addr_q;
	logic [31:0] bfm_fill_data_q;
	logic        as_n_neg_q, ds_n_neg_q;

	assign cpu_req_ack   = (bfm_state == BFM_IDLE) && cpu_req;
	assign cpu_busy      = bfm_busy_q;
	assign cpu_done      = bfm_done_q;
	assign cpu_rd_data   = bfm_rd_data;
	assign cpu_res_berr  = bfm_berr_q;
	assign cpu_fill_stb  = bfm_fill_stb_q;
	assign cpu_fill_addr = bfm_fill_addr_q;
	assign cpu_fill_data = bfm_fill_data_q;

	// Extract big-endian MC68030 read operand to right-aligned C++ result
	always_comb begin
		case (lat_nbytes)
			3'd1: begin
				case (lat_addr[1:0])
					2'd0: bfm_rd_data = {24'd0, rdata_q[31:24]};
					2'd1: bfm_rd_data = {24'd0, rdata_q[23:16]};
					2'd2: bfm_rd_data = {24'd0, rdata_q[15:8]};
					2'd3: bfm_rd_data = {24'd0, rdata_q[7:0]};
				endcase
			end
			3'd2: begin
				case (lat_addr[1:0])
					2'd0:    bfm_rd_data = {16'd0, rdata_q[31:16]};
					2'd1:    bfm_rd_data = {16'd0, rdata_q[23:8]};
					default: bfm_rd_data = {16'd0, rdata_q[15:0]};
				endcase
			end
			default: bfm_rd_data = rdata_q;
		endcase
	end

	assign cpu_as_n = as_n_neg_q;
	assign cpu_ds_n = ds_n_neg_q;

	always @(posedge clk_40) begin
		if (reset) begin
			bfm_state       <= BFM_IDLE;
			lat_addr        <= 32'd0;
			lat_wdata       <= 32'd0;
			rdata_q         <= 32'd0;
			lat_nbytes      <= 3'd4;
			lat_rw          <= 1'b1;
			lat_ciout       <= 1'b0;
			lat_cbreq       <= 1'b0;
			burst_beat      <= 2'd0;
			bfm_busy_q      <= 1'b0;
			bfm_done_q      <= 1'b0;
			bfm_berr_q      <= 1'b0;
			bfm_fill_stb_q  <= 1'b0;
			bfm_fill_addr_q <= 30'd0;
			bfm_fill_data_q <= 32'd0;
			cpu_a           <= 32'd0;
			cpu_fc          <= 3'd5;
			cpu_siz         <= 2'd0;
			cpu_rw          <= 1'b1;
			cpu_ciout_n     <= 1'b1;
			cpu_cbreq_n     <= 1'b1;
			cpu_wdata       <= 32'd0;
		end else begin
			bfm_done_q     <= 1'b0;
			bfm_fill_stb_q <= 1'b0;

			case (bfm_state)
				BFM_IDLE: begin
					bfm_berr_q <= 1'b0;
					if (cpu_req) begin
						lat_addr    <= cpu_req_addr;
						lat_nbytes  <= cpu_req_nbytes;
						lat_rw      <= cpu_req_rw;
						lat_ciout   <= cpu_req_ciout;
						lat_cbreq   <= cpu_req_cbreq;
						lat_wdata   <= cpu_req_wdata;
						burst_beat  <= 2'd0;
						bfm_busy_q  <= 1'b1;

						cpu_a       <= cpu_req_addr;
						cpu_fc      <= 3'd5;
						cpu_siz     <= cpu_req_nbytes[1:0];
						cpu_rw      <= cpu_req_rw;
						cpu_ciout_n <= ~cpu_req_ciout;
						cpu_cbreq_n <= ~(cpu_req_rw && cpu_req_cbreq && !cpu_req_ciout);
						cpu_wdata   <= (cpu_req_nbytes == 3'd1) ? {4{cpu_req_wdata[7:0]}} :
						               (cpu_req_nbytes == 3'd2) ? {2{cpu_req_wdata[15:0]}} :
						                                          cpu_req_wdata;
						bfm_state   <= BFM_WAIT;
					end
				end

				BFM_WAIT: begin
					if (!cpu_as_n) begin
						if (!cpu_berr_n && !cpu_halt_n) begin
							// /BERR + /HALT retry: release bus, wait for both to negate, re-issue
							bfm_state <= BFM_RETRY;
						end else if (!cpu_berr_n) begin
							bfm_berr_q <= 1'b1;
							bfm_state  <= BFM_DONE_HOLD;
						end else if (!cpu_sterm_n) begin
							if (burst_beat == 2'd0) begin
								rdata_q <= cpu_rdata;
							end
							if (lat_rw && lat_cbreq && !lat_ciout && !cpu_cback_n) begin
								// Burst beat 0..2 with /CBACK asserted
								bfm_fill_stb_q  <= 1'b1;
								bfm_fill_addr_q <= {lat_addr[31:4], lat_addr[3:2] + burst_beat};
								bfm_fill_data_q <= cpu_rdata;
								burst_beat      <= burst_beat + 2'd1;
								if (burst_beat == 2'd2) begin
									cpu_cbreq_n <= 1'b1;
								end
							end else if (lat_rw && lat_cbreq && !lat_ciout && (burst_beat != 2'd0)) begin
								// Final burst beat (beat 3)
								bfm_fill_stb_q  <= 1'b1;
								bfm_fill_addr_q <= {lat_addr[31:4], lat_addr[3:2] + burst_beat};
								bfm_fill_data_q <= cpu_rdata;
								bfm_state       <= BFM_DONE_HOLD;
							end else begin
								bfm_state <= BFM_DONE_HOLD;
							end
						end
					end
				end

				BFM_DONE_HOLD: begin
					bfm_done_q <= 1'b1;
					bfm_busy_q <= 1'b0;
					bfm_state  <= BFM_IDLE;
				end

				BFM_RETRY: begin
					if (cpu_berr_n && cpu_halt_n) begin
						burst_beat  <= 2'd0;
						cpu_a       <= lat_addr;
						cpu_fc      <= 3'd5;
						cpu_siz     <= lat_nbytes[1:0];
						cpu_rw      <= lat_rw;
						cpu_ciout_n <= ~lat_ciout;
						cpu_cbreq_n <= ~(lat_rw && lat_cbreq && !lat_ciout);
						bfm_state   <= BFM_WAIT;
					end
				end
			endcase
		end
	end

	always @(negedge clk_40) begin
		if (reset) begin
			as_n_neg_q <= 1'b1;
			ds_n_neg_q <= 1'b1;
		end else if (bfm_state == BFM_WAIT) begin
			as_n_neg_q <= 1'b0;
			ds_n_neg_q <= 1'b0;
		end else begin
			as_n_neg_q <= 1'b1;
			ds_n_neg_q <= 1'b1;
		end
	end

	// FMC <-> RPU / SDRAM / DDR3 wires
	wire        rpu_rd_stb;
	wire        rpu_wr_stb;
	wire [26:2] rpu_word_addr;
	wire  [3:0] rpu_be;

	wire        sdram_rd_req;
	wire        sdram_wr_req;
	wire [26:2] sdram_addr;
	wire  [3:0] sdram_be;
	wire [31:0] sdram_wdata;
	wire        sdram_ack;
	wire        sdram_rvalid;
	wire  [1:0] sdram_rword_idx;
	wire [31:0] sdram_rdata;

	wire        rom_rd_req;
	wire [18:4] rom_line_addr;
	wire        rom_rd_valid;
	wire        rom_rd_beat;
	wire [63:0] rom_rd_data;

	iifx_fmc u_fmc (
		.clk_80           (clk_80),
		.clk_40           (clk_40),
		.reset            (reset),
		.cfg_ram_size_sel (cfg_ram_size_sel),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.fmc_io_cs        (fmc_io_cs),
		.fmc_io_we        (fmc_io_we),
		.fmc_io_addr      (fmc_io_addr),
		.fmc_io_din_d24   (fmc_io_din_d24),
		.fmc_io_dout_d24  (fmc_io_dout_d24),
		.fmc_parity_en    (fmc_parity_en),
		.cpu_mem_sel      (cpu_mem_sel),
		.cpu_addr         (cpu_a),
		.cpu_siz          (cpu_siz),
		.cpu_rw           (cpu_rw),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_cbreq_n      (cpu_cbreq_n),
		.cpu_ciout_n      (cpu_ciout_n),
		.cpu_wdata        (cpu_wdata),
		.cpu_rdata        (cpu_rdata),
		.cpu_sterm_n      (cpu_sterm_n),
		.cpu_cback_n      (cpu_cback_n),
		.cpu_berr_n       (cpu_berr_n),
		.cpu_halt_n       (cpu_halt_n),
		.dma_req          (dma_req),
		.dma_we           (dma_we),
		.dma_addr         (dma_addr),
		.dma_be           (dma_be),
		.dma_wdata        (dma_wdata),
		.dma_rdata        (dma_rdata),
		.dma_ack          (dma_ack),
		.dma_berr         (dma_berr),
		.rpu_rd_stb       (rpu_rd_stb),
		.rpu_wr_stb       (rpu_wr_stb),
		.rpu_word_addr    (rpu_word_addr),
		.rpu_be           (rpu_be),
		.sdram_rd_req     (sdram_rd_req),
		.sdram_wr_req     (sdram_wr_req),
		.sdram_addr       (sdram_addr),
		.sdram_be         (sdram_be),
		.sdram_wdata      (sdram_wdata),
		.sdram_ack        (sdram_ack),
		.sdram_rvalid     (sdram_rvalid),
		.sdram_rword_idx  (sdram_rword_idx),
		.sdram_rdata      (sdram_rdata),
		.rom_rd_req       (rom_rd_req),
		.rom_line_addr    (rom_line_addr),
		.rom_rd_valid     (rom_rd_valid),
		.rom_rd_beat      (rom_rd_beat),
		.rom_rd_data      (rom_rd_data)
	);

	iifx_rpu u_rpu (
		.clk_40        (clk_80),
		.reset         (reset),
		.rpu_enable    (rpu_enable),
		.fmc_parity_en (fmc_parity_en),
		.io_cs         (rpu_io_cs),
		.io_we         (rpu_io_we),
		.io_addr       (rpu_io_addr),
		.io_din_d24    (rpu_io_din_d24),
		.io_dout_d24   (rpu_io_dout_d24),
		.mem_rd_stb    (rpu_rd_stb),
		.mem_wr_stb    (rpu_wr_stb),
		.mem_word_addr (rpu_word_addr),
		.mem_be        (rpu_be),
		.rpu_irq       (rpu_irq)
	);

	// Physical MiSTer dual-rank 128 MB SDRAM bus
	tri  [15:0] SDRAM_DQ;
	wire [12:0] SDRAM_A;
	wire        SDRAM_DQML;
	wire        SDRAM_DQMH;
	wire  [1:0] SDRAM_BA;
	wire        SDRAM_nCS;
	wire        SDRAM_nWE;
	wire        SDRAM_nRAS;
	wire        SDRAM_nCAS;
	wire        SDRAM_CKE;
	wire        SDRAM_CLK;

	iifx_sdram u_sdram (
		.clk_80     (clk_80),
		.clk_ram_ph (clk_ram_ph),
		.init       (cold_reset),
		.SDRAM_DQ   (SDRAM_DQ),
		.SDRAM_A    (SDRAM_A),
		.SDRAM_DQML (SDRAM_DQML),
		.SDRAM_DQMH (SDRAM_DQMH),
		.SDRAM_BA   (SDRAM_BA),
		.SDRAM_nCS  (SDRAM_nCS),
		.SDRAM_nWE  (SDRAM_nWE),
		.SDRAM_nRAS (SDRAM_nRAS),
		.SDRAM_nCAS (SDRAM_nCAS),
		.SDRAM_CKE  (SDRAM_CKE),
		.SDRAM_CLK  (SDRAM_CLK),
		.rd_req     (sdram_rd_req),
		.wr_req     (sdram_wr_req),
		.addr       (sdram_addr),
		.be         (sdram_be),
		.wdata      (sdram_wdata),
		.ack        (sdram_ack),
		.rvalid     (sdram_rvalid),
		.rword_idx  (sdram_rword_idx),
		.rdata      (sdram_rdata),
		.ready      (sdram_ready)
	);

	wire [15:0] r0_dq_out, r1_dq_out;
	wire        r0_dq_oe,  r1_dq_oe;
	wire [31:0] r0_errs,   r1_errs;

	assign SDRAM_DQ = r0_dq_oe ? r0_dq_out : 16'hZZZZ;
	assign SDRAM_DQ = r1_dq_oe ? r1_dq_out : 16'hZZZZ;
	assign sdram_proto_errors = r0_errs + r1_errs + ((r0_dq_oe && r1_dq_oe) ? 32'd1 : 32'd0);

	sdram_rank_model u_rank0 (
		.clk          (SDRAM_CLK),
		.cke          (SDRAM_CKE),
		.nCS          (SDRAM_nCS),
		.nRAS         (SDRAM_nRAS),
		.nCAS         (SDRAM_nCAS),
		.nWE          (SDRAM_nWE),
		.ba           (SDRAM_BA),
		.a            (SDRAM_A),
		.dqmh         (SDRAM_DQMH),
		.dqml         (SDRAM_DQML),
		.dq_in        (SDRAM_DQ),
		.dq_out       (r0_dq_out),
		.dq_oe        (r0_dq_oe),
		.proto_errors (r0_errs)
	);

	sdram_rank_model u_rank1 (
		.clk          (SDRAM_CLK),
		.cke          (SDRAM_CKE),
		.nCS          (~SDRAM_nCS),
		.nRAS         (SDRAM_nRAS),
		.nCAS         (SDRAM_nCAS),
		.nWE          (SDRAM_nWE),
		.ba           (SDRAM_BA),
		.a            (SDRAM_A),
		.dqmh         (SDRAM_DQMH),
		.dqml         (SDRAM_DQML),
		.dq_in        (SDRAM_DQ),
		.dq_out       (r1_dq_out),
		.dq_oe        (r1_dq_oe),
		.proto_errors (r1_errs)
	);

	iifx_ddram_arb u_ddram_arb (
		.clk_80           (clk_80),
		.reset            (reset),
		.DDRAM_CLK        (DDRAM_CLK),
		.DDRAM_BUSY       (DDRAM_BUSY),
		.DDRAM_BURSTCNT   (DDRAM_BURSTCNT),
		.DDRAM_ADDR       (DDRAM_ADDR),
		.DDRAM_DOUT       (DDRAM_DOUT),
		.DDRAM_DOUT_READY (DDRAM_DOUT_READY),
		.DDRAM_RD         (DDRAM_RD),
		.DDRAM_DIN        (DDRAM_DIN),
		.DDRAM_BE         (DDRAM_BE),
		.DDRAM_WE         (DDRAM_WE),
		.vscan_rd_req     (vscan_rd_req),
		.vscan_word_addr  (vscan_word_addr),
		.vscan_burst_len  (vscan_burst_len),
		.vscan_rd_ack     (vscan_rd_ack),
		.vscan_rd_valid   (vscan_rd_valid),
		.vscan_rd_data    (vscan_rd_data),
		.rom_wr_req       (rom_wr_req),
		.rom_wr_word_addr (rom_wr_word_addr),
		.rom_wr_be        (rom_wr_be),
		.rom_wr_data      (rom_wr_data),
		.rom_wr_ack       (rom_wr_ack),
		.rom_rd_req       (rom_rd_req),
		.rom_line_addr    (rom_line_addr),
		.rom_rd_valid     (rom_rd_valid),
		.rom_rd_beat      (rom_rd_beat),
		.rom_rd_data      (rom_rd_data),
		.vcpu_req         (vcpu_req),
		.vcpu_we          (vcpu_we),
		.vcpu_word_addr   (vcpu_word_addr),
		.vcpu_be          (vcpu_be),
		.vcpu_wdata       (vcpu_wdata),
		.vcpu_ack         (vcpu_ack),
		.vcpu_rvalid      (vcpu_rvalid),
		.vcpu_rdata       (vcpu_rdata),
		.flp_req          (flp_req),
		.flp_we           (flp_we),
		.flp_word_addr    (flp_word_addr),
		.flp_be           (flp_be),
		.flp_wdata        (flp_wdata),
		.flp_ack          (flp_ack),
		.flp_rvalid       (flp_rvalid),
		.flp_rdata        (flp_rdata)
	);

	wire _unused_ok = &{1'b0, cpu_req_total, cpu_req_cache, lat_wdata, cpu_ds_n};
endmodule
