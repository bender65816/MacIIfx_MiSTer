// Unit smoke harness integrating ap030_bus, iifx_fmc, iifx_rpu, iifx_sdram
// (with dual-rank 128 MB SDRAM model), and iifx_ddram_arb.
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

	// AP68030 bus transfer stimulus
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

	// AP68030 bus controller pins
	wire [31:0] cpu_a;
	wire  [2:0] cpu_fc;
	wire  [1:0] cpu_siz;
	wire        cpu_rw;
	wire        cpu_as_n;
	wire        cpu_ds_n;
	wire        cpu_cbreq_n;
	wire        cpu_ciout_n;
	wire [31:0] cpu_wdata;
	wire [31:0] cpu_rdata;
	wire        cpu_sterm_n;
	wire        cpu_cback_n;
	wire        cpu_berr_n;
	wire        cpu_halt_n;

	wire        u_res_avec, u_res_ciin, u_bus_idle, u_rmc_n, u_dben_n;
	wire        u_ecs_n, u_ocs_n, u_bus_oe, u_d_oe, u_bg_n, u_bus_granted;

	wire cpu_mem_sel = !reset && (cpu_fc != 3'b111) &&
	                   ((cpu_a[31:30] == 2'b00) || (cpu_a[31:28] == 4'h4));

	assign obs_as_n    = cpu_as_n;
	assign obs_sterm_n = cpu_sterm_n;
	assign obs_cback_n = cpu_cback_n;
	assign obs_berr_n  = cpu_berr_n;
	assign obs_halt_n  = cpu_halt_n;

	ap030_bus u_bus (
		.clk          (clk_40),
		.ce           (1'b1),
		.ce_f         (1'b1),
		.rst          (reset),
		.req          (cpu_req),
		.req_kind     (2'd0),
		.req_addr     (cpu_req_addr),
		.req_nbytes   (cpu_req_nbytes),
		.req_total    (cpu_req_total),
		.req_rw       (cpu_req_rw),
		.req_fc       (3'd5),
		.req_rmc      (1'b0),
		.req_rmc_last (1'b0),
		.req_ciout    (cpu_req_ciout),
		.req_cbreq    (cpu_req_cbreq),
		.req_ocs      (1'b1),
		.req_cache    (cpu_req_cache),
		.req_wdata    (cpu_req_wdata),
		.req_ack      (cpu_req_ack),
		.busy         (cpu_busy),
		.done         (cpu_done),
		.rd_data      (cpu_rd_data),
		.res_berr     (cpu_res_berr),
		.res_avec     (u_res_avec),
		.res_ciin     (u_res_ciin),
		.fill_stb     (cpu_fill_stb),
		.fill_addr    (cpu_fill_addr),
		.fill_data    (cpu_fill_data),
		.rmc_hold     (1'b0),
		.halted       (1'b0),
		.bus_idle     (u_bus_idle),
		.a_o          (cpu_a),
		.fc_o         (cpu_fc),
		.siz_o        (cpu_siz),
		.rw_o         (cpu_rw),
		.rmc_n_o      (u_rmc_n),
		.as_n_o       (cpu_as_n),
		.ds_n_o       (cpu_ds_n),
		.dben_n_o     (u_dben_n),
		.ecs_n_o      (u_ecs_n),
		.ocs_n_o      (u_ocs_n),
		.ciout_n_o    (cpu_ciout_n),
		.cbreq_n_o    (cpu_cbreq_n),
		.bus_oe       (u_bus_oe),
		.d_o          (cpu_wdata),
		.d_oe         (u_d_oe),
		.d_i          (cpu_rdata),
		.dsack0_n     (1'b1),
		.dsack1_n     (1'b1),
		.sterm_n      (cpu_sterm_n),
		.berr_n       (cpu_berr_n),
		.halt_n       (cpu_halt_n),
		.avec_n       (1'b1),
		.ciin_n       (1'b1),
		.cback_n      (cpu_cback_n),
		.br_n         (1'b1),
		.bgack_n      (1'b1),
		.bg_n_o       (u_bg_n),
		.bus_granted  (u_bus_granted)
	);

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
		.clk_40        (clk_40),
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

	wire _unused_ok = &{1'b0, u_res_avec, u_res_ciin, u_bus_idle, u_rmc_n, u_dben_n,
		u_ecs_n, u_ocs_n, u_bus_oe, u_d_oe, u_bg_n, u_bus_granted};
endmodule
