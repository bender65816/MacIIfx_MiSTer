// Macintosh IIfx (820-0318-A) top-level logic board interconnect.
module iifx_machine
	import iifx_pkg::*;
(
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               clk_ram_ph,
	input  wire               clk_vid_100,
	input  wire               reset,
	input  wire               cold_reset,

	// Configuration & host sync
	input  wire         [2:0] cfg_ram_size_sel,
	input  wire         [2:0] cfg_monitor_sense,
	input  wire               cfg_rpu_enable,
	input  wire        [32:0] host_timestamp,

	// ROM loader (clk_40 domain: boot0.rom 512 KB System ROM + boot1.rom 16/32 KB 8-24 DeclROM)
	input  wire               ioctl_download,
	input  wire        [15:0] ioctl_index,
	input  wire               ioctl_wr,
	input  wire        [26:0] ioctl_addr,
	input  wire        [15:0] ioctl_dout,
	output wire               ioctl_wait,

	// Input & Serial
	input  wire        [10:0] ps2_key,
	input  wire        [24:0] ps2_mouse,
	input  wire               uart_rxd,
	output wire               uart_txd,
	input  wire               uart_cts,
	output wire               uart_rts,

	// MiSTer hps_io WIDE=1 block interface (Slots 0..1 Floppy, Slots 2..5 SCSI, Slot 6 XPRAM)
	input  wire         [6:0] img_mounted,
	input  wire               img_readonly,
	input  wire        [63:0] img_size,
	output wire        [31:0] sd_lba[7],
	output wire         [5:0] sd_blk_cnt[7],
	output wire         [6:0] sd_rd,
	output wire         [6:0] sd_wr,
	input  wire         [6:0] sd_ack,
	input  wire        [12:0] sd_buff_addr,
	input  wire        [15:0] sd_buff_dout,
	output wire        [15:0] sd_buff_din[7],
	input  wire               sd_buff_wr,

	// Physical MiSTer 128 MB SDRAM
	inout  wire        [15:0] SDRAM_DQ,
	output wire        [12:0] SDRAM_A,
	output wire               SDRAM_DQML,
	output wire               SDRAM_DQMH,
	output wire         [1:0] SDRAM_BA,
	output wire               SDRAM_nCS,
	output wire               SDRAM_nWE,
	output wire               SDRAM_nRAS,
	output wire               SDRAM_nCAS,
	output wire               SDRAM_CKE,
	output wire               SDRAM_CLK,

	// MiSTer HPS DDR3
	output wire               DDRAM_CLK,
	input  wire               DDRAM_BUSY,
	output wire         [7:0] DDRAM_BURSTCNT,
	output wire        [28:0] DDRAM_ADDR,
	input  wire        [63:0] DDRAM_DOUT,
	input  wire               DDRAM_DOUT_READY,
	output wire               DDRAM_RD,
	output wire        [63:0] DDRAM_DIN,
	output wire         [7:0] DDRAM_BE,
	output wire               DDRAM_WE,

	// Video & Audio outputs
	output wire               ce_pixel,
	output wire         [7:0] vga_r,
	output wire         [7:0] vga_g,
	output wire         [7:0] vga_b,
	output wire               vga_hs,
	output wire               vga_vs,
	output wire               vga_de,
	output wire               new_vmode,
	output wire signed [15:0] audio_l,
	output wire signed [15:0] audio_r,
	output wire               power_off_req,
	output wire        [31:0] dbg_pc
);

	iifx_ce_t ce;
	iifx_clocks u_clocks (
		.clk_40 (clk_40),
		.reset  (reset),
		.ce     (ce)
	);

	// Placeholder Wave 0 pass-throughs (wired completely in Wave 2 integration)
	assign ioctl_wait    = 1'b0;
	assign sd_lba[6]     = 32'h0;
	assign sd_blk_cnt[6] = 6'd0;
	assign sd_rd[6]      = 1'b0;
	assign sd_wr[6]      = 1'b0;
	assign sd_buff_din[6]= 16'h0;

	wire [31:0] cpu_a, cpu_do, cpu_di;
	wire  [2:0] cpu_fc, cpu_ipl_n;
	wire  [1:0] cpu_siz;
	wire        cpu_rw, cpu_rmc_n, cpu_as_n, cpu_ds_n, cpu_cbreq_n, cpu_ciout_n;
	wire        cpu_dsack0_n, cpu_dsack1_n, cpu_sterm_n, cpu_berr_n, cpu_halt_n, cpu_avec_n, cpu_cback_n;
	wire        cpu_reset_oe;

	assign cpu_di       = 32'h0;
	assign cpu_dsack0_n = 1'b1;
	assign cpu_dsack1_n = 1'b1;
	assign cpu_sterm_n  = 1'b1;
	assign cpu_berr_n   = 1'b1;
	assign cpu_halt_n   = 1'b1;
	assign cpu_avec_n   = 1'b1;
	assign cpu_cback_n  = 1'b1;

	ap030_top #(
		.PCREL_PROGRAM_SPACE(1),
		.FAST_PORT(0),
		.USE_CE(0)
	) cpu (
		.clk             (clk_40),
		.ce              (1'b1),
		.a               (cpu_a),
		.fc              (cpu_fc),
		.siz             (cpu_siz),
		.rw              (cpu_rw),
		.rmc_n           (cpu_rmc_n),
		.as_n            (cpu_as_n),
		.ds_n            (cpu_ds_n),
		.dben_n          (),
		.ecs_n           (),
		.ocs_n           (),
		.ciout_n         (cpu_ciout_n),
		.cbreq_n         (cpu_cbreq_n),
		.bus_oe          (),
		.d_o             (cpu_do),
		.d_oe            (),
		.d_i             (cpu_di),
		.dsack0_n        (cpu_dsack0_n),
		.dsack1_n        (cpu_dsack1_n),
		.sterm_n         (cpu_sterm_n),
		.berr_n          (cpu_berr_n),
		.halt_n          (cpu_halt_n),
		.avec_n          (cpu_avec_n),
		.ciin_n          (1'b1),
		.cback_n         (cpu_cback_n),
		.br_n            (1'b1),
		.bg_n            (),
		.bgack_n         (1'b1),
		.ipl_n           (cpu_ipl_n),
		.ipend_n         (),
		.reset_n_i       (~reset),
		.reset_n_oe      (cpu_reset_oe),
		.cdis_n          (1'b1),
		.mmudis_n        (1'b1),
		.refill_n        (),
		.status_n        (),
		.fast_req        (),
		.fast_addr       (),
		.fast_fc         (),
		.fast_rw         (),
		.fast_ci         (),
		.fast_burst      (),
		.fast_be         (),
		.fast_wdata      (),
		.fast_match      (1'b0),
		.fast_ready      (1'b0),
		.fast_valid      (1'b0),
		.fast_last       (1'b0),
		.fast_word       (2'b00),
		.fast_rdata      (32'h0),
		.dbg_pc          (dbg_pc),
		.dbg_sr          (),
		.dbg_state       (),
		.dbg_inst        (),
		.tm_pop          (),
		.tm_md           (),
		.tm_ir           (),
		.tm_q            (),
		.tm_qn           (),
		.tm_scan         (),
		.tm_flush        (),
		.fetch_stop_v    (1'b0),
		.fetch_stop      (32'h0),
		.fetch_scan_v    (1'b0),
		.fetch_scan_to   (32'h0),
		.dbg_halted      (),
		.dbg_vbr         (),
		.dbg_cacr        (),
		.dbg_cache_clear (),
		.snoop_we        (1'b0),
		.snoop_addr      (32'h0),
		.nmi_vec_nocache (1'b0),
		.fetch_lazy      (1'b0)
	);

	mc68882_top fpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (reset),
		.fpu_cs       (1'b0),
		.cpu_as_n     (cpu_as_n),
		.cpu_ds_n     (cpu_ds_n),
		.cpu_rw       (cpu_rw),
		.cpu_siz      (cpu_siz),
		.cpu_addr     (cpu_a[4:0]),
		.cpu_wdata    (cpu_do),
		.fpu_rdata    (),
		.fpu_dsack0_n (),
		.fpu_dsack1_n ()
	);

	iifx_io_sel_t io_sel;
	wire rom_overlay_map0;
	wire [2:0] rom_wait_cfg;
	wire slot9_nmrq, iop1_irq, iop0_irq, asc_irq, scsi_irq, via1_irq, rtc_1hz_irq, rpu_irq;

	iifx_oss oss (
		.clk_40           (clk_40),
		.reset            (reset),
		.ce_20m           (ce.ce_20m),
		.ce_15m6          (ce.ce_15m6),
		.ce_60hz          (ce.ce_60hz),
		.cpu_addr         (cpu_a),
		.cpu_fc           (cpu_fc),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_rw           (cpu_rw),
		.rpu_present      (cfg_rpu_enable),
		.io_sel           (io_sel),
		.undecoded_berr   (),
		.oss_cs           (io_sel.sel_oss),
		.oss_we           (~cpu_rw),
		.oss_addr         (cpu_a[12:0]),
		.oss_din          (cpu_do[31:24]),
		.oss_dout         (),
		.oss_dsack0_n     (),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.power_off_req    (power_off_req),
		.irq_nubus_slots  ({5'b00000, slot9_nmrq}),
		.irq_swim_iop     (iop1_irq),
		.irq_scc_iop      (iop0_irq),
		.irq_asc          (asc_irq),
		.irq_scsi         (scsi_irq),
		.irq_via1         (via1_irq),
		.irq_rtc_1hz      (rtc_1hz_irq),
		.irq_rpu          (rpu_irq),
		.irq_pds          (1'b0),
		.ext_audio_jack   (1'b1),
		.scc_wr_req_pin   (1'b0),
		.cpu_ipl_n        (cpu_ipl_n)
	);

	wire slot9_req, slot9_we, slot9_ack, slot9_berr;
	wire [23:0] slot9_addr;
	wire  [3:0] slot9_be;
	wire [31:0] slot9_wdata, slot9_rdata;

	iifx_biu30 biu30 (
		.clk_40          (clk_40),
		.reset           (reset),
		.ce_10m          (ce.ce_10m),
		.reg_cs          (io_sel.sel_biu30),
		.reg_as_n        (cpu_as_n),
		.reg_ds_n        (cpu_ds_n),
		.reg_rw          (cpu_rw),
		.reg_din_d25_24  (cpu_do[25:24]),
		.reg_dout_d25_24 (),
		.reg_sterm_n     (),
		.cpu_nubus_sel   (1'b0),
		.cpu_addr        (cpu_a),
		.cpu_siz         (cpu_siz),
		.cpu_rw          (cpu_rw),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_wdata       (cpu_do),
		.cpu_rdata       (),
		.cpu_dsack0_n    (),
		.cpu_dsack1_n    (),
		.cpu_berr_n      (),
		.slot9_req       (slot9_req),
		.slot9_we        (slot9_we),
		.slot9_addr      (slot9_addr),
		.slot9_be        (slot9_be),
		.slot9_wdata     (slot9_wdata),
		.slot9_rdata     (slot9_rdata),
		.slot9_ack       (slot9_ack),
		.slot9_berr      (slot9_berr)
	);

	wire fmc_parity_en, rpu_rd_stb, rpu_wr_stb;
	wire [26:2] rpu_word_addr;
	wire  [3:0] rpu_be;
	wire sdram_rd_req, sdram_wr_req, sdram_ack, sdram_rvalid;
	wire [26:2] sdram_addr;
	wire  [3:0] sdram_be;
	wire [31:0] sdram_wdata, sdram_rdata;
	wire  [1:0] sdram_rword_idx;
	wire rom_rd_req, rom_rd_valid, rom_rd_beat;
	wire [18:4] rom_line_addr;
	wire [63:0] rom_rd_data;
	wire dma_req, dma_we, dma_ack, dma_berr;
	wire [31:0] dma_addr, dma_wdata, dma_rdata;
	wire  [3:0] dma_be;

	iifx_fmc fmc (
		.clk_80           (clk_80),
		.clk_40           (clk_40),
		.reset            (reset),
		.cfg_ram_size_sel (cfg_ram_size_sel),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.fmc_io_cs        (io_sel.sel_fmc),
		.fmc_io_we        (~cpu_rw),
		.fmc_io_addr      (cpu_a[4:0]),
		.fmc_io_din_d24   (cpu_do[24]),
		.fmc_io_dout_d24  (),
		.fmc_parity_en    (fmc_parity_en),
		.cpu_mem_sel      (1'b0),
		.cpu_addr         (cpu_a),
		.cpu_siz          (cpu_siz),
		.cpu_rw           (cpu_rw),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_cbreq_n      (cpu_cbreq_n),
		.cpu_ciout_n      (cpu_ciout_n),
		.cpu_wdata        (cpu_do),
		.cpu_rdata        (),
		.cpu_sterm_n      (),
		.cpu_cback_n      (),
		.cpu_berr_n       (),
		.cpu_halt_n       (),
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

	iifx_rpu rpu (
		.clk_40        (clk_40),
		.reset         (reset),
		.rpu_enable    (cfg_rpu_enable),
		.fmc_parity_en (fmc_parity_en),
		.io_cs         (io_sel.sel_rpu),
		.io_we         (~cpu_rw),
		.io_addr       (cpu_a[4:0]),
		.io_din_d24    (cpu_do[24]),
		.io_dout_d24   (),
		.mem_rd_stb    (rpu_rd_stb),
		.mem_wr_stb    (rpu_wr_stb),
		.mem_word_addr (rpu_word_addr),
		.mem_be        (rpu_be),
		.rpu_irq       (rpu_irq)
	);

	iifx_sdram sdram (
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
		.ready      ()
	);

	wire vscan_rd_req, vscan_rd_ack, vscan_rd_valid;
	wire [16:0] vscan_word_addr;
	wire  [3:0] vscan_burst_len;
	wire [63:0] vscan_rd_data;
	wire vcpu_req, vcpu_we, vcpu_ack, vcpu_rvalid;
	wire [16:0] vcpu_word_addr;
	wire  [7:0] vcpu_be;
	wire [63:0] vcpu_wdata, vcpu_rdata;
	wire flp_ddr_req, flp_ddr_we, flp_ddr_ack, flp_ddr_rvalid;
	wire [18:0] flp_ddr_word_addr;
	wire  [7:0] flp_ddr_be;
	wire [63:0] flp_ddr_wdata, flp_ddr_rdata;

	iifx_ddram_arb ddram_arb (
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
		.rom_wr_req       (1'b0),
		.rom_wr_word_addr (16'h0),
		.rom_wr_be        (8'h0),
		.rom_wr_data      (64'h0),
		.rom_wr_ack       (),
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
		.flp_req          (flp_ddr_req),
		.flp_we           (flp_ddr_we),
		.flp_word_addr    (flp_ddr_word_addr),
		.flp_be           (flp_ddr_be),
		.flp_wdata        (flp_ddr_wdata),
		.flp_ack          (flp_ddr_ack),
		.flp_rvalid       (flp_ddr_rvalid),
		.flp_rdata        (flp_ddr_rdata)
	);

	wire scc_p_cs, scc_p_rd, scc_p_wr, scc_irq, scc_wreq_a, scc_wreq_b;
	wire [3:0] scc_p_addr;
	wire [7:0] scc_p_wdata, scc_p_rdata, scc_ctl;

	iifx_iop_344s1021 iop0_scc (
		.clk_40        (clk_40),
		.reset         (reset),
		.ce_15m6       (ce.ce_15m6),
		.ce_1m9584     (ce.ce_1m9584),
		.host_cs       (io_sel.sel_iop0_scc),
		.host_as_n     (cpu_as_n),
		.host_ds_n     (cpu_ds_n),
		.host_rw       (cpu_rw),
		.host_addr     (cpu_a[5:0]),
		.host_din      (cpu_do[31:24]),
		.host_dout     (),
		.host_dsack0_n (),
		.host_berr_n   (),
		.host_irq      (iop0_irq),
		.periph_cs     (scc_p_cs),
		.periph_rd     (scc_p_rd),
		.periph_wr     (scc_p_wr),
		.periph_addr   (scc_p_addr),
		.periph_wdata  (scc_p_wdata),
		.periph_rdata  (scc_p_rdata),
		.periph_irq    (scc_irq),
		.periph_dreq1  (scc_wreq_a),
		.periph_dreq2  (scc_wreq_b),
		.scc_ctl_out   (scc_ctl),
		.gpout0        (),
		.gpin0         (1'b1),
		.gpin1         (1'b1),
		.crsns1        (1'b0),
		.crsns2        (1'b0)
	);

	iifx_scc_wrap scc (
		.clk_40       (clk_40),
		.reset        (reset),
		.ce_7m8336    (ce.ce_7m8336),
		.ce_3m9168    (ce.ce_3m9168),
		.ce_3m6864    (ce.ce_3m6864),
		.scc_ctl_in   (scc_ctl),
		.periph_cs    (scc_p_cs),
		.periph_rd    (scc_p_rd),
		.periph_wr    (scc_p_wr),
		.periph_addr  (scc_p_addr),
		.periph_wdata (scc_p_wdata),
		.periph_rdata (scc_p_rdata),
		.scc_irq      (scc_irq),
		.scc_wreq_a   (scc_wreq_a),
		.scc_wreq_b   (scc_wreq_b),
		.uart_rxd     (uart_rxd),
		.uart_txd     (uart_txd),
		.uart_cts     (uart_cts),
		.uart_rts     (uart_rts)
	);

	wire swim_p_cs, swim_p_rd, swim_p_wr, swim_dat1byte, adb_drive_low, adb_bus_high;
	wire [3:0] swim_p_addr;
	wire [7:0] swim_p_wdata, swim_p_rdata;

	iifx_iop_344s1021 iop1_swim (
		.clk_40        (clk_40),
		.reset         (reset),
		.ce_15m6       (ce.ce_15m6),
		.ce_1m9584     (ce.ce_1m9584),
		.host_cs       (io_sel.sel_iop1_swim),
		.host_as_n     (cpu_as_n),
		.host_ds_n     (cpu_ds_n),
		.host_rw       (cpu_rw),
		.host_addr     (cpu_a[5:0]),
		.host_din      (cpu_do[31:24]),
		.host_dout     (),
		.host_dsack0_n (),
		.host_berr_n   (),
		.host_irq      (iop1_irq),
		.periph_cs     (swim_p_cs),
		.periph_rd     (swim_p_rd),
		.periph_wr     (swim_p_wr),
		.periph_addr   (swim_p_addr),
		.periph_wdata  (swim_p_wdata),
		.periph_rdata  (swim_p_rdata),
		.periph_irq    (1'b0),
		.periph_dreq1  (swim_dat1byte),
		.periph_dreq2  (1'b0),
		.scc_ctl_out   (),
		.gpout0        (adb_drive_low),
		.gpin0         (adb_bus_high),
		.gpin1         (1'b1),
		.crsns1        (1'b0),
		.crsns2        (1'b0)
	);

	iifx_adb_devices adb (
		.clk_40             (clk_40),
		.reset              (reset),
		.ce_1m9584          (ce.ce_1m9584),
		.ps2_key            (ps2_key),
		.ps2_mouse          (ps2_mouse),
		.adb_host_drive_low (adb_drive_low),
		.adb_bus_high       (adb_bus_high)
	);

	iifx_floppy_subsys floppy (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.reset             (reset),
		.ce_15m6           (ce.ce_15m6),
		.periph_cs         (swim_p_cs),
		.periph_rd         (swim_p_rd),
		.periph_wr         (swim_p_wr),
		.periph_addr       (swim_p_addr),
		.periph_wdata      (swim_p_wdata),
		.periph_rdata      (swim_p_rdata),
		.swim_dat1byte     (swim_dat1byte),
		.img_mounted       (img_mounted[1:0]),
		.img_readonly      (img_readonly),
		.img_size          (img_size),
		.sd_lba_0          (sd_lba[0]),
		.sd_lba_1          (sd_lba[1]),
		.sd_blk_cnt_0      (sd_blk_cnt[0]),
		.sd_blk_cnt_1      (sd_blk_cnt[1]),
		.sd_rd             (sd_rd[1:0]),
		.sd_wr             (sd_wr[1:0]),
		.sd_ack            (sd_ack[1:0]),
		.sd_buff_addr      (sd_buff_addr),
		.sd_buff_dout      (sd_buff_dout),
		.sd_buff_din_0     (sd_buff_din[0]),
		.sd_buff_din_1     (sd_buff_din[1]),
		.sd_buff_wr        (sd_buff_wr),
		.flp_ddr_req       (flp_ddr_req),
		.flp_ddr_we        (flp_ddr_we),
		.flp_ddr_word_addr (flp_ddr_word_addr),
		.flp_ddr_be        (flp_ddr_be),
		.flp_ddr_wdata     (flp_ddr_wdata),
		.flp_ddr_ack       (flp_ddr_ack),
		.flp_ddr_rvalid    (flp_ddr_rvalid),
		.flp_ddr_rdata     (flp_ddr_rdata)
	);

	wire snd_mute;
	iifx_via1_rtc via1_rtc (
		.clk_40          (clk_40),
		.reset           (reset),
		.cold_reset      (cold_reset),
		.ce_via_e        (ce.ce_via_e),
		.ce_32k768       (ce.ce_32k768),
		.ce_1hz          (ce.ce_1hz),
		.host_timestamp  (host_timestamp),
		.via_cs          (io_sel.sel_via1),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_rw          (cpu_rw),
		.via_rs          (cpu_a[12:9]),
		.via_din         (cpu_do[31:24]),
		.via_dout        (),
		.via_dsack0_n    (),
		.nvram_ext_addr  (8'h00),
		.nvram_ext_we    (1'b0),
		.nvram_ext_wdata (8'h00),
		.nvram_ext_rdata (),
		.nvram_dirty     (),
		.snd_mute        (snd_mute),
		.via1_irq        (via1_irq),
		.rtc_1hz_irq     (rtc_1hz_irq)
	);

	asc_344s0063 asc (
		.clk_40       (clk_40),
		.reset        (reset),
		.ce_asc_22k25 (ce.ce_asc_22k25),
		.ce_asc_22k05 (ce.ce_asc_22k05),
		.ce_asc_44k1  (ce.ce_asc_44k1),
		.ce_audio_48k (ce.ce_audio_48k),
		.snd_mute     (snd_mute),
		.asc_cs       (io_sel.sel_asc),
		.asc_we       (~cpu_rw),
		.asc_addr     (cpu_a[11:0]),
		.asc_din      (cpu_do[31:24]),
		.asc_dout     (),
		.asc_irq      (asc_irq),
		.audio_l      (audio_l),
		.audio_r      (audio_r)
	);

	wire scsi_bus_rst, scsi_bus_sel, scsi_bus_bsy_i, scsi_bus_atn, scsi_bus_ack, scsi_bus_doe;
	wire scsi_bus_bsy_t, scsi_bus_req_t, scsi_bus_msg_t, scsi_bus_cd_t, scsi_bus_io_t;
	wire [7:0] scsi_bus_di, scsi_bus_dt;

	scsi_dma_344s0064 scsi_dma (
		.clk_40        (clk_40),
		.reset         (reset),
		.ce_20m        (ce.ce_20m),
		.ce_10m        (ce.ce_10m),
		.scsi_cs       (io_sel.sel_scsi_dma),
		.cpu_as_n      (cpu_as_n),
		.cpu_ds_n      (cpu_ds_n),
		.cpu_rw        (cpu_rw),
		.cpu_siz       (cpu_siz),
		.cpu_addr      (cpu_a[14:0]),
		.cpu_wdata     (cpu_do),
		.scsi_rdata    (),
		.scsi_dsack0_n (),
		.scsi_dsack1_n (),
		.scsi_berr_n   (),
		.scsi_irq      (scsi_irq),
		.dma_req       (dma_req),
		.dma_we        (dma_we),
		.dma_addr      (dma_addr),
		.dma_be        (dma_be),
		.dma_wdata     (dma_wdata),
		.dma_rdata     (dma_rdata),
		.dma_ack       (dma_ack),
		.dma_berr      (dma_berr),
		.bus_rst       (scsi_bus_rst),
		.bus_sel       (scsi_bus_sel),
		.bus_bsy_i     (scsi_bus_bsy_i),
		.bus_atn       (scsi_bus_atn),
		.bus_ack       (scsi_bus_ack),
		.bus_data_i    (scsi_bus_di),
		.bus_data_oe   (scsi_bus_doe),
		.bus_bsy_t     (scsi_bus_bsy_t),
		.bus_req_t     (scsi_bus_req_t),
		.bus_msg_t     (scsi_bus_msg_t),
		.bus_cd_t      (scsi_bus_cd_t),
		.bus_io_t      (scsi_bus_io_t),
		.bus_data_t    (scsi_bus_dt)
	);

	scsi_targets scsi_devs (
		.clk_40        (clk_40),
		.reset         (reset),
		.bus_rst       (scsi_bus_rst),
		.bus_sel       (scsi_bus_sel),
		.bus_bsy_i     (scsi_bus_bsy_i),
		.bus_atn       (scsi_bus_atn),
		.bus_ack       (scsi_bus_ack),
		.bus_data_i    (scsi_bus_di),
		.bus_data_oe   (scsi_bus_doe),
		.bus_bsy_t     (scsi_bus_bsy_t),
		.bus_req_t     (scsi_bus_req_t),
		.bus_msg_t     (scsi_bus_msg_t),
		.bus_cd_t      (scsi_bus_cd_t),
		.bus_io_t      (scsi_bus_io_t),
		.bus_data_t    (scsi_bus_dt),
		.img_mounted   (img_mounted[5:2]),
		.img_readonly  (img_readonly),
		.img_size      (img_size),
		.sd_lba_0      (sd_lba[2]),
		.sd_lba_1      (sd_lba[3]),
		.sd_lba_2      (sd_lba[4]),
		.sd_lba_3      (sd_lba[5]),
		.sd_blk_cnt_0  (sd_blk_cnt[2]),
		.sd_blk_cnt_1  (sd_blk_cnt[3]),
		.sd_blk_cnt_2  (sd_blk_cnt[4]),
		.sd_blk_cnt_3  (sd_blk_cnt[5]),
		.sd_rd         (sd_rd[5:2]),
		.sd_wr         (sd_wr[5:2]),
		.sd_ack        (sd_ack[5:2]),
		.sd_buff_addr  (sd_buff_addr),
		.sd_buff_dout  (sd_buff_dout),
		.sd_buff_din_0 (sd_buff_din[2]),
		.sd_buff_din_1 (sd_buff_din[3]),
		.sd_buff_din_2 (sd_buff_din[4]),
		.sd_buff_din_3 (sd_buff_din[5]),
		.sd_buff_wr    (sd_buff_wr)
	);

	nubus_jmfb_824 video_824 (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.clk_vid_100       (clk_vid_100),
		.reset             (reset),
		.cfg_monitor_sense (cfg_monitor_sense),
		.declrom_wr        (1'b0),
		.declrom_addr      (14'h0),
		.declrom_wdata     (8'h0),
		.slot_req          (slot9_req),
		.slot_we           (slot9_we),
		.slot_addr         (slot9_addr),
		.slot_be           (slot9_be),
		.slot_wdata        (slot9_wdata),
		.slot_rdata        (slot9_rdata),
		.slot_ack          (slot9_ack),
		.slot_berr         (slot9_berr),
		.slot_nmrq         (slot9_nmrq),
		.vcpu_req          (vcpu_req),
		.vcpu_we           (vcpu_we),
		.vcpu_word_addr    (vcpu_word_addr),
		.vcpu_be           (vcpu_be),
		.vcpu_wdata        (vcpu_wdata),
		.vcpu_ack          (vcpu_ack),
		.vcpu_rvalid       (vcpu_rvalid),
		.vcpu_rdata        (vcpu_rdata),
		.vscan_rd_req      (vscan_rd_req),
		.vscan_word_addr   (vscan_word_addr),
		.vscan_burst_len   (vscan_burst_len),
		.vscan_rd_ack      (vscan_rd_ack),
		.vscan_rd_valid    (vscan_rd_valid),
		.vscan_rd_data     (vscan_rd_data),
		.ce_pixel          (ce_pixel),
		.vga_r             (vga_r),
		.vga_g             (vga_g),
		.vga_b             (vga_b),
		.vga_hs            (vga_hs),
		.vga_vs            (vga_vs),
		.vga_de            (vga_de),
		.new_vmode         (new_vmode)
	);

	wire _unused_ok = &{1'b0, ioctl_download, ioctl_index, ioctl_wr, ioctl_addr,
		ioctl_dout, img_mounted[6], sd_ack[6], cpu_rmc_n, cpu_reset_oe,
		ce.ce_16m9344, io_sel.sel_clocksel, io_sel.sel_adbsel, io_sel.sel_io_berr};

endmodule
