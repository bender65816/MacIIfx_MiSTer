// Unit test wrapper instantiating iifx_clocks, iifx_oss, and iifx_biu30.
module tb_bus_smoke
	import iifx_pkg::*;
(
	input  wire        clk_40,
	input  wire        reset,

	// Clock enables exposed as flat outputs for C++ harness
	output wire        ce_20m,
	output wire        ce_10m,
	output wire        ce_15m6,
	output wire        ce_7m8336,
	output wire        ce_3m9168,
	output wire        ce_1m9584,
	output wire        ce_via_e,
	output wire        ce_3m6864,
	output wire        ce_16m9344,
	output wire        ce_asc_22k25,
	output wire        ce_asc_22k05,
	output wire        ce_asc_44k1,
	output wire        ce_60hz,
	output wire        ce_32k768,
	output wire        ce_1hz,
	output wire        ce_audio_48k,

	// OSS direct stimulus (allows manual ce_15m6/ce_60hz injection when oss_use_ext_ce=1)
	input  wire        oss_use_ext_ce,
	input  wire        oss_ext_ce_15m6,
	input  wire        oss_ext_ce_60hz,
	input  wire [31:0] cpu_addr,
	input  wire  [2:0] cpu_fc,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire [31:0] cpu_wdata,
	input  wire        rpu_present,

	output wire [11:0] io_sel_bits,
	output wire        undecoded_berr,
	output wire  [7:0] oss_dout,
	output wire        oss_dsack0_n,
	output wire        rom_overlay_map0,
	output wire  [2:0] rom_wait_cfg,
	output wire        power_off_req,
	output wire  [2:0] cpu_ipl_n,

	input  wire  [5:0] irq_nubus_slots,
	input  wire        irq_swim_iop,
	input  wire        irq_scc_iop,
	input  wire        irq_asc,
	input  wire        irq_scsi,
	input  wire        irq_via1,
	input  wire        irq_rtc_1hz,
	input  wire        irq_rpu,
	input  wire        irq_pds,
	input  wire        ext_audio_jack,
	input  wire        scc_wr_req_pin,

	// BIU30 ports
	input  wire        cpu_nubus_sel,
	input  wire        cfg_nubus_fast,
	output wire  [1:0] biu_reg_dout,
	output wire        biu_reg_sterm_n,
	output wire [31:0] biu_cpu_rdata,
	output wire        biu_cpu_dsack0_n,
	output wire        biu_cpu_dsack1_n,
	output wire        biu_cpu_berr_n,
	output wire        slot9_req,
	output wire        slot9_we,
	output wire [23:0] slot9_addr,
	output wire  [3:0] slot9_be,
	output wire [31:0] slot9_wdata,
	input  wire [31:0] slot9_rdata,
	input  wire        slot9_ack,
	input  wire        slot9_berr
);
	iifx_ce_t ce;
	iifx_clocks u_clocks (
		.clk_40 (clk_40),
		.reset  (reset),
		.ce     (ce)
	);

	assign ce_20m       = ce.ce_20m;
	assign ce_10m       = ce.ce_10m;
	assign ce_15m6      = ce.ce_15m6;
	assign ce_7m8336    = ce.ce_7m8336;
	assign ce_3m9168    = ce.ce_3m9168;
	assign ce_1m9584    = ce.ce_1m9584;
	assign ce_via_e     = ce.ce_via_e;
	assign ce_3m6864    = ce.ce_3m6864;
	assign ce_16m9344   = ce.ce_16m9344;
	assign ce_asc_22k25 = ce.ce_asc_22k25;
	assign ce_asc_22k05 = ce.ce_asc_22k05;
	assign ce_asc_44k1  = ce.ce_asc_44k1;
	assign ce_60hz      = ce.ce_60hz;
	assign ce_32k768    = ce.ce_32k768;
	assign ce_1hz       = ce.ce_1hz;
	assign ce_audio_48k = ce.ce_audio_48k;

	iifx_io_sel_t io_sel;
	assign io_sel_bits = {
		io_sel.sel_io_berr,
		io_sel.sel_rpu,
		io_sel.sel_fmc,
		io_sel.sel_oss,
		io_sel.sel_biu30,
		io_sel.sel_adbsel,
		io_sel.sel_iop1_swim,
		io_sel.sel_asc,
		io_sel.sel_scsi_dma,
		io_sel.sel_iop0_scc,
		io_sel.sel_clocksel,
		io_sel.sel_via1
	};

	iifx_oss u_oss (
		.clk_40           (clk_40),
		.reset            (reset),
		.ce_20m           (ce.ce_20m),
		.ce_15m6          (oss_use_ext_ce ? oss_ext_ce_15m6 : ce.ce_15m6),
		.ce_60hz          (oss_use_ext_ce ? oss_ext_ce_60hz : ce.ce_60hz),
		.cpu_addr         (cpu_addr),
		.cpu_fc           (cpu_fc),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_rw           (cpu_rw),
		.rpu_present      (rpu_present),
		.io_sel           (io_sel),
		.undecoded_berr   (undecoded_berr),
		.oss_cs           (io_sel.sel_oss),
		.oss_we           (~cpu_rw),
		.oss_addr         (cpu_addr[12:0]),
		.oss_din          (cpu_wdata[31:24]),
		.oss_dout         (oss_dout),
		.oss_dsack0_n     (oss_dsack0_n),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.power_off_req    (power_off_req),
		.irq_nubus_slots  (irq_nubus_slots),
		.irq_swim_iop     (irq_swim_iop),
		.irq_scc_iop      (irq_scc_iop),
		.irq_asc          (irq_asc),
		.irq_scsi         (irq_scsi),
		.irq_via1         (irq_via1),
		.irq_rtc_1hz      (irq_rtc_1hz),
		.irq_rpu          (irq_rpu),
		.irq_pds          (irq_pds),
		.ext_audio_jack   (ext_audio_jack),
		.scc_wr_req_pin   (scc_wr_req_pin),
		.cpu_ipl_n        (cpu_ipl_n)
	);

	iifx_biu30 u_biu30 (
		.clk_40          (clk_40),
		.reset           (reset),
		.ce_10m          (ce.ce_10m),
		.cfg_nubus_fast  (cfg_nubus_fast),
		.reg_cs          (io_sel.sel_biu30),
		.reg_as_n        (cpu_as_n),
		.reg_ds_n        (cpu_ds_n),
		.reg_rw          (cpu_rw),
		.reg_din_d25_24  (cpu_wdata[25:24]),
		.reg_dout_d25_24 (biu_reg_dout),
		.reg_sterm_n     (biu_reg_sterm_n),
		.cpu_nubus_sel   (cpu_nubus_sel),
		.cpu_addr        (cpu_addr),
		.cpu_siz         (cpu_siz),
		.cpu_rw          (cpu_rw),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_wdata       (cpu_wdata),
		.cpu_rdata       (biu_cpu_rdata),
		.cpu_dsack0_n    (biu_cpu_dsack0_n),
		.cpu_dsack1_n    (biu_cpu_dsack1_n),
		.cpu_berr_n      (biu_cpu_berr_n),
		.slot9_req       (slot9_req),
		.slot9_we        (slot9_we),
		.slot9_addr      (slot9_addr),
		.slot9_be        (slot9_be),
		.slot9_wdata     (slot9_wdata),
		.slot9_rdata     (slot9_rdata),
		.slot9_ack       (slot9_ack),
		.slot9_berr      (slot9_berr)
	);
endmodule
