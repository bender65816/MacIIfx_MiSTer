// Top-level wrapper for independent black-box verification of IOP/65C02/ADB RTL.
module tb_iop_adv_top (
	input  wire        clk,
	input  wire        reset,

	// cpu65c02_cmos
	input  wire        cpu_ce,
	input  wire        cpu_irq_n,
	input  wire        cpu_nmi_n,
	output wire [15:0] cpu_addr,
	output wire        cpu_we,
	output wire  [7:0] cpu_dout,
	input  wire  [7:0] cpu_din,
	output wire        cpu_sync,

	// iifx_iop_344s1021
	input  wire        iop_ce_15m6,
	input  wire        iop_ce_1m9584,
	input  wire        iop_host_cs,
	input  wire        iop_host_as_n,
	input  wire        iop_host_ds_n,
	input  wire        iop_host_rw,
	input  wire  [5:0] iop_host_addr,
	input  wire  [7:0] iop_host_din,
	output wire  [7:0] iop_host_dout,
	output wire        iop_host_dsack0_n,
	output wire        iop_host_berr_n,
	output wire        iop_host_irq,
	output wire        iop_periph_cs,
	output wire        iop_periph_rd,
	output wire        iop_periph_wr,
	output wire  [3:0] iop_periph_addr,
	output wire  [7:0] iop_periph_wdata,
	input  wire  [7:0] iop_periph_rdata,
	input  wire        iop_periph_irq,
	input  wire        iop_periph_dreq1,
	input  wire        iop_periph_dreq2,
	output wire  [7:0] iop_scc_ctl_out,
	output wire        iop_gpout0,
	input  wire        iop_gpin0,
	input  wire        iop_gpin1,
	input  wire        iop_crsns1,
	input  wire        iop_crsns2,

	// iifx_adb_devices
	input  wire        adb_ce_1m9584,
	input  wire  [1:0] adb_mouse_div,
	input  wire [10:0] adb_ps2_key,
	input  wire [24:0] adb_ps2_mouse,
	input  wire        adb_host_drive_low,
	output wire        adb_bus_high
);

	cpu65c02_cmos u_cpu (
		.clk   (clk),
		.reset (reset),
		.ce    (cpu_ce),
		.irq_n (cpu_irq_n),
		.nmi_n (cpu_nmi_n),
		.addr  (cpu_addr),
		.we    (cpu_we),
		.dout  (cpu_dout),
		.din   (cpu_din),
		.sync  (cpu_sync)
	);

	iifx_iop_344s1021 u_iop (
		.clk_40        (clk),
		.reset         (reset),
		.ce_15m6       (iop_ce_15m6),
		.ce_1m9584     (iop_ce_1m9584),
		.host_cs       (iop_host_cs),
		.host_as_n     (iop_host_as_n),
		.host_ds_n     (iop_host_ds_n),
		.host_rw       (iop_host_rw),
		.host_addr     (iop_host_addr),
		.host_din      (iop_host_din),
		.host_dout     (iop_host_dout),
		.host_dsack0_n (iop_host_dsack0_n),
		.host_berr_n   (iop_host_berr_n),
		.host_irq      (iop_host_irq),
		.periph_cs     (iop_periph_cs),
		.periph_rd     (iop_periph_rd),
		.periph_wr     (iop_periph_wr),
		.periph_addr   (iop_periph_addr),
		.periph_wdata  (iop_periph_wdata),
		.periph_rdata  (iop_periph_rdata),
		.periph_irq    (iop_periph_irq),
		.periph_dreq1  (iop_periph_dreq1),
		.periph_dreq2  (iop_periph_dreq2),
		.scc_ctl_out   (iop_scc_ctl_out),
		.gpout0        (iop_gpout0),
		.gpin0         (iop_gpin0),
		.gpin1         (iop_gpin1),
		.crsns1        (iop_crsns1),
		.crsns2        (iop_crsns2)
	);

	iifx_adb_devices u_adb (
		.clk_40             (clk),
		.reset              (reset),
		.ce_1m9584          (adb_ce_1m9584),
		.cfg_mouse_div      (adb_mouse_div),
		.ps2_key            (adb_ps2_key),
		.ps2_mouse          (adb_ps2_mouse),
		.adb_host_drive_low (adb_host_drive_low),
		.adb_bus_high       (adb_bus_high)
	);

endmodule
