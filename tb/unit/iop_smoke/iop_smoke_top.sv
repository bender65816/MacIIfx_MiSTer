// Unit test harness wrapping iifx_iop_344s1021 + iifx_adb_devices.
module iop_smoke_top (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_15m6,
	input  wire        ce_1m9584,

	input  wire        host_cs,
	input  wire        host_as_n,
	input  wire        host_ds_n,
	input  wire        host_rw,
	input  wire  [5:0] host_addr,
	input  wire  [7:0] host_din,
	output wire  [7:0] host_dout,
	output wire        host_dsack0_n,
	output wire        host_berr_n,
	output wire        host_irq,

	output wire        periph_cs,
	output wire        periph_rd,
	output wire        periph_wr,
	output wire  [3:0] periph_addr,
	output wire  [7:0] periph_wdata,
	input  wire  [7:0] periph_rdata,
	input  wire        periph_irq,
	input  wire        periph_dreq1,
	input  wire        periph_dreq2,

	output wire  [7:0] scc_ctl_out,
	input  wire [10:0] ps2_key,
	input  wire [24:0] ps2_mouse,
	output wire        adb_drive_low,
	output wire        adb_bus_high
);

	iifx_iop_344s1021 u_iop (
		.clk_40        (clk_40),
		.reset         (reset),
		.ce_15m6       (ce_15m6),
		.ce_1m9584     (ce_1m9584),
		.host_cs       (host_cs),
		.host_as_n     (host_as_n),
		.host_ds_n     (host_ds_n),
		.host_rw       (host_rw),
		.host_addr     (host_addr),
		.host_din      (host_din),
		.host_dout     (host_dout),
		.host_dsack0_n (host_dsack0_n),
		.host_berr_n   (host_berr_n),
		.host_irq      (host_irq),
		.periph_cs     (periph_cs),
		.periph_rd     (periph_rd),
		.periph_wr     (periph_wr),
		.periph_addr   (periph_addr),
		.periph_wdata  (periph_wdata),
		.periph_rdata  (periph_rdata),
		.periph_irq    (periph_irq),
		.periph_dreq1  (periph_dreq1),
		.periph_dreq2  (periph_dreq2),
		.scc_ctl_out   (scc_ctl_out),
		.gpout0        (adb_drive_low),
		.gpin0         (adb_bus_high),
		.gpin1         (1'b1),
		.crsns1        (1'b0),
		.crsns2        (1'b0)
	);

	iifx_adb_devices u_adb (
		.clk_40             (clk_40),
		.reset              (reset),
		.ce_1m9584          (ce_1m9584),
		.ps2_key            (ps2_key),
		.ps2_mouse          (ps2_mouse),
		.adb_host_drive_low (adb_drive_low),
		.adb_bus_high       (adb_bus_high)
	);

endmodule
