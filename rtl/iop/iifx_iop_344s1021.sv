// Apple IOP (344S1021-A / 343S0099) I/O Processor (65C02 + 32 KB dual-port M10K SRAM + 2-ch DMA).
module iifx_iop_344s1021 (
	input  wire       clk_40,
	input  wire       reset,
	input  wire       ce_15m6,
	input  wire       ce_1m9584,

	// 68030 Host Port (8-bit on D31:24; +$00..+$0B host regs, +$20..+$3E bypass window)
	input  wire       host_cs,
	input  wire       host_as_n,
	input  wire       host_ds_n,
	input  wire       host_rw,
	input  wire [5:0] host_addr,
	input  wire [7:0] host_din,
	output wire [7:0] host_dout,
	output wire       host_dsack0_n,
	output wire       host_berr_n,
	output wire       host_irq,          // active-high to OSS (bit 7 SCC IOP / bit 6 SWIM IOP)

	// Peripheral Bus ($F040..$F04F internal / +$20..+$3E bypass)
	output wire       periph_cs,
	output wire       periph_rd,
	output wire       periph_wr,
	output wire [3:0] periph_addr,
	output wire [7:0] periph_wdata,
	input  wire [7:0] periph_rdata,
	input  wire       periph_irq,        // active-high PINT (e.g. ~scc_int_n)
	input  wire       periph_dreq1,      // active-high REQA (SCC WREQA or SWIM DAT1BYTE)
	input  wire       periph_dreq2,      // active-high REQB (SCC WREQB)

	// Internal control & GPIO pins ($F030 SCCControlReg, $F032 TimerDPLLctl)
	output wire [7:0] scc_ctl_out,
	output wire       gpout0,            // $F032 bit 1 (/FDBO ADB drive low on IOP 1)
	input  wire       gpin0,             // $F032 bit 2 (FDBI ADB sense high on IOP 1)
	input  wire       gpin1,             // $F032 bit 3
	input  wire       crsns1,            // $F032 bit 5
	input  wire       crsns2             // $F032 bit 7
);
	assign host_dout     = 8'h00;
	assign host_dsack0_n = 1'b1;
	assign host_berr_n   = 1'b1;
	assign host_irq      = 1'b0;
	assign periph_cs     = 1'b0;
	assign periph_rd     = 1'b0;
	assign periph_wr     = 1'b0;
	assign periph_addr   = 4'h0;
	assign periph_wdata  = 8'h00;
	assign scc_ctl_out   = 8'h01;
	assign gpout0        = 1'b0;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_15m6, ce_1m9584, host_cs, host_as_n,
		host_ds_n, host_rw, host_addr, host_din, periph_rdata, periph_irq,
		periph_dreq1, periph_dreq2, gpin0, gpin1, crsns1, crsns2};
endmodule
