// Apple BIU30 (344S0074-A) NuBus Interface Unit ($50F1_8000 & $9000_0000..$FFFF_FFFF).
module iifx_biu30 (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_10m,

	// BIU30 local status/control register ($50F1_8000..$50F1_9FFF, D25:24)
	input  wire        reg_cs,
	input  wire        reg_as_n,
	input  wire        reg_ds_n,
	input  wire        reg_rw,
	input  wire  [1:0] reg_din_d25_24,
	output wire  [1:0] reg_dout_d25_24,
	output wire        reg_sterm_n,

	// CPU -> NuBus space ($9000_0000..$FFFF_FFFF, fc != 3'b111)
	input  wire        cpu_nubus_sel,
	input  wire [31:0] cpu_addr,
	input  wire  [1:0] cpu_siz,
	input  wire        cpu_rw,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] cpu_rdata,
	output wire        cpu_dsack0_n,
	output wire        cpu_dsack1_n,
	output wire        cpu_berr_n,

	// NuBus Slot $9 Standard Slot Port ($F900_0000..$F9FF_FFFF, big-endian byte-lane normalized)
	output wire        slot9_req,
	output wire        slot9_we,
	output wire [23:0] slot9_addr,      // offset within 16 MB slot space ($00_0000..$FF_FFFF)
	output wire  [3:0] slot9_be,        // [3]=cpu D31:24 (byte +0), [0]=cpu D7:0 (byte +3)
	output wire [31:0] slot9_wdata,     // cpu big-endian lane data
	input  wire [31:0] slot9_rdata,     // cpu big-endian lane data
	input  wire        slot9_ack,
	input  wire        slot9_berr
);
	assign reg_dout_d25_24 = 2'b00;
	assign reg_sterm_n     = 1'b1;
	assign cpu_rdata       = 32'h0;
	assign cpu_dsack0_n    = 1'b1;
	assign cpu_dsack1_n    = 1'b1;
	assign cpu_berr_n      = 1'b1;
	assign slot9_req       = 1'b0;
	assign slot9_we        = 1'b0;
	assign slot9_addr      = 24'h0;
	assign slot9_be        = 4'h0;
	assign slot9_wdata     = 32'h0;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_10m, reg_cs, reg_as_n, reg_ds_n, reg_rw,
		reg_din_d25_24, cpu_nubus_sel, cpu_addr, cpu_siz, cpu_rw, cpu_as_n, cpu_ds_n,
		cpu_wdata, slot9_rdata, slot9_ack, slot9_berr};
endmodule
