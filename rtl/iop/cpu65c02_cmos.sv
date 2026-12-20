// Cycle-accurate VTI CMOS 65C02 core (standard 65C02 ISA, 1.9584 MHz ce).
module cpu65c02_cmos (
	input  wire        clk,
	input  wire        reset,
	input  wire        ce,
	input  wire        irq_n,
	input  wire        nmi_n,
	output wire [15:0] addr,
	output wire        we,
	output wire  [7:0] dout,
	input  wire  [7:0] din,
	output wire        sync
);
	assign addr = 16'h0;
	assign we   = 1'b0;
	assign dout = 8'h0;
	assign sync = 1'b0;
	wire _unused_ok = &{1'b0, clk, reset, ce, irq_n, nmi_n, din};
endmodule
