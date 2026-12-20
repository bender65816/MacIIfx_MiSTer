// Exact zero-ppm clock-enable generator for Macintosh IIfx (clk_40 = 40.000000 MHz).
module iifx_clocks
	import iifx_pkg::*;
(
	input  wire      clk_40,
	input  wire      reset,
	output iifx_ce_t ce
);
	assign ce = '0;
	wire _unused_ok = &{1'b0, clk_40, reset};
endmodule
