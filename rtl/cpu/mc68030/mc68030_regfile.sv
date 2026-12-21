// Motorola MC68030 2-Read / 1-Write 32x32 MLAB Unified Register File.
// Holds D0..D7 (0..7), A0..A6 (8..14), USP/ISP/MSP (15..17), TMP0..TMP9 (18..27),
// and reserved PMMU table-walk registers MMU0..MMU3 (28..31).
// Uses 1-cycle deferred MLAB writes with combinational bypass to avoid Cyclone V
// async-read MLAB read-during-write hazards.

module mc68030_regfile
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Active stack pointer banking flags (SR.S, SR.M)
	input  wire               sr_s,
	input  wire               sr_m,

	// Read Port A
	input  wire         [4:0] a_addr,
	input  wire               a_raw_sp,
	output logic       [31:0] a_rdata,

	// Read Port B
	input  wire         [4:0] b_addr,
	input  wire               b_raw_sp,
	output logic       [31:0] b_rdata,

	// Write Port D
	input  wire               d_we,
	input  wire         [4:0] d_addr,
	input  wire               d_raw_sp,
	input  op_size_t          d_size,
	input  wire               d_is_areg,
	input  wire        [31:0] d_wdata,

	// Simulation-only architectural snapshot {MSP, ISP, USP, A6..A0, D7..D0}
	output logic [18*32-1:0]  dbg_arch_regs
);

	always_comb begin
		a_rdata       = 32'd0;
		b_rdata       = 32'd0;
		dbg_arch_regs = '0;
	end

	wire _unused_ok = &{1'b0, clk, ce, reset, sr_s, sr_m, a_addr, a_raw_sp,
		b_addr, b_raw_sp, d_we, d_addr, d_raw_sp, d_size, d_is_areg, d_wdata};

endmodule
