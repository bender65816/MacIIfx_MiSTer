// Differential lockstep harness pairing clean-sheet mc68882_top (DUT)
// with mc68882_ref_top (REF) on a shared MC68030 CPU-space CIR bus.
module tb_fpu_lockstep (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	input  wire        fpu_cs,
	input  wire        dut_cs_en,
	input  wire        ref_cs_en,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire  [4:0] cpu_addr,
	input  wire [31:0] cpu_wdata,

	output wire [31:0] dut_rdata,
	output wire        dut_dsack0_n,
	output wire        dut_dsack1_n,
	output wire [31:0] ref_rdata,
	output wire        ref_dsack0_n,
	output wire        ref_dsack1_n
);

	mc68882_top #(
		.FPU_MODEL (1'b1)
	) u_dut (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (reset),
		.fpu_cs       (fpu_cs & dut_cs_en),
		.cpu_as_n     (cpu_as_n),
		.cpu_ds_n     (cpu_ds_n),
		.cpu_rw       (cpu_rw),
		.cpu_siz      (cpu_siz),
		.cpu_addr     (cpu_addr),
		.cpu_wdata    (cpu_wdata),
		.fpu_rdata    (dut_rdata),
		.fpu_dsack0_n (dut_dsack0_n),
		.fpu_dsack1_n (dut_dsack1_n)
	);

	mc68882_ref_top u_ref (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (reset),
		.fpu_cs       (fpu_cs & ref_cs_en),
		.cpu_as_n     (cpu_as_n),
		.cpu_ds_n     (cpu_ds_n),
		.cpu_rw       (cpu_rw),
		.cpu_siz      (cpu_siz),
		.cpu_addr     (cpu_addr),
		.cpu_wdata    (cpu_wdata),
		.fpu_rdata    (ref_rdata),
		.fpu_dsack0_n (ref_dsack0_n),
		.fpu_dsack1_n (ref_dsack1_n)
	);

endmodule
