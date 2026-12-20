// Motorola MC68882 FPU @ 40 MHz (FC=7, A[19:16]=4'b0010, CpID=3'b001).
module mc68882_top (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// MC68030 CPU-Space Coprocessor Bus (/SELFPU)
	input  wire        fpu_cs,           // FC==7 && A[19:16]==4'b0010 && A[15:13]==3'b001
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire  [4:0] cpu_addr,         // CIR register offset $00..$1F
	input  wire [31:0] cpu_wdata,
	output wire [31:0] fpu_rdata,
	output wire        fpu_dsack0_n,
	output wire        fpu_dsack1_n
);
	assign fpu_rdata    = 32'h0;
	assign fpu_dsack0_n = 1'b1;
	assign fpu_dsack1_n = 1'b1;
	wire _unused_ok = &{1'b0, clk_80, clk_40, reset, fpu_cs, cpu_as_n, cpu_ds_n,
		cpu_rw, cpu_siz, cpu_addr, cpu_wdata};
endmodule
