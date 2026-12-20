// Optional Apple RPU (RAM Parity Unit, $50F1_E000) for Macintosh IIfx.
module iifx_rpu (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        rpu_enable,       // OSD enable for parity ASIC
	input  wire        fmc_parity_en,    // FMCConfig bit 4

	// Host I/O ($50F1_E000: +$00 D24 WWP / clear error, +$10 rpuReset)
	input  wire        io_cs,
	input  wire        io_we,
	input  wire  [4:0] io_addr,
	input  wire        io_din_d24,
	output wire        io_dout_d24,

	// Memory read/write snoops from FMC
	input  wire        mem_rd_stb,
	input  wire        mem_wr_stb,
	input  wire [26:2] mem_word_addr,
	input  wire  [3:0] mem_be,

	// OSS IRQ bit 14 (active-high parity error pending)
	output wire        rpu_irq
);
	assign io_dout_d24 = 1'b0;
	assign rpu_irq     = 1'b0;
	wire _unused_ok = &{1'b0, clk_40, reset, rpu_enable, fmc_parity_en, io_cs, io_we,
		io_addr, io_din_d24, mem_rd_stb, mem_wr_stb, mem_word_addr, mem_be};
endmodule
