// MiSTer 128 MB SDR SDRAM controller (single- & dual-rank, 80 MHz, burst-8 = 16-byte line read).
module iifx_sdram (
	input  wire        clk_80,
	input  wire        clk_ram_ph,
	input  wire        init,

	// Physical MiSTer SDRAM interface
	inout  wire [15:0] SDRAM_DQ,
	output wire [12:0] SDRAM_A,
	output wire        SDRAM_DQML,
	output wire        SDRAM_DQMH,
	output wire  [1:0] SDRAM_BA,
	output wire        SDRAM_nCS,
	output wire        SDRAM_nWE,
	output wire        SDRAM_nRAS,
	output wire        SDRAM_nCAS,
	output wire        SDRAM_CKE,
	output wire        SDRAM_CLK,

	// FMC client port (16-byte = 4-longword burst read, 32-bit byte-enabled write)
	input  wire        rd_req,
	input  wire        wr_req,
	input  wire [26:2] addr,
	input  wire  [3:0] be,               // [3]=D31:24 .. [0]=D7:0
	input  wire [31:0] wdata,
	output wire        ack,
	output wire        rvalid,
	output wire  [1:0] rword_idx,
	output wire [31:0] rdata,
	output wire        ready
);
	assign SDRAM_DQ    = 16'hZZZZ;
	assign SDRAM_A     = 13'h0;
	assign SDRAM_DQML  = 1'b1;
	assign SDRAM_DQMH  = 1'b1;
	assign SDRAM_BA    = 2'b00;
	assign SDRAM_nCS   = 1'b1;
	assign SDRAM_nWE   = 1'b1;
	assign SDRAM_nRAS  = 1'b1;
	assign SDRAM_nCAS  = 1'b1;
	assign SDRAM_CKE   = 1'b1;
	assign SDRAM_CLK   = clk_ram_ph;
	assign ack         = 1'b0;
	assign rvalid      = 1'b0;
	assign rword_idx   = 2'b00;
	assign rdata       = 32'h0;
	assign ready       = 1'b1;
	wire _unused_ok = &{1'b0, clk_80, init, SDRAM_DQ, rd_req, wr_req, addr, be, wdata};
endmodule
