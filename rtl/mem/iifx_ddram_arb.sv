// 4-port HPS DDR3 arbiter (clk_80 domain, addresses >= 0x2400_0000 clear of ascal):
//   Port 0 (highest): NuBus 8-24 video scanline burst reader
//   Port 1          : System ROM ioctl writer / FMC 16-byte ROM burst reader
//   Port 2          : NuBus 8-24 CPU VRAM 64-bit byte-enabled read/write
//   Port 3 (lowest) : Dual FDHD floppy DDR3 track buffer read/write
module iifx_ddram_arb
	import iifx_pkg::*;
(
	input  wire        clk_80,
	input  wire        reset,

	// MiSTer HPS DDR3 Avalon-MM master
	output wire        DDRAM_CLK,
	input  wire        DDRAM_BUSY,
	output wire  [7:0] DDRAM_BURSTCNT,
	output wire [28:0] DDRAM_ADDR,
	input  wire [63:0] DDRAM_DOUT,
	input  wire        DDRAM_DOUT_READY,
	output wire        DDRAM_RD,
	output wire [63:0] DDRAM_DIN,
	output wire  [7:0] DDRAM_BE,
	output wire        DDRAM_WE,

	// Port 0: Video scanout burst read (1..8 x 64-bit words from DDR3_VRAM_WORD_BASE)
	input  wire        vscan_rd_req,
	input  wire [16:0] vscan_word_addr,  // 64-bit word offset inside 1 MB VRAM
	input  wire  [3:0] vscan_burst_len,  // 1..8 words
	output wire        vscan_rd_ack,
	output wire        vscan_rd_valid,
	output wire [63:0] vscan_rd_data,

	// Port 1A: System ROM ioctl loader (512 KB @ DDR3_ROM_WORD_BASE)
	input  wire        rom_wr_req,
	input  wire [15:0] rom_wr_word_addr, // 64-bit word offset inside 512 KB ROM
	input  wire  [7:0] rom_wr_be,
	input  wire [63:0] rom_wr_data,
	output wire        rom_wr_ack,

	// Port 1B: FMC 16-byte (2x64b) ROM cache-line burst read
	input  wire        rom_rd_req,
	input  wire [18:4] rom_line_addr,
	output wire        rom_rd_valid,
	output wire        rom_rd_beat,
	output wire [63:0] rom_rd_data,

	// Port 2: NuBus 8-24 CPU VRAM read/write (1 MB @ DDR3_VRAM_WORD_BASE)
	input  wire        vcpu_req,
	input  wire        vcpu_we,
	input  wire [16:0] vcpu_word_addr,
	input  wire  [7:0] vcpu_be,
	input  wire [63:0] vcpu_wdata,
	output wire        vcpu_ack,
	output wire        vcpu_rvalid,
	output wire [63:0] vcpu_rdata,

	// Port 3: Floppy DDR3 track cache (4 MB @ DDR3_FLP0_WORD_BASE)
	input  wire        flp_req,
	input  wire        flp_we,
	input  wire [18:0] flp_word_addr,    // 64-bit word offset inside 4 MB floppy region
	input  wire  [7:0] flp_be,
	input  wire [63:0] flp_wdata,
	output wire        flp_ack,
	output wire        flp_rvalid,
	output wire [63:0] flp_rdata
);
	assign DDRAM_CLK      = clk_80;
	assign DDRAM_BURSTCNT = 8'd1;
	assign DDRAM_ADDR     = 29'h0;
	assign DDRAM_RD       = 1'b0;
	assign DDRAM_DIN      = 64'h0;
	assign DDRAM_BE       = 8'h0;
	assign DDRAM_WE       = 1'b0;
	assign vscan_rd_ack   = 1'b0;
	assign vscan_rd_valid = 1'b0;
	assign vscan_rd_data  = 64'h0;
	assign rom_wr_ack     = 1'b0;
	assign rom_rd_valid   = 1'b0;
	assign rom_rd_beat    = 1'b0;
	assign rom_rd_data    = 64'h0;
	assign vcpu_ack       = 1'b0;
	assign vcpu_rvalid    = 1'b0;
	assign vcpu_rdata     = 64'h0;
	assign flp_ack        = 1'b0;
	assign flp_rvalid     = 1'b0;
	assign flp_rdata      = 64'h0;
	wire _unused_ok = &{1'b0, reset, DDRAM_BUSY, DDRAM_DOUT, DDRAM_DOUT_READY,
		vscan_rd_req, vscan_word_addr, vscan_burst_len, rom_wr_req, rom_wr_word_addr,
		rom_wr_be, rom_wr_data, rom_rd_req, rom_line_addr, vcpu_req, vcpu_we,
		vcpu_word_addr, vcpu_be, vcpu_wdata, flp_req, flp_we, flp_word_addr, flp_be, flp_wdata};
endmodule
