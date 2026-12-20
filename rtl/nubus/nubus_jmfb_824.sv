// NuBus Slot $9 Apple Macintosh Display Card 8-24 (JMFB / Stopwatch / AC842 / Endeavor, BoardID $0027).
module nubus_jmfb_824
	import iifx_pkg::*;
(
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        clk_vid_100,
	input  wire        reset,

	// OSD Monitor Sense configuration (MON_13_640x480 .. MON_PAL_768x576)
	input  wire  [2:0] cfg_monitor_sense,

	// 16 KB Declaration ROM (341-0868 v1.2) ioctl loader (clk_40 domain)
	input  wire        declrom_wr,
	input  wire [13:0] declrom_addr,
	input  wire  [7:0] declrom_wdata,

	// NuBus Standard Slot $9 Slave ($F900_0000..$F9FF_FFFF, clk_40 domain)
	input  wire        slot_req,
	input  wire        slot_we,
	input  wire [23:0] slot_addr,
	input  wire  [3:0] slot_be,          // [3]=D31:24 (byte +0) .. [0]=D7:0 (byte +3)
	input  wire [31:0] slot_wdata,
	output wire [31:0] slot_rdata,
	output wire        slot_ack,
	output wire        slot_berr,
	output wire        slot_nmrq,        // active-high VBL interrupt to OSS bit 0 (Slot 9)

	// HPS DDR3 Port 2: CPU VRAM read/write (clk_80 domain, 1 MB @ DDR3_VRAM_WORD_BASE)
	output wire        vcpu_req,
	output wire        vcpu_we,
	output wire [16:0] vcpu_word_addr,
	output wire  [7:0] vcpu_be,
	output wire [63:0] vcpu_wdata,
	input  wire        vcpu_ack,
	input  wire        vcpu_rvalid,
	input  wire [63:0] vcpu_rdata,

	// HPS DDR3 Port 0: Scanline burst reader (clk_80 domain)
	output wire        vscan_rd_req,
	output wire [16:0] vscan_word_addr,
	output wire  [3:0] vscan_burst_len,
	input  wire        vscan_rd_ack,
	input  wire        vscan_rd_valid,
	input  wire [63:0] vscan_rd_data,

	// MiSTer Video Output (clk_vid_100 domain)
	output wire        ce_pixel,
	output wire  [7:0] vga_r,
	output wire  [7:0] vga_g,
	output wire  [7:0] vga_b,
	output wire        vga_hs,
	output wire        vga_vs,
	output wire        vga_de,
	output wire        new_vmode
);
	assign slot_rdata      = 32'h0;
	assign slot_ack        = 1'b0;
	assign slot_berr       = 1'b1;
	assign slot_nmrq       = 1'b0;
	assign vcpu_req        = 1'b0;
	assign vcpu_we         = 1'b0;
	assign vcpu_word_addr  = 17'h0;
	assign vcpu_be         = 8'h0;
	assign vcpu_wdata      = 64'h0;
	assign vscan_rd_req    = 1'b0;
	assign vscan_word_addr = 17'h0;
	assign vscan_burst_len = 4'd8;
	assign ce_pixel        = 1'b0;
	assign vga_r           = 8'h0;
	assign vga_g           = 8'h0;
	assign vga_b           = 8'h0;
	assign vga_hs          = 1'b0;
	assign vga_vs          = 1'b0;
	assign vga_de          = 1'b0;
	assign new_vmode       = 1'b0;
	wire _unused_ok = &{1'b0, clk_80, clk_40, clk_vid_100, reset, cfg_monitor_sense,
		declrom_wr, declrom_addr, declrom_wdata, slot_req, slot_we, slot_addr,
		slot_be, slot_wdata, vcpu_ack, vcpu_rvalid, vcpu_rdata, vscan_rd_ack,
		vscan_rd_valid, vscan_rd_data};
endmodule
