// Apple SWIM (343S0061-A) + Dual Internal Sony FDHD SuperDrives (/ENBL1 & /ENBL2, 400K/800K GCR & 720K/1.44MB MFM).
module iifx_floppy_subsys (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_15m6,

	// IOP 1 Peripheral Bus ($F040..$F04F / Bypass $50F1_2020..3E)
	input  wire        periph_cs,
	input  wire        periph_rd,
	input  wire        periph_wr,
	input  wire  [3:0] periph_addr,
	input  wire  [7:0] periph_wdata,
	output wire  [7:0] periph_rdata,
	output wire        swim_dat1byte,    // pin 33 DAT1BYTE -> IOP 1 DMA 1 REQA

	// MiSTer hps_io WIDE=1 block interface for Slots 0 & 1 (Drive 1 /ENBL1, Drive 2 /ENBL2)
	input  wire  [1:0] img_mounted,
	input  wire        img_readonly,
	input  wire [63:0] img_size,
	output wire [31:0] sd_lba_0,
	output wire [31:0] sd_lba_1,
	output wire  [5:0] sd_blk_cnt_0,
	output wire  [5:0] sd_blk_cnt_1,
	output wire  [1:0] sd_rd,
	output wire  [1:0] sd_wr,
	input  wire  [1:0] sd_ack,
	input  wire [12:0] sd_buff_addr,
	input  wire [15:0] sd_buff_dout,
	output wire [15:0] sd_buff_din_0,
	output wire [15:0] sd_buff_din_1,
	input  wire        sd_buff_wr,

	// HPS DDR3 Track Cache Port (clk_80 domain, 4 MB @ DDR3_FLP0_WORD_BASE)
	output wire        flp_ddr_req,
	output wire        flp_ddr_we,
	output wire [18:0] flp_ddr_word_addr,
	output wire  [7:0] flp_ddr_be,
	output wire [63:0] flp_ddr_wdata,
	input  wire        flp_ddr_ack,
	input  wire        flp_ddr_rvalid,
	input  wire [63:0] flp_ddr_rdata
);
	assign periph_rdata      = 8'hFF;
	assign swim_dat1byte     = 1'b0;
	assign sd_lba_0          = 32'h0;
	assign sd_lba_1          = 32'h0;
	assign sd_blk_cnt_0      = 6'd0;
	assign sd_blk_cnt_1      = 6'd0;
	assign sd_rd             = 2'b00;
	assign sd_wr             = 2'b00;
	assign sd_buff_din_0     = 16'h0;
	assign sd_buff_din_1     = 16'h0;
	assign flp_ddr_req       = 1'b0;
	assign flp_ddr_we        = 1'b0;
	assign flp_ddr_word_addr = 19'h0;
	assign flp_ddr_be        = 8'h0;
	assign flp_ddr_wdata     = 64'h0;
	wire _unused_ok = &{1'b0, clk_80, clk_40, reset, ce_15m6, periph_cs, periph_rd,
		periph_wr, periph_addr, periph_wdata, img_mounted, img_readonly, img_size,
		sd_ack, sd_buff_addr, sd_buff_dout, sd_buff_wr, flp_ddr_ack, flp_ddr_rvalid,
		flp_ddr_rdata};
endmodule
