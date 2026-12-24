//============================================================================
//  Macintosh IIfx (820-0318-A) for MiSTer FPGA
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

import iifx_pkg::*;

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign UART_DTR = 1'b0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;

assign VGA_SL         = 2'b00;
assign VGA_F1         = 1'b0;
assign VGA_SCALER     = 1'b0;
assign VGA_DISABLE    = 1'b0;
assign HDMI_FREEZE    = 1'b0;
assign HDMI_BLACKOUT  = 1'b0;
assign HDMI_BOB_DEINT = 1'b0;

assign AUDIO_S   = 1'b1;
assign AUDIO_MIX = 2'b00;
assign BUTTONS   = 2'b00;

wire [1:0] ar = status[122:121];
assign VIDEO_ARX = (!ar) ? 12'd4 : (ar - 1'd1);
assign VIDEO_ARY = (!ar) ? 12'd3 : 12'd0;

`include "build_id.v"
localparam CONF_STR = {
	"MacIIfx;;",
	"-;",
	"S0,DSKIMGDC42,Floppy 1 (Internal);",
	"S1,DSKIMGDC42,Floppy 2 (Internal);",
	"-;",
	"S2,IMGVHDDAVHD,SCSI ID 0 HDD;",
	"S3,IMGVHDDAVHD,SCSI ID 1 HDD;",
	"S4,IMGVHDDAVHD,SCSI ID 2 HDD;",
	"S5,ISOTOAST,SCSI ID 3 CD-ROM;",
	"-;",
	"O[4:2],Memory Size,128 MB,64 MB,32 MB,16 MB,8 MB,4 MB;",
	"O[7:5],Monitor (8-24),13\" 640x480,16\" 832x624,21\" 1152x870,15\" 640x870 B&W,12\" 512x384,21\" 1152x870 B&W,NTSC 640x480i,PAL 768x576i;",
	"O[8],RAM Parity (RPU),Off,On;",
	"O[9],32-Bit Addressing,Off,On;",
	"O[122:121],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
	"-;",
	"F1,ROM,Load 8-24 Video ROM;",
	"SC6,NVRSAV,XPRAM NVRAM;",
	"R[10],Save XPRAM NVRAM;",
	"-;",
	"T[0],Reset;",
	"R[0],Reset and close OSD;",
	"v,0;",
	"V,v",`BUILD_DATE
};

wire         clk_40;
wire         clk_80;
wire         clk_ram_ph;
wire         clk_vid_100;
wire         pll_locked;

pll pll (
	.refclk   (CLK_50M),
	.rst      (1'b0),
	.outclk_0 (clk_40),
	.outclk_1 (clk_80),
	.outclk_2 (clk_ram_ph),
	.outclk_3 (clk_vid_100),
	.locked   (pll_locked)
);

wire         forced_scandoubler;
wire   [1:0] buttons;
wire [127:0] status;
wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;

wire   [6:0] img_mounted;
wire         img_readonly;
wire  [63:0] img_size;
wire  [31:0] sd_lba[7];
wire   [5:0] sd_blk_cnt[7];
wire   [6:0] sd_rd;
wire   [6:0] sd_wr;
wire   [6:0] sd_ack;
wire  [12:0] sd_buff_addr;
wire  [15:0] sd_buff_dout;
wire  [15:0] sd_buff_din[7];
wire         sd_buff_wr;

wire         ioctl_download;
wire  [15:0] ioctl_index;
wire         ioctl_wr;
wire  [26:0] ioctl_addr;
wire  [15:0] ioctl_dout;
wire         ioctl_wait;
wire  [32:0] host_timestamp;
wire         new_vmode;

hps_io #(.CONF_STR(CONF_STR), .WIDE(1), .VDNUM(7)) hps_io (
	.clk_sys            (clk_40),
	.HPS_BUS            (HPS_BUS),
	.EXT_BUS            (),
	.gamma_bus          (),

	.forced_scandoubler (forced_scandoubler),
	.new_vmode          (new_vmode),

	.buttons            (buttons),
	.status             (status),
	.status_menumask    (16'h0000),

	.ps2_key            (ps2_key),
	.ps2_mouse          (ps2_mouse),

	.img_mounted        (img_mounted),
	.img_readonly       (img_readonly),
	.img_size           (img_size),
	.sd_lba             (sd_lba),
	.sd_blk_cnt         (sd_blk_cnt),
	.sd_rd              (sd_rd),
	.sd_wr              (sd_wr),
	.sd_ack             (sd_ack),
	.sd_buff_addr       (sd_buff_addr),
	.sd_buff_dout       (sd_buff_dout),
	.sd_buff_din        (sd_buff_din),
	.sd_buff_wr         (sd_buff_wr),

	.ioctl_download     (ioctl_download),
	.ioctl_index        (ioctl_index),
	.ioctl_wr           (ioctl_wr),
	.ioctl_addr         (ioctl_addr),
	.ioctl_dout         (ioctl_dout),
	.ioctl_wait         (ioctl_wait),

	.TIMESTAMP          (host_timestamp)
);

logic [2:0] cfg_ram_size_sel;
always_comb begin
	case (status[4:2])
		3'd0:    cfg_ram_size_sel = RAM_CFG_128MB;
		3'd1:    cfg_ram_size_sel = RAM_CFG_64MB;
		3'd2:    cfg_ram_size_sel = RAM_CFG_32MB;
		3'd3:    cfg_ram_size_sel = RAM_CFG_16MB;
		3'd4:    cfg_ram_size_sel = RAM_CFG_8MB;
		3'd5:    cfg_ram_size_sel = RAM_CFG_4MB;
		default: cfg_ram_size_sel = RAM_CFG_128MB;
	endcase
end

wire cold_reset_raw = RESET | ~pll_locked;
wire nvram_load_busy;
wire warm_reset_req = status[0] | buttons[1] | nvram_load_busy | (ioctl_download && (ioctl_index[5:0] == 6'd0));
reg [9:0] rst_hold_cnt;
reg       cold_reset;
reg       reset;
initial begin
	rst_hold_cnt = 10'h3FF;
	cold_reset   = 1'b1;
	reset        = 1'b1;
end
always @(posedge clk_40) begin
	cold_reset <= cold_reset_raw;
	if (cold_reset_raw || warm_reset_req)
		rst_hold_cnt <= 10'h3FF;
	else if (rst_hold_cnt != 10'd0)
		rst_hold_cnt <= rst_hold_cnt - 10'd1;
	reset <= cold_reset_raw || warm_reset_req || (rst_hold_cnt != 10'd0);
end
wire power_off_req;

assign CLK_VIDEO = clk_vid_100;
assign LED_DISK  = {1'b1, |sd_rd || |sd_wr};
assign LED_POWER = {1'b1, ~power_off_req};
assign LED_USER  = ioctl_download;

iifx_machine machine (
	.clk_80            (clk_80),
	.clk_40            (clk_40),
	.clk_ram_ph        (clk_ram_ph),
	.clk_vid_100       (clk_vid_100),
	.reset             (reset),
	.cold_reset        (cold_reset),

	.cfg_ram_size_sel  (cfg_ram_size_sel),
	.cfg_monitor_sense (status[7:5]),
	.cfg_rpu_enable    (status[8]),
	.cfg_addr32_en     (status[9]),
	.nvram_save_req    (status[10]),
	.nvram_load_busy   (nvram_load_busy),
	.host_timestamp    (host_timestamp),

	.ioctl_download    (ioctl_download),
	.ioctl_index       (ioctl_index),
	.ioctl_wr          (ioctl_wr),
	.ioctl_addr        (ioctl_addr),
	.ioctl_dout        (ioctl_dout),
	.ioctl_wait        (ioctl_wait),

	.ps2_key           (ps2_key),
	.ps2_mouse         (ps2_mouse),
	.uart_rxd          (UART_RXD),
	.uart_txd          (UART_TXD),
	.uart_cts          (UART_CTS),
	.uart_rts          (UART_RTS),

	.img_mounted       (img_mounted),
	.img_readonly      (img_readonly),
	.img_size          (img_size),
	.sd_lba            (sd_lba),
	.sd_blk_cnt        (sd_blk_cnt),
	.sd_rd             (sd_rd),
	.sd_wr             (sd_wr),
	.sd_ack            (sd_ack),
	.sd_buff_addr      (sd_buff_addr),
	.sd_buff_dout      (sd_buff_dout),
	.sd_buff_din       (sd_buff_din),
	.sd_buff_wr        (sd_buff_wr),

	.SDRAM_DQ          (SDRAM_DQ),
	.SDRAM_A           (SDRAM_A),
	.SDRAM_DQML        (SDRAM_DQML),
	.SDRAM_DQMH        (SDRAM_DQMH),
	.SDRAM_BA          (SDRAM_BA),
	.SDRAM_nCS         (SDRAM_nCS),
	.SDRAM_nWE         (SDRAM_nWE),
	.SDRAM_nRAS        (SDRAM_nRAS),
	.SDRAM_nCAS        (SDRAM_nCAS),
	.SDRAM_CKE         (SDRAM_CKE),
	.SDRAM_CLK         (SDRAM_CLK),

	.DDRAM_CLK         (DDRAM_CLK),
	.DDRAM_BUSY        (DDRAM_BUSY),
	.DDRAM_BURSTCNT    (DDRAM_BURSTCNT),
	.DDRAM_ADDR        (DDRAM_ADDR),
	.DDRAM_DOUT        (DDRAM_DOUT),
	.DDRAM_DOUT_READY  (DDRAM_DOUT_READY),
	.DDRAM_RD          (DDRAM_RD),
	.DDRAM_DIN         (DDRAM_DIN),
	.DDRAM_BE          (DDRAM_BE),
	.DDRAM_WE          (DDRAM_WE),

	.ce_pixel          (CE_PIXEL),
	.vga_r             (VGA_R),
	.vga_g             (VGA_G),
	.vga_b             (VGA_B),
	.vga_hs            (VGA_HS),
	.vga_vs            (VGA_VS),
	.vga_de            (VGA_DE),
	.new_vmode         (new_vmode),
	.audio_l           (AUDIO_L),
	.audio_r           (AUDIO_R),
	.power_off_req     (power_off_req),
	.dbg_pc            ()
);

endmodule
