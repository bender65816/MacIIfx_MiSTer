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

`include "build_id.v"
localparam CONF_STR = {
	"MacIIfx;UART57600:115200;",
	"-;",
	"SC2,IMGVHDHDA,HDD (SCSI ID 0);",
	"SC3,IMGVHDHDA,HDD (SCSI ID 1);",
	"SC4,IMGVHDHDA,HDD (SCSI ID 2);",
	"-;",
	"SC5,ISOTO*,CD-ROM (SCSI ID 3);",
	"-;",
	"S0,DSKIMGDC*,Floppy 1 (Internal);",
	"S1,DSKIMGDC*,Floppy 2 (Internal);",
	"-;",
	"h1O[4:2],Memory,128 MB,64 MB,32 MB,16 MB,8 MB,4 MB;",
	"h2O[4:2],Memory,64 MB,32 MB,16 MB,8 MB,4 MB;",
	"h3O[4:2],Memory,32 MB,16 MB,8 MB,4 MB;",
	"-;",
	"P1,Audio & Video;",
	"P1-;",
	"P1O[7:5],Monitor,13\" 640x480,16\" 832x624,21\" 1152x870,15\" 640x870 B&W,12\" 512x384,21\" 1152x870 B&W,NTSC 640x480i,PAL 768x576i;",
	"P1O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1O[13:12],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",
	"P2,Advanced;",
	"P2-;",
	"P2O[15:14],Mouse speed,Normal,/2,/4,/8;",
	"P2O[16],NuBus video,Authentic,Fast;",
	"P2O[8],RAM parity (RPU),Off,On;",
	"P2O[9],32-bit addressing,Off,On;",
	"P2-;",
	"P2SC6,NVR,PRAM image;",
	"P2T[10],Wipe PRAM (erases settings!);",
	"-;",
	"R[11],Interrupt (NMI / MacsBug);",
	"-;",
	"h0-,Changes pending;",
	"R[0],Apply and reset;",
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
wire  [15:0] sdram_sz;
wire  [15:0] osd_menumask;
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
	.status_menumask    (osd_menumask),
	.sdram_sz           (sdram_sz),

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

wire sdram_is_32m  = sdram_sz[15] && (sdram_sz[1:0] == 2'd1);
wire sdram_is_64m  = sdram_sz[15] && (sdram_sz[1:0] == 2'd2);
wire sdram_is_128m = !sdram_is_32m && !sdram_is_64m;

logic [2:0] cfg_ram_size_sel;
always_comb begin
	if (sdram_is_32m) begin
		case (status[4:2])
			3'd0:    cfg_ram_size_sel = RAM_CFG_32MB;
			3'd1:    cfg_ram_size_sel = RAM_CFG_16MB;
			3'd2:    cfg_ram_size_sel = RAM_CFG_8MB;
			3'd3:    cfg_ram_size_sel = RAM_CFG_4MB;
			default: cfg_ram_size_sel = RAM_CFG_32MB;
		endcase
	end else if (sdram_is_64m) begin
		case (status[4:2])
			3'd0:    cfg_ram_size_sel = RAM_CFG_64MB;
			3'd1:    cfg_ram_size_sel = RAM_CFG_32MB;
			3'd2:    cfg_ram_size_sel = RAM_CFG_16MB;
			3'd3:    cfg_ram_size_sel = RAM_CFG_8MB;
			3'd4:    cfg_ram_size_sel = RAM_CFG_4MB;
			default: cfg_ram_size_sel = RAM_CFG_64MB;
		endcase
	end else begin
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
end

wire is_sysrom_dl   = ioctl_download && (ioctl_index[5:0] == 6'd0);
wire cold_reset_raw = RESET | ~pll_locked;
wire nvram_load_busy;

reg       rom_loaded;
reg       wipe_q;
reg       apply_q;
reg       wipe_armed;
reg       pram_wipe_req;
reg [2:0] act_ram_cfg;
reg [2:0] act_mon_cfg;
reg       act_rpu_cfg;
reg       act_addr32_cfg;
reg [9:0] rst_hold_cnt;
reg       cold_reset;
reg       reset;

initial begin
	rom_loaded     = 1'b0;
	wipe_q         = 1'b0;
	apply_q        = 1'b0;
	wipe_armed     = 1'b0;
	pram_wipe_req  = 1'b0;
	act_ram_cfg    = RAM_CFG_128MB;
	act_mon_cfg    = 3'd0;
	act_rpu_cfg    = 1'b0;
	act_addr32_cfg = 1'b0;
	rst_hold_cnt   = 10'h3FF;
	cold_reset     = 1'b1;
	reset          = 1'b1;
end

wire user_reset_trig = (status[0] && !apply_q) || buttons[1];
wire warm_reset_req  = !rom_loaded | status[0] | buttons[1] | nvram_load_busy | is_sysrom_dl;

always @(posedge clk_40) begin
	if (is_sysrom_dl)
		rom_loaded <= 1'b1;

	wipe_q        <= status[10];
	apply_q       <= status[0];
	pram_wipe_req <= 1'b0;

	if (cold_reset_raw) begin
		wipe_armed <= 1'b0;
	end else if (status[10] && !wipe_q) begin
		wipe_armed <= 1'b1;
	end else if (user_reset_trig && wipe_armed) begin
		wipe_armed    <= 1'b0;
		pram_wipe_req <= 1'b1;
	end

	cold_reset <= cold_reset_raw;
	if (cold_reset_raw || warm_reset_req)
		rst_hold_cnt <= 10'h3FF;
	else if (rst_hold_cnt != 10'd0)
		rst_hold_cnt <= rst_hold_cnt - 10'd1;
	reset <= cold_reset_raw || warm_reset_req || (rst_hold_cnt != 10'd0);

	if (reset) begin
		act_ram_cfg    <= cfg_ram_size_sel;
		act_mon_cfg    <= status[7:5];
		act_rpu_cfg    <= status[8];
		act_addr32_cfg <= status[9];
	end
end

wire osd_pending = (act_ram_cfg != cfg_ram_size_sel) ||
                   (act_mon_cfg != status[7:5]) ||
                   (act_rpu_cfg != status[8]) ||
                   (act_addr32_cfg != status[9]) ||
                   wipe_armed;
assign osd_menumask = {12'd0, sdram_is_32m, sdram_is_64m, sdram_is_128m, osd_pending};

wire power_off_req;
wire vga_de_core;

reg [4:0] vf_cfg_meta, vf_cfg_sync;
always @(posedge clk_vid_100) begin
	vf_cfg_meta <= {(act_mon_cfg == 3'd3), status[13:12], ar};
	vf_cfg_sync <= vf_cfg_meta;
end

wire [1:0]  vf_ar       = vf_cfg_sync[1:0];
wire [1:0]  vf_scale    = vf_cfg_sync[3:2];
wire        vf_portrait = vf_cfg_sync[4];
wire [11:0] vf_orig_arx = vf_portrait ? 12'd64 : 12'd4;
wire [11:0] vf_orig_ary = vf_portrait ? 12'd87 : 12'd3;

video_freak video_freak (
	.*,
	.VGA_DE_IN (vga_de_core),
	.ARX       ((!vf_ar) ? vf_orig_arx : (12'(vf_ar) - 12'd1)),
	.ARY       ((!vf_ar) ? vf_orig_ary : 12'd0),
	.CROP_SIZE (12'd0),
	.CROP_OFF  (5'd0),
	.SCALE     ({1'b0, vf_scale})
);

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
	.nvram_save_req    (1'b0),
	.nvram_wipe_req    (pram_wipe_req),
	.osd_status        (OSD_STATUS),
	.cfg_nubus_fast    (status[16]),
	.cfg_mouse_div     (status[15:14]),
	.nmi_req_trig      (status[11]),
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
	.vga_de            (vga_de_core),
	.new_vmode         (new_vmode),
	.audio_l           (AUDIO_L),
	.audio_r           (AUDIO_R),
	.power_off_req     (power_off_req),
	.dbg_pc            ()
);

endmodule
