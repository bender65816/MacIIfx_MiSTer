// Full-system Verilator top-level wrapping iifx_machine + dual-rank 128 MB SDRAM.
module sim_iifx_top
	import iifx_pkg::*;
(
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               clk_ram_ph,
	input  wire               clk_vid_100,
	input  wire               reset,
	input  wire               cold_reset,

	input  wire         [2:0] cfg_ram_size_sel,
	input  wire         [2:0] cfg_monitor_sense,
	input  wire               cfg_rpu_enable,
	input  wire        [32:0] host_timestamp,

	input  wire               ioctl_download,
	input  wire        [15:0] ioctl_index,
	input  wire               ioctl_wr,
	input  wire        [26:0] ioctl_addr,
	input  wire        [15:0] ioctl_dout,
	output wire               ioctl_wait,

	input  wire        [10:0] ps2_key,
	input  wire        [24:0] ps2_mouse,
	input  wire               uart_rxd,
	output wire               uart_txd,
	input  wire               uart_cts,
	output wire               uart_rts,

	input  wire         [6:0] img_mounted,
	input  wire               img_readonly,
	input  wire        [63:0] img_size,
	output wire        [31:0] sd_lba_0,
	output wire        [31:0] sd_lba_1,
	output wire        [31:0] sd_lba_2,
	output wire        [31:0] sd_lba_3,
	output wire        [31:0] sd_lba_4,
	output wire        [31:0] sd_lba_5,
	output wire        [31:0] sd_lba_6,
	output wire         [5:0] sd_blk_cnt_0,
	output wire         [5:0] sd_blk_cnt_1,
	output wire         [5:0] sd_blk_cnt_2,
	output wire         [5:0] sd_blk_cnt_3,
	output wire         [5:0] sd_blk_cnt_4,
	output wire         [5:0] sd_blk_cnt_5,
	output wire         [5:0] sd_blk_cnt_6,
	output wire         [6:0] sd_rd,
	output wire         [6:0] sd_wr,
	input  wire         [6:0] sd_ack,
	input  wire        [12:0] sd_buff_addr,
	input  wire        [15:0] sd_buff_dout,
	output wire        [15:0] sd_buff_din_0,
	output wire        [15:0] sd_buff_din_1,
	output wire        [15:0] sd_buff_din_2,
	output wire        [15:0] sd_buff_din_3,
	output wire        [15:0] sd_buff_din_4,
	output wire        [15:0] sd_buff_din_5,
	output wire        [15:0] sd_buff_din_6,
	input  wire               sd_buff_wr,

	output wire               DDRAM_CLK,
	input  wire               DDRAM_BUSY,
	output wire         [7:0] DDRAM_BURSTCNT,
	output wire        [28:0] DDRAM_ADDR,
	input  wire        [63:0] DDRAM_DOUT,
	input  wire               DDRAM_DOUT_READY,
	output wire               DDRAM_RD,
	output wire        [63:0] DDRAM_DIN,
	output wire         [7:0] DDRAM_BE,
	output wire               DDRAM_WE,

	output wire               ce_pixel,
	output wire         [7:0] vga_r,
	output wire         [7:0] vga_g,
	output wire         [7:0] vga_b,
	output wire               vga_hs,
	output wire               vga_vs,
	output wire               vga_de,
	output wire               new_vmode,
	output wire signed [15:0] audio_l,
	output wire signed [15:0] audio_r,
	output wire               power_off_req,
	output wire        [31:0] dbg_pc,
	output wire        [15:0] dbg_iop0_pc,
	output wire        [15:0] dbg_iop1_pc,
	output wire        [31:0] sdram_proto_errors
);

	wire [31:0] sd_lba[7];
	wire  [5:0] sd_blk_cnt[7];
	wire [15:0] sd_buff_din[7];

	assign sd_lba_0 = sd_lba[0]; assign sd_blk_cnt_0 = sd_blk_cnt[0]; assign sd_buff_din_0 = sd_buff_din[0];
	assign sd_lba_1 = sd_lba[1]; assign sd_blk_cnt_1 = sd_blk_cnt[1]; assign sd_buff_din_1 = sd_buff_din[1];
	assign sd_lba_2 = sd_lba[2]; assign sd_blk_cnt_2 = sd_blk_cnt[2]; assign sd_buff_din_2 = sd_buff_din[2];
	assign sd_lba_3 = sd_lba[3]; assign sd_blk_cnt_3 = sd_blk_cnt[3]; assign sd_buff_din_3 = sd_buff_din[3];
	assign sd_lba_4 = sd_lba[4]; assign sd_blk_cnt_4 = sd_blk_cnt[4]; assign sd_buff_din_4 = sd_buff_din[4];
	assign sd_lba_5 = sd_lba[5]; assign sd_blk_cnt_5 = sd_blk_cnt[5]; assign sd_buff_din_5 = sd_buff_din[5];
	assign sd_lba_6 = sd_lba[6]; assign sd_blk_cnt_6 = sd_blk_cnt[6]; assign sd_buff_din_6 = sd_buff_din[6];

	tri  [15:0] SDRAM_DQ;
	wire [12:0] SDRAM_A;
	wire        SDRAM_DQML;
	wire        SDRAM_DQMH;
	wire  [1:0] SDRAM_BA;
	wire        SDRAM_nCS;
	wire        SDRAM_nWE;
	wire        SDRAM_nRAS;
	wire        SDRAM_nCAS;
	wire        SDRAM_CKE;
	wire        SDRAM_CLK;

	wire        nvram_load_busy_nc;

	iifx_machine u_machine (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.clk_ram_ph        (clk_ram_ph),
		.clk_vid_100       (clk_vid_100),
		.reset             (reset),
		.cold_reset        (cold_reset),
		.cfg_ram_size_sel  (cfg_ram_size_sel),
		.cfg_monitor_sense (cfg_monitor_sense),
		.cfg_rpu_enable    (cfg_rpu_enable),
		.cfg_addr32_en     (1'b0),
		.nvram_save_req    (1'b0),
		.nvram_load_busy   (nvram_load_busy_nc),
		.host_timestamp    (host_timestamp),
		.ioctl_download    (ioctl_download),
		.ioctl_index       (ioctl_index),
		.ioctl_wr          (ioctl_wr),
		.ioctl_addr        (ioctl_addr),
		.ioctl_dout        (ioctl_dout),
		.ioctl_wait        (ioctl_wait),
		.ps2_key           (ps2_key),
		.ps2_mouse         (ps2_mouse),
		.uart_rxd          (uart_rxd),
		.uart_txd          (uart_txd),
		.uart_cts          (uart_cts),
		.uart_rts          (uart_rts),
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
		.ce_pixel          (ce_pixel),
		.vga_r             (vga_r),
		.vga_g             (vga_g),
		.vga_b             (vga_b),
		.vga_hs            (vga_hs),
		.vga_vs            (vga_vs),
		.vga_de            (vga_de),
		.new_vmode         (new_vmode),
		.audio_l           (audio_l),
		.audio_r           (audio_r),
		.power_off_req     (power_off_req),
		.dbg_pc            (dbg_pc)
	);

	wire [15:0] r0_dq_out, r1_dq_out;
	wire        r0_dq_oe,  r1_dq_oe;
	wire [31:0] r0_errs,   r1_errs;

	assign SDRAM_DQ = r0_dq_oe ? r0_dq_out : 16'hZZZZ;
	assign SDRAM_DQ = r1_dq_oe ? r1_dq_out : 16'hZZZZ;
	assign sdram_proto_errors = r0_errs + r1_errs + ((r0_dq_oe && r1_dq_oe) ? 32'd1 : 32'd0);
	assign dbg_iop0_pc = u_machine.iop0_scc.cpu_addr;
	assign dbg_iop1_pc = u_machine.iop1_swim.cpu_addr;

	sdram_rank_model u_rank0 (
		.clk          (SDRAM_CLK),
		.cke          (SDRAM_CKE),
		.nCS          (SDRAM_nCS),
		.nRAS         (SDRAM_nRAS),
		.nCAS         (SDRAM_nCAS),
		.nWE          (SDRAM_nWE),
		.ba           (SDRAM_BA),
		.a            (SDRAM_A),
		.dqmh         (SDRAM_DQMH),
		.dqml         (SDRAM_DQML),
		.dq_in        (SDRAM_DQ),
		.dq_out       (r0_dq_out),
		.dq_oe        (r0_dq_oe),
		.proto_errors (r0_errs)
	);

	sdram_rank_model u_rank1 (
		.clk          (SDRAM_CLK),
		.cke          (SDRAM_CKE),
		.nCS          (~SDRAM_nCS),
		.nRAS         (SDRAM_nRAS),
		.nCAS         (SDRAM_nCAS),
		.nWE          (SDRAM_nWE),
		.ba           (SDRAM_BA),
		.a            (SDRAM_A),
		.dqmh         (SDRAM_DQMH),
		.dqml         (SDRAM_DQML),
		.dq_in        (SDRAM_DQ),
		.dq_out       (r1_dq_out),
		.dq_oe        (r1_dq_oe),
		.proto_errors (r1_errs)
	);

	wire _unused_ok = &{1'b0, nvram_load_busy_nc};

endmodule
