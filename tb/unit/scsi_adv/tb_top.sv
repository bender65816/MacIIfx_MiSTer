module tb_top (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_20m,
	input  wire        ce_10m,

	// 68030 Slave Port
	input  wire        scsi_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire [14:0] cpu_addr,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] scsi_rdata,
	output wire        scsi_dsack0_n,
	output wire        scsi_dsack1_n,
	output wire        scsi_berr_n,
	output wire        scsi_irq,

	// 32-bit Bus-Master DMA Port
	output wire        dma_req,
	output wire        dma_we,
	output wire [31:0] dma_addr,
	output wire  [3:0] dma_be,
	output wire [31:0] dma_wdata,
	input  wire [31:0] dma_rdata,
	input  wire        dma_ack,
	input  wire        dma_berr,

	// MiSTer hps_io WIDE=1 block interface
	input  wire  [3:0] img_mounted,
	input  wire        img_readonly,
	input  wire [63:0] img_size,
	output wire [31:0] sd_lba_0,
	output wire [31:0] sd_lba_1,
	output wire [31:0] sd_lba_2,
	output wire [31:0] sd_lba_3,
	output wire  [5:0] sd_blk_cnt_0,
	output wire  [5:0] sd_blk_cnt_1,
	output wire  [5:0] sd_blk_cnt_2,
	output wire  [5:0] sd_blk_cnt_3,
	output wire  [3:0] sd_rd,
	output wire  [3:0] sd_wr,
	input  wire  [3:0] sd_ack,
	input  wire [12:0] sd_buff_addr,
	input  wire [15:0] sd_buff_dout,
	output wire [15:0] sd_buff_din_0,
	output wire [15:0] sd_buff_din_1,
	output wire [15:0] sd_buff_din_2,
	output wire [15:0] sd_buff_din_3,
	input  wire        sd_buff_wr
);
	wire       bus_rst;
	wire       bus_sel;
	wire       bus_bsy_i;
	wire       bus_atn;
	wire       bus_ack;
	wire [7:0] bus_data_i;
	wire       bus_data_oe;
	wire       bus_bsy_t;
	wire       bus_req_t;
	wire       bus_msg_t;
	wire       bus_cd_t;
	wire       bus_io_t;
	wire [7:0] bus_data_t;

	scsi_dma_344s0064 u_dma (
		.clk_40        (clk_40),
		.reset         (reset),
		.ce_20m        (ce_20m),
		.ce_10m        (ce_10m),
		.scsi_cs       (scsi_cs),
		.cpu_as_n      (cpu_as_n),
		.cpu_ds_n      (cpu_ds_n),
		.cpu_rw        (cpu_rw),
		.cpu_siz       (cpu_siz),
		.cpu_addr      (cpu_addr),
		.cpu_wdata     (cpu_wdata),
		.scsi_rdata    (scsi_rdata),
		.scsi_dsack0_n (scsi_dsack0_n),
		.scsi_dsack1_n (scsi_dsack1_n),
		.scsi_berr_n   (scsi_berr_n),
		.scsi_irq      (scsi_irq),
		.dma_req       (dma_req),
		.dma_we        (dma_we),
		.dma_addr      (dma_addr),
		.dma_be        (dma_be),
		.dma_wdata     (dma_wdata),
		.dma_rdata     (dma_rdata),
		.dma_ack       (dma_ack),
		.dma_berr      (dma_berr),
		.bus_rst       (bus_rst),
		.bus_sel       (bus_sel),
		.bus_bsy_i     (bus_bsy_i),
		.bus_atn       (bus_atn),
		.bus_ack       (bus_ack),
		.bus_data_i    (bus_data_i),
		.bus_data_oe   (bus_data_oe),
		.bus_bsy_t     (bus_bsy_t),
		.bus_req_t     (bus_req_t),
		.bus_msg_t     (bus_msg_t),
		.bus_cd_t      (bus_cd_t),
		.bus_io_t      (bus_io_t),
		.bus_data_t    (bus_data_t)
	);

	scsi_targets u_targets (
		.clk_40        (clk_40),
		.reset         (reset),
		.bus_rst       (bus_rst),
		.bus_sel       (bus_sel),
		.bus_bsy_i     (bus_bsy_i),
		.bus_atn       (bus_atn),
		.bus_ack       (bus_ack),
		.bus_data_i    (bus_data_i),
		.bus_data_oe   (bus_data_oe),
		.bus_bsy_t     (bus_bsy_t),
		.bus_req_t     (bus_req_t),
		.bus_msg_t     (bus_msg_t),
		.bus_cd_t      (bus_cd_t),
		.bus_io_t      (bus_io_t),
		.bus_data_t    (bus_data_t),
		.img_mounted   (img_mounted),
		.img_readonly  (img_readonly),
		.img_size      (img_size),
		.sd_lba_0      (sd_lba_0),
		.sd_lba_1      (sd_lba_1),
		.sd_lba_2      (sd_lba_2),
		.sd_lba_3      (sd_lba_3),
		.sd_blk_cnt_0  (sd_blk_cnt_0),
		.sd_blk_cnt_1  (sd_blk_cnt_1),
		.sd_blk_cnt_2  (sd_blk_cnt_2),
		.sd_blk_cnt_3  (sd_blk_cnt_3),
		.sd_rd         (sd_rd),
		.sd_wr         (sd_wr),
		.sd_ack        (sd_ack),
		.sd_buff_addr  (sd_buff_addr),
		.sd_buff_dout  (sd_buff_dout),
		.sd_buff_din_0 (sd_buff_din_0),
		.sd_buff_din_1 (sd_buff_din_1),
		.sd_buff_din_2 (sd_buff_din_2),
		.sd_buff_din_3 (sd_buff_din_3),
		.sd_buff_wr    (sd_buff_wr)
	);
endmodule
