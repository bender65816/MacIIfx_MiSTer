// Multi-target SCSI-2 subsystem: 3x HDDs (SCSI IDs 0, 1, 2) + 1x AppleCD 300 CD-ROM (SCSI ID 3).
// Connects to hps_io WIDE=1 block slots 2..5 (local indices 0..3; sd_blk_cnt <= 7).
module scsi_targets (
	input  wire        clk_40,
	input  wire        reset,

	// SCSI Physical Bus from 344S0064-C Initiator
	input  wire        bus_rst,
	input  wire        bus_sel,
	input  wire        bus_bsy_i,
	input  wire        bus_atn,
	input  wire        bus_ack,
	input  wire  [7:0] bus_data_i,
	input  wire        bus_data_oe,
	output wire        bus_bsy_t,
	output wire        bus_req_t,
	output wire        bus_msg_t,
	output wire        bus_cd_t,
	output wire        bus_io_t,
	output wire  [7:0] bus_data_t,

	// MiSTer hps_io WIDE=1 block interface for 4 drives (0=ID0 HDD, 1=ID1 HDD, 2=ID2 HDD, 3=ID3 CD-ROM)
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
	assign bus_bsy_t     = 1'b0;
	assign bus_req_t     = 1'b0;
	assign bus_msg_t     = 1'b0;
	assign bus_cd_t      = 1'b0;
	assign bus_io_t      = 1'b0;
	assign bus_data_t    = 8'h00;
	assign sd_lba_0      = 32'h0;
	assign sd_lba_1      = 32'h0;
	assign sd_lba_2      = 32'h0;
	assign sd_lba_3      = 32'h0;
	assign sd_blk_cnt_0  = 6'd0;
	assign sd_blk_cnt_1  = 6'd0;
	assign sd_blk_cnt_2  = 6'd0;
	assign sd_blk_cnt_3  = 6'd0;
	assign sd_rd         = 4'h0;
	assign sd_wr         = 4'h0;
	assign sd_buff_din_0 = 16'h0;
	assign sd_buff_din_1 = 16'h0;
	assign sd_buff_din_2 = 16'h0;
	assign sd_buff_din_3 = 16'h0;
	wire _unused_ok = &{1'b0, clk_40, reset, bus_rst, bus_sel, bus_bsy_i, bus_atn, bus_ack,
		bus_data_i, bus_data_oe, img_mounted, img_readonly, img_size, sd_ack,
		sd_buff_addr, sd_buff_dout, sd_buff_wr};
endmodule
