// Multi-target SCSI-2 subsystem: 3x HDDs (SCSI IDs 0, 1, 2) + 1x AppleCD 300 CD-ROM (SCSI ID 3).
// Connects to hps_io WIDE=1 block slots 2..5 (local indices 0..3; sd_blk_cnt <= 7).
// Reference: ANSI X3.131-1994 (SCSI-2), AppleCD 300 / Sony CDU-8003A Command Set.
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

	// SCSI-2 Bus Phases {MSG, C/D, I/O}
	localparam [2:0] PH_DATA_OUT = 3'b000;
	localparam [2:0] PH_DATA_IN  = 3'b001;
	localparam [2:0] PH_COMMAND  = 3'b010;
	localparam [2:0] PH_STATUS   = 3'b011;
	localparam [2:0] PH_MSG_OUT  = 3'b110;
	localparam [2:0] PH_MSG_IN   = 3'b111;

	// SCSI Status Bytes
	localparam [7:0] STAT_GOOD   = 8'h00;
	localparam [7:0] STAT_CHECK  = 8'h02;

	// Synthetic Data-In response types
	localparam [2:0] SYN_NONE    = 3'd0;
	localparam [2:0] SYN_INQUIRY = 3'd1;
	localparam [2:0] SYN_SENSE   = 3'd2;
	localparam [2:0] SYN_CAP     = 3'd3;
	localparam [2:0] SYN_MSENSE  = 3'd4;
	localparam [2:0] SYN_SUBCH   = 3'd5;
	localparam [2:0] SYN_TOC     = 3'd6;

	// Target FSM states (>16 states -> explicit user encoding for Cyclone V)
	localparam [4:0] ST_BUS_FREE     = 5'd0;
	localparam [4:0] ST_SEL_WAIT     = 5'd1;
	localparam [4:0] ST_MSG_OUT      = 5'd2;
	localparam [4:0] ST_CMD          = 5'd3;
	localparam [4:0] ST_EXEC         = 5'd4;
	localparam [4:0] ST_MSF_CALC     = 5'd5;
	localparam [4:0] ST_DATA_IN_SYN  = 5'd6;
	localparam [4:0] ST_SD_RD_REQ    = 5'd7;
	localparam [4:0] ST_SD_RD_WAIT   = 5'd8;
	localparam [4:0] ST_DATA_IN_BLK  = 5'd9;
	localparam [4:0] ST_DATA_OUT_BLK = 5'd10;
	localparam [4:0] ST_SD_WR_REQ    = 5'd11;
	localparam [4:0] ST_SD_WR_WAIT   = 5'd12;
	localparam [4:0] ST_DATA_OUT_DRN = 5'd13;
	localparam [4:0] ST_STATUS       = 5'd14;
	localparam [4:0] ST_MSG_IN       = 5'd15;
	localparam [4:0] ST_BUS_FREE_WT  = 5'd16;

	(* syn_encoding = "user" *) reg [4:0] state;

	// Split 2048B M10K sector buffer: lo = even bytes (sd_buff[7:0]), hi = odd bytes (sd_buff[15:8])
	// hps_io SD transfers and SCSI bus byte transfers are strictly time-disjoint, allowing
	// single-write/single-read Simple Dual-Port M10K inference (2 M10Ks total).
	(* ramstyle = "M10K" *) reg [7:0] sec_buf_lo [0:1023];
	(* ramstyle = "M10K" *) reg [7:0] sec_buf_hi [0:1023];

	reg [7:0] buf_rd_lo;
	reg [7:0] buf_rd_hi;

	reg        scsi_buf_we_lo;
	reg        scsi_buf_we_hi;
	reg  [9:0] scsi_buf_waddr;
	reg  [7:0] scsi_buf_wdata;
	reg [11:0] buf_byte_idx;
	reg        m10k_valid;

	wire [9:0] buf_waddr    = sd_buff_wr ? sd_buff_addr[9:0] : scsi_buf_waddr;
	wire [7:0] buf_wdata_lo = sd_buff_wr ? sd_buff_dout[7:0]  : scsi_buf_wdata;
	wire [7:0] buf_wdata_hi = sd_buff_wr ? sd_buff_dout[15:8] : scsi_buf_wdata;
	wire       buf_we_lo    = sd_buff_wr | scsi_buf_we_lo;
	wire       buf_we_hi    = sd_buff_wr | scsi_buf_we_hi;
	wire [9:0] buf_raddr    = ((state == ST_SD_WR_REQ) || (state == ST_SD_WR_WAIT))
	                        ? sd_buff_addr[9:0]
	                        : buf_byte_idx[10:1];

	// Reset-free Simple Dual-Port M10K inference blocks
	always @(posedge clk_40) begin
		if (buf_we_lo)
			sec_buf_lo[buf_waddr] <= buf_wdata_lo;
		buf_rd_lo <= sec_buf_lo[buf_raddr];
	end

	always @(posedge clk_40) begin
		if (buf_we_hi)
			sec_buf_hi[buf_waddr] <= buf_wdata_hi;
		buf_rd_hi <= sec_buf_hi[buf_raddr];
	end

	wire [7:0] hps_rd_lo  = buf_rd_lo;
	wire [7:0] hps_rd_hi  = buf_rd_hi;
	wire [7:0] scsi_rd_lo = buf_rd_lo;
	wire [7:0] scsi_rd_hi = buf_rd_hi;

	// Per-drive persistent metadata
	reg  [3:0] prev_img_mounted;
	reg  [3:0] drv_present;
	reg  [3:0] drv_ro;
	reg  [3:0] drv_ua;
	reg [31:0] drv_blocks [0:3];
	reg  [7:0] drv_sense_key  [0:3];
	reg  [7:0] drv_sense_asc  [0:3];
	reg  [7:0] drv_sense_ascq [0:3];

	// Active transaction state
	reg  [1:0] cur_id;
	reg  [2:0] cur_lun;
	reg        had_identify;
	reg  [2:0] phase_r;
	reg        bsy_r;
	reg        req_r;
	reg        hsk_phase;
	reg  [7:0] data_t_r;
	reg  [7:0] status_r;

	reg  [7:0] cdb [0:11];
	reg  [3:0] cdb_idx;
	reg  [3:0] cdb_len;

	reg  [2:0] syn_type;
	reg  [7:0] syn_idx;
	reg  [7:0] syn_len;
	reg  [5:0] ms_page_code;
	reg        ms_dbd;
	reg        toc_msf;

	reg [31:0] xfer_lba;
	reg [15:0] xfer_blks;
	reg  [7:0] drain_rem;

	// CD-ROM lead-out MSF calculator registers
	reg [23:0] msf_rem;
	reg  [7:0] msf_min;
	reg  [7:0] msf_sec;
	reg  [7:0] msf_frm;

	// hps_io SD block request registers
	reg [31:0] sd_lba_r;
	reg  [5:0] sd_blk_cnt_r;
	reg  [3:0] sd_rd_r;
	reg  [3:0] sd_wr_r;

	// Current drive helpers
	wire        is_cd      = (cur_id == 2'd3);
	wire [31:0] cur_blocks = drv_blocks[cur_id];
	wire        cur_pres   = drv_present[cur_id];
	wire        cur_ro     = drv_ro[cur_id];
	wire        cur_ua     = drv_ua[cur_id];
	wire [11:0] blk_bytes  = is_cd ? 12'd2048 : 12'd512;
	wire  [2:0] eff_lun    = had_identify ? cur_lun : cdb[1][7:5];

	// Selection decode: IDs 0..2 respond when mounted; ID 3 (CD-ROM) always responds
	wire sel_id0 = bus_data_i[0] && drv_present[0];
	wire sel_id1 = bus_data_i[1] && drv_present[1];
	wire sel_id2 = bus_data_i[2] && drv_present[2];
	wire sel_id3 = bus_data_i[3];
	wire sel_hit = sel_id0 || sel_id1 || sel_id2 || sel_id3;
	wire [1:0] sel_id = sel_id0 ? 2'd0 :
	                    sel_id1 ? 2'd1 :
	                    sel_id2 ? 2'd2 : 2'd3;

	// CDB length from opcode group (cdb[0][7:5])
	function [3:0] get_cdb_len(input [2:0] op_grp);
		case (op_grp)
			3'b000:  get_cdb_len = 4'd6;
			3'b001:  get_cdb_len = 4'd10;
			3'b010:  get_cdb_len = 4'd10;
			3'b101:  get_cdb_len = 4'd12;
			default: get_cdb_len = 4'd6;
		endcase
	endfunction

	// Mode Sense page byte helper
	function [7:0] ms_page_byte(
		input [5:0] pg,
		input [4:0] off,
		input       cd_mode,
		input [24:0] blks_div128
	);
		reg [23:0] cyls;
		begin
			cyls = (blks_div128 == 25'd0) ? 24'd1 : blks_div128[23:0];
			ms_page_byte = 8'h00;
			case (pg)
				6'h01: begin // Read-Write Error Recovery (12B)
					case (off)
						5'd0:  ms_page_byte = 8'h01;
						5'd1:  ms_page_byte = 8'h0A;
						5'd3:  ms_page_byte = 8'h03;
						5'd8:  ms_page_byte = 8'h03;
						default: ms_page_byte = 8'h00;
					endcase
				end
				6'h02: begin // Disconnect-Reconnect (16B)
					case (off)
						5'd0:  ms_page_byte = 8'h02;
						5'd1:  ms_page_byte = 8'h0E;
						5'd2:  ms_page_byte = 8'h80;
						5'd3:  ms_page_byte = 8'h80;
						5'd5:  ms_page_byte = 8'h0A;
						default: ms_page_byte = 8'h00;
					endcase
				end
				6'h03: begin // Format Device (24B)
					case (off)
						5'd0:  ms_page_byte = 8'h03;
						5'd1:  ms_page_byte = 8'h16;
						5'd11: ms_page_byte = 8'd32;               // sectors/track = 32
						5'd12: ms_page_byte = cd_mode ? 8'h08 : 8'h02; // bytes/sector hi
						5'd13: ms_page_byte = 8'h00;               // bytes/sector lo
						5'd15: ms_page_byte = 8'h01;               // interleave = 1
						5'd20: ms_page_byte = 8'h40;               // HSEC
						default: ms_page_byte = 8'h00;
					endcase
				end
				6'h04: begin // Rigid Disk Geometry (24B)
					case (off)
						5'd0:  ms_page_byte = 8'h04;
						5'd1:  ms_page_byte = 8'h16;
						5'd2:  ms_page_byte = cyls[23:16];
						5'd3:  ms_page_byte = cyls[15:8];
						5'd4:  ms_page_byte = cyls[7:0];
						5'd5:  ms_page_byte = 8'd4;                // heads = 4
						5'd20: ms_page_byte = 8'h0E;               // 3600 RPM hi
						5'd21: ms_page_byte = 8'h10;               // 3600 RPM lo
						default: ms_page_byte = 8'h00;
					endcase
				end
				6'h0E: begin // CD-ROM Audio Control (16B)
					case (off)
						5'd0:  ms_page_byte = 8'h0E;
						5'd1:  ms_page_byte = 8'h0E;
						5'd2:  ms_page_byte = 8'h04;               // IMMED
						5'd7:  ms_page_byte = 8'h4B;               // 75 blocks/sec
						5'd8:  ms_page_byte = 8'h01;               // port 0 -> ch 0
						5'd9:  ms_page_byte = 8'hFF;               // vol 0
						5'd10: ms_page_byte = 8'h02;               // port 1 -> ch 1
						5'd11: ms_page_byte = 8'hFF;               // vol 1
						default: ms_page_byte = 8'h00;
					endcase
				end
				6'h30: begin // Apple Vendor Page (24B: $30, $16, "APPLE COMPUTER, INC   ")
					case (off)
						5'd0:  ms_page_byte = 8'h30;
						5'd1:  ms_page_byte = 8'h16;
						5'd2:  ms_page_byte = "A";
						5'd3:  ms_page_byte = "P";
						5'd4:  ms_page_byte = "P";
						5'd5:  ms_page_byte = "L";
						5'd6:  ms_page_byte = "E";
						5'd7:  ms_page_byte = " ";
						5'd8:  ms_page_byte = "C";
						5'd9:  ms_page_byte = "O";
						5'd10: ms_page_byte = "M";
						5'd11: ms_page_byte = "P";
						5'd12: ms_page_byte = "U";
						5'd13: ms_page_byte = "T";
						5'd14: ms_page_byte = "E";
						5'd15: ms_page_byte = "R";
						5'd16: ms_page_byte = ",";
						5'd17: ms_page_byte = " ";
						5'd18: ms_page_byte = "I";
						5'd19: ms_page_byte = "N";
						5'd20: ms_page_byte = "C";
						5'd21: ms_page_byte = " ";
						5'd22: ms_page_byte = " ";
						5'd23: ms_page_byte = " ";
						default: ms_page_byte = 8'h00;
					endcase
				end
				default: ms_page_byte = 8'h00;
			endcase
		end
	endfunction

	// Mode Sense total response length (before alloc clamp)
	reg [7:0] ms_total_len;
	always @(*) begin
		reg [7:0] hdr_len;
		reg [7:0] pg_len;
		hdr_len = ms_dbd ? 8'd4 : 8'd12;
		case (ms_page_code)
			6'h00:   pg_len = 8'd0;
			6'h01:   pg_len = 8'd12;
			6'h02:   pg_len = 8'd16;
			6'h03:   pg_len = 8'd24;
			6'h04:   pg_len = 8'd24;
			6'h0E:   pg_len = 8'd16;
			6'h30:   pg_len = 8'd24;
			6'h3F:   pg_len = is_cd ? 8'd68 : 8'd100; // CD: 01+02+0E+30; HDD: 01+02+03+04+30
			default: pg_len = 8'd0;
		endcase
		ms_total_len = hdr_len + pg_len;
	end

	// Combinational synthetic Data-In byte generator
	reg [7:0] syn_byte;
	always @(*) begin
		reg [31:0] last_lba;
		reg  [7:0] hdr_len;
		reg  [7:0] rel_idx;
		syn_byte = 8'h00;
		last_lba = (cur_blocks != 32'd0) ? (cur_blocks - 32'd1) : 32'd0;
		hdr_len  = ms_dbd ? 8'd4 : 8'd12;
		rel_idx  = syn_idx - hdr_len;

		case (syn_type)
			SYN_INQUIRY: begin
				if (is_cd) begin
					// Sony CDU-8003A / AppleCD 300
					case (syn_idx)
						8'd0:  syn_byte = (eff_lun != 3'd0) ? 8'h7F : 8'h05;
						8'd1:  syn_byte = 8'h80; // Removable
						8'd2:  syn_byte = 8'h02; // SCSI-2
						8'd3:  syn_byte = 8'h02; // SCSI-2 response format
						8'd4:  syn_byte = 8'd31; // Additional length
						8'd8:  syn_byte = "S";
						8'd9:  syn_byte = "O";
						8'd10: syn_byte = "N";
						8'd11: syn_byte = "Y";
						8'd12: syn_byte = " ";
						8'd13: syn_byte = " ";
						8'd14: syn_byte = " ";
						8'd15: syn_byte = " ";
						8'd16: syn_byte = "C";
						8'd17: syn_byte = "D";
						8'd18: syn_byte = "-";
						8'd19: syn_byte = "R";
						8'd20: syn_byte = "O";
						8'd21: syn_byte = "M";
						8'd22: syn_byte = " ";
						8'd23: syn_byte = "C";
						8'd24: syn_byte = "D";
						8'd25: syn_byte = "U";
						8'd26: syn_byte = "-";
						8'd27: syn_byte = "8";
						8'd28: syn_byte = "0";
						8'd29: syn_byte = "0";
						8'd30: syn_byte = "3";
						8'd31: syn_byte = "A";
						8'd32: syn_byte = "1";
						8'd33: syn_byte = ".";
						8'd34: syn_byte = "9";
						8'd35: syn_byte = "a";
						default: syn_byte = 8'h00;
					endcase
				end else begin
					// Quantum LP105S (Apple-certified HDD string for Apple HD SC Setup)
					case (syn_idx)
						8'd0:  syn_byte = (eff_lun != 3'd0) ? 8'h7F : 8'h00;
						8'd1:  syn_byte = 8'h00; // Fixed
						8'd2:  syn_byte = 8'h02; // SCSI-2
						8'd3:  syn_byte = 8'h02; // SCSI-2 response format
						8'd4:  syn_byte = 8'd31; // Additional length
						8'd8:  syn_byte = "Q";
						8'd9:  syn_byte = "U";
						8'd10: syn_byte = "A";
						8'd11: syn_byte = "N";
						8'd12: syn_byte = "T";
						8'd13: syn_byte = "U";
						8'd14: syn_byte = "M";
						8'd15: syn_byte = " ";
						8'd16: syn_byte = "L";
						8'd17: syn_byte = "P";
						8'd18: syn_byte = "1";
						8'd19: syn_byte = "0";
						8'd20: syn_byte = "5";
						8'd21: syn_byte = "S";
						8'd22: syn_byte = " ";
						8'd23: syn_byte = "9";
						8'd24: syn_byte = "1";
						8'd25: syn_byte = "0";
						8'd26: syn_byte = "1";
						8'd27: syn_byte = "0";
						8'd28: syn_byte = "9";
						8'd29: syn_byte = "4";
						8'd30: syn_byte = "0";
						8'd31: syn_byte = "5";
						8'd32: syn_byte = "3";
						8'd33: syn_byte = ".";
						8'd34: syn_byte = "1";
						8'd35: syn_byte = " ";
						default: syn_byte = 8'h00;
					endcase
				end
			end

			SYN_SENSE: begin
				case (syn_idx)
					8'd0:  syn_byte = 8'h70; // Current error, fixed format
					8'd2:  syn_byte = (eff_lun != 3'd0) ? 8'h05 :
					                  (cur_ua ? 8'h06 : drv_sense_key[cur_id]);
					8'd7:  syn_byte = 8'd10; // Additional sense length (18B total)
					8'd12: syn_byte = (eff_lun != 3'd0) ? 8'h25 :
					                  (cur_ua ? 8'h28 : drv_sense_asc[cur_id]);
					8'd13: syn_byte = (eff_lun != 3'd0) ? 8'h00 :
					                  (cur_ua ? 8'h00 : drv_sense_ascq[cur_id]);
					default: syn_byte = 8'h00;
				endcase
			end

			SYN_CAP: begin
				case (syn_idx)
					8'd0: syn_byte = last_lba[31:24];
					8'd1: syn_byte = last_lba[23:16];
					8'd2: syn_byte = last_lba[15:8];
					8'd3: syn_byte = last_lba[7:0];
					8'd4: syn_byte = 8'h00;
					8'd5: syn_byte = 8'h00;
					8'd6: syn_byte = is_cd ? 8'h08 : 8'h02; // 2048 vs 512
					8'd7: syn_byte = 8'h00;
					default: syn_byte = 8'h00;
				endcase
			end

			SYN_MSENSE: begin
				if (syn_idx < 8'd4) begin
					case (syn_idx)
						8'd0: syn_byte = ms_total_len - 8'd1;
						8'd1: syn_byte = is_cd ? 8'h01 : 8'h00;
						8'd2: syn_byte = cur_ro ? 8'h80 : 8'h00;
						8'd3: syn_byte = ms_dbd ? 8'd0 : 8'd8;
						default: syn_byte = 8'h00;
					endcase
				end else if (!ms_dbd && (syn_idx < 8'd12)) begin
					case (syn_idx)
						8'd4:  syn_byte = 8'h00;
						8'd5:  syn_byte = cur_blocks[23:16];
						8'd6:  syn_byte = cur_blocks[15:8];
						8'd7:  syn_byte = cur_blocks[7:0];
						8'd8:  syn_byte = 8'h00;
						8'd9:  syn_byte = 8'h00;
						8'd10: syn_byte = is_cd ? 8'h08 : 8'h02;
						8'd11: syn_byte = 8'h00;
						default: syn_byte = 8'h00;
					endcase
				end else if (ms_page_code == 6'h3F) begin
					if (is_cd) begin
						// CD-ROM all pages: $01(12), $02(16), $0E(16), $30(24)
						if (rel_idx < 8'd12)
							syn_byte = ms_page_byte(6'h01, rel_idx[4:0], 1'b1, cur_blocks[31:7]);
						else if (rel_idx < 8'd28)
							syn_byte = ms_page_byte(6'h02, rel_idx[4:0] - 5'd12, 1'b1, cur_blocks[31:7]);
						else if (rel_idx < 8'd44)
							syn_byte = ms_page_byte(6'h0E, rel_idx[4:0] - 5'd28, 1'b1, cur_blocks[31:7]);
						else
							syn_byte = ms_page_byte(6'h30, 5'(rel_idx - 8'd44), 1'b1, cur_blocks[31:7]);
					end else begin
						// HDD all pages: $01(12), $02(16), $03(24), $04(24), $30(24)
						if (rel_idx < 8'd12)
							syn_byte = ms_page_byte(6'h01, rel_idx[4:0], 1'b0, cur_blocks[31:7]);
						else if (rel_idx < 8'd28)
							syn_byte = ms_page_byte(6'h02, rel_idx[4:0] - 5'd12, 1'b0, cur_blocks[31:7]);
						else if (rel_idx < 8'd52)
							syn_byte = ms_page_byte(6'h03, 5'(rel_idx - 8'd28), 1'b0, cur_blocks[31:7]);
						else if (rel_idx < 8'd76)
							syn_byte = ms_page_byte(6'h04, 5'(rel_idx - 8'd52), 1'b0, cur_blocks[31:7]);
						else
							syn_byte = ms_page_byte(6'h30, 5'(rel_idx - 8'd76), 1'b0, cur_blocks[31:7]);
					end
				end else begin
					syn_byte = ms_page_byte(ms_page_code, rel_idx[4:0], is_cd, cur_blocks[31:7]);
				end
			end

			SYN_SUBCH: begin
				case (syn_idx)
					8'd1: syn_byte = 8'h15; // No current audio status
					8'd3: syn_byte = 8'd12; // Sub-channel data length
					8'd4: syn_byte = 8'h01; // Current position format
					8'd5: syn_byte = 8'h14; // ADR=1, CTRL=4 (data track)
					8'd6: syn_byte = 8'h01; // Track 1
					8'd7: syn_byte = 8'h01; // Index 1
					default: syn_byte = 8'h00;
				endcase
			end

			SYN_TOC: begin
				case (syn_idx)
					8'd0:  syn_byte = 8'h00;
					8'd1:  syn_byte = 8'd18; // TOC data length = 18
					8'd2:  syn_byte = 8'd1;  // First track = 1
					8'd3:  syn_byte = 8'd1;  // Last track = 1
					// Track 1 descriptor
					8'd5:  syn_byte = 8'h14; // ADR=1, CTRL=4 (data)
					8'd6:  syn_byte = 8'h01; // Track 1
					8'd10: syn_byte = toc_msf ? 8'd2 : 8'd0; // 00:02:00 MSF or LBA 0
					// Lead-out descriptor
					8'd13: syn_byte = 8'h14;
					8'd14: syn_byte = 8'hAA; // Lead-out track
					8'd16: syn_byte = toc_msf ? 8'd0    : cur_blocks[31:24];
					8'd17: syn_byte = toc_msf ? msf_min : cur_blocks[23:16];
					8'd18: syn_byte = toc_msf ? msf_sec : cur_blocks[15:8];
					8'd19: syn_byte = toc_msf ? msf_frm : cur_blocks[7:0];
					default: syn_byte = 8'h00;
				endcase
			end

			default: syn_byte = 8'h00;
		endcase
	end

	// Main target controller
	integer i;
	always @(posedge clk_40) begin
		scsi_buf_we_lo <= 1'b0;
		scsi_buf_we_hi <= 1'b0;

		if (reset) begin
			prev_img_mounted <= 4'h0;
			drv_present      <= 4'h0;
			drv_ro           <= 4'b1000;
			drv_ua           <= 4'h0;
			for (i = 0; i < 4; i = i + 1) begin
				drv_blocks[i]     <= 32'd0;
				drv_sense_key[i]  <= 8'h00;
				drv_sense_asc[i]  <= 8'h00;
				drv_sense_ascq[i] <= 8'h00;
			end
			state            <= ST_BUS_FREE;
			cur_id           <= 2'd0;
			cur_lun          <= 3'd0;
			had_identify     <= 1'b0;
			phase_r          <= 3'b000;
			bsy_r            <= 1'b0;
			req_r            <= 1'b0;
			hsk_phase        <= 1'b0;
			data_t_r         <= 8'h00;
			status_r         <= STAT_GOOD;
			for (i = 0; i < 12; i = i + 1)
				cdb[i]       <= 8'h00;
			cdb_idx          <= 4'd0;
			cdb_len          <= 4'd6;
			syn_type         <= SYN_NONE;
			syn_idx          <= 8'd0;
			syn_len          <= 8'd0;
			ms_page_code     <= 6'h00;
			ms_dbd           <= 1'b0;
			toc_msf          <= 1'b0;
			xfer_lba         <= 32'd0;
			xfer_blks        <= 16'd0;
			drain_rem        <= 8'd0;
			buf_byte_idx     <= 12'd0;
			m10k_valid       <= 1'b0;
			scsi_buf_waddr   <= 10'd0;
			scsi_buf_wdata   <= 8'h00;
			msf_rem          <= 24'd0;
			msf_min          <= 8'd0;
			msf_sec          <= 8'd0;
			msf_frm          <= 8'd0;
			sd_lba_r         <= 32'd0;
			sd_blk_cnt_r     <= 6'd0;
			sd_rd_r          <= 4'h0;
			sd_wr_r          <= 4'h0;
		end else begin
			// Latch per-drive capacity and readonly on img_mounted rising edge
			prev_img_mounted <= img_mounted;
			for (i = 0; i < 4; i = i + 1) begin
				if (img_mounted[i] && !prev_img_mounted[i]) begin
					drv_present[i]    <= (img_size != 64'd0);
					drv_ro[i]         <= (i == 3) ? 1'b1 : img_readonly;
					drv_ua[i]         <= (img_size != 64'd0);
					drv_blocks[i]     <= (i == 3) ? img_size[42:11] : img_size[40:9];
					drv_sense_key[i]  <= 8'h00;
					drv_sense_asc[i]  <= 8'h00;
					drv_sense_ascq[i] <= 8'h00;
				end
			end

			if (bus_rst) begin
				// SCSI Bus Reset: abort active command and assert Unit Attention on mounted drives
				state     <= ST_BUS_FREE;
				bsy_r     <= 1'b0;
				req_r     <= 1'b0;
				hsk_phase <= 1'b0;
				phase_r   <= 3'b000;
				sd_rd_r   <= 4'h0;
				sd_wr_r   <= 4'h0;
				drv_ua    <= drv_present;
				for (i = 0; i < 4; i = i + 1) begin
					drv_sense_key[i]  <= 8'h00;
					drv_sense_asc[i]  <= 8'h00;
					drv_sense_ascq[i] <= 8'h00;
				end
			end else begin
				case (state)
					ST_BUS_FREE: begin
						bsy_r     <= 1'b0;
						req_r     <= 1'b0;
						hsk_phase <= 1'b0;
						phase_r   <= 3'b000;
						if (bus_sel && !bus_bsy_i && sel_hit) begin
							cur_id       <= sel_id;
							cur_lun      <= 3'd0;
							had_identify <= 1'b0;
							bsy_r        <= 1'b1;
							state        <= ST_SEL_WAIT;
						end
					end

					ST_SEL_WAIT: begin
						if (!bus_sel) begin
							hsk_phase <= 1'b0;
							if (bus_atn) begin
								phase_r <= PH_MSG_OUT;
								state   <= ST_MSG_OUT;
							end else begin
								phase_r <= PH_COMMAND;
								cdb_idx <= 4'd0;
								cdb_len <= 4'd6;
								state   <= ST_CMD;
							end
						end
					end

					ST_MSG_OUT: begin
						phase_r <= PH_MSG_OUT;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							if (bus_data_i[7]) begin
								cur_lun      <= bus_data_i[2:0];
								had_identify <= 1'b1;
							end
							if (!bus_atn) begin
								phase_r <= PH_COMMAND;
								cdb_idx <= 4'd0;
								cdb_len <= 4'd6;
								state   <= ST_CMD;
							end
						end
					end

					ST_CMD: begin
						phase_r <= PH_COMMAND;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r        <= 1'b0;
							hsk_phase    <= 1'b0;
							cdb[cdb_idx] <= bus_data_i;
							if (cdb_idx == 4'd0) begin
								cdb_len <= get_cdb_len(bus_data_i[7:5]);
								cdb_idx <= 4'd1;
							end else if ((cdb_idx + 4'd1) >= cdb_len) begin
								state <= ST_EXEC;
							end else begin
								cdb_idx <= cdb_idx + 4'd1;
							end
						end
					end

					ST_EXEC: begin
						status_r  <= STAT_GOOD;
						hsk_phase <= 1'b0;

						// Commands exempt from Unit Attention / Not Ready: INQUIRY & REQUEST SENSE
						if (cdb[0] == 8'h12) begin
							// INQUIRY
							syn_type <= SYN_INQUIRY;
							syn_idx  <= 8'd0;
							syn_len  <= (cdb[4] > 8'd36) ? 8'd36 : cdb[4];
							if (cdb[4] == 8'd0) begin
								phase_r <= PH_STATUS;
								state   <= ST_STATUS;
							end else begin
								phase_r <= PH_DATA_IN;
								state   <= ST_DATA_IN_SYN;
							end
						end else if (cdb[0] == 8'h03) begin
							// REQUEST SENSE
							syn_type <= SYN_SENSE;
							syn_idx  <= 8'd0;
							syn_len  <= (cdb[4] > 8'd18) ? 8'd18 : cdb[4];
							if (cdb[4] == 8'd0) begin
								drv_ua[cur_id]         <= 1'b0;
								drv_sense_key[cur_id]  <= 8'h00;
								drv_sense_asc[cur_id]  <= 8'h00;
								drv_sense_ascq[cur_id] <= 8'h00;
								phase_r <= PH_STATUS;
								state   <= ST_STATUS;
							end else begin
								phase_r <= PH_DATA_IN;
								state   <= ST_DATA_IN_SYN;
							end
						end else if (eff_lun != 3'd0) begin
							// Unsupported LUN -> Illegal Request
							drv_sense_key[cur_id]  <= 8'h05;
							drv_sense_asc[cur_id]  <= 8'h25;
							drv_sense_ascq[cur_id] <= 8'h00;
							status_r <= STAT_CHECK;
							phase_r  <= PH_STATUS;
							state    <= ST_STATUS;
						end else if (cur_ua) begin
							// Unit Attention -> report once and clear
							drv_ua[cur_id]         <= 1'b0;
							drv_sense_key[cur_id]  <= 8'h06;
							drv_sense_asc[cur_id]  <= 8'h28;
							drv_sense_ascq[cur_id] <= 8'h00;
							status_r <= STAT_CHECK;
							phase_r  <= PH_STATUS;
							state    <= ST_STATUS;
						end else begin
							case (cdb[0])
								8'h00: begin // TEST UNIT READY
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end

								8'h04: begin // FORMAT UNIT
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end else if (cur_ro) begin
										drv_sense_key[cur_id]  <= 8'h07;
										drv_sense_asc[cur_id]  <= 8'h27;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end

								8'h08: begin // READ(6)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										xfer_lba  <= {11'd0, cdb[1][4:0], cdb[2], cdb[3]};
										xfer_blks <= (cdb[4] == 8'd0) ? 16'd256 : {8'd0, cdb[4]};
										if (({11'd0, cdb[1][4:0], cdb[2], cdb[3]} +
										     ((cdb[4] == 8'd0) ? 32'd256 : {24'd0, cdb[4]})) > cur_blocks) begin
											drv_sense_key[cur_id]  <= 8'h05;
											drv_sense_asc[cur_id]  <= 8'h21;
											drv_sense_ascq[cur_id] <= 8'h00;
											status_r <= STAT_CHECK;
											phase_r  <= PH_STATUS;
											state    <= ST_STATUS;
										end else begin
											state <= ST_SD_RD_REQ;
										end
									end
								end

								8'h0A: begin // WRITE(6)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if (cur_ro) begin
										drv_sense_key[cur_id]  <= 8'h07;
										drv_sense_asc[cur_id]  <= 8'h27;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										xfer_lba     <= {11'd0, cdb[1][4:0], cdb[2], cdb[3]};
										xfer_blks    <= (cdb[4] == 8'd0) ? 16'd256 : {8'd0, cdb[4]};
										buf_byte_idx <= 12'd0;
										if (({11'd0, cdb[1][4:0], cdb[2], cdb[3]} +
										     ((cdb[4] == 8'd0) ? 32'd256 : {24'd0, cdb[4]})) > cur_blocks) begin
											drv_sense_key[cur_id]  <= 8'h05;
											drv_sense_asc[cur_id]  <= 8'h21;
											drv_sense_ascq[cur_id] <= 8'h00;
											status_r <= STAT_CHECK;
											phase_r  <= PH_STATUS;
											state    <= ST_STATUS;
										end else begin
											phase_r <= PH_DATA_OUT;
											state   <= ST_DATA_OUT_BLK;
										end
									end
								end

								8'h15: begin // MODE SELECT(6)
									if (cdb[4] == 8'd0) begin
										phase_r <= PH_STATUS;
										state   <= ST_STATUS;
									end else begin
										drain_rem <= cdb[4];
										phase_r   <= PH_DATA_OUT;
										state     <= ST_DATA_OUT_DRN;
									end
								end

								8'h1A: begin // MODE SENSE(6)
									ms_page_code <= cdb[2][5:0];
									ms_dbd       <= cdb[1][3];
									case (cdb[2][5:0])
										6'h00, 6'h01, 6'h02, 6'h03, 6'h04, 6'h0E, 6'h30, 6'h3F: begin
											reg [7:0] eff_ms_len;
											reg [7:0] hdr_l;
											reg [7:0] pg_l;
											hdr_l = cdb[1][3] ? 8'd4 : 8'd12;
											case (cdb[2][5:0])
												6'h00:   pg_l = 8'd0;
												6'h01:   pg_l = 8'd12;
												6'h02:   pg_l = 8'd16;
												6'h03:   pg_l = 8'd24;
												6'h04:   pg_l = 8'd24;
												6'h0E:   pg_l = 8'd16;
												6'h30:   pg_l = 8'd24;
												default: pg_l = is_cd ? 8'd68 : 8'd100;
											endcase
											eff_ms_len = hdr_l + pg_l;
											syn_type <= SYN_MSENSE;
											syn_idx  <= 8'd0;
											syn_len  <= (cdb[4] < eff_ms_len) ? cdb[4] : eff_ms_len;
											if (cdb[4] == 8'd0) begin
												phase_r <= PH_STATUS;
												state   <= ST_STATUS;
											end else begin
												phase_r <= PH_DATA_IN;
												state   <= ST_DATA_IN_SYN;
											end
										end
										default: begin
											drv_sense_key[cur_id]  <= 8'h05;
											drv_sense_asc[cur_id]  <= 8'h24;
											drv_sense_ascq[cur_id] <= 8'h00;
											status_r <= STAT_CHECK;
											phase_r  <= PH_STATUS;
											state    <= ST_STATUS;
										end
									endcase
								end

								8'h1B, 8'h1E: begin // START/STOP UNIT, PREVENT/ALLOW MEDIUM REMOVAL
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end

								8'h25: begin // READ CAPACITY(10)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										syn_type <= SYN_CAP;
										syn_idx  <= 8'd0;
										syn_len  <= 8'd8;
										phase_r  <= PH_DATA_IN;
										state    <= ST_DATA_IN_SYN;
									end
								end

								8'h28: begin // READ(10)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if ({cdb[7], cdb[8]} == 16'd0) begin
										phase_r <= PH_STATUS;
										state   <= ST_STATUS;
									end else if (({cdb[2], cdb[3], cdb[4], cdb[5]} +
									              {16'd0, cdb[7], cdb[8]}) > cur_blocks) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h21;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										xfer_lba  <= {cdb[2], cdb[3], cdb[4], cdb[5]};
										xfer_blks <= {cdb[7], cdb[8]};
										state     <= ST_SD_RD_REQ;
									end
								end

								8'h2A: begin // WRITE(10)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if (cur_ro) begin
										drv_sense_key[cur_id]  <= 8'h07;
										drv_sense_asc[cur_id]  <= 8'h27;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if ({cdb[7], cdb[8]} == 16'd0) begin
										phase_r <= PH_STATUS;
										state   <= ST_STATUS;
									end else if (({cdb[2], cdb[3], cdb[4], cdb[5]} +
									              {16'd0, cdb[7], cdb[8]}) > cur_blocks) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h21;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										xfer_lba     <= {cdb[2], cdb[3], cdb[4], cdb[5]};
										xfer_blks    <= {cdb[7], cdb[8]};
										buf_byte_idx <= 12'd0;
										phase_r      <= PH_DATA_OUT;
										state        <= ST_DATA_OUT_BLK;
									end
								end

								8'h2F: begin // VERIFY(10)
									if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end else if (({cdb[2], cdb[3], cdb[4], cdb[5]} +
									              {16'd0, cdb[7], cdb[8]}) > cur_blocks) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h21;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end

								8'h42: begin // CD-ROM READ SUB-CHANNEL
									if (!is_cd) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h20;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										syn_type <= SYN_SUBCH;
										syn_idx  <= 8'd0;
										syn_len  <= ({cdb[7], cdb[8]} > 16'd16) ? 8'd16 : cdb[8];
										if ({cdb[7], cdb[8]} == 16'd0) begin
											phase_r <= PH_STATUS;
											state   <= ST_STATUS;
										end else begin
											phase_r <= PH_DATA_IN;
											state   <= ST_DATA_IN_SYN;
										end
									end
								end

								8'h43: begin // CD-ROM READ TOC
									if (!is_cd) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h20;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else if (!cur_pres) begin
										drv_sense_key[cur_id]  <= 8'h02;
										drv_sense_asc[cur_id]  <= 8'h3A;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
										phase_r  <= PH_STATUS;
										state    <= ST_STATUS;
									end else begin
										toc_msf  <= cdb[1][1];
										syn_type <= SYN_TOC;
										syn_idx  <= 8'd0;
										syn_len  <= ({cdb[7], cdb[8]} > 16'd20) ? 8'd20 : cdb[8];
										if ({cdb[7], cdb[8]} == 16'd0) begin
											phase_r <= PH_STATUS;
											state   <= ST_STATUS;
										end else if (cdb[1][1]) begin
											// Compute lead-out MSF from (cur_blocks + 150)
											msf_rem <= cur_blocks[23:0] + 24'd150;
											msf_min <= 8'd0;
											msf_sec <= 8'd0;
											msf_frm <= 8'd0;
											state   <= ST_MSF_CALC;
										end else begin
											phase_r <= PH_DATA_IN;
											state   <= ST_DATA_IN_SYN;
										end
									end
								end

								8'h45, 8'h47, 8'h48, 8'hA5: begin // CD-ROM PLAY AUDIO variants
									if (!is_cd) begin
										drv_sense_key[cur_id]  <= 8'h05;
										drv_sense_asc[cur_id]  <= 8'h20;
										drv_sense_ascq[cur_id] <= 8'h00;
										status_r <= STAT_CHECK;
									end
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end

								default: begin
									drv_sense_key[cur_id]  <= 8'h05;
									drv_sense_asc[cur_id]  <= 8'h20;
									drv_sense_ascq[cur_id] <= 8'h00;
									status_r <= STAT_CHECK;
									phase_r  <= PH_STATUS;
									state    <= ST_STATUS;
								end
							endcase
						end
					end

					ST_MSF_CALC: begin
						if (msf_rem >= 24'd4500) begin
							msf_rem <= msf_rem - 24'd4500;
							msf_min <= msf_min + 8'd1;
						end else if (msf_rem >= 24'd75) begin
							msf_rem <= msf_rem - 24'd75;
							msf_sec <= msf_sec + 8'd1;
						end else begin
							msf_frm <= msf_rem[7:0];
							phase_r <= PH_DATA_IN;
							state   <= ST_DATA_IN_SYN;
						end
					end

					ST_DATA_IN_SYN: begin
						phase_r <= PH_DATA_IN;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								data_t_r  <= syn_byte;
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							if ((syn_idx + 8'd1) >= syn_len) begin
								if (syn_type == SYN_SENSE) begin
									drv_ua[cur_id]         <= 1'b0;
									drv_sense_key[cur_id]  <= 8'h00;
									drv_sense_asc[cur_id]  <= 8'h00;
									drv_sense_ascq[cur_id] <= 8'h00;
								end
								phase_r <= PH_STATUS;
								state   <= ST_STATUS;
							end else begin
								syn_idx <= syn_idx + 8'd1;
							end
						end
					end

					ST_SD_RD_REQ: begin
						sd_lba_r     <= is_cd ? {xfer_lba[29:0], 2'b00} : xfer_lba;
						sd_blk_cnt_r <= is_cd ? 6'd3 : 6'd0;
						sd_rd_r      <= (4'h1 << cur_id);
						if (sd_ack[cur_id]) begin
							sd_rd_r <= 4'h0;
							state   <= ST_SD_RD_WAIT;
						end
					end

					ST_SD_RD_WAIT: begin
						if (!sd_ack[cur_id]) begin
							buf_byte_idx <= 12'd0;
							m10k_valid   <= 1'b0;
							hsk_phase    <= 1'b0;
							phase_r      <= PH_DATA_IN;
							state        <= ST_DATA_IN_BLK;
						end
					end

					ST_DATA_IN_BLK: begin
						phase_r <= PH_DATA_IN;
						if (!m10k_valid) begin
							m10k_valid <= 1'b1;
						end else if (!hsk_phase) begin
							if (!bus_ack) begin
								data_t_r  <= buf_byte_idx[0] ? scsi_rd_hi : scsi_rd_lo;
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							if ((buf_byte_idx + 12'd1) >= blk_bytes) begin
								if (xfer_blks <= 16'd1) begin
									phase_r <= PH_STATUS;
									state   <= ST_STATUS;
								end else begin
									xfer_blks <= xfer_blks - 16'd1;
									xfer_lba  <= xfer_lba + 32'd1;
									state     <= ST_SD_RD_REQ;
								end
							end else begin
								buf_byte_idx <= buf_byte_idx + 12'd1;
								m10k_valid   <= 1'b0;
							end
						end
					end

					ST_DATA_OUT_BLK: begin
						phase_r <= PH_DATA_OUT;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r          <= 1'b0;
							hsk_phase      <= 1'b0;
							scsi_buf_waddr <= buf_byte_idx[10:1];
							scsi_buf_wdata <= bus_data_i;
							if (buf_byte_idx[0])
								scsi_buf_we_hi <= 1'b1;
							else
								scsi_buf_we_lo <= 1'b1;

							if ((buf_byte_idx + 12'd1) >= blk_bytes) begin
								state <= ST_SD_WR_REQ;
							end else begin
								buf_byte_idx <= buf_byte_idx + 12'd1;
							end
						end
					end

					ST_SD_WR_REQ: begin
						sd_lba_r     <= is_cd ? {xfer_lba[29:0], 2'b00} : xfer_lba;
						sd_blk_cnt_r <= is_cd ? 6'd3 : 6'd0;
						sd_wr_r      <= (4'h1 << cur_id);
						if (sd_ack[cur_id]) begin
							sd_wr_r <= 4'h0;
							state   <= ST_SD_WR_WAIT;
						end
					end

					ST_SD_WR_WAIT: begin
						if (!sd_ack[cur_id]) begin
							if (xfer_blks <= 16'd1) begin
								phase_r <= PH_STATUS;
								state   <= ST_STATUS;
							end else begin
								xfer_blks    <= xfer_blks - 16'd1;
								xfer_lba     <= xfer_lba + 32'd1;
								buf_byte_idx <= 12'd0;
								hsk_phase    <= 1'b0;
								phase_r      <= PH_DATA_OUT;
								state        <= ST_DATA_OUT_BLK;
							end
						end
					end

					ST_DATA_OUT_DRN: begin
						phase_r <= PH_DATA_OUT;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							if (drain_rem <= 8'd1) begin
								phase_r <= PH_STATUS;
								state   <= ST_STATUS;
							end else begin
								drain_rem <= drain_rem - 8'd1;
							end
						end
					end

					ST_STATUS: begin
						phase_r <= PH_STATUS;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								data_t_r  <= status_r;
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							phase_r   <= PH_MSG_IN;
							state     <= ST_MSG_IN;
						end
					end

					ST_MSG_IN: begin
						phase_r <= PH_MSG_IN;
						if (!hsk_phase) begin
							if (!bus_ack) begin
								data_t_r  <= 8'h00; // COMMAND COMPLETE
								req_r     <= 1'b1;
								hsk_phase <= 1'b1;
							end
						end else if (bus_ack) begin
							req_r     <= 1'b0;
							hsk_phase <= 1'b0;
							state     <= ST_BUS_FREE_WT;
						end
					end

					ST_BUS_FREE_WT: begin
						if (!bus_ack) begin
							bsy_r   <= 1'b0;
							phase_r <= 3'b000;
							state   <= ST_BUS_FREE;
						end
					end

					default: state <= ST_BUS_FREE;
				endcase
			end
		end
	end

	// Outputs
	assign bus_bsy_t     = bsy_r;
	assign bus_req_t     = req_r;
	assign bus_msg_t     = phase_r[2];
	assign bus_cd_t      = phase_r[1];
	assign bus_io_t      = phase_r[0];
	assign bus_data_t    = data_t_r;

	assign sd_lba_0      = sd_lba_r;
	assign sd_lba_1      = sd_lba_r;
	assign sd_lba_2      = sd_lba_r;
	assign sd_lba_3      = sd_lba_r;
	assign sd_blk_cnt_0  = sd_blk_cnt_r;
	assign sd_blk_cnt_1  = sd_blk_cnt_r;
	assign sd_blk_cnt_2  = sd_blk_cnt_r;
	assign sd_blk_cnt_3  = sd_blk_cnt_r;
	assign sd_rd         = sd_rd_r;
	assign sd_wr         = sd_wr_r;

	assign sd_buff_din_0 = {hps_rd_hi, hps_rd_lo};
	assign sd_buff_din_1 = {hps_rd_hi, hps_rd_lo};
	assign sd_buff_din_2 = {hps_rd_hi, hps_rd_lo};
	assign sd_buff_din_3 = {hps_rd_hi, hps_rd_lo};

	wire _unused_ok = &{1'b0, bus_data_oe, img_size[63:43], img_size[8:0],
		sd_buff_addr[12:10], cur_blocks[31:24]};

endmodule
