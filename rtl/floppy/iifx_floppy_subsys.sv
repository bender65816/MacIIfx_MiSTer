// Apple SWIM (343S0061-A) + Dual Internal Sony FDHD SuperDrives (/ENBL1 & /ENBL2).
// Implements IWM + ISM register sets, 2-byte FIFO, CCITT-16 CRC, 400K/800K GCR,
// 720K/1.44MB IBM System/34 MFM, DiskCopy 4.2 (.dc42) support, and DDR3/HPS caching.
// Reference: Apple SWIM 343S0061-A Datasheet, ISM ASIC Spec, Sony FDHD SuperDrive Spec.
module iifx_floppy_subsys (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,
	input  wire        cold_reset,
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

	// -------------------------------------------------------------------------
	// Disk format encodings
	// -------------------------------------------------------------------------
	localparam [1:0] FMT_400K  = 2'd0;
	localparam [1:0] FMT_800K  = 2'd1;
	localparam [1:0] FMT_720K  = 2'd2;
	localparam [1:0] FMT_1440K = 2'd3;

	// -------------------------------------------------------------------------
	// Pure combinational helpers: CCITT-16 CRC, Apple 6-and-2 GCR, geometry
	// -------------------------------------------------------------------------
	function automatic [15:0] crc16_byte(input [15:0] crc_in, input [7:0] data_in);
		reg [15:0] c;
		integer b;
		begin
			c = crc_in ^ {data_in, 8'h00};
			for (b = 0; b < 8; b = b + 1) begin
				if (c[15])
					c = {c[14:0], 1'b0} ^ 16'h1021;
				else
					c = {c[14:0], 1'b0};
			end
			crc16_byte = c;
		end
	endfunction

	function automatic [7:0] gcr_enc(input [5:0] v);
		case (v)
			6'd0:  gcr_enc = 8'h96; 6'd1:  gcr_enc = 8'h97; 6'd2:  gcr_enc = 8'h9A; 6'd3:  gcr_enc = 8'h9B;
			6'd4:  gcr_enc = 8'h9D; 6'd5:  gcr_enc = 8'h9E; 6'd6:  gcr_enc = 8'h9F; 6'd7:  gcr_enc = 8'hA6;
			6'd8:  gcr_enc = 8'hA7; 6'd9:  gcr_enc = 8'hAB; 6'd10: gcr_enc = 8'hAC; 6'd11: gcr_enc = 8'hAD;
			6'd12: gcr_enc = 8'hAE; 6'd13: gcr_enc = 8'hAF; 6'd14: gcr_enc = 8'hB2; 6'd15: gcr_enc = 8'hB3;
			6'd16: gcr_enc = 8'hB4; 6'd17: gcr_enc = 8'hB5; 6'd18: gcr_enc = 8'hB6; 6'd19: gcr_enc = 8'hB7;
			6'd20: gcr_enc = 8'hB9; 6'd21: gcr_enc = 8'hBA; 6'd22: gcr_enc = 8'hBB; 6'd23: gcr_enc = 8'hBC;
			6'd24: gcr_enc = 8'hBD; 6'd25: gcr_enc = 8'hBE; 6'd26: gcr_enc = 8'hBF; 6'd27: gcr_enc = 8'hCB;
			6'd28: gcr_enc = 8'hCD; 6'd29: gcr_enc = 8'hCE; 6'd30: gcr_enc = 8'hCF; 6'd31: gcr_enc = 8'hD3;
			6'd32: gcr_enc = 8'hD6; 6'd33: gcr_enc = 8'hD7; 6'd34: gcr_enc = 8'hD9; 6'd35: gcr_enc = 8'hDA;
			6'd36: gcr_enc = 8'hDB; 6'd37: gcr_enc = 8'hDC; 6'd38: gcr_enc = 8'hDD; 6'd39: gcr_enc = 8'hDE;
			6'd40: gcr_enc = 8'hDF; 6'd41: gcr_enc = 8'hE5; 6'd42: gcr_enc = 8'hE6; 6'd43: gcr_enc = 8'hE7;
			6'd44: gcr_enc = 8'hE9; 6'd45: gcr_enc = 8'hEA; 6'd46: gcr_enc = 8'hEB; 6'd47: gcr_enc = 8'hEC;
			6'd48: gcr_enc = 8'hED; 6'd49: gcr_enc = 8'hEE; 6'd50: gcr_enc = 8'hEF; 6'd51: gcr_enc = 8'hF2;
			6'd52: gcr_enc = 8'hF3; 6'd53: gcr_enc = 8'hF4; 6'd54: gcr_enc = 8'hF5; 6'd55: gcr_enc = 8'hF6;
			6'd56: gcr_enc = 8'hF7; 6'd57: gcr_enc = 8'hF9; 6'd58: gcr_enc = 8'hFA; 6'd59: gcr_enc = 8'hFB;
			6'd60: gcr_enc = 8'hFC; 6'd61: gcr_enc = 8'hFD; 6'd62: gcr_enc = 8'hFE; 6'd63: gcr_enc = 8'hFF;
		endcase
	endfunction

	function automatic [5:0] gcr_dec(input [7:0] b);
		case (b)
			8'h96: gcr_dec = 6'd0;  8'h97: gcr_dec = 6'd1;  8'h9A: gcr_dec = 6'd2;  8'h9B: gcr_dec = 6'd3;
			8'h9D: gcr_dec = 6'd4;  8'h9E: gcr_dec = 6'd5;  8'h9F: gcr_dec = 6'd6;  8'hA6: gcr_dec = 6'd7;
			8'hA7: gcr_dec = 6'd8;  8'hAB: gcr_dec = 6'd9;  8'hAC: gcr_dec = 6'd10; 8'hAD: gcr_dec = 6'd11;
			8'hAE: gcr_dec = 6'd12; 8'hAF: gcr_dec = 6'd13; 8'hB2: gcr_dec = 6'd14; 8'hB3: gcr_dec = 6'd15;
			8'hB4: gcr_dec = 6'd16; 8'hB5: gcr_dec = 6'd17; 8'hB6: gcr_dec = 6'd18; 8'hB7: gcr_dec = 6'd19;
			8'hB9: gcr_dec = 6'd20; 8'hBA: gcr_dec = 6'd21; 8'hBB: gcr_dec = 6'd22; 8'hBC: gcr_dec = 6'd23;
			8'hBD: gcr_dec = 6'd24; 8'hBE: gcr_dec = 6'd25; 8'hBF: gcr_dec = 6'd26; 8'hCB: gcr_dec = 6'd27;
			8'hCD: gcr_dec = 6'd28; 8'hCE: gcr_dec = 6'd29; 8'hCF: gcr_dec = 6'd30; 8'hD3: gcr_dec = 6'd31;
			8'hD6: gcr_dec = 6'd32; 8'hD7: gcr_dec = 6'd33; 8'hD9: gcr_dec = 6'd34; 8'hDA: gcr_dec = 6'd35;
			8'hDB: gcr_dec = 6'd36; 8'hDC: gcr_dec = 6'd37; 8'hDD: gcr_dec = 6'd38; 8'hDE: gcr_dec = 6'd39;
			8'hDF: gcr_dec = 6'd40; 8'hE5: gcr_dec = 6'd41; 8'hE6: gcr_dec = 6'd42; 8'hE7: gcr_dec = 6'd43;
			8'hE9: gcr_dec = 6'd44; 8'hEA: gcr_dec = 6'd45; 8'hEB: gcr_dec = 6'd46; 8'hEC: gcr_dec = 6'd47;
			8'hED: gcr_dec = 6'd48; 8'hEE: gcr_dec = 6'd49; 8'hEF: gcr_dec = 6'd50; 8'hF2: gcr_dec = 6'd51;
			8'hF3: gcr_dec = 6'd52; 8'hF4: gcr_dec = 6'd53; 8'hF5: gcr_dec = 6'd54; 8'hF6: gcr_dec = 6'd55;
			8'hF7: gcr_dec = 6'd56; 8'hF9: gcr_dec = 6'd57; 8'hFA: gcr_dec = 6'd58; 8'hFB: gcr_dec = 6'd59;
			8'hFC: gcr_dec = 6'd60; 8'hFD: gcr_dec = 6'd61; 8'hFE: gcr_dec = 6'd62; 8'hFF: gcr_dec = 6'd63;
			default: gcr_dec = 6'd0;
		endcase
	endfunction

	function automatic [4:0] sectors_per_track(input [1:0] fmt, input [6:0] cyl);
		begin
			case (fmt)
				FMT_720K:  sectors_per_track = 5'd9;
				FMT_1440K: sectors_per_track = 5'd18;
				default: begin
					if (cyl < 7'd16)      sectors_per_track = 5'd12;
					else if (cyl < 7'd32) sectors_per_track = 5'd11;
					else if (cyl < 7'd48) sectors_per_track = 5'd10;
					else if (cyl < 7'd64) sectors_per_track = 5'd9;
					else                  sectors_per_track = 5'd8;
				end
			endcase
		end
	endfunction

	// Linear 512-byte sector index (0..2879); sec is 0-based for GCR and 1-based for MFM
	function automatic [11:0] calc_linear_sector(
		input [1:0] fmt,
		input [6:0] cyl,
		input       head,
		input [4:0] sec
	);
		reg [11:0] trk;
		reg [11:0] base;
		reg [11:0] off;
		reg [11:0] sec0;
		begin
			case (fmt)
				FMT_720K: begin
					trk  = {4'd0, cyl, head};
					sec0 = (sec > 5'd0) ? {7'd0, (sec - 5'd1)} : 12'd0;
					calc_linear_sector = (trk << 3) + trk + sec0;
				end
				FMT_1440K: begin
					trk  = {4'd0, cyl, head};
					sec0 = (sec > 5'd0) ? {7'd0, (sec - 5'd1)} : 12'd0;
					calc_linear_sector = (trk << 4) + (trk << 1) + sec0;
				end
				FMT_400K: begin
					sec0 = {7'd0, sec};
					if (cyl < 7'd16) begin
						off  = {5'd0, cyl};
						base = (off << 3) + (off << 2);
					end else if (cyl < 7'd32) begin
						off  = {5'd0, cyl - 7'd16};
						base = 12'd192 + (off << 3) + (off << 1) + off;
					end else if (cyl < 7'd48) begin
						off  = {5'd0, cyl - 7'd32};
						base = 12'd368 + (off << 3) + (off << 1);
					end else if (cyl < 7'd64) begin
						off  = {5'd0, cyl - 7'd48};
						base = 12'd528 + (off << 3) + off;
					end else begin
						off  = {5'd0, cyl - 7'd64};
						base = 12'd672 + (off << 3);
					end
					calc_linear_sector = base + sec0;
				end
				default: begin // FMT_800K
					sec0 = {7'd0, sec};
					if (cyl < 7'd16) begin
						off  = {4'd0, cyl, head};
						base = (off << 3) + (off << 2);
					end else if (cyl < 7'd32) begin
						off  = {4'd0, cyl - 7'd16, head};
						base = 12'd384 + (off << 3) + (off << 1) + off;
					end else if (cyl < 7'd48) begin
						off  = {4'd0, cyl - 7'd32, head};
						base = 12'd736 + (off << 3) + (off << 1);
					end else if (cyl < 7'd64) begin
						off  = {4'd0, cyl - 7'd48, head};
						base = 12'd1056 + (off << 3) + off;
					end else begin
						off  = {4'd0, cyl - 7'd64, head};
						base = 12'd1344 + (off << 3);
					end
					calc_linear_sector = base + sec0;
				end
			endcase
		end
	endfunction

	// -------------------------------------------------------------------------
	// SWIM (343S0061-A) IWM + ISM Register State (clk_40 domain)
	// -------------------------------------------------------------------------
	reg        ism_mode;
	reg  [1:0] ism_seq;

	// IWM mode state
	reg        iwm_ca0, iwm_ca1, iwm_ca2, iwm_lstrb;
	reg        iwm_motor_on, iwm_sel_drv2, iwm_q6, iwm_q7;
	reg  [4:0] iwm_mode_reg;
	reg  [7:0] iwm_rd_latch;
	reg        iwm_wr_pending;
	reg  [7:0] iwm_wr_latch;

	// ISM mode registers
	reg  [7:0] ism_mode_reg;    // [7]MotorOn [6]ISM [5]HDSEL [4]WriteMode [3]ACTION [2]Drv2 [1]Drv1 [0]ClearFIFO
	reg  [7:0] ism_setup_reg;   // [7]MotorTO [6]TransSpDis [5]IBM [4]ECM [3]ClkDiv2 [2]GCR [1]Sel35 [0]HeadSelEn
	reg  [7:0] ism_phase_reg;   // [7:4]ph_en, [3:0]ph_out ({LSTRB, CA2, CA1, CA0})
	reg  [7:0] ism_iwm_cfg_reg;
	reg  [6:0] r_error;
	reg  [3:0] param_ptr;
	reg  [7:0] param_ram [0:15];

	// 2-entry x 11-bit SWIM FIFO: [10]=crc_nz, [9]=is_crc, [8]=is_mark, [7:0]=data
	reg [10:0] fifo_mem [0:1];
	reg        fifo_rd_ptr;
	reg        fifo_wr_ptr;
	reg  [1:0] fifo_count;

	// Live CCITT-16 CRC registers (read path & write path)
	reg [15:0] rd_crc_reg;
	reg        rd_prev_mark;
	reg        ism_synced;
	reg [15:0] wr_crc_reg;
	reg        wr_prev_mark;
	reg  [1:0] wr_crc_emit;     // 2=emit hi, 1=emit lo, 0=idle
	reg [15:0] wr_crc_latched;

	// -------------------------------------------------------------------------
	// Dual Sony FDHD SuperDrive State (Drive 0 = /ENBL1, Drive 1 = /ENBL2)
	// -------------------------------------------------------------------------
	reg  [1:0] drv_disk_in;
	reg  [1:0] drv_eject_lat;
	reg  [1:0] drv_wp;
	reg  [1:0] drv_dir;
	reg  [1:0] drv_motor;
	reg  [1:0] drv_mfm_mode;
	reg  [1:0] drv_is_hd;
	reg  [1:0] drv_is_dc42;
	reg  [1:0] drv_fmt [0:1];
	reg  [6:0] drv_cyl [0:1];
	reg  [8:0] drv_step_cnt [0:1];
	reg  [9:0] drv_tach_cnt;

	wire       iwm_latch_acc    = !ism_mode && periph_cs && (periph_rd || periph_wr);
	wire       eff_iwm_ca0      = (iwm_latch_acc && (periph_addr[3:1] == 3'b000)) ? periph_addr[0] : iwm_ca0;
	wire       eff_iwm_ca1      = (iwm_latch_acc && (periph_addr[3:1] == 3'b001)) ? periph_addr[0] : iwm_ca1;
	wire       eff_iwm_ca2      = (iwm_latch_acc && (periph_addr[3:1] == 3'b010)) ? periph_addr[0] : iwm_ca2;
	wire       eff_iwm_lstrb    = (iwm_latch_acc && (periph_addr[3:1] == 3'b011)) ? periph_addr[0] : iwm_lstrb;
	wire       eff_iwm_motor_on = (iwm_latch_acc && (periph_addr[3:1] == 3'b100)) ? periph_addr[0] : iwm_motor_on;
	wire       eff_iwm_sel_drv2 = (iwm_latch_acc && (periph_addr[3:1] == 3'b101)) ? periph_addr[0] : iwm_sel_drv2;
	wire       eff_iwm_q6       = (iwm_latch_acc && (periph_addr[3:1] == 3'b110)) ? periph_addr[0] : iwm_q6;
	wire       eff_iwm_q7       = (iwm_latch_acc && (periph_addr[3:1] == 3'b111)) ? periph_addr[0] : iwm_q7;

	wire       drv0_en = ism_mode ? ism_mode_reg[1] : (eff_iwm_motor_on && !eff_iwm_sel_drv2);
	wire       drv1_en = ism_mode ? ism_mode_reg[2] : (eff_iwm_motor_on &&  eff_iwm_sel_drv2);
	wire       drive_enabled = drv0_en | drv1_en;
	wire       active_drv    = drv1_en ? 1'b1 : 1'b0;

	wire       eff_lstrb = ism_mode ? (ism_phase_reg[7] ? ism_phase_reg[3] : 1'b0) : eff_iwm_lstrb;
	wire       eff_ca2   = ism_mode ? (ism_phase_reg[6] ? ism_phase_reg[2] : 1'b0) : eff_iwm_ca2;
	wire       eff_ca1   = ism_mode ? (ism_phase_reg[5] ? ism_phase_reg[1] : 1'b0) : eff_iwm_ca1;
	wire       eff_ca0   = ism_mode ? (ism_phase_reg[4] ? ism_phase_reg[0] : 1'b0) : eff_iwm_ca0;
	wire       eff_hdsel = ism_mode ? ism_mode_reg[5] : 1'b0;

	reg        prev_lstrb;
	wire       lstrb_rise = eff_lstrb && !prev_lstrb;

	// 16-state Sony FDHD sense mux ({HDSEL, CA2, CA1, CA0})
	reg        drive_sense;
	always @(*) begin
		if (!drive_enabled) begin
			drive_sense = 1'b1;
		end else begin
			case ({eff_hdsel, eff_ca2, eff_ca1, eff_ca0})
				4'b0000: drive_sense = drv_dir[active_drv];                                 // DirPrev
				4'b0001: drive_sense = (drv_step_cnt[active_drv] == 9'd0);                  // /StepBusy (1=ready)
				4'b0010: drive_sense = ~drv_motor[active_drv];                              // /MotorOn (0=on)
				4'b0011: drive_sense = drv_eject_lat[active_drv];                           // EjectOn
				4'b0100: drive_sense = 1'b0;                                                // RdData0
				4'b0101: drive_sense = 1'b1;                                                // MFMDrive (FDHD)
				4'b0110: drive_sense = 1'b1;                                                // DoubleSided
				4'b0111: drive_sense = 1'b0;                                                // /DriveInstalled
				4'b1000: drive_sense = ~drv_disk_in[active_drv];                            // /DiskInPlace (0=in)
				4'b1001: drive_sense = ~drv_wp[active_drv];                                 // /WriteProtect (0=RO)
				4'b1010: drive_sense = (drv_cyl[active_drv] != 7'd0);                       // /Track0 (0=trk0)
				4'b1011: drive_sense = drv_tach_cnt[9];                                     // Tach / Index
				4'b1100: drive_sense = 1'b1;                                                // RdData1
				4'b1101: drive_sense = drv_mfm_mode[active_drv];                            // MFMModeOn
				4'b1110: drive_sense = ~(drv_disk_in[active_drv] && drv_motor[active_drv]); // /Ready (0=ready)
				4'b1111: drive_sense = drv_disk_in[active_drv] & ~drv_is_hd[active_drv];    // 1MegMedia (0=1.44M HD)
			endcase
		end
	end

	// SWIM Handshake & DMA Request (pin 33 DAT1BYTE -> IOP 1 DMA 1 REQA)
	wire       ism_action   = ism_mode_reg[3];
	wire       ism_wr_mode  = ism_mode_reg[4];
	wire       ism_clr_fifo = ism_mode_reg[0];
	wire       dat1byte     = (!ism_wr_mode) ? (fifo_count >= 2'd1) : (ism_action && (fifo_count <= 2'd1));
	wire       dat2bytes    = (!ism_wr_mode) ? (fifo_count >= 2'd2) : (ism_action && (fifo_count == 2'd0));
	wire       mark_in_fifo = (!ism_wr_mode) && (fifo_count >= 2'd1) && fifo_mem[fifo_rd_ptr][8];
	wire       crc_not_zero = (!ism_wr_mode && (fifo_count >= 2'd1)) ? fifo_mem[fifo_rd_ptr][10] : (rd_crc_reg != 16'h0000);

	assign swim_dat1byte = ism_mode & dat1byte;

	// -------------------------------------------------------------------------
	// M10K Buffers (Reset-Free Synchronous Reads for Cyclone V M10K Inference)
	// -------------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [15:0] sd_stage_ram [0:2047];
	reg        sd_stage_we;
	reg [10:0] sd_stage_waddr;
	reg [15:0] sd_stage_wdata;
	reg [10:0] sd_stage_raddr;
	reg [15:0] sd_stage_q;

	always @(posedge clk_40) begin
		if (sd_stage_we)
			sd_stage_ram[sd_stage_waddr] <= sd_stage_wdata;
		sd_stage_q <= sd_stage_ram[sd_stage_raddr];
	end

	(* ramstyle = "M10K" *) reg [7:0] sec_rd_buf [0:511];
	reg        sec_rd_we;
	reg  [8:0] sec_rd_waddr;
	reg  [7:0] sec_rd_wdata;
	reg  [8:0] sec_rd_raddr;
	reg  [7:0] sec_rd_q;

	always @(posedge clk_40) begin
		if (sec_rd_we)
			sec_rd_buf[sec_rd_waddr] <= sec_rd_wdata;
		sec_rd_q <= sec_rd_buf[sec_rd_raddr];
	end

	(* ramstyle = "M10K" *) reg [7:0] sec_wr_buf [0:511];
	reg        sec_wr_we;
	reg  [8:0] sec_wr_waddr;
	reg  [7:0] sec_wr_wdata;
	reg  [8:0] sec_wr_raddr;
	reg  [7:0] sec_wr_q;

	always @(posedge clk_40) begin
		if (sec_wr_we)
			sec_wr_buf[sec_wr_waddr] <= sec_wr_wdata;
		sec_wr_q <= sec_wr_buf[sec_wr_raddr];
	end

	// -------------------------------------------------------------------------
	// DDR3 clk_40 <-> clk_80 Toggle Handshake Bridge
	// -------------------------------------------------------------------------
	reg        ddr_req_tog_40;
	reg        ddr_cmd_we;
	reg [18:0] ddr_cmd_addr;
	reg  [7:0] ddr_cmd_be;
	reg [63:0] ddr_cmd_wdata;

	reg        ddr_req_tog_80;
	reg        ddr_done_tog_80;
	reg [63:0] ddr_resp_rdata_80;
	reg        ddr_done_tog_40;

	reg  [1:0] ddr80_st;
	localparam [1:0] DDR80_IDLE   = 2'd0;
	localparam [1:0] DDR80_REQ    = 2'd1;
	localparam [1:0] DDR80_RVALID = 2'd2;

	reg        flp_ddr_req_r;
	reg        flp_ddr_we_r;
	reg [18:0] flp_ddr_word_addr_r;
	reg  [7:0] flp_ddr_be_r;
	reg [63:0] flp_ddr_wdata_r;
	reg        cold_rst_80;
	initial cold_rst_80 = 1'b1;

	assign flp_ddr_req       = flp_ddr_req_r;
	assign flp_ddr_we        = flp_ddr_we_r;
	assign flp_ddr_word_addr = flp_ddr_word_addr_r;
	assign flp_ddr_be        = flp_ddr_be_r;
	assign flp_ddr_wdata     = flp_ddr_wdata_r;

	always @(posedge clk_80) begin
		cold_rst_80 <= cold_reset;
		if (cold_rst_80) begin
			ddr_req_tog_80      <= 1'b0;
			ddr_done_tog_80     <= 1'b0;
			ddr_resp_rdata_80   <= 64'h0;
			ddr80_st            <= DDR80_IDLE;
			flp_ddr_req_r       <= 1'b0;
			flp_ddr_we_r        <= 1'b0;
			flp_ddr_word_addr_r <= 19'h0;
			flp_ddr_be_r        <= 8'h0;
			flp_ddr_wdata_r     <= 64'h0;
		end else begin
			ddr_req_tog_80 <= ddr_req_tog_40;
			case (ddr80_st)
				DDR80_IDLE: begin
					if (ddr_req_tog_80 != ddr_done_tog_80) begin
						flp_ddr_req_r       <= 1'b1;
						flp_ddr_we_r        <= ddr_cmd_we;
						flp_ddr_word_addr_r <= ddr_cmd_addr;
						flp_ddr_be_r        <= ddr_cmd_be;
						flp_ddr_wdata_r     <= ddr_cmd_wdata;
						ddr80_st            <= DDR80_REQ;
					end
				end
				DDR80_REQ: begin
					if (flp_ddr_ack) begin
						flp_ddr_req_r <= 1'b0;
						if (ddr_cmd_we) begin
							ddr_done_tog_80 <= ddr_req_tog_80;
							ddr80_st        <= DDR80_IDLE;
						end else if (flp_ddr_rvalid) begin
							ddr_resp_rdata_80 <= flp_ddr_rdata;
							ddr_done_tog_80   <= ddr_req_tog_80;
							ddr80_st          <= DDR80_IDLE;
						end else begin
							ddr80_st <= DDR80_RVALID;
						end
					end
				end
				DDR80_RVALID: begin
					if (flp_ddr_rvalid) begin
						ddr_resp_rdata_80 <= flp_ddr_rdata;
						ddr_done_tog_80   <= ddr_req_tog_80;
						ddr80_st          <= DDR80_IDLE;
					end
				end
				default: ddr80_st <= DDR80_IDLE;
			endcase
		end
	end

	always @(posedge clk_40) begin
		if (cold_reset)
			ddr_done_tog_40 <= 1'b0;
		else
			ddr_done_tog_40 <= ddr_done_tog_80;
	end

	wire ddr_busy_40 = (ddr_req_tog_40 != ddr_done_tog_40);

	// -------------------------------------------------------------------------
	// HPS Image Mount / Loader / Writer + DDR3 Sector Cache FSM (clk_40 domain)
	// -------------------------------------------------------------------------
	reg  [1:0] img_mounted_d;
	reg  [1:0] mount_pending;
	reg  [1:0] mount_ro;
	reg [21:0] mount_size [0:1];

	// Active read sector cache tag
	reg        sec_rd_valid;
	reg        sec_rd_drv;
	reg [11:0] sec_rd_lsec;

	// Prefetch / writeback requests from track streamer & write parser
	reg        rd_pf_req;
	reg        rd_pf_drv;
	reg [11:0] rd_pf_lsec;

	reg        wr_fl_req;
	reg        wr_fl_drv;
	reg [11:0] wr_fl_lsec;

	// HPS SD interface regs
	reg [31:0] sd_lba_r [0:1];
	reg  [5:0] sd_blk_cnt_r [0:1];
	reg  [1:0] sd_rd_r;
	reg  [1:0] sd_wr_r;

	assign sd_lba_0      = sd_lba_r[0];
	assign sd_lba_1      = sd_lba_r[1];
	assign sd_blk_cnt_0  = sd_blk_cnt_r[0];
	assign sd_blk_cnt_1  = sd_blk_cnt_r[1];
	assign sd_rd         = sd_rd_r;
	assign sd_wr         = sd_wr_r;
	assign sd_buff_din_0 = sd_stage_q;
	assign sd_buff_din_1 = sd_stage_q;

	(* syn_encoding = "user" *)
	reg  [4:0] mem_st;
	localparam [4:0]
		MEM_IDLE          = 5'd0,
		MEM_MNT_SD_REQ    = 5'd1,
		MEM_MNT_SD_ACK    = 5'd2,
		MEM_MNT_DDR_RD_S  = 5'd3,
		MEM_MNT_DDR_PACK  = 5'd4,
		MEM_MNT_DDR_WAIT  = 5'd5,
		MEM_MNT_NEXT      = 5'd6,
		MEM_RD_DDR_ISSUE  = 5'd7,
		MEM_RD_DDR_WAIT   = 5'd8,
		MEM_RD_BUF_FILL   = 5'd9,
		MEM_WR_BUF_RD     = 5'd10,
		MEM_WR_DDR_WAIT   = 5'd11,
		MEM_WR_SD_DDR_RD  = 5'd12,
		MEM_WR_SD_DDR_WT  = 5'd13,
		MEM_WR_SD_STG     = 5'd14,
		MEM_WR_SD_REQ     = 5'd15,
		MEM_WR_SD_ACK     = 5'd16;

	reg        mem_drv;
	reg [11:0] mem_lba_cur;
	reg [11:0] mem_lba_rem;
	reg  [3:0] mem_blk_n;        // blocks in current SD transfer (1..8)
	reg  [9:0] mem_word_idx;     // 64-bit word index within chunk or sector
	reg  [9:0] mem_word_cnt;     // total 64-bit words in current chunk
	reg  [2:0] mem_sub_idx;      // 0..3 for 16-bit pack, 0..7 for byte unpack/pack
	reg [63:0] mem_word_acc;
	reg [31:0] mem_prev_hi32;
	reg [11:0] mem_lsec;
	reg        mem_is_dc42;
	reg        mem_first_lba;

	// .dc42 header capture registers during LBA 0 load
	reg [31:0] dc42_data_sz;
	reg [31:0] dc42_tag_sz;
	reg [15:0] dc42_magic;

	// Track streamer / write parser M10K port signals
	reg  [8:0] stream_rd_addr;
	reg        wrp_buf_we;
	reg  [8:0] wrp_buf_waddr;
	reg  [7:0] wrp_buf_wdata;

	// Mux M10K address/write controls cleanly
	always @(*) begin
		// sd_stage_ram
		sd_stage_we    = 1'b0;
		sd_stage_waddr = 11'd0;
		sd_stage_wdata = 16'h0;
		sd_stage_raddr = 11'd0;
		if (mem_st == MEM_MNT_SD_ACK && sd_buff_wr) begin
			sd_stage_we    = 1'b1;
			sd_stage_waddr = sd_buff_addr[10:0];
			sd_stage_wdata = sd_buff_dout;
		end else if (mem_st == MEM_WR_SD_STG) begin
			sd_stage_we    = 1'b1;
			sd_stage_waddr = {mem_word_idx[8:0], mem_sub_idx[1:0]};
			case (mem_sub_idx[1:0])
				2'd0: sd_stage_wdata = mem_word_acc[15:0];
				2'd1: sd_stage_wdata = mem_word_acc[31:16];
				2'd2: sd_stage_wdata = mem_word_acc[47:32];
				2'd3: sd_stage_wdata = mem_word_acc[63:48];
			endcase
		end

		if (mem_st == MEM_WR_SD_REQ || mem_st == MEM_WR_SD_ACK) begin
			sd_stage_raddr = sd_buff_addr[10:0];
		end else begin
			sd_stage_raddr = {mem_word_idx[8:0], mem_sub_idx[1:0]};
		end

		// sec_rd_buf
		sec_rd_we    = (mem_st == MEM_RD_BUF_FILL);
		sec_rd_waddr = {mem_word_idx[5:0], mem_sub_idx[2:0]};
		case (mem_sub_idx[2:0])
			3'd0: sec_rd_wdata = mem_word_acc[7:0];
			3'd1: sec_rd_wdata = mem_word_acc[15:8];
			3'd2: sec_rd_wdata = mem_word_acc[23:16];
			3'd3: sec_rd_wdata = mem_word_acc[31:24];
			3'd4: sec_rd_wdata = mem_word_acc[39:32];
			3'd5: sec_rd_wdata = mem_word_acc[47:40];
			3'd6: sec_rd_wdata = mem_word_acc[55:48];
			3'd7: sec_rd_wdata = mem_word_acc[63:56];
		endcase
		sec_rd_raddr = stream_rd_addr;

		// sec_wr_buf
		sec_wr_we    = wrp_buf_we;
		sec_wr_waddr = wrp_buf_waddr;
		sec_wr_wdata = wrp_buf_wdata;
		// For MEM_WR_BUF_RD, compute byte address inside 0..511
		if (!mem_is_dc42) begin
			sec_wr_raddr = {mem_word_idx[5:0], mem_sub_idx[2:0]};
		end else begin
			// .dc42: word 0 reads bytes 0..3 into lanes 4..7; word w (1..63) reads 8*w-4..8*w+3; word 64 reads 508..511
			if (mem_word_idx == 10'd0)
				sec_wr_raddr = {7'd0, mem_sub_idx[1:0]};
			else if (mem_word_idx == 10'd64)
				sec_wr_raddr = 9'd508 + {7'd0, mem_sub_idx[1:0]};
			else
				sec_wr_raddr = ({mem_word_idx[5:0], 3'd0} - 9'd4) + {6'd0, mem_sub_idx[2:0]};
		end
	end

	// -------------------------------------------------------------------------
	// Byte-Rate Tick Generator (~16 us HD/GCR, ~32 us DD MFM)
	// -------------------------------------------------------------------------
	reg  [8:0] byte_div;
	wire       is_gcr_mode      = !ism_mode || ism_setup_reg[2];
	wire       media_is_mfm     = (drv_fmt[active_drv] == FMT_1440K) || (drv_fmt[active_drv] == FMT_720K);
	wire       stream_fmt_match = (media_is_mfm == !is_gcr_mode);
	wire [8:0] byte_div_max     = (!is_gcr_mode && ism_setup_reg[3]) ? 9'd499 : 9'd249;
	wire       byte_tick        = ce_15m6 && (byte_div == byte_div_max);

	wire       drv_spinning  = drive_enabled && drv_disk_in[active_drv] &&
	                           (drv_motor[active_drv] || (ism_mode && ism_mode_reg[7]) || (!ism_mode && iwm_motor_on));
	wire       stream_rd_en  = drv_spinning && stream_fmt_match &&
	                           (ism_mode ? (ism_action && !ism_wr_mode && !ism_clr_fifo) : (!iwm_q7 && !iwm_q6));
	wire       stream_wr_en  = drv_spinning && !drv_wp[active_drv] &&
	                           (ism_mode ? (ism_action && ism_wr_mode && !ism_clr_fifo) : (iwm_q7 && iwm_q6));

	// -------------------------------------------------------------------------
	// Track Read Streamer (IBM System/34 MFM & Apple 3.5" Sony GCR)
	// -------------------------------------------------------------------------
	(* syn_encoding = "user" *)
	reg  [4:0] str_st;
	localparam [4:0]
		STR_MFM_SYNC1     = 5'd0,
		STR_MFM_ID_MARK   = 5'd1,
		STR_MFM_ID_FE     = 5'd2,
		STR_MFM_ID_C      = 5'd3,
		STR_MFM_ID_H      = 5'd4,
		STR_MFM_ID_R      = 5'd5,
		STR_MFM_ID_N      = 5'd6,
		STR_MFM_ID_CRC_H  = 5'd7,
		STR_MFM_ID_CRC_L  = 5'd8,
		STR_MFM_GAP2      = 5'd9,
		STR_MFM_SYNC2     = 5'd10,
		STR_MFM_DM_MARK   = 5'd11,
		STR_MFM_DM_FB     = 5'd12,
		STR_MFM_DATA      = 5'd13,
		STR_MFM_DT_CRC_H  = 5'd14,
		STR_MFM_DT_CRC_L  = 5'd15,
		STR_MFM_GAP3      = 5'd16,
		STR_GCR_SYNC1     = 5'd17,
		STR_GCR_ADDR      = 5'd18,
		STR_GCR_GAP1      = 5'd19,
		STR_GCR_DATA_HDR  = 5'd20,
		STR_GCR_DATA_BODY = 5'd21,
		STR_GCR_DATA_CHK  = 5'd22,
		STR_GCR_DATA_EPI  = 5'd23,
		STR_GCR_GAP2      = 5'd24;

	reg  [9:0] str_cnt;
	reg  [4:0] str_sec;        // MFM: 1..spt, GCR: 0..spt-1
	reg  [4:0] last_id_sec;    // Most recent IDAM/Address sector seen
	reg [15:0] str_gen_crc;
	reg        str_prev_gcr;

	// GCR 6-and-2 streaming encoder state
	reg  [7:0] gcr_c1, gcr_c2, gcr_c3;
	reg  [7:0] gcr_ea, gcr_eb, gcr_ec;
	reg  [7:0] gcr_grp;        // 0..174
	reg  [1:0] gcr_sub;        // 0..3 GCR byte within group
	reg  [7:0] gcr_raw_a, gcr_raw_b;
	reg  [2:0] gcr_fetch_st;   // 0=addr A, 1=addr B, 2=cap A/addr C, 3=cap B, 4=cap C & encode
	reg  [9:0] gcr_raw_idx;    // 0..523 (0..11=tag 0, 12..523=sec_rd_buf[0..511])
	reg        gcr_grp_ready;

	// -------------------------------------------------------------------------
	// Track Write Parser (MFM DAM $A1x3,$FB & Apple GCR $D5,$AA,$AD)
	// -------------------------------------------------------------------------
	reg  [3:0] wrp_st;
	localparam [3:0]
		WRP_IDLE        = 4'd0,
		WRP_MFM_MARK    = 4'd1,
		WRP_MFM_ID_C    = 4'd2,
		WRP_MFM_ID_H    = 4'd3,
		WRP_MFM_ID_R    = 4'd4,
		WRP_MFM_ID_N    = 4'd5,
		WRP_MFM_DATA    = 4'd6,
		WRP_GCR_AA      = 4'd7,
		WRP_GCR_AD      = 4'd8,
		WRP_GCR_SEC     = 4'd9,
		WRP_GCR_BODY    = 4'd10,
		WRP_GCR_CHK     = 4'd11;

	reg  [1:0] wrp_mark_cnt;
	reg  [8:0] wrp_byte_cnt;
	reg  [4:0] wrp_target_sec;
	reg  [7:0] wrp_gcr_c1, wrp_gcr_c2, wrp_gcr_c3;
	reg  [5:0] wrp_gcr_top;
	reg  [7:0] wrp_gcr_grp;
	reg  [1:0] wrp_gcr_sub;
	reg  [9:0] wrp_gcr_out_idx;
	reg        wrp_gcr_c1_carry;

	// -------------------------------------------------------------------------
	// Peripheral Read Data Mux (Combinational)
	// -------------------------------------------------------------------------
	reg [7:0] periph_rdata_c;
	assign periph_rdata = periph_rdata_c;

	always @(*) begin
		periph_rdata_c = 8'hFF;
		if (!ism_mode) begin
			case ({eff_iwm_q7, eff_iwm_q6})
				2'b00: periph_rdata_c = eff_iwm_motor_on ? iwm_rd_latch : 8'hFF;
				2'b01: periph_rdata_c = {drive_sense, 1'b0, eff_iwm_motor_on, iwm_mode_reg};
				2'b10: periph_rdata_c = {~iwm_wr_pending, 1'b1, 6'b111111};
				2'b11: periph_rdata_c = 8'hFF;
			endcase
		end else begin
			case (periph_addr)
				4'h8: periph_rdata_c = ism_action ? ((fifo_count > 2'd0) ? fifo_mem[fifo_rd_ptr][7:0] : 8'h00) : 8'h00;
				4'h9: periph_rdata_c = (fifo_count > 2'd0) ? fifo_mem[fifo_rd_ptr][7:0] : 8'h00;
				4'hA: periph_rdata_c = {1'b0, r_error};
				4'hB: periph_rdata_c = param_ram[param_ptr];
				4'hC: periph_rdata_c = ism_phase_reg;
				4'hD: periph_rdata_c = ism_setup_reg;
				4'hE: periph_rdata_c = ism_mode_reg | 8'h40;
				4'hF: periph_rdata_c = {dat1byte, dat2bytes, (r_error != 7'h00), drive_enabled,
				                        drive_sense, drive_sense, crc_not_zero, mark_in_fifo};
				default: periph_rdata_c = 8'hFF;
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// Main Synchronous Control Block (clk_40 domain)
	// -------------------------------------------------------------------------
	wire [21:0] mount_sz_p0 = mount_size[0] + 22'd511;
	wire [21:0] mount_sz_p1 = mount_size[1] + 22'd511;
	wire [11:0] mount_blks_0 = mount_sz_p0[20:9];
	wire [11:0] mount_blks_1 = mount_sz_p1[20:9];

	wire [4:0] cur_spt = sectors_per_track(drv_fmt[active_drv], drv_cyl[active_drv]);
	wire [11:0] desired_lsec = calc_linear_sector(
		drv_fmt[active_drv],
		drv_cyl[active_drv],
		(drv_fmt[active_drv] == FMT_400K) ? 1'b0 : eff_hdsel,
		str_sec
	);

	integer i;

	always @(posedge clk_40) begin
		if (cold_reset) begin
			ism_mode         <= 1'b0;
			ism_seq          <= 2'd0;
			iwm_ca0          <= 1'b0;
			iwm_ca1          <= 1'b0;
			iwm_ca2          <= 1'b0;
			iwm_lstrb        <= 1'b0;
			iwm_motor_on     <= 1'b0;
			iwm_sel_drv2     <= 1'b0;
			iwm_q6           <= 1'b0;
			iwm_q7           <= 1'b0;
			iwm_mode_reg     <= 5'h00;
			iwm_rd_latch     <= 8'h00;
			iwm_wr_pending   <= 1'b0;
			iwm_wr_latch     <= 8'h00;

			ism_mode_reg     <= 8'h40;
			ism_setup_reg    <= 8'h00;
			ism_phase_reg    <= 8'hF0;
			ism_iwm_cfg_reg  <= 8'h00;
			r_error          <= 7'h00;
			param_ptr        <= 4'd0;
			for (i = 0; i < 16; i = i + 1)
				param_ram[i] <= 8'h00;

			fifo_mem[0]      <= 11'd0;
			fifo_mem[1]      <= 11'd0;
			fifo_rd_ptr      <= 1'b0;
			fifo_wr_ptr      <= 1'b0;
			fifo_count       <= 2'd0;

			rd_crc_reg       <= 16'hFFFF;
			rd_prev_mark     <= 1'b0;
			ism_synced       <= 1'b0;
			wr_crc_reg       <= 16'hFFFF;
			wr_prev_mark     <= 1'b0;
			wr_crc_emit      <= 2'd0;
			wr_crc_latched   <= 16'hFFFF;

			drv_disk_in        <= 2'b00;
			drv_eject_lat      <= 2'b00;
			drv_wp           <= 2'b00;
			drv_dir          <= 2'b00;
			drv_motor        <= 2'b00;
			drv_mfm_mode     <= 2'b00;
			drv_is_hd        <= 2'b00;
			drv_is_dc42      <= 2'b00;
			drv_fmt[0]       <= FMT_1440K;
			drv_fmt[1]       <= FMT_1440K;
			drv_cyl[0]       <= 7'd0;
			drv_cyl[1]       <= 7'd0;
			drv_step_cnt[0]  <= 9'd0;
			drv_step_cnt[1]  <= 9'd0;
			drv_tach_cnt     <= 10'd0;
			prev_lstrb       <= 1'b0;

			img_mounted_d    <= 2'b00;
			mount_pending    <= 2'b00;
			mount_ro         <= 2'b00;
			mount_size[0]    <= 22'd0;
			mount_size[1]    <= 22'd0;

			sec_rd_valid     <= 1'b0;
			sec_rd_drv       <= 1'b0;
			sec_rd_lsec      <= 12'd0;
			rd_pf_req        <= 1'b0;
			rd_pf_drv        <= 1'b0;
			rd_pf_lsec       <= 12'd0;
			wr_fl_req        <= 1'b0;
			wr_fl_drv        <= 1'b0;
			wr_fl_lsec       <= 12'd0;

			sd_lba_r[0]      <= 32'd0;
			sd_lba_r[1]      <= 32'd0;
			sd_blk_cnt_r[0]  <= 6'd0;
			sd_blk_cnt_r[1]  <= 6'd0;
			sd_rd_r          <= 2'b00;
			sd_wr_r          <= 2'b00;

			ddr_req_tog_40   <= 1'b0;
			ddr_cmd_we       <= 1'b0;
			ddr_cmd_addr     <= 19'd0;
			ddr_cmd_be       <= 8'h00;
			ddr_cmd_wdata    <= 64'h0;

			mem_st           <= MEM_IDLE;
			mem_drv          <= 1'b0;
			mem_lba_cur      <= 12'd0;
			mem_lba_rem      <= 12'd0;
			mem_blk_n        <= 4'd0;
			mem_word_idx     <= 10'd0;
			mem_word_cnt     <= 10'd0;
			mem_sub_idx      <= 3'd0;
			mem_word_acc     <= 64'h0;
			mem_prev_hi32    <= 32'h0;
			mem_lsec         <= 12'd0;
			mem_is_dc42      <= 1'b0;
			mem_first_lba    <= 1'b0;
			dc42_data_sz     <= 32'd0;
			dc42_tag_sz      <= 32'd0;
			dc42_magic       <= 16'h0;

			byte_div         <= 9'd0;
			str_st           <= STR_MFM_SYNC1;
			str_cnt          <= 10'd0;
			str_sec          <= 5'd1;
			last_id_sec      <= 5'd1;
			str_gen_crc      <= 16'hFFFF;
			str_prev_gcr     <= 1'b0;
			stream_rd_addr   <= 9'd0;

			gcr_c1           <= 8'h00;
			gcr_c2           <= 8'h00;
			gcr_c3           <= 8'h00;
			gcr_ea           <= 8'h00;
			gcr_eb           <= 8'h00;
			gcr_ec           <= 8'h00;
			gcr_grp          <= 8'd0;
			gcr_sub          <= 2'd0;
			gcr_raw_a        <= 8'h00;
			gcr_raw_b        <= 8'h00;
			gcr_fetch_st     <= 3'd0;
			gcr_raw_idx      <= 10'd0;
			gcr_grp_ready    <= 1'b0;

			wrp_st           <= WRP_IDLE;
			wrp_mark_cnt     <= 2'd0;
			wrp_byte_cnt     <= 9'd0;
			wrp_target_sec   <= 5'd1;
			wrp_gcr_c1       <= 8'h00;
			wrp_gcr_c2       <= 8'h00;
			wrp_gcr_c3       <= 8'h00;
			wrp_gcr_top      <= 6'd0;
			wrp_gcr_grp      <= 8'd0;
			wrp_gcr_sub      <= 2'd0;
			wrp_gcr_out_idx  <= 10'd0;
			wrp_gcr_c1_carry <= 1'b0;
			wrp_buf_we       <= 1'b0;
			wrp_buf_waddr    <= 9'd0;
			wrp_buf_wdata    <= 8'h00;
		end else begin
			// Default one-shot write pulse for sec_wr_buf
			wrp_buf_we <= 1'b0;

			// -----------------------------------------------------------------
			// Mount pulse capture (Slots 0 & 1; active across soft reset)
			// -----------------------------------------------------------------
			img_mounted_d <= img_mounted;
			for (i = 0; i < 2; i = i + 1) begin
				if (img_mounted[i] && !img_mounted_d[i]) begin
					drv_disk_in[i]   <= 1'b0;
					drv_eject_lat[i] <= 1'b0;
					if (img_size != 64'd0) begin
						mount_pending[i] <= 1'b1;
						mount_ro[i]      <= img_readonly;
						mount_size[i]    <= img_size[21:0];
					end else begin
						mount_pending[i] <= 1'b0;
					end
				end
			end

			if (reset) begin
				ism_mode         <= 1'b0;
				ism_seq          <= 2'd0;
				iwm_ca0          <= 1'b0;
				iwm_ca1          <= 1'b0;
				iwm_ca2          <= 1'b0;
				iwm_lstrb        <= 1'b0;
				iwm_motor_on     <= 1'b0;
				iwm_sel_drv2     <= 1'b0;
				iwm_q6           <= 1'b0;
				iwm_q7           <= 1'b0;
				iwm_mode_reg     <= 5'h00;
				iwm_rd_latch     <= 8'h00;
				iwm_wr_pending   <= 1'b0;
				iwm_wr_latch     <= 8'h00;

				ism_mode_reg     <= 8'h40;
				ism_setup_reg    <= 8'h00;
				ism_phase_reg    <= 8'hF0;
				ism_iwm_cfg_reg  <= 8'h00;
				r_error          <= 7'h00;
				param_ptr        <= 4'd0;
				for (i = 0; i < 16; i = i + 1)
					param_ram[i] <= 8'h00;

				fifo_mem[0]      <= 11'd0;
				fifo_mem[1]      <= 11'd0;
				fifo_rd_ptr      <= 1'b0;
				fifo_wr_ptr      <= 1'b0;
				fifo_count       <= 2'd0;

				rd_crc_reg       <= 16'hFFFF;
				rd_prev_mark     <= 1'b0;
				ism_synced       <= 1'b0;
				wr_crc_reg       <= 16'hFFFF;
				wr_prev_mark     <= 1'b0;
				wr_crc_emit      <= 2'd0;
				wr_crc_latched   <= 16'hFFFF;

				drv_dir          <= 2'b00;
				drv_motor        <= 2'b00;
				drv_mfm_mode     <= 2'b00;
				drv_step_cnt[0]  <= 9'd0;
				drv_step_cnt[1]  <= 9'd0;
				drv_tach_cnt     <= 10'd0;
				prev_lstrb       <= 1'b0;

				byte_div         <= 9'd0;
				str_st           <= STR_MFM_SYNC1;
				str_cnt          <= 10'd0;
				str_sec          <= 5'd1;
				last_id_sec      <= 5'd1;
				str_gen_crc      <= 16'hFFFF;
				str_prev_gcr     <= 1'b0;
				stream_rd_addr   <= 9'd0;

				gcr_c1           <= 8'h00;
				gcr_c2           <= 8'h00;
				gcr_c3           <= 8'h00;
				gcr_ea           <= 8'h00;
				gcr_eb           <= 8'h00;
				gcr_ec           <= 8'h00;
				gcr_grp          <= 8'd0;
				gcr_sub          <= 2'd0;
				gcr_raw_a        <= 8'h00;
				gcr_raw_b        <= 8'h00;
				gcr_fetch_st     <= 3'd0;
				gcr_raw_idx      <= 10'd0;
				gcr_grp_ready    <= 1'b0;

				wrp_st           <= WRP_IDLE;
				wrp_mark_cnt     <= 2'd0;
				wrp_byte_cnt     <= 9'd0;
				wrp_target_sec   <= 5'd1;
				wrp_gcr_c1       <= 8'h00;
				wrp_gcr_c2       <= 8'h00;
				wrp_gcr_c3       <= 8'h00;
				wrp_gcr_top      <= 6'd0;
				wrp_gcr_grp      <= 8'd0;
				wrp_gcr_sub      <= 2'd0;
				wrp_gcr_out_idx  <= 10'd0;
				wrp_gcr_c1_carry <= 1'b0;
				wrp_buf_waddr    <= 9'd0;
				wrp_buf_wdata    <= 8'h00;
			end else begin
				// -----------------------------------------------------------------
				// 1. Drive mechanics timers & LSTRB command execution
				// -----------------------------------------------------------------
				prev_lstrb <= eff_lstrb;

				if (drv_step_cnt[0] != 9'd0) drv_step_cnt[0] <= drv_step_cnt[0] - 9'd1;
				if (drv_step_cnt[1] != 9'd0) drv_step_cnt[1] <= drv_step_cnt[1] - 9'd1;

				if (ce_15m6 && (drv_motor[0] || drv_motor[1]))
					drv_tach_cnt <= drv_tach_cnt + 10'd1;

				if (lstrb_rise && drive_enabled) begin
					case ({eff_hdsel, eff_ca1, eff_ca0})
						3'b000: drv_dir[active_drv] <= eff_ca2;
						3'b001: begin
							if (!eff_ca2) begin
								if (!drv_dir[active_drv]) begin
									if (drv_cyl[active_drv] < 7'd79)
										drv_cyl[active_drv] <= drv_cyl[active_drv] + 7'd1;
								end else begin
									if (drv_cyl[active_drv] > 7'd0)
										drv_cyl[active_drv] <= drv_cyl[active_drv] - 7'd1;
								end
								drv_step_cnt[active_drv] <= 9'd255;
								sec_rd_valid             <= 1'b0;
							end
						end
						3'b010: drv_motor[active_drv]    <= ~eff_ca2;
						3'b011: if (eff_ca2) begin
							drv_disk_in[active_drv]   <= 1'b0;
							drv_motor[active_drv]     <= 1'b0;
							drv_eject_lat[active_drv] <= 1'b1;
						end
						3'b100: if (eff_ca2) drv_eject_lat[active_drv] <= 1'b0;
						3'b101: drv_mfm_mode[active_drv] <= ~eff_ca2;
						default: ;
					endcase
				end

			// -----------------------------------------------------------------
			// 3. Byte-rate divider
			// -----------------------------------------------------------------
			if (ce_15m6) begin
				if (byte_div >= byte_div_max)
					byte_div <= 9'd0;
				else
					byte_div <= byte_div + 9'd1;
			end

			// -----------------------------------------------------------------
			// 4. SWIM Bus Accesses + FIFO / CRC Coordination
			// -----------------------------------------------------------------
			begin : swim_bus_and_fifo
				reg        cpu_fifo_push;
				reg [10:0] cpu_fifo_wval;
				reg        cpu_fifo_pop;
				reg        str_fifo_push;
				reg [10:0] str_fifo_wval;
				reg        str_fifo_pop;
				reg        do_clear_fifo;
				reg  [7:0] emit_byte;
				reg        emit_mark;
				reg        emit_valid;
				reg [15:0] next_rd_crc;
				reg  [7:0] wr_byte_out;
				reg        wr_mark_out;
				reg        wr_byte_valid;
				reg [15:0] next_wr_crc;
				reg        c3_msb;
				reg  [7:0] c3_rot;
				reg  [8:0] sum1, sum2;
				reg  [7:0] dec_val;
				reg  [8:0] dsum;

				cpu_fifo_push = 1'b0;
				cpu_fifo_wval = 11'd0;
				cpu_fifo_pop  = 1'b0;
				str_fifo_push = 1'b0;
				str_fifo_wval = 11'd0;
				str_fifo_pop  = 1'b0;
				do_clear_fifo = ism_mode && ism_clr_fifo;
				emit_byte     = 8'h00;
				emit_mark     = 1'b0;
				emit_valid    = 1'b0;
				next_rd_crc   = rd_crc_reg;
				wr_byte_out   = 8'h00;
				wr_mark_out   = 1'b0;
				wr_byte_valid = 1'b0;
				next_wr_crc   = wr_crc_reg;
				c3_msb        = 1'b0;
				c3_rot        = 8'h00;
				sum1          = 9'd0;
				sum2          = 9'd0;
				dec_val       = 8'h00;
				dsum          = 9'd0;

				// ---- CPU / IOP 1 Register Access ----
				if (periph_cs && (periph_rd || periph_wr)) begin
					if (!ism_mode) begin
						// IWM mode: phase/control line toggles on both read and write
						case (periph_addr)
							4'h0: iwm_ca0      <= 1'b0;
							4'h1: iwm_ca0      <= 1'b1;
							4'h2: iwm_ca1      <= 1'b0;
							4'h3: iwm_ca1      <= 1'b1;
							4'h4: iwm_ca2      <= 1'b0;
							4'h5: iwm_ca2      <= 1'b1;
							4'h6: iwm_lstrb    <= 1'b0;
							4'h7: iwm_lstrb    <= 1'b1;
							4'h8: iwm_motor_on <= 1'b0;
							4'h9: iwm_motor_on <= 1'b1;
							4'hA: iwm_sel_drv2 <= 1'b0;
							4'hB: iwm_sel_drv2 <= 1'b1;
							4'hC: iwm_q6       <= 1'b0;
							4'hD: iwm_q6       <= 1'b1;
							4'hE: iwm_q7       <= 1'b0;
							4'hF: iwm_q7       <= 1'b1;
						endcase

						// IWM read data clears MSB latch after read
						if (periph_rd && !eff_iwm_q7 && !eff_iwm_q6 && eff_iwm_motor_on)
							iwm_rd_latch <= 8'h00;

						// IWM write data when Q7=1 (including write to q7H $F), Q6=1, MotorOn=1
						if (periph_wr && (iwm_q7 || (periph_addr == 4'hF)) && (periph_addr != 4'hE) && iwm_q6 && iwm_motor_on) begin
							iwm_wr_latch   <= periph_wdata;
							iwm_wr_pending <= 1'b1;
						end

						// IWM -> ISM switch sequence: {L7, L6, MotorOn} == 3'b110 (q7H $F sets L7=1 immediately), 4x write with bit6 = 1,0,1,1
						if (periph_wr && (periph_addr == 4'hF) && iwm_q6 && !iwm_motor_on) begin
							iwm_mode_reg <= periph_wdata[4:0];
							case (ism_seq)
								2'd0: ism_seq <= periph_wdata[6] ? 2'd1 : 2'd0;
								2'd1: ism_seq <= periph_wdata[6] ? 2'd1 : 2'd2;
								2'd2: ism_seq <= periph_wdata[6] ? 2'd3 : 2'd0;
								2'd3: begin
									if (periph_wdata[6]) begin
										ism_mode      <= 1'b1;
										ism_seq       <= 2'd0;
										ism_mode_reg  <= 8'h40;
										ism_phase_reg <= {4'hF, iwm_lstrb, iwm_ca2, iwm_ca1, iwm_ca0};
										do_clear_fifo  = 1'b1;
									end else begin
										ism_seq <= 2'd2;
									end
								end
							endcase
						end else begin
							ism_seq <= 2'd0;
						end
					end else begin
						// ISM Mode Writes ($0..$7)
						if (periph_wr && !periph_addr[3]) begin
							case (periph_addr[2:0])
								3'h0: begin // $0 wData
									cpu_fifo_push = 1'b1;
									cpu_fifo_wval = {1'b0, 1'b0, 1'b0, periph_wdata};
								end
								3'h1: begin // $1 wMark
									cpu_fifo_push = 1'b1;
									cpu_fifo_wval = {1'b0, 1'b0, 1'b1, periph_wdata};
								end
								3'h2: begin // $2 wCRC (ACTION=1) / wIWMConfig (ACTION=0)
									if (ism_action) begin
										cpu_fifo_push = 1'b1;
										cpu_fifo_wval = {1'b0, 1'b1, 1'b0, 8'h00};
									end else begin
										ism_iwm_cfg_reg <= periph_wdata;
									end
								end
								3'h3: begin // $3 wParams
									param_ram[param_ptr] <= periph_wdata;
									param_ptr            <= param_ptr + 4'd1;
								end
								3'h4: ism_phase_reg <= periph_wdata; // $4 wPhase
								3'h5: ism_setup_reg <= periph_wdata; // $5 wSetup
								3'h6: begin // $6 wZeroes
									param_ptr <= 4'd0;
									if (periph_wdata[6]) begin
										ism_mode     <= 1'b0;
										ism_mode_reg <= (ism_mode_reg & ~periph_wdata) & 8'hBF;
										iwm_lstrb    <= ism_phase_reg[3];
										iwm_ca2      <= ism_phase_reg[2];
										iwm_ca1      <= ism_phase_reg[1];
										iwm_ca0      <= ism_phase_reg[0];
									end else begin
										ism_mode_reg <= (ism_mode_reg & ~periph_wdata) | 8'h40;
									end
								end
								3'h7: begin // $7 wOnes
									ism_mode_reg <= (ism_mode_reg | periph_wdata) | 8'h40;
									if (periph_wdata[0])
										do_clear_fifo = 1'b1;
								end
							endcase
						end

						// ISM Mode Reads ($8..$F)
						if (periph_rd && periph_addr[3]) begin
							case (periph_addr[2:0])
								3'h0: begin // $8 rData (ACTION=1) / rCorrection (ACTION=0)
									if (ism_action) begin
										cpu_fifo_pop = 1'b1;
										if (fifo_count > 2'd0 && fifo_mem[fifo_rd_ptr][8])
											r_error[1] <= 1'b1; // MarkInData
									end
								end
								3'h1: begin // $9 rMark
									cpu_fifo_pop = 1'b1;
								end
								3'h2: begin // $A rError (read-clears)
									r_error <= 7'h00;
								end
								3'h3: begin // $B rParams
									param_ptr <= param_ptr + 4'd1;
								end
								default: ;
							endcase
						end
					end
				end

				// ---- Mode change resets track streamer state cleanly ----
				if (is_gcr_mode != str_prev_gcr) begin
					str_prev_gcr  <= is_gcr_mode;
					str_cnt       <= 10'd0;
					str_sec       <= is_gcr_mode ? 5'd0 : 5'd1;
					last_id_sec   <= is_gcr_mode ? 5'd0 : 5'd1;
					str_st        <= is_gcr_mode ? STR_GCR_SYNC1 : STR_MFM_SYNC1;
					gcr_grp_ready <= 1'b0;
					gcr_fetch_st  <= 3'd0;
				end

				// ---- Sector Prefetch Trigger ----
				if (drv_spinning && !rd_pf_req &&
				    (!sec_rd_valid || (sec_rd_drv != active_drv) || (sec_rd_lsec != desired_lsec))) begin
					rd_pf_req  <= 1'b1;
					rd_pf_drv  <= active_drv;
					rd_pf_lsec <= desired_lsec;
				end

				// ---- GCR 3-byte group pre-fetcher (runs between byte ticks, 1-cycle M10K latency) ----
				if (str_st == STR_GCR_DATA_BODY && !gcr_grp_ready && sec_rd_valid &&
				    (sec_rd_drv == active_drv) && (sec_rd_lsec == desired_lsec)) begin
					case (gcr_fetch_st)
						3'd0: begin
							if (gcr_raw_idx >= 10'd12)
								stream_rd_addr <= gcr_raw_idx[8:0] - 9'd12;
							gcr_fetch_st <= 3'd1;
						end
						3'd1: begin
							if ((gcr_raw_idx + 10'd1) >= 10'd12)
								stream_rd_addr <= gcr_raw_idx[8:0] - 9'd11;
							gcr_fetch_st <= 3'd2;
						end
						3'd2: begin
							gcr_raw_a <= (gcr_raw_idx < 10'd12) ? 8'h00 : sec_rd_q;
							if ((gcr_raw_idx + 10'd2) >= 10'd12 && (gcr_raw_idx + 10'd2) < 10'd524)
								stream_rd_addr <= gcr_raw_idx[8:0] - 9'd10;
							gcr_fetch_st <= 3'd3;
						end
						3'd3: begin
							gcr_raw_b <= ((gcr_raw_idx + 10'd1) < 10'd12) ? 8'h00 : sec_rd_q;
							gcr_fetch_st <= 3'd4;
						end
						3'd4: begin
							c3_msb = gcr_c3[7];
							c3_rot = {gcr_c3[6:0], gcr_c3[7]};
							gcr_ea <= gcr_raw_a ^ c3_rot;
							sum1   = {1'b0, gcr_c1} + {1'b0, gcr_raw_a} + {8'd0, c3_msb};
							gcr_c1 <= sum1[7:0];
							gcr_eb <= gcr_raw_b ^ sum1[7:0];
							sum2   = {1'b0, gcr_c2} + {1'b0, gcr_raw_b} + {8'd0, sum1[8]};
							gcr_c2 <= sum2[7:0];
							if (gcr_grp < 8'd174) begin
								dec_val = ((gcr_raw_idx + 10'd2) < 10'd12) ? 8'h00 : sec_rd_q;
								gcr_ec <= dec_val ^ sum2[7:0];
								gcr_c3 <= c3_rot + dec_val + {7'd0, sum2[8]};
							end else begin
								gcr_ec <= 8'h00;
								gcr_c3 <= c3_rot;
							end
							gcr_grp_ready <= 1'b1;
							gcr_fetch_st  <= 3'd0;
						end
						default: gcr_fetch_st <= 3'd0;
					endcase
				end

				// ---- Track Read Streamer (on byte_tick) ----
				if (stream_rd_en && byte_tick) begin
					if (!is_gcr_mode) begin
						// IBM System/34 MFM Streamer
						case (str_st)
							STR_MFM_SYNC1: begin
								emit_byte  = 8'h00;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd11) begin
									str_cnt     <= 10'd0;
									str_gen_crc <= 16'hFFFF;
									str_st      <= STR_MFM_ID_MARK;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_MFM_ID_MARK: begin
								emit_byte   = 8'hA1;
								emit_mark   = 1'b1;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, 8'hA1);
								if (str_cnt == 10'd2) begin
									str_cnt <= 10'd0;
									str_st  <= STR_MFM_ID_FE;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_MFM_ID_FE: begin
								emit_byte   = 8'hFE;
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, 8'hFE);
								str_st      <= STR_MFM_ID_C;
							end
							STR_MFM_ID_C: begin
								emit_byte   = {1'b0, drv_cyl[active_drv]};
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, {1'b0, drv_cyl[active_drv]});
								str_st      <= STR_MFM_ID_H;
							end
							STR_MFM_ID_H: begin
								emit_byte   = {7'd0, eff_hdsel};
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, {7'd0, eff_hdsel});
								str_st      <= STR_MFM_ID_R;
							end
							STR_MFM_ID_R: begin
								emit_byte   = {3'd0, str_sec};
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								last_id_sec <= str_sec;
								str_gen_crc <= crc16_byte(str_gen_crc, {3'd0, str_sec});
								str_st      <= STR_MFM_ID_N;
							end
							STR_MFM_ID_N: begin
								emit_byte   = 8'h02; // 512 bytes/sector
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, 8'h02);
								str_st      <= STR_MFM_ID_CRC_H;
							end
							STR_MFM_ID_CRC_H: begin
								emit_byte  = str_gen_crc[15:8];
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								str_st     <= STR_MFM_ID_CRC_L;
							end
							STR_MFM_ID_CRC_L: begin
								emit_byte  = str_gen_crc[7:0];
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								str_cnt    <= 10'd0;
								str_st     <= STR_MFM_GAP2;
							end
							STR_MFM_GAP2: begin
								emit_byte  = 8'h4E;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd21) begin
									str_cnt <= 10'd0;
									str_st  <= STR_MFM_SYNC2;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_MFM_SYNC2: begin
								emit_byte  = 8'h00;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd11) begin
									if (sec_rd_valid && (sec_rd_drv == active_drv) && (sec_rd_lsec == desired_lsec)) begin
										str_cnt        <= 10'd0;
										str_gen_crc    <= 16'hFFFF;
										stream_rd_addr <= 9'd0;
										str_st         <= STR_MFM_DM_MARK;
									end
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_MFM_DM_MARK: begin
								emit_byte   = 8'hA1;
								emit_mark   = 1'b1;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, 8'hA1);
								if (str_cnt == 10'd2) begin
									str_cnt <= 10'd0;
									str_st  <= STR_MFM_DM_FB;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_MFM_DM_FB: begin
								emit_byte      = 8'hFB;
								emit_mark      = 1'b0;
								emit_valid     = 1'b1;
								str_gen_crc    <= crc16_byte(str_gen_crc, 8'hFB);
								stream_rd_addr <= 9'd0;
								str_cnt        <= 10'd0;
								str_st         <= STR_MFM_DATA;
							end
							STR_MFM_DATA: begin
								emit_byte   = sec_rd_q;
								emit_mark   = 1'b0;
								emit_valid  = 1'b1;
								str_gen_crc <= crc16_byte(str_gen_crc, sec_rd_q);
								if (str_cnt == 10'd511) begin
									str_cnt <= 10'd0;
									str_st  <= STR_MFM_DT_CRC_H;
								end else begin
									str_cnt        <= str_cnt + 10'd1;
									stream_rd_addr <= str_cnt[8:0] + 9'd1;
								end
							end
							STR_MFM_DT_CRC_H: begin
								emit_byte  = str_gen_crc[15:8];
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								str_st     <= STR_MFM_DT_CRC_L;
							end
							STR_MFM_DT_CRC_L: begin
								emit_byte  = str_gen_crc[7:0];
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								str_cnt    <= 10'd0;
								str_st     <= STR_MFM_GAP3;
								if (str_sec >= cur_spt)
									str_sec <= 5'd1;
								else
									str_sec <= str_sec + 5'd1;
							end
							STR_MFM_GAP3: begin
								emit_byte  = 8'h4E;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd53) begin
									str_cnt <= 10'd0;
									str_st  <= STR_MFM_SYNC1;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							default: begin
								str_cnt <= 10'd0;
								str_st  <= STR_MFM_SYNC1;
							end
						endcase
					end else begin
						// Apple 3.5" Sony GCR Streamer
						case (str_st)
							STR_GCR_SYNC1: begin
								emit_byte  = 8'hFF;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd7) begin
									str_cnt <= 10'd0;
									str_st  <= STR_GCR_ADDR;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_ADDR: begin
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								case (str_cnt[3:0])
									4'd0: emit_byte = 8'hD5;
									4'd1: emit_byte = 8'hAA;
									4'd2: emit_byte = 8'h96;
									4'd3: emit_byte = gcr_enc(drv_cyl[active_drv][5:0]);
									4'd4: begin
										emit_byte   = gcr_enc({1'b0, str_sec});
										last_id_sec <= str_sec;
									end
									4'd5: emit_byte = gcr_enc({(drv_fmt[active_drv] == FMT_400K) ? 1'b0 : eff_hdsel, 4'b0000, drv_cyl[active_drv][6]});
									4'd6: emit_byte = gcr_enc((drv_fmt[active_drv] == FMT_800K) ? 6'h22 : 6'h02);
									4'd7: emit_byte = gcr_enc(
										drv_cyl[active_drv][5:0] ^
										{1'b0, str_sec} ^
										{(drv_fmt[active_drv] == FMT_400K) ? 1'b0 : eff_hdsel, 4'b0000, drv_cyl[active_drv][6]} ^
										((drv_fmt[active_drv] == FMT_800K) ? 6'h22 : 6'h02)
									);
									4'd8:  emit_byte = 8'hDE;
									4'd9:  emit_byte = 8'hAA;
									default: emit_byte = 8'hFF;
								endcase
								if (str_cnt == 10'd10) begin
									str_cnt <= 10'd0;
									str_st  <= STR_GCR_GAP1;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_GAP1: begin
								emit_byte  = 8'hFF;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd5) begin
									if (sec_rd_valid && (sec_rd_drv == active_drv) && (sec_rd_lsec == desired_lsec)) begin
										str_cnt <= 10'd0;
										str_st  <= STR_GCR_DATA_HDR;
									end
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_DATA_HDR: begin
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								case (str_cnt[1:0])
									2'd0: emit_byte = 8'hD5;
									2'd1: emit_byte = 8'hAA;
									2'd2: emit_byte = 8'hAD;
									2'd3: emit_byte = gcr_enc({1'b0, str_sec});
								endcase
								if (str_cnt == 10'd3) begin
									str_cnt       <= 10'd0;
									gcr_c1        <= 8'h00;
									gcr_c2        <= 8'h00;
									gcr_c3        <= 8'h00;
									gcr_grp       <= 8'd0;
									gcr_sub       <= 2'd0;
									gcr_raw_idx   <= 10'd0;
									gcr_grp_ready <= 1'b0;
									gcr_fetch_st  <= 3'd0;
									str_st        <= STR_GCR_DATA_BODY;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_DATA_BODY: begin
								if (gcr_grp_ready) begin
									emit_mark  = 1'b0;
									emit_valid = 1'b1;
									case (gcr_sub)
										2'd0: emit_byte = gcr_enc({gcr_ea[7:6], gcr_eb[7:6], (gcr_grp < 8'd174) ? gcr_ec[7:6] : 2'b00});
										2'd1: emit_byte = gcr_enc(gcr_ea[5:0]);
										2'd2: emit_byte = gcr_enc(gcr_eb[5:0]);
										2'd3: emit_byte = gcr_enc(gcr_ec[5:0]);
									endcase
									if ((gcr_grp < 8'd174 && gcr_sub == 2'd3) || (gcr_grp == 8'd174 && gcr_sub == 2'd2)) begin
										gcr_sub       <= 2'd0;
										gcr_grp_ready <= 1'b0;
										gcr_fetch_st  <= 3'd0;
										if (gcr_grp == 8'd174) begin
											str_cnt <= 10'd0;
											str_st  <= STR_GCR_DATA_CHK;
										end else begin
											gcr_grp     <= gcr_grp + 8'd1;
											gcr_raw_idx <= gcr_raw_idx + 10'd3;
										end
									end else begin
										gcr_sub <= gcr_sub + 2'd1;
									end
								end
							end
							STR_GCR_DATA_CHK: begin
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								case (str_cnt[1:0])
									2'd0: emit_byte = gcr_enc({gcr_c1[7:6], gcr_c2[7:6], gcr_c3[7:6]});
									2'd1: emit_byte = gcr_enc(gcr_c1[5:0]);
									2'd2: emit_byte = gcr_enc(gcr_c2[5:0]);
									2'd3: emit_byte = gcr_enc(gcr_c3[5:0]);
								endcase
								if (str_cnt == 10'd3) begin
									str_cnt <= 10'd0;
									str_st  <= STR_GCR_DATA_EPI;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_DATA_EPI: begin
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								case (str_cnt[1:0])
									2'd0: emit_byte = 8'hDE;
									2'd1: emit_byte = 8'hAA;
									default: emit_byte = 8'hFF;
								endcase
								if (str_cnt == 10'd2) begin
									str_cnt <= 10'd0;
									str_st  <= STR_GCR_GAP2;
									if (str_sec + 5'd1 >= cur_spt)
										str_sec <= 5'd0;
									else
										str_sec <= str_sec + 5'd1;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							STR_GCR_GAP2: begin
								emit_byte  = 8'hFF;
								emit_mark  = 1'b0;
								emit_valid = 1'b1;
								if (str_cnt == 10'd5) begin
									str_cnt <= 10'd0;
									str_st  <= STR_GCR_SYNC1;
								end else begin
									str_cnt <= str_cnt + 10'd1;
								end
							end
							default: begin
								str_cnt <= 10'd0;
								str_st  <= STR_GCR_SYNC1;
							end
						endcase
					end
				end

				if (!ism_mode || is_gcr_mode || !ism_action || ism_wr_mode) begin
					ism_synced <= 1'b0;
					if (!ism_action || ism_wr_mode) begin
						rd_crc_reg   <= 16'hFFFF;
						rd_prev_mark <= 1'b0;
					end
				end

				// Push streamed read byte into SWIM Read FIFO (ISM) or IWM latch
				if (emit_valid) begin
					if (!ism_mode) begin
						iwm_rd_latch <= emit_byte;
					end else if (is_gcr_mode || ism_synced || emit_mark) begin
						if (!is_gcr_mode && emit_mark)
							ism_synced <= 1'b1;
						if (emit_mark && !rd_prev_mark)
							next_rd_crc = crc16_byte(16'hFFFF, emit_byte);
						else
							next_rd_crc = crc16_byte(rd_crc_reg, emit_byte);
						rd_crc_reg    <= next_rd_crc;
						rd_prev_mark  <= emit_mark;
						str_fifo_push  = 1'b1;
						str_fifo_wval  = {(next_rd_crc != 16'h0000), 1'b0, emit_mark, emit_byte};
					end
				end

				// ---- Track Write Serializer (on byte_tick) ----
				if (stream_wr_en && byte_tick) begin
					if (!ism_mode) begin
						if (iwm_wr_pending) begin
							wr_byte_out    = iwm_wr_latch;
							wr_mark_out    = 1'b0;
							wr_byte_valid  = 1'b1;
							iwm_wr_pending <= 1'b0;
						end
					end else begin
						if (wr_crc_emit == 2'd2) begin
							wr_byte_out   = wr_crc_latched[15:8];
							wr_mark_out   = 1'b0;
							wr_byte_valid = 1'b1;
							wr_crc_emit   <= 2'd1;
						end else if (wr_crc_emit == 2'd1) begin
							wr_byte_out   = wr_crc_latched[7:0];
							wr_mark_out   = 1'b0;
							wr_byte_valid = 1'b1;
							wr_crc_emit   <= 2'd0;
						end else if (fifo_count > 2'd0) begin
							str_fifo_pop = 1'b1;
							if (fifo_mem[fifo_rd_ptr][9]) begin
								// wCRC queued: emit 2-byte CCITT-16 CRC
								wr_byte_out    = wr_crc_reg[15:8];
								wr_mark_out    = 1'b0;
								wr_byte_valid  = 1'b1;
								wr_crc_latched <= wr_crc_reg;
								wr_crc_emit    <= 2'd1;
								wr_prev_mark   <= 1'b0;
							end else begin
								wr_byte_out   = fifo_mem[fifo_rd_ptr][7:0];
								wr_mark_out   = fifo_mem[fifo_rd_ptr][8];
								wr_byte_valid = 1'b1;
								if (wr_mark_out && !wr_prev_mark)
									next_wr_crc = crc16_byte(16'hFFFF, wr_byte_out);
								else
									next_wr_crc = crc16_byte(wr_crc_reg, wr_byte_out);
								wr_crc_reg   <= next_wr_crc;
								wr_prev_mark <= wr_mark_out;
							end
						end else begin
							r_error[0] <= 1'b1; // Write underrun
						end
					end
				end

				// ---- Write Sector Parser (MFM DAM & Apple 6-and-2 GCR Data Field) ----
				if (!stream_wr_en) begin
					wrp_st       <= WRP_IDLE;
					wrp_mark_cnt <= 2'd0;
				end else if (wr_byte_valid) begin
					if (!is_gcr_mode) begin
						// MFM Write Parser
						case (wrp_st)
							WRP_IDLE: begin
								if (wr_mark_out && (wr_byte_out == 8'hA1)) begin
									wrp_mark_cnt <= 2'd1;
									wrp_st       <= WRP_MFM_MARK;
								end
							end
							WRP_MFM_MARK: begin
								if (wr_mark_out && (wr_byte_out == 8'hA1)) begin
									if (wrp_mark_cnt < 2'd3)
										wrp_mark_cnt <= wrp_mark_cnt + 2'd1;
								end else if (wrp_mark_cnt >= 2'd3 && !wr_mark_out && (wr_byte_out == 8'hFB)) begin
									wrp_byte_cnt   <= 9'd0;
									wrp_target_sec <= (last_id_sec >= 5'd1 && last_id_sec <= cur_spt) ? last_id_sec : 5'd1;
									wrp_st         <= WRP_MFM_DATA;
								end else if (wrp_mark_cnt >= 2'd3 && !wr_mark_out && (wr_byte_out == 8'hFE)) begin
									wrp_st <= WRP_MFM_ID_C;
								end else begin
									wrp_mark_cnt <= 2'd0;
									wrp_st       <= WRP_IDLE;
								end
							end
							WRP_MFM_ID_C: wrp_st <= WRP_MFM_ID_H;
							WRP_MFM_ID_H: wrp_st <= WRP_MFM_ID_R;
							WRP_MFM_ID_R: begin
								last_id_sec <= wr_byte_out[4:0];
								wrp_st      <= WRP_MFM_ID_N;
							end
							WRP_MFM_ID_N: wrp_st <= WRP_IDLE;
							WRP_MFM_DATA: begin
								wrp_buf_we    <= 1'b1;
								wrp_buf_waddr <= wrp_byte_cnt;
								wrp_buf_wdata <= wr_byte_out;
								if (wrp_byte_cnt == 9'd511) begin
									wr_fl_req  <= 1'b1;
									wr_fl_drv  <= active_drv;
									wr_fl_lsec <= calc_linear_sector(drv_fmt[active_drv], drv_cyl[active_drv], eff_hdsel, wrp_target_sec);
									if (sec_rd_valid && (sec_rd_drv == active_drv) &&
									    (sec_rd_lsec == calc_linear_sector(drv_fmt[active_drv], drv_cyl[active_drv], eff_hdsel, wrp_target_sec)))
										sec_rd_valid <= 1'b0;
									wrp_st <= WRP_IDLE;
								end else begin
									wrp_byte_cnt <= wrp_byte_cnt + 9'd1;
								end
							end
							default: wrp_st <= WRP_IDLE;
						endcase
					end else begin
						// Apple 3.5" Sony GCR Write Parser ($D5, $AA, $AD + sec + 175 groups + 4 chk)
						case (wrp_st)
							WRP_IDLE: begin
								if (wr_byte_out == 8'hD5)
									wrp_st <= WRP_GCR_AA;
							end
							WRP_GCR_AA: begin
								if (wr_byte_out == 8'hAA)
									wrp_st <= WRP_GCR_AD;
								else if (wr_byte_out != 8'hD5)
									wrp_st <= WRP_IDLE;
							end
							WRP_GCR_AD: begin
								if (wr_byte_out == 8'hAD)
									wrp_st <= WRP_GCR_SEC;
								else
									wrp_st <= WRP_IDLE;
							end
							WRP_GCR_SEC: begin
								dec_val          = {2'b00, gcr_dec(wr_byte_out)};
								wrp_target_sec   <= dec_val[4:0];
								wrp_gcr_c1       <= 8'h00;
								wrp_gcr_c2       <= 8'h00;
								wrp_gcr_c3       <= 8'h00;
								wrp_gcr_grp      <= 8'd0;
								wrp_gcr_sub      <= 2'd0;
								wrp_gcr_out_idx  <= 10'd0;
								wrp_gcr_c1_carry <= 1'b0;
								wrp_st           <= WRP_GCR_BODY;
							end
							WRP_GCR_BODY: begin
								case (wrp_gcr_sub)
									2'd0: begin
										wrp_gcr_top <= gcr_dec(wr_byte_out);
										wrp_gcr_sub <= 2'd1;
									end
									2'd1: begin
										c3_msb = wrp_gcr_c3[7];
										c3_rot = {wrp_gcr_c3[6:0], wrp_gcr_c3[7]};
										dec_val = {wrp_gcr_top[5:4], gcr_dec(wr_byte_out)} ^ c3_rot;
										dsum = {1'b0, wrp_gcr_c1} + {1'b0, dec_val} + {8'd0, c3_msb};
										wrp_gcr_c1       <= dsum[7:0];
										wrp_gcr_c1_carry <= dsum[8];
										wrp_gcr_c3       <= c3_rot;
										if (wrp_gcr_out_idx >= 10'd12 && wrp_gcr_out_idx < 10'd524) begin
											wrp_buf_we    <= 1'b1;
											wrp_buf_waddr <= wrp_gcr_out_idx[8:0] - 9'd12;
											wrp_buf_wdata <= dec_val;
										end
										wrp_gcr_out_idx <= wrp_gcr_out_idx + 10'd1;
										wrp_gcr_sub     <= 2'd2;
									end
									2'd2: begin
										dec_val = {wrp_gcr_top[3:2], gcr_dec(wr_byte_out)} ^ wrp_gcr_c1;
										dsum = {1'b0, wrp_gcr_c2} + {1'b0, dec_val} + {8'd0, wrp_gcr_c1_carry};
										wrp_gcr_c2       <= dsum[7:0];
										wrp_gcr_c1_carry <= dsum[8];
										if (wrp_gcr_out_idx >= 10'd12 && wrp_gcr_out_idx < 10'd524) begin
											wrp_buf_we    <= 1'b1;
											wrp_buf_waddr <= wrp_gcr_out_idx[8:0] - 9'd12;
											wrp_buf_wdata <= dec_val;
										end
										wrp_gcr_out_idx <= wrp_gcr_out_idx + 10'd1;
										if (wrp_gcr_grp == 8'd174) begin
											wrp_gcr_sub <= 2'd0;
											wrp_st      <= WRP_GCR_CHK;
										end else begin
											wrp_gcr_sub <= 2'd3;
										end
									end
									2'd3: begin
										dec_val = {wrp_gcr_top[1:0], gcr_dec(wr_byte_out)} ^ wrp_gcr_c2;
										wrp_gcr_c3 <= wrp_gcr_c3 + dec_val + {7'd0, wrp_gcr_c1_carry};
										if (wrp_gcr_out_idx >= 10'd12 && wrp_gcr_out_idx < 10'd524) begin
											wrp_buf_we    <= 1'b1;
											wrp_buf_waddr <= wrp_gcr_out_idx[8:0] - 9'd12;
											wrp_buf_wdata <= dec_val;
										end
										wrp_gcr_out_idx <= wrp_gcr_out_idx + 10'd1;
										wrp_gcr_grp     <= wrp_gcr_grp + 8'd1;
										wrp_gcr_sub     <= 2'd0;
									end
								endcase
							end
							WRP_GCR_CHK: begin
								if (wrp_gcr_sub == 2'd3) begin
									wr_fl_req  <= 1'b1;
									wr_fl_drv  <= active_drv;
									wr_fl_lsec <= calc_linear_sector(
										drv_fmt[active_drv],
										drv_cyl[active_drv],
										(drv_fmt[active_drv] == FMT_400K) ? 1'b0 : eff_hdsel,
										wrp_target_sec
									);
									if (sec_rd_valid && (sec_rd_drv == active_drv) &&
									    (sec_rd_lsec == calc_linear_sector(
										drv_fmt[active_drv],
										drv_cyl[active_drv],
										(drv_fmt[active_drv] == FMT_400K) ? 1'b0 : eff_hdsel,
										wrp_target_sec)))
										sec_rd_valid <= 1'b0;
									wrp_st <= WRP_IDLE;
								end else begin
									wrp_gcr_sub <= wrp_gcr_sub + 2'd1;
								end
							end
							default: wrp_st <= WRP_IDLE;
						endcase
					end
				end

				// ---- Unified 2-Entry FIFO Update (handles simultaneous push + pop) ----
				if (do_clear_fifo) begin
					fifo_rd_ptr  <= 1'b0;
					fifo_wr_ptr  <= 1'b0;
					fifo_count   <= 2'd0;
					rd_crc_reg   <= 16'hFFFF;
					rd_prev_mark <= 1'b0;
					ism_synced   <= 1'b0;
					wr_crc_reg   <= 16'hFFFF;
					wr_prev_mark <= 1'b0;
					wr_crc_emit  <= 2'd0;
				end else begin
					// Select active push/pop sources by direction
					if (!ism_wr_mode) begin
						// Read mode: streamer pushes, CPU pops
						case ({str_fifo_push, cpu_fifo_pop})
							2'b10: begin
								if (fifo_count < 2'd2) begin
									fifo_mem[fifo_wr_ptr] <= str_fifo_wval;
									fifo_wr_ptr           <= ~fifo_wr_ptr;
									fifo_count            <= fifo_count + 2'd1;
								end else begin
									r_error[0] <= 1'b1;
								end
							end
							2'b01: begin
								if (fifo_count > 2'd0) begin
									fifo_rd_ptr <= ~fifo_rd_ptr;
									fifo_count  <= fifo_count - 2'd1;
								end else begin
									r_error[0] <= 1'b1;
								end
							end
							2'b11: begin
								fifo_mem[fifo_wr_ptr] <= str_fifo_wval;
								fifo_wr_ptr           <= ~fifo_wr_ptr;
								fifo_rd_ptr           <= ~fifo_rd_ptr;
							end
							default: ;
						endcase
					end else begin
						// Write mode: CPU pushes, serializer pops
						case ({cpu_fifo_push, str_fifo_pop})
							2'b10: begin
								if (fifo_count < 2'd2) begin
									fifo_mem[fifo_wr_ptr] <= cpu_fifo_wval;
									fifo_wr_ptr           <= ~fifo_wr_ptr;
									fifo_count            <= fifo_count + 2'd1;
								end else begin
									r_error[0] <= 1'b1;
								end
							end
							2'b01: begin
								if (fifo_count > 2'd0) begin
									fifo_rd_ptr <= ~fifo_rd_ptr;
									fifo_count  <= fifo_count - 2'd1;
								end
							end
							2'b11: begin
								fifo_mem[fifo_wr_ptr] <= cpu_fifo_wval;
								fifo_wr_ptr           <= ~fifo_wr_ptr;
								fifo_rd_ptr           <= ~fifo_rd_ptr;
							end
							default: ;
						endcase
					end
				end
			end
			end

			// -----------------------------------------------------------------
			// 5. Memory / SD Loader & Writer FSM (clk_40 domain)
			// -----------------------------------------------------------------
			case (mem_st)
				MEM_IDLE: begin
					if (mount_pending[0] || mount_pending[1]) begin
						mem_drv       <= mount_pending[0] ? 1'b0 : 1'b1;
						mem_lba_cur   <= 12'd0;
						mem_lba_rem   <= mount_pending[0] ? mount_blks_0 : mount_blks_1;
						mem_first_lba <= 1'b1;
						dc42_data_sz  <= 32'd0;
						dc42_tag_sz   <= 32'd0;
						dc42_magic    <= 16'h0000;
						mem_st        <= MEM_MNT_SD_REQ;
					end else if (wr_fl_req) begin
						wr_fl_req     <= 1'b0;
						mem_drv       <= wr_fl_drv;
						mem_lsec      <= wr_fl_lsec;
						mem_is_dc42   <= drv_is_dc42[wr_fl_drv];
						mem_word_idx  <= 10'd0;
						mem_word_cnt  <= drv_is_dc42[wr_fl_drv] ? 10'd65 : 10'd64;
						mem_sub_idx   <= 3'd0;
						mem_word_acc  <= 64'h0;
						mem_first_lba <= 1'b0;
						mem_st        <= MEM_WR_BUF_RD;
					end else if (rd_pf_req) begin
						rd_pf_req    <= 1'b0;
						mem_drv      <= rd_pf_drv;
						mem_lsec     <= rd_pf_lsec;
						mem_is_dc42  <= drv_is_dc42[rd_pf_drv];
						mem_word_idx <= 10'd0;
						mem_word_cnt <= drv_is_dc42[rd_pf_drv] ? 10'd65 : 10'd64;
						mem_sub_idx  <= 3'd0;
						mem_st       <= MEM_RD_DDR_ISSUE;
					end
				end

				// ---- Mount: read LBA 0 (1 blk) then up to 8-block (sd_blk_cnt <= 7) chunks ----
				MEM_MNT_SD_REQ: begin
					if (mem_first_lba) begin
						mem_blk_n              <= 4'd1;
						sd_blk_cnt_r[mem_drv]  <= 6'd0;
					end else if (mem_lba_rem >= 12'd8) begin
						mem_blk_n              <= 4'd8;
						sd_blk_cnt_r[mem_drv]  <= 6'd7;
					end else begin
						mem_blk_n              <= mem_lba_rem[3:0];
						sd_blk_cnt_r[mem_drv]  <= {2'd0, mem_lba_rem[3:0] - 4'd1};
					end
					sd_lba_r[mem_drv] <= {20'd0, mem_lba_cur};
					sd_rd_r[mem_drv]  <= 1'b1;
					mem_st            <= MEM_MNT_SD_ACK;
				end

				MEM_MNT_SD_ACK: begin
					if (sd_ack[mem_drv])
						sd_rd_r[mem_drv] <= 1'b0;

					// Capture DiskCopy 4.2 header fields from LBA 0
					if (mem_first_lba && sd_buff_wr) begin
						case (sd_buff_addr[7:0])
							8'd32: dc42_data_sz[31:16] <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};
							8'd33: dc42_data_sz[15:0]  <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};
							8'd34: dc42_tag_sz[31:16]  <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};
							8'd35: dc42_tag_sz[15:0]   <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};
							8'd41: dc42_magic          <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};
							default: ;
						endcase
					end

					if (!sd_rd_r[mem_drv] && !sd_ack[mem_drv]) begin
						if (mem_first_lba) begin
							// Auto-detect .dc42 vs raw format
							if ((dc42_magic == 16'h0100) &&
							    (dc42_data_sz + dc42_tag_sz + 32'd84 == {10'd0, mount_size[mem_drv]})) begin
								drv_is_dc42[mem_drv] <= 1'b1;
								if (dc42_data_sz == 32'd409600) begin
									drv_fmt[mem_drv]   <= FMT_400K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else if (dc42_data_sz == 32'd819200) begin
									drv_fmt[mem_drv]   <= FMT_800K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else if (dc42_data_sz == 32'd737280) begin
									drv_fmt[mem_drv]   <= FMT_720K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else begin
									drv_fmt[mem_drv]   <= FMT_1440K;
									drv_is_hd[mem_drv] <= 1'b1;
								end
							end else begin
								drv_is_dc42[mem_drv] <= 1'b0;
								if (mount_size[mem_drv] == 22'd409600) begin
									drv_fmt[mem_drv]   <= FMT_400K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else if (mount_size[mem_drv] == 22'd819200) begin
									drv_fmt[mem_drv]   <= FMT_800K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else if (mount_size[mem_drv] == 22'd737280) begin
									drv_fmt[mem_drv]   <= FMT_720K;
									drv_is_hd[mem_drv] <= 1'b0;
								end else begin
									drv_fmt[mem_drv]   <= FMT_1440K;
									drv_is_hd[mem_drv] <= 1'b1;
								end
							end
						end
						mem_word_idx <= 10'd0;
						mem_word_cnt <= {mem_blk_n, 6'd0}; // mem_blk_n * 64 words
						mem_sub_idx  <= 3'd0;
						mem_st       <= MEM_MNT_DDR_RD_S;
					end
				end

				MEM_MNT_DDR_RD_S: begin
					// Wait 1 cycle for synchronous M10K read of sd_stage_ram
					mem_st <= MEM_MNT_DDR_PACK;
				end

				MEM_MNT_DDR_PACK: begin
					case (mem_sub_idx[1:0])
						2'd0: mem_word_acc[15:0]  <= sd_stage_q;
						2'd1: mem_word_acc[31:16] <= sd_stage_q;
						2'd2: mem_word_acc[47:32] <= sd_stage_q;
						2'd3: mem_word_acc[63:48] <= sd_stage_q;
					endcase
					if (mem_sub_idx[1:0] == 2'd3) begin
						ddr_cmd_we     <= 1'b1;
						ddr_cmd_addr   <= {mem_drv, ({mem_lba_cur, 6'd0} + {8'd0, mem_word_idx})};
						ddr_cmd_be     <= 8'hFF;
						ddr_cmd_wdata  <= {sd_stage_q, mem_word_acc[47:0]};
						ddr_req_tog_40 <= ~ddr_req_tog_40;
						mem_st         <= MEM_MNT_DDR_WAIT;
					end else begin
						mem_sub_idx <= mem_sub_idx + 3'd1;
						mem_st      <= MEM_MNT_DDR_RD_S;
					end
				end

				MEM_MNT_DDR_WAIT: begin
					if (!ddr_busy_40) begin
						mem_sub_idx <= 3'd0;
						if (mem_word_idx + 10'd1 >= mem_word_cnt) begin
							mem_st <= MEM_MNT_NEXT;
						end else begin
							mem_word_idx <= mem_word_idx + 10'd1;
							mem_st       <= MEM_MNT_DDR_RD_S;
						end
					end
				end

				MEM_MNT_NEXT: begin
					mem_first_lba <= 1'b0;
					if (mem_lba_rem <= {8'd0, mem_blk_n}) begin
						mount_pending[mem_drv] <= 1'b0;
						drv_wp[mem_drv]        <= mount_ro[mem_drv];
						drv_disk_in[mem_drv]   <= 1'b1;
						sec_rd_valid           <= 1'b0;
						mem_st                 <= MEM_IDLE;
					end else begin
						mem_lba_cur <= mem_lba_cur + {8'd0, mem_blk_n};
						mem_lba_rem <= mem_lba_rem - {8'd0, mem_blk_n};
						mem_st      <= MEM_MNT_SD_REQ;
					end
				end

				// ---- Read Sector Prefetch: DDR3 -> sec_rd_buf[0:511] ----
				MEM_RD_DDR_ISSUE: begin
					ddr_cmd_we <= 1'b0;
					if (!mem_is_dc42)
						ddr_cmd_addr <= {mem_drv, mem_lsec, mem_word_idx[5:0]};
					else
						ddr_cmd_addr <= {mem_drv, ({mem_lsec, 6'd0} + 18'd10 + {8'd0, mem_word_idx})};
					ddr_cmd_be     <= 8'hFF;
					ddr_req_tog_40 <= ~ddr_req_tog_40;
					mem_st         <= MEM_RD_DDR_WAIT;
				end

				MEM_RD_DDR_WAIT: begin
					if (!ddr_busy_40) begin
						if (!mem_is_dc42) begin
							mem_word_acc <= ddr_resp_rdata_80;
							mem_sub_idx  <= 3'd0;
							mem_st       <= MEM_RD_BUF_FILL;
						end else if (mem_word_idx == 10'd0) begin
							// .dc42 offset 84 = 10*8 + 4: capture upper 4 bytes of word 0
							mem_prev_hi32 <= ddr_resp_rdata_80[63:32];
							mem_word_idx  <= 10'd1;
							mem_st        <= MEM_RD_DDR_ISSUE;
						end else begin
							mem_word_acc  <= {ddr_resp_rdata_80[31:0], mem_prev_hi32};
							mem_prev_hi32 <= ddr_resp_rdata_80[63:32];
							mem_sub_idx   <= 3'd0;
							mem_word_idx  <= mem_word_idx - 10'd1; // write target word 0..63
							mem_st        <= MEM_RD_BUF_FILL;
						end
					end
				end

				MEM_RD_BUF_FILL: begin
					if (mem_sub_idx == 3'd7) begin
						if (!mem_is_dc42) begin
							if (mem_word_idx == 10'd63) begin
								sec_rd_valid <= 1'b1;
								sec_rd_drv   <= mem_drv;
								sec_rd_lsec  <= mem_lsec;
								mem_st       <= MEM_IDLE;
							end else begin
								mem_word_idx <= mem_word_idx + 10'd1;
								mem_st       <= MEM_RD_DDR_ISSUE;
							end
						end else begin
							if (mem_word_idx == 10'd63) begin
								sec_rd_valid <= 1'b1;
								sec_rd_drv   <= mem_drv;
								sec_rd_lsec  <= mem_lsec;
								mem_st       <= MEM_IDLE;
							end else begin
								mem_word_idx <= mem_word_idx + 10'd2; // advance to next DDR3 word (2..64)
								mem_st       <= MEM_RD_DDR_ISSUE;
							end
						end
					end else begin
						mem_sub_idx <= mem_sub_idx + 3'd1;
					end
				end

				// ---- Write Sector Flush: sec_wr_buf -> DDR3 -> sd_stage_ram -> sd_wr ----
				MEM_WR_BUF_RD: begin
					// 1-cycle M10K read latency: capture on sub_idx > 0 or use 2-phase
					// Use mem_first_lba as read-ready phase flag (0=present addr, 1=latch data)
					if (!mem_first_lba) begin
						mem_first_lba <= 1'b1;
					end else begin
						mem_first_lba <= 1'b0;
						if (!mem_is_dc42) begin
							case (mem_sub_idx)
								3'd0: mem_word_acc[7:0]   <= sec_wr_q;
								3'd1: mem_word_acc[15:8]  <= sec_wr_q;
								3'd2: mem_word_acc[23:16] <= sec_wr_q;
								3'd3: mem_word_acc[31:24] <= sec_wr_q;
								3'd4: mem_word_acc[39:32] <= sec_wr_q;
								3'd5: mem_word_acc[47:40] <= sec_wr_q;
								3'd6: mem_word_acc[55:48] <= sec_wr_q;
								3'd7: mem_word_acc[63:56] <= sec_wr_q;
							endcase
							if (mem_sub_idx == 3'd7) begin
								ddr_cmd_we     <= 1'b1;
								ddr_cmd_addr   <= {mem_drv, mem_lsec, mem_word_idx[5:0]};
								ddr_cmd_be     <= 8'hFF;
								ddr_cmd_wdata  <= {sec_wr_q, mem_word_acc[55:0]};
								ddr_req_tog_40 <= ~ddr_req_tog_40;
								mem_st         <= MEM_WR_DDR_WAIT;
							end else begin
								mem_sub_idx <= mem_sub_idx + 3'd1;
							end
						end else if (mem_word_idx == 10'd0) begin
							// .dc42 word 0: bytes 0..3 -> upper 32 bits (be = 8'hF0)
							case (mem_sub_idx[1:0])
								2'd0: mem_word_acc[39:32] <= sec_wr_q;
								2'd1: mem_word_acc[47:40] <= sec_wr_q;
								2'd2: mem_word_acc[55:48] <= sec_wr_q;
								2'd3: mem_word_acc[63:56] <= sec_wr_q;
							endcase
							if (mem_sub_idx[1:0] == 2'd3) begin
								ddr_cmd_we     <= 1'b1;
								ddr_cmd_addr   <= {mem_drv, ({mem_lsec, 6'd0} + 18'd10)};
								ddr_cmd_be     <= 8'hF0;
								ddr_cmd_wdata  <= {sec_wr_q, mem_word_acc[55:32], 32'h0};
								ddr_req_tog_40 <= ~ddr_req_tog_40;
								mem_st         <= MEM_WR_DDR_WAIT;
							end else begin
								mem_sub_idx <= mem_sub_idx + 3'd1;
							end
						end else if (mem_word_idx == 10'd64) begin
							// .dc42 word 64: bytes 508..511 -> lower 32 bits (be = 8'h0F)
							case (mem_sub_idx[1:0])
								2'd0: mem_word_acc[7:0]   <= sec_wr_q;
								2'd1: mem_word_acc[15:8]  <= sec_wr_q;
								2'd2: mem_word_acc[23:16] <= sec_wr_q;
								2'd3: mem_word_acc[31:24] <= sec_wr_q;
							endcase
							if (mem_sub_idx[1:0] == 2'd3) begin
								ddr_cmd_we     <= 1'b1;
								ddr_cmd_addr   <= {mem_drv, ({mem_lsec, 6'd0} + 18'd74)};
								ddr_cmd_be     <= 8'h0F;
								ddr_cmd_wdata  <= {32'h0, sec_wr_q, mem_word_acc[23:0]};
								ddr_req_tog_40 <= ~ddr_req_tog_40;
								mem_st         <= MEM_WR_DDR_WAIT;
							end else begin
								mem_sub_idx <= mem_sub_idx + 3'd1;
							end
						end else begin
							// .dc42 words 1..63: full 8-byte words
							case (mem_sub_idx)
								3'd0: mem_word_acc[7:0]   <= sec_wr_q;
								3'd1: mem_word_acc[15:8]  <= sec_wr_q;
								3'd2: mem_word_acc[23:16] <= sec_wr_q;
								3'd3: mem_word_acc[31:24] <= sec_wr_q;
								3'd4: mem_word_acc[39:32] <= sec_wr_q;
								3'd5: mem_word_acc[47:40] <= sec_wr_q;
								3'd6: mem_word_acc[55:48] <= sec_wr_q;
								3'd7: mem_word_acc[63:56] <= sec_wr_q;
							endcase
							if (mem_sub_idx == 3'd7) begin
								ddr_cmd_we     <= 1'b1;
								ddr_cmd_addr   <= {mem_drv, ({mem_lsec, 6'd0} + 18'd10 + {8'd0, mem_word_idx})};
								ddr_cmd_be     <= 8'hFF;
								ddr_cmd_wdata  <= {sec_wr_q, mem_word_acc[55:0]};
								ddr_req_tog_40 <= ~ddr_req_tog_40;
								mem_st         <= MEM_WR_DDR_WAIT;
							end else begin
								mem_sub_idx <= mem_sub_idx + 3'd1;
							end
						end
					end
				end

				MEM_WR_DDR_WAIT: begin
					if (!ddr_busy_40) begin
						mem_sub_idx   <= 3'd0;
						mem_first_lba <= 1'b0;
						if (mem_word_idx + 10'd1 >= mem_word_cnt) begin
							// Stage 1 (raw) or 2 (.dc42) complete LBAs from DDR3 into sd_stage_ram
							mem_word_idx <= 10'd0;
							mem_word_cnt <= mem_is_dc42 ? 10'd128 : 10'd64;
							mem_st       <= MEM_WR_SD_DDR_RD;
						end else begin
							mem_word_idx <= mem_word_idx + 10'd1;
							mem_st       <= MEM_WR_BUF_RD;
						end
					end
				end

				MEM_WR_SD_DDR_RD: begin
					ddr_cmd_we     <= 1'b0;
					ddr_cmd_addr   <= {mem_drv, ({mem_lsec, 6'd0} + {8'd0, mem_word_idx})};
					ddr_cmd_be     <= 8'hFF;
					ddr_req_tog_40 <= ~ddr_req_tog_40;
					mem_st         <= MEM_WR_SD_DDR_WT;
				end

				MEM_WR_SD_DDR_WT: begin
					if (!ddr_busy_40) begin
						mem_word_acc <= ddr_resp_rdata_80;
						mem_sub_idx  <= 3'd0;
						mem_st       <= MEM_WR_SD_STG;
					end
				end

				MEM_WR_SD_STG: begin
					if (mem_sub_idx[1:0] == 2'd3) begin
						mem_sub_idx <= 3'd0;
						if (mem_word_idx + 10'd1 >= mem_word_cnt)
							mem_st <= MEM_WR_SD_REQ;
						else begin
							mem_word_idx <= mem_word_idx + 10'd1;
							mem_st       <= MEM_WR_SD_DDR_RD;
						end
					end else begin
						mem_sub_idx <= mem_sub_idx + 3'd1;
					end
				end

				MEM_WR_SD_REQ: begin
					sd_lba_r[mem_drv]     <= {20'd0, mem_lsec};
					sd_blk_cnt_r[mem_drv] <= mem_is_dc42 ? 6'd1 : 6'd0;
					sd_wr_r[mem_drv]      <= 1'b1;
					mem_st                <= MEM_WR_SD_ACK;
				end

				MEM_WR_SD_ACK: begin
					if (sd_ack[mem_drv])
						sd_wr_r[mem_drv] <= 1'b0;
					if (!sd_wr_r[mem_drv] && !sd_ack[mem_drv])
						mem_st <= MEM_IDLE;
				end

				default: mem_st <= MEM_IDLE;
			endcase
		end
	end

	wire _unused_ok = &{1'b0, sd_buff_addr[12:11], ism_iwm_cfg_reg,
	                    mount_sz_p0[21], mount_sz_p0[8:0], mount_sz_p1[21], mount_sz_p1[8:0]};

endmodule
