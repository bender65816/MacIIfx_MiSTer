// VIA1 (65C22 @ $50F0_0000, 783.36 kHz E-clock) + Custom CMOS RTC & 256-Byte XPRAM (343-0042-B).
module iifx_via1_rtc (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        cold_reset,
	input  wire        ce_via_e,
	input  wire        ce_32k768,
	input  wire        ce_1hz,
	input  wire [32:0] host_timestamp,   // MiSTer UNIX seconds since 1970-01-01
	input  wire        cfg_addr32_en
`ifdef VERILATOR
	                                 = 1'b0
`endif
	, // Default XPRAM $8A: 1=32-bit ($05), 0=24-bit ($00)

	// 68030 Host Port ($50F0_0000..$50F0_1FFF, RS = A[12:9], 8-bit on D31:24)
	input  wire        via_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [3:0] via_rs,
	input  wire  [7:0] via_din,
	output wire  [7:0] via_dout,
	output wire        via_dsack0_n,

	// Persistence port for 256-byte XPRAM (Slot 6 / NVRAM)
	input  wire  [7:0] nvram_ext_addr,
	input  wire        nvram_ext_we,
	input  wire        nvram_ext_wipe
`ifdef VERILATOR
	                                  = 1'b0
`endif
	,
	input  wire  [7:0] nvram_ext_wdata,
	output wire  [7:0] nvram_ext_rdata,
	input  wire        nvram_dirty_clr
`ifdef VERILATOR
	                                   = 1'b0
`endif
	,
	output wire        nvram_dirty,
	output wire        nvram_we_stb,

	// Outputs
	output wire        snd_mute,         // VIA1 PB7 (vSndEnb: 1 = mute)
	output wire        via1_irq,         // active-high to OSS bit 11
	output wire        rtc_1hz_irq       // active-high to OSS bit 12
);

	// -------------------------------------------------------------------------
	// 68030 to 65C22 E-clock bus synchronization
	// -------------------------------------------------------------------------
	wire       via_active = via_cs && !cpu_as_n && !cpu_ds_n;
	reg        via_done;
	reg  [7:0] via_rdata_lat;
	wire [7:0] via_core_dout;
	wire       via_bus_ce = via_active && !via_done && ce_via_e;

	always @(posedge clk_40) begin
		if (reset || cold_reset) begin
			via_done      <= 1'b0;
			via_rdata_lat <= 8'h00;
		end else if (!via_active) begin
			via_done <= 1'b0;
		end else if (via_bus_ce) begin
			via_done      <= 1'b1;
			via_rdata_lat <= via_core_dout;
		end
	end

	assign via_dout     = via_done ? via_rdata_lat : via_core_dout;
	assign via_dsack0_n = !(via_active && via_done);

	// -------------------------------------------------------------------------
	// VIA1 Port A / Port B & Control Line wiring
	// -------------------------------------------------------------------------
	// PA strap: (PA & $56) == $52 -> boxMacIIfx (13)
	localparam [7:0] PA_STRAP_IIFX = 8'b1101_0011;

	wire [7:0] via_pb_out;
	wire [7:0] via_ddrb;
	wire [7:0] via_pa_out_nc;
	wire [7:0] via_ddra_nc;
	wire       via_ca2_out_nc, via_ca2_oe_nc;
	wire       via_cb1_out_nc, via_cb1_oe_nc;
	wire       via_cb2_out_nc, via_cb2_oe_nc;
	wire [7:0] via_pcr_nc;

	reg        rtc_dout;
	reg        rtc_1hz_sq;

	assign snd_mute     = via_ddrb[7] ? via_pb_out[7] : 1'b1;
	wire   rtc_ce_n     = via_ddrb[2] ? via_pb_out[2] : 1'b1;
	wire   rtc_sck      = via_ddrb[1] ? via_pb_out[1] : 1'b1;
	wire   rtc_din      = via_ddrb[0] ? via_pb_out[0] : 1'b1;
	wire [7:0] via_pb_in = {7'b111_1111, rtc_dout};

	always @(posedge clk_40) begin
		if (cold_reset) begin
			rtc_1hz_sq <= 1'b1;
		end else begin
			rtc_1hz_sq <= !ce_1hz;
		end
	end

	assign rtc_1hz_irq = !rtc_1hz_sq;

	via6522 u_via1 (
		.clk        (clk_40),
		.reset      (reset),
		.cold_reset (cold_reset),
		.ph0_en     (ce_via_e),
		.bus_ce     (via_bus_ce),
		.cs         (via_cs),
		.we         (!cpu_rw),
		.addr       (via_rs),
		.din        (via_din),
		.dout       (via_core_dout),
		.irq        (via1_irq),
		.pa_in      (PA_STRAP_IIFX),
		.pa_out     (via_pa_out_nc),
		.ddra       (via_ddra_nc),
		.pb_in      (via_pb_in),
		.pb_out     (via_pb_out),
		.ddrb       (via_ddrb),
		.ca1_in     (1'b1),
		.ca2_in     (rtc_1hz_sq),
		.ca2_out    (via_ca2_out_nc),
		.ca2_oe     (via_ca2_oe_nc),
		.cb1_in     (1'b1),
		.cb1_out    (via_cb1_out_nc),
		.cb1_oe     (via_cb1_oe_nc),
		.cb2_in     (1'b1),
		.cb2_out    (via_cb2_out_nc),
		.cb2_oe     (via_cb2_oe_nc),
		.pcr_out    (via_pcr_nc)
	);

	// -------------------------------------------------------------------------
	// 343-0042-B Custom CMOS RTC & 256-Byte Unified XPRAM
	// -------------------------------------------------------------------------
	localparam [2:0] RTC_CMD        = 3'd0;
	localparam [2:0] RTC_EXT_ADDR   = 3'd1;
	localparam [2:0] RTC_READ_DATA  = 3'd2;
	localparam [2:0] RTC_WRITE_DATA = 3'd3;
	localparam [2:0] RTC_DONE       = 3'd4;

	localparam [1:0] TGT_SEC        = 2'd0;
	localparam [1:0] TGT_TEST       = 2'd1;
	localparam [1:0] TGT_WP         = 2'd2;
	localparam [1:0] TGT_XPRAM      = 2'd3;

	reg [31:0] seconds;
	reg  [7:0] test_reg;
	reg        write_protect;
	(* ramstyle = "M10K" *) reg [7:0] xpram [0:255];
	reg        xpram_pend_we;
	reg  [7:0] xpram_pend_addr;
	reg  [7:0] xpram_pend_data;
	reg  [7:0] xpram_rtc_q;
	reg  [7:0] xpram_ext_q;
	reg        rtc_load_tx_q;
	reg        dirty_r;
	reg        we_stb_r;
	reg        cfg_addr32_prev;
	reg        nvr_legacy_heal;
	reg        host_ts_tog_prev;

	reg  [2:0] rtc_state;
	reg  [2:0] rtc_bit_cnt;
	reg  [7:0] rtc_rx_shift;
	reg  [7:0] rtc_tx_shift;
	reg        rtc_sck_prev;
	reg        rtc_cmd_rd;
	reg  [2:0] rtc_ext_sec;
	reg  [1:0] rtc_tgt;
	reg  [1:0] rtc_sec_idx;
	reg  [7:0] rtc_xpram_addr;

	wire sck_rise = !rtc_sck_prev &&  rtc_sck;
	wire sck_fall =  rtc_sck_prev && !rtc_sck;
	wire sec_tick = (test_reg[7:6] == 2'b00) ? ce_1hz : ce_32k768;

	wire [7:0] rx_byte = {rtc_rx_shift[6:0], rtc_din};

	function automatic [7:0] get_sec_byte(input [31:0] sec_val, input [1:0] idx);
		begin
			case (idx)
				2'd0: get_sec_byte = sec_val[7:0];
				2'd1: get_sec_byte = sec_val[15:8];
				2'd2: get_sec_byte = sec_val[23:16];
				2'd3: get_sec_byte = sec_val[31:24];
			endcase
		end
	endfunction

	integer i;
	initial begin
		via_done       = 1'b0;
		via_rdata_lat  = 8'h00;
		rtc_dout       = 1'b1;
		rtc_1hz_sq     = 1'b1;
		seconds        = 32'hA000_0000;
		test_reg       = 8'h00;
		write_protect  = 1'b1;
		dirty_r        = 1'b0;
		we_stb_r       = 1'b0;
		cfg_addr32_prev  = 1'b0;
		nvr_legacy_heal  = 1'b0;
		host_ts_tog_prev = 1'b0;
		rtc_state      = RTC_CMD;
		rtc_bit_cnt    = 3'd0;
		rtc_rx_shift   = 8'h00;
		rtc_tx_shift   = 8'hFF;
		rtc_sck_prev   = 1'b1;
		rtc_cmd_rd     = 1'b0;
		rtc_ext_sec    = 3'd0;
		rtc_tgt        = TGT_SEC;
		rtc_sec_idx    = 2'd0;
		rtc_xpram_addr = 8'h00;
		xpram_pend_we   = 1'b0;
		xpram_pend_addr = 8'h00;
		xpram_pend_data = 8'h00;
		xpram_rtc_q     = 8'h00;
		xpram_ext_q     = 8'h00;
		rtc_load_tx_q   = 1'b0;
		for (i = 0; i < 256; i = i + 1)
			xpram[i] = 8'h00;
		xpram[8'h08] = 8'h17; // SPVolCtl ('mcky' tracking 2, speaker volume 7; ROM $4080C686)
		xpram[8'h09] = 8'h88; // SPClikCaret (DoubleTime/CaretTime = 32 ticks; ROM $4080C687)
		xpram[8'h0A] = 8'h00; // SPMisc1
		xpram[8'h0B] = 8'h4C; // SPMisc2 (mouse scaling on, menu blink 3; ROM $4080C689)
		xpram[8'h0C] = 8'h4E; // 'N'
		xpram[8'h0D] = 8'h75; // 'u'
		xpram[8'h0E] = 8'h4D; // 'M'
		xpram[8'h0F] = 8'h63; // 'c'
		xpram[8'h10] = 8'hA8; // SPValid signature (ROM $4080C676 table)
		xpram[8'h14] = 8'hCC; // SPPortA hi
		xpram[8'h15] = 8'h0A; // SPPortA lo
		xpram[8'h16] = 8'hCC; // SPPortB hi
		xpram[8'h17] = 8'h0A; // SPPortB lo
		xpram[8'h1D] = 8'h02; // SPFont lo (Geneva)
		xpram[8'h1E] = 8'h63; // SPKbd (repeat threshold 6, rate 3)
		xpram[8'h77] = 8'h01; // osDefault = 1 (Mac OS, ROM $4080C68A table)
		xpram[8'h78] = 8'hFF; // bootDefault
		xpram[8'h79] = 8'hFF;
		xpram[8'h7A] = 8'hFF;
		xpram[8'h7B] = 8'hDF;
		xpram[8'h89] = 8'h00; // Enhanced IOP mode
	end

	wire [7:0] rtc_rd_addr = (rtc_state == RTC_EXT_ADDR) ? {rtc_ext_sec, rx_byte[6:2]} :
	                         (rx_byte[6] == 1'b0)        ? {6'b0000_10, rx_byte[3:2]} :
	                                                       {4'b0001, rx_byte[5:2]};
	wire [7:0] rtc_tx_cur  = rtc_load_tx_q ? xpram_rtc_q : rtc_tx_shift;

	always @(posedge clk_40) begin
		if (xpram_pend_we)
			xpram[xpram_pend_addr] <= xpram_pend_data;
		xpram_rtc_q <= xpram[rtc_rd_addr];
		xpram_ext_q <= xpram[nvram_ext_addr];
	end

	always @(posedge clk_40) begin
		rtc_sck_prev  <= rtc_sck;
		xpram_pend_we <= 1'b0;
		rtc_load_tx_q <= 1'b0;
		we_stb_r      <= 1'b0;
		if (rtc_load_tx_q)
			rtc_tx_shift <= xpram_rtc_q;

		if (cold_reset) begin
			if (host_timestamp != 33'd0) begin
				seconds          <= host_timestamp[31:0] + 32'h7C25_B080;
				host_ts_tog_prev <= host_timestamp[32];
			end else begin
				seconds          <= 32'hA000_0000;
			end
			test_reg       <= 8'h00;
			write_protect  <= 1'b1;
			dirty_r        <= 1'b0;
			we_stb_r       <= 1'b0;
			rtc_state      <= RTC_CMD;
			rtc_bit_cnt    <= 3'd0;
			rtc_rx_shift   <= 8'h00;
			rtc_tx_shift   <= 8'hFF;
			rtc_dout       <= 1'b1;
			rtc_cmd_rd     <= 1'b0;
			rtc_ext_sec    <= 3'd0;
			rtc_tgt        <= TGT_SEC;
			rtc_sec_idx    <= 2'd0;
			rtc_xpram_addr <= 8'h00;
			rtc_load_tx_q  <= 1'b0;
			xpram_pend_we   <= 1'b1;
			xpram_pend_addr <= 8'h8A;
			xpram_pend_data <= cfg_addr32_en ? 8'h05 : 8'h00;
			cfg_addr32_prev <= cfg_addr32_en;
			nvr_legacy_heal <= 1'b0;
		end else begin
			if (nvram_dirty_clr)
				dirty_r <= 1'b0;

			if (host_timestamp[32] != host_ts_tog_prev) begin
				host_ts_tog_prev <= host_timestamp[32];
				seconds          <= host_timestamp[31:0] + 32'h7C25_B080;
			end else if (sec_tick) begin
				seconds <= seconds + 32'd1;
			end

			if (nvram_ext_we) begin
				xpram_pend_we   <= 1'b1;
				xpram_pend_addr <= nvram_ext_addr;
				xpram_pend_data <= nvram_ext_wdata;
				if (nvram_ext_wipe) begin
					nvr_legacy_heal <= 1'b0;
					dirty_r         <= 1'b1;
					if (nvram_ext_addr == 8'h8A)
						cfg_addr32_prev <= cfg_addr32_en;
				end else begin
					if (nvram_ext_addr == 8'h00)
						nvr_legacy_heal <= 1'b0;
					if ((nvram_ext_addr == 8'h08) && (nvram_ext_wdata == 8'h00)) begin
						xpram_pend_data <= 8'h17;
						dirty_r         <= 1'b1;
						we_stb_r        <= 1'b1;
					end else if ((nvram_ext_addr == 8'h09) && (nvram_ext_wdata == 8'h00)) begin
						xpram_pend_data <= 8'h88;
						nvr_legacy_heal <= 1'b1;
						dirty_r         <= 1'b1;
						we_stb_r        <= 1'b1;
					end else if ((nvram_ext_addr == 8'h0B) && nvr_legacy_heal && (nvram_ext_wdata[6:0] == 7'h00)) begin
						xpram_pend_data <= {nvram_ext_wdata[7], 7'h4C};
					end else if ((nvram_ext_addr[7:2] == 6'b0010_00) && nvr_legacy_heal) begin
						xpram_pend_data <= 8'h00;
					end
				end
			end else if ((cfg_addr32_en != cfg_addr32_prev) && rtc_ce_n) begin
				xpram_pend_we   <= 1'b1;
				xpram_pend_addr <= 8'h8A;
				xpram_pend_data <= cfg_addr32_en ? 8'h05 : 8'h00;
				cfg_addr32_prev <= cfg_addr32_en;
				dirty_r         <= 1'b1;
				we_stb_r        <= 1'b1;
			end

			if (rtc_ce_n) begin
				rtc_state     <= RTC_CMD;
				rtc_bit_cnt   <= 3'd0;
				rtc_dout      <= 1'b1;
				rtc_load_tx_q <= 1'b0;
			end else begin
				case (rtc_state)
					RTC_CMD: begin
						if (sck_rise) begin
							rtc_rx_shift <= rx_byte;
							if (rtc_bit_cnt == 3'd7) begin
								rtc_bit_cnt <= 3'd0;
								if (rx_byte[6:3] == 4'b0111) begin
									// Extended 256-byte XPRAM: z011_1sss + 0aaa_aa00
									rtc_cmd_rd  <= rx_byte[7];
									rtc_ext_sec <= rx_byte[2:0];
									rtc_tgt     <= TGT_XPRAM;
									rtc_state   <= RTC_EXT_ADDR;
								end else if (rx_byte[6:5] == 2'b00 && rx_byte[1:0] == 2'b01) begin
									// Seconds bytes 0..3: z00x_bb01 (bit 4 don't-care)
									rtc_cmd_rd  <= rx_byte[7];
									rtc_tgt     <= TGT_SEC;
									rtc_sec_idx <= rx_byte[3:2];
									if (rx_byte[7]) begin
										rtc_tx_shift <= get_sec_byte(seconds, rx_byte[3:2]);
										rtc_state    <= RTC_READ_DATA;
									end else begin
										rtc_state    <= RTC_WRITE_DATA;
									end
								end else if (rx_byte == 8'h31) begin
									// Test register write (unprotected)
									rtc_cmd_rd <= 1'b0;
									rtc_tgt    <= TGT_TEST;
									rtc_state  <= RTC_WRITE_DATA;
								end else if (rx_byte == 8'h35) begin
									// Write-protect register write (unprotected)
									rtc_cmd_rd <= 1'b0;
									rtc_tgt    <= TGT_WP;
									rtc_state  <= RTC_WRITE_DATA;
								end else if (rx_byte[6:4] == 3'b010 && rx_byte[1:0] == 2'b01) begin
									// Legacy PRAM $10..$13 -> XPRAM $08..$0B
									rtc_cmd_rd     <= rx_byte[7];
									rtc_tgt        <= TGT_XPRAM;
									rtc_xpram_addr <= {6'b0000_10, rx_byte[3:2]};
									if (rx_byte[7]) begin
										rtc_load_tx_q <= 1'b1;
										rtc_state     <= RTC_READ_DATA;
									end else begin
										rtc_state    <= RTC_WRITE_DATA;
									end
								end else if (rx_byte[6] == 1'b1 && rx_byte[1:0] == 2'b01) begin
									// Legacy PRAM $00..$0F -> XPRAM $10..$1F
									rtc_cmd_rd     <= rx_byte[7];
									rtc_tgt        <= TGT_XPRAM;
									rtc_xpram_addr <= {4'b0001, rx_byte[5:2]};
									if (rx_byte[7]) begin
										rtc_load_tx_q <= 1'b1;
										rtc_state     <= RTC_READ_DATA;
									end else begin
										rtc_state    <= RTC_WRITE_DATA;
									end
								end else begin
									rtc_state <= RTC_DONE;
								end
							end else begin
								rtc_bit_cnt <= rtc_bit_cnt + 3'd1;
							end
						end
					end

					RTC_EXT_ADDR: begin
						if (sck_rise) begin
							rtc_rx_shift <= rx_byte;
							if (rtc_bit_cnt == 3'd7) begin
								rtc_bit_cnt    <= 3'd0;
								rtc_xpram_addr <= {rtc_ext_sec, rx_byte[6:2]};
								if (rtc_cmd_rd) begin
									rtc_load_tx_q <= 1'b1;
									rtc_state     <= RTC_READ_DATA;
								end else begin
									rtc_state    <= RTC_WRITE_DATA;
								end
							end else begin
								rtc_bit_cnt <= rtc_bit_cnt + 3'd1;
							end
						end
					end

					RTC_READ_DATA: begin
						if (sck_fall) begin
							rtc_dout     <= rtc_tx_cur[7];
							rtc_tx_shift <= {rtc_tx_cur[6:0], 1'b1};
						end else if (sck_rise) begin
							if (rtc_bit_cnt == 3'd7) begin
								rtc_bit_cnt <= 3'd0;
								rtc_state   <= RTC_CMD;
							end else begin
								rtc_bit_cnt <= rtc_bit_cnt + 3'd1;
							end
						end
					end

					RTC_WRITE_DATA: begin
						if (sck_rise) begin
							rtc_rx_shift <= rx_byte;
							if (rtc_bit_cnt == 3'd7) begin
								rtc_bit_cnt <= 3'd0;
								rtc_state   <= RTC_CMD;
								case (rtc_tgt)
									TGT_SEC: begin
										if (!write_protect) begin
											case (rtc_sec_idx)
												2'd0: seconds[7:0]   <= rx_byte;
												2'd1: seconds[15:8]  <= rx_byte;
												2'd2: seconds[23:16] <= rx_byte;
												2'd3: seconds[31:24] <= rx_byte;
											endcase
										end
									end
									TGT_TEST: test_reg      <= rx_byte;
									TGT_WP:   write_protect <= rx_byte[7];
									TGT_XPRAM: begin
										if (!write_protect) begin
											xpram_pend_we   <= 1'b1;
											xpram_pend_addr <= rtc_xpram_addr;
											xpram_pend_data <= rx_byte;
											dirty_r         <= 1'b1;
											we_stb_r        <= 1'b1;
										end
									end
								endcase
							end else begin
								rtc_bit_cnt <= rtc_bit_cnt + 3'd1;
							end
						end
					end

					default: ;
				endcase
			end
		end
	end

	assign nvram_ext_rdata = xpram_ext_q;
	assign nvram_dirty     = dirty_r;
	assign nvram_we_stb    = we_stb_r;

	wire _unused_ok = &{1'b0, via_pb_out[6:3], via_ddrb[6:3],
		test_reg[5:0], rtc_rx_shift[7], via_pa_out_nc, via_ddra_nc,
		via_ca2_out_nc, via_ca2_oe_nc, via_cb1_out_nc, via_cb1_oe_nc,
		via_cb2_out_nc, via_cb2_oe_nc, via_pcr_nc};

endmodule
