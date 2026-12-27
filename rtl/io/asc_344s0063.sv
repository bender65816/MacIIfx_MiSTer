// Apple ASC (344S0063) Sound Chip mapped at $50F1_0000 on Macintosh IIfx (version $00).
module asc_344s0063 (
	input  wire               clk_40,
	input  wire               reset,
	input  wire               ce_asc_22k25,
	input  wire               ce_asc_22k05,
	input  wire               ce_asc_44k1,
	input  wire               ce_audio_48k,
	input  wire               snd_mute,

	// 68030 Host Port ($50F1_0000..$50F1_0FFF, 8-bit on D31:24; OSS generates /DSACK0)
	input  wire               asc_cs,
	input  wire               asc_we,
	input  wire        [11:0] asc_addr,
	input  wire         [7:0] asc_din,
	output wire         [7:0] asc_dout,

	// Interrupt & signed 16-bit 48 kHz stereo PCM outputs
	output wire               asc_irq,
	output wire signed [15:0] audio_l,
	output wire signed [15:0] audio_r
);

	// -------------------------------------------------------------------------
	// 2 KB Dual-Port M10K Buffer ($000..$7FF, reset-free reads)
	// -------------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [7:0] ram [0:2047];
	reg  [7:0] host_ram_q;
	reg  [7:0] eng_ram_q;

	// Host edge detect: commit side-effects once per 68030 bus cycle
	reg        asc_cs_d;
	wire       asc_strobe = asc_cs && !asc_cs_d;
	wire       host_wr    = asc_strobe && asc_we;
	wire       host_rd    = asc_strobe && !asc_we;

	// Control registers
	reg  [1:0] asc_mode;          // $801[1:0]: 0=Off, 1=FIFO, 2=Wavetable
	reg  [4:0] chip_ctrl;         // $802[4:0]: [1]=Stereo, [0]=Analog/PWM
	reg        fifo_overrun;      // $802[7]
	reg        fifo_clr;          // $803[7]: holds/resets FIFO pointers & counts
	reg  [1:0] fifo_ctrl_lo;      // $803[1:0]
	reg  [3:0] fifo_int;          // $804[3:0]: [0]=A half, [1]=A full, [2]=B half, [3]=B full
	reg  [7:0] fifo_int_rd_lat;
	reg  [7:0] wave_oneshot;      // $805 (mask 8'h8F)
	reg  [2:0] vol_ctrl;          // $806[7:5] (bits [4:0] always 0)
	reg  [1:0] clk_rate;          // $807[1:0]
	reg  [7:0] scratch_reg [0:5]; // $80A..$80F
	reg [31:0] wave_phase  [0:3]; // $810..$82F (9.15 phase per voice, index [23:15])
	reg [31:0] wave_inc    [0:3]; // $810..$82F (9.15 increment per voice)
	reg  [7:0] ch_mask     [0:7]; // $830..$837

	// FIFO pointers & counts (1024 bytes each: Ch A = $000..$3FF, Ch B = $400..$7FF)
	reg  [9:0] wptr_a, rptr_a;
	reg  [9:0] wptr_b, rptr_b;
	reg [10:0] cnt_a,  cnt_b;

	// Sample clock selection
	wire asc_sample_tick = (clk_rate == 2'd2) ? ce_asc_22k05 :
	                       (clk_rate == 2'd3) ? ce_asc_44k1  : ce_asc_22k25;

	// Host M10K write address/enable
	wire host_fifo_push_a = host_wr && (asc_mode == 2'd1) && !fifo_clr && (asc_addr[11:10] == 2'b00) && (cnt_a < 11'd1024);
	wire host_fifo_push_b = host_wr && (asc_mode == 2'd1) && !fifo_clr && (asc_addr[11:10] == 2'b01) && (cnt_b < 11'd1024);
	wire host_sram_we     = host_wr && (asc_mode != 2'd1) && !asc_addr[11];

	wire        host_ram_we    = host_fifo_push_a || host_fifo_push_b || host_sram_we;
	wire [10:0] host_ram_waddr = host_fifo_push_a ? {1'b0, wptr_a} :
	                             host_fifo_push_b ? {1'b1, wptr_b} : asc_addr[10:0];

	always @(posedge clk_40) begin
		if (host_ram_we)
			ram[host_ram_waddr] <= asc_din;
		host_ram_q <= ram[asc_addr[10:0]];
	end

	// Audio engine Port B read FSM (reset-free M10K read)
	localparam [2:0] ENG_IDLE  = 3'd0;
	localparam [2:0] ENG_FIFO0 = 3'd1;
	localparam [2:0] ENG_FIFO1 = 3'd2;
	localparam [2:0] ENG_WAV0  = 3'd3;
	localparam [2:0] ENG_WAV1  = 3'd4;
	localparam [2:0] ENG_WAV2  = 3'd5;
	localparam [2:0] ENG_WAV3  = 3'd6;

	reg  [2:0] eng_state;
	reg  [9:0] rptr_b_lat;
	reg [10:0] eng_ram_raddr;

	always @(*) begin
		case (eng_state)
			ENG_FIFO0: eng_ram_raddr = {1'b1, rptr_b_lat};
			ENG_WAV0:  eng_ram_raddr = {2'd1, wave_phase[1][23:15]};
			ENG_WAV1:  eng_ram_raddr = {2'd2, wave_phase[2][23:15]};
			ENG_WAV2:  eng_ram_raddr = {2'd3, wave_phase[3][23:15]};
			default: begin
				if (asc_mode == 2'd1)
					eng_ram_raddr = {1'b0, rptr_a};
				else
					eng_ram_raddr = {2'd0, wave_phase[0][23:15]};
			end
		endcase
	end

	always @(posedge clk_40) begin
		eng_ram_q <= ram[eng_ram_raddr];
	end

	// Sample latches
	reg  [7:0] fifo_samp_a;
	reg        fifo_pop_a_d;
	reg        fifo_pop_b_d;
	reg  [7:0] wav_samp [0:3];
	reg [17:0] wav_dc_l;
	reg [17:0] wav_dc_r;
	reg signed [15:0] target_l;
	reg signed [15:0] target_r;

	wire fifo_pop_a = asc_sample_tick && (asc_mode == 2'd1) && !fifo_clr && (cnt_a != 11'd0);
	wire fifo_pop_b = asc_sample_tick && (asc_mode == 2'd1) && !fifo_clr && (cnt_b != 11'd0);

	wire signed [7:0] s_fifo_a = {~fifo_samp_a[7], fifo_samp_a[6:0]};

	// 344S0063 unsigned wavetable mixer ($830..$833 voice masks; 4-voice mono or 2+2 stereo)
	wire       wav_mask_en = (ch_mask[0] != 8'h00) || (ch_mask[1] != 8'h00) ||
	                         (ch_mask[2] != 8'h00) || (ch_mask[3] != 8'h00);
	wire [7:0] wv0 = (!wav_mask_en || (ch_mask[0] != 8'h00)) ? wav_samp[0] : 8'd0;
	wire [7:0] wv1 = (!wav_mask_en || (ch_mask[1] != 8'h00)) ? wav_samp[1] : 8'd0;
	wire [7:0] wv2 = (!wav_mask_en || (ch_mask[2] != 8'h00)) ? wav_samp[2] : 8'd0;
	wire [7:0] wv3 = (!wav_mask_en || (ch_mask[3] != 8'h00)) ? eng_ram_q   : 8'd0;

	wire [8:0] wav_pair_l = {1'b0, wv0} + {1'b0, wv1};
	wire [8:0] wav_pair_r = {1'b0, wv2} + {1'b0, wv3};
	wire [9:0] wav_raw_l  = chip_ctrl[1] ? {1'b0, wav_pair_l} : ({1'b0, wav_pair_l} + {1'b0, wav_pair_r});
	wire [9:0] wav_raw_r  = chip_ctrl[1] ? {1'b0, wav_pair_r} : ({1'b0, wav_pair_l} + {1'b0, wav_pair_r});

	wire signed [19:0] wav_ac_l = $signed({2'b00, wav_raw_l, 8'h00}) - $signed({2'b00, wav_dc_l});
	wire signed [19:0] wav_ac_r = $signed({2'b00, wav_raw_r, 8'h00}) - $signed({2'b00, wav_dc_r});
	wire signed [19:0] wav_dc_next_l = $signed({2'b00, wav_dc_l}) + (wav_ac_l >>> 6);
	wire signed [19:0] wav_dc_next_r = $signed({2'b00, wav_dc_r}) + (wav_ac_r >>> 6);

	wire signed [15:0] wav_pcm_l = (wav_ac_l > 20'sd32767)  ? 16'sd32767  :
	                               (wav_ac_l < -20'sd32768) ? -16'sd32768 : wav_ac_l[15:0];
	wire signed [15:0] wav_pcm_r = (wav_ac_r > 20'sd32767)  ? 16'sd32767  :
	                               (wav_ac_r < -20'sd32768) ? -16'sd32768 : wav_ac_r[15:0];

	wire [10:0] next_cnt_a = cnt_a + (host_fifo_push_a ? 11'd1 : 11'd0) - (fifo_pop_a ? 11'd1 : 11'd0);
	wire [10:0] next_cnt_b = cnt_b + (host_fifo_push_b ? 11'd1 : 11'd0) - (fifo_pop_b ? 11'd1 : 11'd0);

	// Main register, FIFO, and audio engine state machine
	integer k;
	initial begin
		asc_cs_d        = 1'b0;
		asc_mode        = 2'd0;
		chip_ctrl       = 5'd0;
		fifo_overrun    = 1'b0;
		fifo_clr        = 1'b0;
		fifo_ctrl_lo    = 2'd0;
		fifo_int        = 4'd0;
		fifo_int_rd_lat = 8'h00;
		wave_oneshot    = 8'h00;
		vol_ctrl        = 3'd0;
		clk_rate        = 2'd0;
		wptr_a          = 10'd0;
		rptr_a          = 10'd0;
		wptr_b          = 10'd0;
		rptr_b          = 10'd0;
		cnt_a           = 11'd0;
		cnt_b           = 11'd0;
		eng_state       = ENG_IDLE;
		rptr_b_lat      = 10'd0;
		fifo_samp_a     = 8'h80;
		fifo_pop_a_d    = 1'b0;
		fifo_pop_b_d    = 1'b0;
		wav_dc_l        = 18'd32768;
		wav_dc_r        = 18'd32768;
		target_l        = 16'sd0;
		target_r        = 16'sd0;
		for (k = 0; k < 6; k = k + 1) scratch_reg[k] = 8'h00;
		for (k = 0; k < 4; k = k + 1) begin
			wave_phase[k] = 32'd0;
			wave_inc[k]   = 32'd0;
			wav_samp[k]   = 8'h80;
		end
		for (k = 0; k < 8; k = k + 1) ch_mask[k] = 8'h00;
	end

	wire [1:0] wav_wr_idx = {~asc_addr[4], asc_addr[3]};
	wire [2:0] wav_wr_off = asc_addr[2:0];

	always @(posedge clk_40) begin
		if (reset) begin
			asc_cs_d        <= 1'b0;
			asc_mode        <= 2'd0;
			chip_ctrl       <= 5'd0;
			fifo_overrun    <= 1'b0;
			fifo_clr        <= 1'b0;
			fifo_ctrl_lo    <= 2'd0;
			fifo_int        <= 4'd0;
			fifo_int_rd_lat <= 8'h00;
			wave_oneshot    <= 8'h00;
			vol_ctrl        <= 3'd0;
			clk_rate        <= 2'd0;
			wptr_a          <= 10'd0;
			rptr_a          <= 10'd0;
			wptr_b          <= 10'd0;
			rptr_b          <= 10'd0;
			cnt_a           <= 11'd0;
			cnt_b           <= 11'd0;
			eng_state       <= ENG_IDLE;
			rptr_b_lat      <= 10'd0;
			fifo_samp_a     <= 8'h80;
			fifo_pop_a_d    <= 1'b0;
			fifo_pop_b_d    <= 1'b0;
			wav_dc_l        <= 18'd32768;
			wav_dc_r        <= 18'd32768;
			target_l        <= 16'sd0;
			target_r        <= 16'sd0;
			for (k = 0; k < 6; k = k + 1) scratch_reg[k] <= 8'h00;
			for (k = 0; k < 4; k = k + 1) begin
				wave_phase[k] <= 32'd0;
				wave_inc[k]   <= 32'd0;
				wav_samp[k]   <= 8'h80;
			end
			for (k = 0; k < 8; k = k + 1) ch_mask[k] <= 8'h00;
		end else begin
			asc_cs_d <= asc_cs;

			// FIFO pointer & count maintenance
			if (fifo_clr) begin
				wptr_a <= 10'd0;
				rptr_a <= 10'd0;
				cnt_a  <= 11'd0;
				wptr_b <= 10'd0;
				rptr_b <= 10'd0;
				cnt_b  <= 11'd0;
			end else begin
				if (host_fifo_push_a)
					wptr_a <= wptr_a + 10'd1;
				if (host_fifo_push_b)
					wptr_b <= wptr_b + 10'd1;
				if (fifo_pop_a)
					rptr_a <= rptr_a + 10'd1;
				if (fifo_pop_b)
					rptr_b <= rptr_b + 10'd1;

				cnt_a <= next_cnt_a;
				cnt_b <= next_cnt_b;

				// FIFO Full & Overrun interrupts
				if (host_wr && (asc_mode == 2'd1) && (asc_addr[11:10] == 2'b00)) begin
					if (cnt_a == 11'd1024) begin
						fifo_overrun <= 1'b1;
						fifo_int[1]  <= 1'b1;
					end else if (next_cnt_a == 11'd1024) begin
						fifo_int[1]  <= 1'b1;
					end
				end
				if (host_wr && (asc_mode == 2'd1) && (asc_addr[11:10] == 2'b01)) begin
					if (cnt_b == 11'd1024) begin
						fifo_overrun <= 1'b1;
						fifo_int[3]  <= 1'b1;
					end else if (next_cnt_b == 11'd1024) begin
						fifo_int[3]  <= 1'b1;
					end
				end

				// FIFO Half-Full interrupts (set when draining across/below 512 bytes)
				if (fifo_pop_a && ((cnt_a == 11'd513) || (cnt_a == 11'd1)))
					fifo_int[0] <= 1'b1;
				if (fifo_pop_b && ((cnt_b == 11'd513) || (cnt_b == 11'd1)))
					fifo_int[2] <= 1'b1;
			end

			// Audio engine Port B sequencer
			case (eng_state)
				ENG_IDLE: begin
					if (asc_mode != 2'd2) begin
						wav_dc_l <= chip_ctrl[1] ? 18'd16384 : 18'd32768;
						wav_dc_r <= chip_ctrl[1] ? 18'd16384 : 18'd32768;
					end
					if (asc_sample_tick) begin
						if (asc_mode == 2'd0) begin
							target_l <= 16'sd0;
							target_r <= 16'sd0;
						end else if (asc_mode == 2'd1) begin
							rptr_b_lat   <= rptr_b;
							fifo_pop_a_d <= fifo_pop_a;
							fifo_pop_b_d <= fifo_pop_b;
							eng_state    <= ENG_FIFO0;
						end else if (asc_mode == 2'd2) begin
							eng_state <= ENG_WAV0;
						end
					end
				end

				ENG_FIFO0: begin
					fifo_samp_a <= fifo_pop_a_d ? eng_ram_q : 8'h80;
					eng_state   <= ENG_FIFO1;
				end

				ENG_FIFO1: begin
					target_l  <= {s_fifo_a, 8'h00};
					target_r  <= chip_ctrl[1] ? (fifo_pop_b_d ? {{~eng_ram_q[7], eng_ram_q[6:0]}, 8'h00} : 16'sd0)
					                          : {s_fifo_a, 8'h00};
					eng_state <= ENG_IDLE;
				end

				ENG_WAV0: begin
					wav_samp[0] <= eng_ram_q;
					eng_state   <= ENG_WAV1;
				end

				ENG_WAV1: begin
					wav_samp[1] <= eng_ram_q;
					eng_state   <= ENG_WAV2;
				end

				ENG_WAV2: begin
					wav_samp[2] <= eng_ram_q;
					eng_state   <= ENG_WAV3;
				end

				ENG_WAV3: begin
					wav_samp[3] <= eng_ram_q;
					wav_dc_l    <= wav_dc_next_l[17:0];
					wav_dc_r    <= wav_dc_next_r[17:0];
					target_l    <= wav_pcm_l;
					target_r    <= wav_pcm_r;
					for (k = 0; k < 4; k = k + 1) begin
						if (!(wave_oneshot[k] && wave_phase[k][24]))
							wave_phase[k] <= wave_phase[k] + wave_inc[k];
					end
					eng_state   <= ENG_IDLE;
				end

				default: eng_state <= ENG_IDLE;
			endcase

			// Host read side-effect: reading $804 returns and clears fifo_int[3:0]
			if (host_rd && (asc_addr == 12'h804)) begin
				fifo_int_rd_lat <= {4'b0000, fifo_int};
				fifo_int        <= 4'b0000;
			end

			// Host register writes ($800..$837)
			if (host_wr && asc_addr[11]) begin
				if (asc_addr[10:6] == 5'd0) begin
					case (asc_addr[5:0])
						6'h01: asc_mode <= asc_din[1:0];
						6'h02: begin
							chip_ctrl <= asc_din[4:0];
							if (!asc_din[7])
								fifo_overrun <= 1'b0;
						end
						6'h03: begin
							fifo_clr     <= asc_din[7];
							fifo_ctrl_lo <= asc_din[1:0];
						end
						6'h04: fifo_int     <= asc_din[3:0];
						6'h05: wave_oneshot <= asc_din & 8'h8F;
						6'h06: vol_ctrl     <= asc_din[7:5];
						6'h07: clk_rate     <= asc_din[1:0];
						6'h0A: scratch_reg[0] <= asc_din;
						6'h0B: scratch_reg[1] <= asc_din;
						6'h0C: scratch_reg[2] <= asc_din;
						6'h0D: scratch_reg[3] <= asc_din;
						6'h0E: scratch_reg[4] <= asc_din;
						6'h0F: scratch_reg[5] <= asc_din;
						default: begin
							if (asc_addr[5:0] >= 6'h10 && asc_addr[5:0] <= 6'h2F) begin
								case (wav_wr_off)
									3'd0: wave_phase[wav_wr_idx][31:24] <= asc_din;
									3'd1: wave_phase[wav_wr_idx][23:16] <= asc_din;
									3'd2: wave_phase[wav_wr_idx][15:8]  <= asc_din;
									3'd3: wave_phase[wav_wr_idx][7:0]   <= asc_din;
									3'd4: wave_inc[wav_wr_idx][31:24]   <= asc_din;
									3'd5: wave_inc[wav_wr_idx][23:16]   <= asc_din;
									3'd6: wave_inc[wav_wr_idx][15:8]    <= asc_din;
									3'd7: wave_inc[wav_wr_idx][7:0]     <= asc_din;
								endcase
							end else if (asc_addr[5:0] >= 6'h30 && asc_addr[5:0] <= 6'h37) begin
								ch_mask[asc_addr[2:0]] <= asc_din;
							end
						end
					endcase
				end
			end
		end
	end

	// -------------------------------------------------------------------------
	// Host Read Mux
	// -------------------------------------------------------------------------
	reg [7:0] reg_dout;
	always @(*) begin
		reg_dout = 8'h00;
		if (asc_addr[10:6] == 5'd0) begin
			case (asc_addr[5:0])
				6'h00: reg_dout = 8'h00; // ascVersion = $00 (344S0063)
				6'h01: reg_dout = {6'b000000, asc_mode};
				6'h02: reg_dout = {fifo_overrun, 2'b00, chip_ctrl};
				6'h03: reg_dout = {fifo_clr, 5'b00000, fifo_ctrl_lo};
				6'h04: reg_dout = asc_cs_d ? fifo_int_rd_lat : {4'b0000, fifo_int};
				6'h05: reg_dout = wave_oneshot;
				6'h06: reg_dout = {vol_ctrl, 5'b00000};
				6'h07: reg_dout = {6'b000000, clk_rate};
				6'h0A: reg_dout = scratch_reg[0];
				6'h0B: reg_dout = scratch_reg[1];
				6'h0C: reg_dout = scratch_reg[2];
				6'h0D: reg_dout = scratch_reg[3];
				6'h0E: reg_dout = scratch_reg[4];
				6'h0F: reg_dout = scratch_reg[5];
				default: begin
					if (asc_addr[5:0] >= 6'h10 && asc_addr[5:0] <= 6'h2F) begin
						case (wav_wr_off)
							3'd0: reg_dout = wave_phase[wav_wr_idx][31:24];
							3'd1: reg_dout = wave_phase[wav_wr_idx][23:16];
							3'd2: reg_dout = wave_phase[wav_wr_idx][15:8];
							3'd3: reg_dout = wave_phase[wav_wr_idx][7:0];
							3'd4: reg_dout = wave_inc[wav_wr_idx][31:24];
							3'd5: reg_dout = wave_inc[wav_wr_idx][23:16];
							3'd6: reg_dout = wave_inc[wav_wr_idx][15:8];
							3'd7: reg_dout = wave_inc[wav_wr_idx][7:0];
						endcase
					end else if (asc_addr[5:0] >= 6'h30 && asc_addr[5:0] <= 6'h37) begin
						reg_dout = ch_mask[asc_addr[2:0]];
					end
				end
			endcase
		end
	end

	assign asc_dout = asc_addr[11] ? reg_dout : host_ram_q;
	assign asc_irq  = |fifo_int;

	// -------------------------------------------------------------------------
	// Volume scaling ($806[7:5] 344S0063 attenuator curve) & 48 kHz LPF output
	// -------------------------------------------------------------------------
	reg [8:0] vol_gain;
	always @(*) begin
		case (vol_ctrl)
			3'd0: vol_gain = 9'd0;
			3'd1: vol_gain = 9'd80;
			3'd2: vol_gain = 9'd128;
			3'd3: vol_gain = 9'd156;
			3'd4: vol_gain = 9'd184;
			3'd5: vol_gain = 9'd208;
			3'd6: vol_gain = 9'd232;
			3'd7: vol_gain = 9'd256;
		endcase
	end

	wire signed [25:0] mul_l = target_l * $signed({1'b0, vol_gain});
	wire signed [25:0] mul_r = target_r * $signed({1'b0, vol_gain});
	wire signed [15:0] scaled_l = (snd_mute || (asc_mode == 2'd0)) ? 16'sd0 : mul_l[23:8];
	wire signed [15:0] scaled_r = (snd_mute || (asc_mode == 2'd0)) ? 16'sd0 : mul_r[23:8];

	reg signed [15:0] audio_l_r;
	reg signed [15:0] audio_r_r;
	wire signed [16:0] diff_l = {scaled_l[15], scaled_l} - {audio_l_r[15], audio_l_r};
	wire signed [16:0] diff_r = {scaled_r[15], scaled_r} - {audio_r_r[15], audio_r_r};

	initial begin
		audio_l_r = 16'sd0;
		audio_r_r = 16'sd0;
	end

	always @(posedge clk_40) begin
		if (reset) begin
			audio_l_r <= 16'sd0;
			audio_r_r <= 16'sd0;
		end else if (ce_audio_48k) begin
			audio_l_r <= audio_l_r + diff_l[16:1];
			audio_r_r <= audio_r_r + diff_r[16:1];
		end
	end

	assign audio_l = audio_l_r;
	assign audio_r = audio_r_r;

	wire _unused_ok = &{1'b0, wav_dc_next_l[19:18], wav_dc_next_r[19:18],
		mul_l[25:24], mul_l[7:0], mul_r[25:24], mul_r[7:0], diff_l[0], diff_r[0]};

endmodule
