// Virtual Apple Extended Keyboard II ($02) + Apple Desktop Bus Mouse ($03) on IOP 1 ADB line.
module iifx_adb_devices (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_1m9584,
	input  wire  [1:0] cfg_mouse_div
`ifdef VERILATOR
	                                 = 2'd0
`endif
	,
	input  wire [10:0] ps2_key,
	input  wire [24:0] ps2_mouse,
	input  wire        adb_host_drive_low, // IOP 1 $F032 bit 1 (GPOUT0 = 1 pulls ADB low)
	output wire        adb_bus_high        // IOP 1 $F032 bit 2 (GPIN0  = 1 when neither host nor device pulls low)
);

	// Timing constants in ce_1m9584 ticks (1.9584 MHz -> 0.51062 us/tick, 196 ticks = 100 us)
	localparam logic [13:0] T_RESET_MIN   = 14'd5000; // ~2.55 ms (spec >= 2.6 ms)
	localparam logic [13:0] T_ATTN_MIN    = 14'd900;  // ~460 us (spec 560..1040 us)
	localparam logic [13:0] T_ATTN_MAX    = 14'd2400; // ~1225 us
	localparam logic [13:0] T_SYNC_MIN    = 14'd40;   // ~20 us (spec 40..95 us)
	localparam logic [13:0] T_SYNC_MAX    = 14'd280;  // ~143 us
	localparam logic [13:0] T_BIT_TIMEOUT = 14'd450;  // ~230 us max half-bit / Tlt listen timeout
	localparam logic [13:0] T_SRQ_LEN     = 14'd588;  // ~300 us SRQ low pulse
	localparam logic [13:0] T_TLT_WAIT    = 14'd392;  // ~200 us Stop-to-Start Tlt
	localparam logic [13:0] T_BIT0_LOW    = 14'd127;  // ~65 us
	localparam logic [13:0] T_BIT0_HIGH   = 14'd69;   // ~35 us
	localparam logic [13:0] T_BIT1_LOW    = 14'd69;   // ~35 us
	localparam logic [13:0] T_BIT1_HIGH   = 14'd127;  // ~65 us
	localparam logic [13:0] T_STOP_LOW    = 14'd137;  // ~70 us

	logic adb_dev_drive_low;
	assign adb_bus_high = ~adb_host_drive_low & ~adb_dev_drive_low;

	// ------------------------------------------------------------------------
	// PS/2 Set 2 -> Apple ADB 7-bit Scan Code Translation
	// ------------------------------------------------------------------------
	function automatic logic [7:0] ps2_to_adb(input logic ext, input logic [7:0] sc);
		// Returns {valid, adb_code[6:0]}
		if (!ext) begin
			case (sc)
				8'h1C: ps2_to_adb = {1'b1, 7'h00}; // A
				8'h1B: ps2_to_adb = {1'b1, 7'h01}; // S
				8'h23: ps2_to_adb = {1'b1, 7'h02}; // D
				8'h2B: ps2_to_adb = {1'b1, 7'h03}; // F
				8'h33: ps2_to_adb = {1'b1, 7'h04}; // H
				8'h34: ps2_to_adb = {1'b1, 7'h05}; // G
				8'h1A: ps2_to_adb = {1'b1, 7'h06}; // Z
				8'h22: ps2_to_adb = {1'b1, 7'h07}; // X
				8'h21: ps2_to_adb = {1'b1, 7'h08}; // C
				8'h2A: ps2_to_adb = {1'b1, 7'h09}; // V
				8'h32: ps2_to_adb = {1'b1, 7'h0B}; // B
				8'h15: ps2_to_adb = {1'b1, 7'h0C}; // Q
				8'h1D: ps2_to_adb = {1'b1, 7'h0D}; // W
				8'h24: ps2_to_adb = {1'b1, 7'h0E}; // E
				8'h2D: ps2_to_adb = {1'b1, 7'h0F}; // R
				8'h35: ps2_to_adb = {1'b1, 7'h10}; // Y
				8'h2C: ps2_to_adb = {1'b1, 7'h11}; // T
				8'h16: ps2_to_adb = {1'b1, 7'h12}; // 1
				8'h1E: ps2_to_adb = {1'b1, 7'h13}; // 2
				8'h26: ps2_to_adb = {1'b1, 7'h14}; // 3
				8'h25: ps2_to_adb = {1'b1, 7'h15}; // 4
				8'h36: ps2_to_adb = {1'b1, 7'h16}; // 6
				8'h2E: ps2_to_adb = {1'b1, 7'h17}; // 5
				8'h55: ps2_to_adb = {1'b1, 7'h18}; // =
				8'h46: ps2_to_adb = {1'b1, 7'h19}; // 9
				8'h3D: ps2_to_adb = {1'b1, 7'h1A}; // 7
				8'h4E: ps2_to_adb = {1'b1, 7'h1B}; // -
				8'h3E: ps2_to_adb = {1'b1, 7'h1C}; // 8
				8'h45: ps2_to_adb = {1'b1, 7'h1D}; // 0
				8'h5B: ps2_to_adb = {1'b1, 7'h1E}; // ]
				8'h44: ps2_to_adb = {1'b1, 7'h1F}; // O
				8'h3C: ps2_to_adb = {1'b1, 7'h20}; // U
				8'h54: ps2_to_adb = {1'b1, 7'h21}; // [
				8'h43: ps2_to_adb = {1'b1, 7'h22}; // I
				8'h4D: ps2_to_adb = {1'b1, 7'h23}; // P
				8'h5A: ps2_to_adb = {1'b1, 7'h24}; // Return
				8'h4B: ps2_to_adb = {1'b1, 7'h25}; // L
				8'h3B: ps2_to_adb = {1'b1, 7'h26}; // J
				8'h52: ps2_to_adb = {1'b1, 7'h27}; // '
				8'h42: ps2_to_adb = {1'b1, 7'h28}; // K
				8'h4C: ps2_to_adb = {1'b1, 7'h29}; // ;
				8'h5D: ps2_to_adb = {1'b1, 7'h2A}; // backslash
				8'h41: ps2_to_adb = {1'b1, 7'h2B}; // ,
				8'h4A: ps2_to_adb = {1'b1, 7'h2C}; // /
				8'h31: ps2_to_adb = {1'b1, 7'h2D}; // N
				8'h3A: ps2_to_adb = {1'b1, 7'h2E}; // M
				8'h49: ps2_to_adb = {1'b1, 7'h2F}; // .
				8'h0D: ps2_to_adb = {1'b1, 7'h30}; // Tab
				8'h29: ps2_to_adb = {1'b1, 7'h31}; // Space
				8'h0E: ps2_to_adb = {1'b1, 7'h32}; // `
				8'h66: ps2_to_adb = {1'b1, 7'h33}; // Delete/Backspace
				8'h76: ps2_to_adb = {1'b1, 7'h35}; // Escape
				8'h14: ps2_to_adb = {1'b1, 7'h36}; // Control
				8'h12: ps2_to_adb = {1'b1, 7'h38}; // Left Shift
				8'h58: ps2_to_adb = {1'b1, 7'h39}; // Caps Lock
				8'h11: ps2_to_adb = {1'b1, 7'h3A}; // Left Option (Alt)
				8'h59: ps2_to_adb = {1'b1, 7'h38}; // Right Shift
				8'h71: ps2_to_adb = {1'b1, 7'h41}; // KP .
				8'h7C: ps2_to_adb = {1'b1, 7'h43}; // KP *
				8'h79: ps2_to_adb = {1'b1, 7'h45}; // KP +
				8'h77: ps2_to_adb = {1'b1, 7'h47}; // Clear (NumLock)
				8'h7B: ps2_to_adb = {1'b1, 7'h4E}; // KP -
				8'h70: ps2_to_adb = {1'b1, 7'h52}; // KP 0
				8'h69: ps2_to_adb = {1'b1, 7'h53}; // KP 1
				8'h72: ps2_to_adb = {1'b1, 7'h54}; // KP 2
				8'h7A: ps2_to_adb = {1'b1, 7'h55}; // KP 3
				8'h6B: ps2_to_adb = {1'b1, 7'h56}; // KP 4
				8'h73: ps2_to_adb = {1'b1, 7'h57}; // KP 5
				8'h74: ps2_to_adb = {1'b1, 7'h58}; // KP 6
				8'h6C: ps2_to_adb = {1'b1, 7'h59}; // KP 7
				8'h75: ps2_to_adb = {1'b1, 7'h5B}; // KP 8
				8'h7D: ps2_to_adb = {1'b1, 7'h5C}; // KP 9
				8'h05: ps2_to_adb = {1'b1, 7'h7A}; // F1
				8'h06: ps2_to_adb = {1'b1, 7'h78}; // F2
				8'h04: ps2_to_adb = {1'b1, 7'h63}; // F3
				8'h0C: ps2_to_adb = {1'b1, 7'h76}; // F4
				8'h03: ps2_to_adb = {1'b1, 7'h60}; // F5
				8'h0B: ps2_to_adb = {1'b1, 7'h61}; // F6
				8'h83: ps2_to_adb = {1'b1, 7'h62}; // F7
				8'h0A: ps2_to_adb = {1'b1, 7'h64}; // F8
				8'h01: ps2_to_adb = {1'b1, 7'h65}; // F9
				8'h09: ps2_to_adb = {1'b1, 7'h6D}; // F10
				8'h78: ps2_to_adb = {1'b1, 7'h67}; // F11
				8'h07: ps2_to_adb = {1'b1, 7'h6F}; // F12
				default: ps2_to_adb = 8'h00;
			endcase
		end else begin
			case (sc)
				8'h1F: ps2_to_adb = {1'b1, 7'h37}; // Left GUI -> Command
				8'h27: ps2_to_adb = {1'b1, 7'h37}; // Right GUI -> Command
				8'h11: ps2_to_adb = {1'b1, 7'h3A}; // Right Alt -> Option
				8'h14: ps2_to_adb = {1'b1, 7'h36}; // Right Ctrl -> Control
				8'h6B: ps2_to_adb = {1'b1, 7'h3B}; // Left Arrow
				8'h74: ps2_to_adb = {1'b1, 7'h3C}; // Right Arrow
				8'h72: ps2_to_adb = {1'b1, 7'h3D}; // Down Arrow
				8'h75: ps2_to_adb = {1'b1, 7'h3E}; // Up Arrow
				8'h4A: ps2_to_adb = {1'b1, 7'h4B}; // KP /
				8'h5A: ps2_to_adb = {1'b1, 7'h4C}; // KP Enter
				8'h71: ps2_to_adb = {1'b1, 7'h75}; // Forward Delete
				8'h6C: ps2_to_adb = {1'b1, 7'h73}; // Home
				8'h69: ps2_to_adb = {1'b1, 7'h77}; // End
				8'h7D: ps2_to_adb = {1'b1, 7'h74}; // Page Up
				8'h7A: ps2_to_adb = {1'b1, 7'h79}; // Page Down
				default: ps2_to_adb = 8'h00;
			endcase
		end
	endfunction

	// ------------------------------------------------------------------------
	// Virtual Keyboard ($02) & Mouse ($03) Device State
	// ------------------------------------------------------------------------
	logic  [3:0] kbd_addr;
	logic  [7:0] kbd_handler;
	logic        kbd_srq_en;
	logic [15:0] kbd_reg2;        // Active-low modifiers & LEDs
	(* ramstyle = "logic" *) logic [7:0] kbd_fifo [0:15];
	logic  [3:0] kbd_wr_ptr, kbd_rd_ptr;
	logic  [4:0] kbd_count;
	wire         kbd_has_data = (kbd_count != 5'd0);

	logic  [3:0] mse_addr;
	logic  [7:0] mse_handler;
	logic        mse_srq_en;
	(* ramstyle = "logic" *) logic               mse_q_btn  [0:7];
	(* ramstyle = "logic" *) logic               mse_q_edge [0:7];
	(* ramstyle = "logic" *) logic signed [10:0] mse_q_dx   [0:7];
	(* ramstyle = "logic" *) logic signed [10:0] mse_q_dy   [0:7];
	logic  [2:0] mse_rd_ptr;
	logic  [2:0] mse_wr_ptr;
	logic  [3:0] mse_cnt;
	logic        mse_last_btn;
	wire         mse_has_data = (mse_cnt != 4'd0);

	// 4-bit rotating random ID for Talk Reg 3
	logic  [3:0] rand_lfsr;

	// PS/2 strobe edge detectors
	logic        ps2_key_stb_d;
	logic        ps2_mouse_stb_d;

	// Head mouse segment and clamped 7-bit delta
	logic               mse_head_btn;
	logic signed [10:0] mse_head_dx, mse_head_dy;
	logic signed  [6:0] mse_dx_clamp, mse_dy_clamp;
	logic signed [10:0] mse_rem_dx, mse_rem_dy;
	logic               mse_head_drained;
	always_comb begin
		mse_head_btn = mse_q_btn[mse_rd_ptr];
		mse_head_dx  = mse_q_dx[mse_rd_ptr];
		mse_head_dy  = mse_q_dy[mse_rd_ptr];

		if (mse_head_dx > 11'sd63)       mse_dx_clamp = 7'sd63;
		else if (mse_head_dx < -11'sd64) mse_dx_clamp = 7'sh40;
		else                             mse_dx_clamp = mse_head_dx[6:0];

		if (mse_head_dy > 11'sd63)       mse_dy_clamp = 7'sd63;
		else if (mse_head_dy < -11'sd64) mse_dy_clamp = 7'sh40;
		else                             mse_dy_clamp = mse_head_dy[6:0];

		mse_rem_dx       = mse_head_dx - $signed({{4{mse_dx_clamp[6]}}, mse_dx_clamp});
		mse_rem_dy       = mse_head_dy - $signed({{4{mse_dy_clamp[6]}}, mse_dy_clamp});
		mse_head_drained = (mse_rem_dx == 11'sd0) && (mse_rem_dy == 11'sd0);
	end

	// ------------------------------------------------------------------------
	// ADB Bus Protocol FSM (clocked on clk_40, timed by ce_1m9584)
	// ------------------------------------------------------------------------
	typedef enum logic [3:0] {
		ADB_IDLE        = 4'd0,
		ADB_ATTN_LOW    = 4'd1,
		ADB_SYNC_HIGH   = 4'd2,
		ADB_CMD_LOW     = 4'd3,
		ADB_CMD_HIGH    = 4'd4,
		ADB_STOP_SRQ    = 4'd5,
		ADB_TALK_TLT    = 4'd6,
		ADB_TALK_LOW    = 4'd7,
		ADB_TALK_HIGH   = 4'd8,
		ADB_TALK_STOP   = 4'd9,
		ADB_LISTEN_TLT  = 4'd10,
		ADB_LISTEN_LOW  = 4'd11,
		ADB_LISTEN_HIGH = 4'd12,
		ADB_LISTEN_STOP = 4'd13
	} adb_state_t;

	adb_state_t   adb_state;
	logic  [13:0] timer;
	logic  [13:0] low_ticks;
	logic   [7:0] cmd_byte;
	logic   [3:0] bit_cnt;
	logic  [15:0] tx_shift;
	logic   [4:0] tx_bits_left; // 1 start + 16 data bits = 17
	logic         tx_cur_bit;
	logic  [12:0] rx_shift;
	logic   [4:0] rx_bit_idx;   // 0 = start bit, 1..16 = data bits
	logic         srq_active;
	logic         talk_pending;
	logic         listen_pending;

	wire [3:0] cmd_addr = cmd_byte[7:4];
	wire [1:0] cmd_reg  = cmd_byte[1:0];

	// Arbitrate clk_40 PS/2 capture vs ce_1m9584 ADB command updates
	logic  [7:0] ps2_mapped;
	logic        ps2_key_push_raw;
	logic        ps2_mse_stb;
	logic signed [10:0] ps2_raw_dx, ps2_raw_dy;
	logic signed [11:0] ps2_acc_dx, ps2_acc_dy;
	logic        [11:0] ps2_abs_dx, ps2_abs_dy;
	logic        [11:0] ps2_qabs_dx, ps2_qabs_dy;

	wire _unused_ok = &{1'b0, ps2_mouse[7:6], ps2_mouse[3:1], cmd_byte[3:2],
	                    ps2_qabs_dx[11], ps2_qabs_dy[11]};
	logic signed [10:0] ps2_dx_ext, ps2_dy_ext;
	logic signed  [3:0] mse_rem_acc_x, mse_rem_acc_y;
	logic signed  [3:0] mse_rem_next_x, mse_rem_next_y;
	logic         [1:0] mse_div_prev;
	logic        ps2_btn_in;
	logic        ps2_btn_edge;
	logic        ps2_has_mot;

	logic  [7:0] next_cmd_w;
	logic        adb_reset_pulse;
	logic        adb_cmd_fire;
	logic        adb_send_reset;
	logic        adb_kbd_clr;
	logic  [4:0] adb_kbd_pop_cnt;
	logic        kbd_push_ok;
	logic        adb_mse_clr;
	logic        adb_mse_talk0;
	logic  [2:0] mse_tail_ptr;
	logic signed [11:0] mse_coal_dx, mse_coal_dy;
	logic signed [10:0] mse_coal_dx_sat, mse_coal_dy_sat;
	logic        mse_pop;
	logic        mse_can_push;
	logic        mse_tail_busy;
	logic        mse_do_coalesce;
	logic        mse_do_push;
	logic        mse_full_ovf_mot;

	always_comb begin
		ps2_mapped       = ps2_to_adb(ps2_key[8], ps2_key[7:0]);
		ps2_key_push_raw = (ps2_key[10] != ps2_key_stb_d) && ps2_mapped[7];

		ps2_mse_stb = (ps2_mouse[24] != ps2_mouse_stb_d);
		ps2_raw_dx  = ps2_mse_stb ? {{2{ps2_mouse[4]}}, ps2_mouse[4], ps2_mouse[15:8]} : 11'sd0;
		ps2_raw_dy  = ps2_mse_stb ? -{{2{ps2_mouse[5]}}, ps2_mouse[5], ps2_mouse[23:16]} : 11'sd0;
		ps2_acc_dx  = $signed({ps2_raw_dx[10], ps2_raw_dx}) + $signed({{8{mse_rem_acc_x[3]}}, mse_rem_acc_x});
		ps2_acc_dy  = $signed({ps2_raw_dy[10], ps2_raw_dy}) + $signed({{8{mse_rem_acc_y[3]}}, mse_rem_acc_y});
		ps2_abs_dx  = ps2_acc_dx[11] ? (~ps2_acc_dx + 12'd1) : ps2_acc_dx;
		ps2_abs_dy  = ps2_acc_dy[11] ? (~ps2_acc_dy + 12'd1) : ps2_acc_dy;
		ps2_qabs_dx = ps2_abs_dx >> cfg_mouse_div;
		ps2_qabs_dy = ps2_abs_dy >> cfg_mouse_div;
		ps2_dx_ext  = ps2_mse_stb ? (ps2_acc_dx[11] ? -$signed(ps2_qabs_dx[10:0]) : $signed(ps2_qabs_dx[10:0])) : 11'sd0;
		ps2_dy_ext  = ps2_mse_stb ? (ps2_acc_dy[11] ? -$signed(ps2_qabs_dy[10:0]) : $signed(ps2_qabs_dy[10:0])) : 11'sd0;
		mse_rem_next_x = 4'(ps2_acc_dx - ($signed({ps2_dx_ext[10], ps2_dx_ext}) <<< cfg_mouse_div));
		mse_rem_next_y = 4'(ps2_acc_dy - ($signed({ps2_dy_ext[10], ps2_dy_ext}) <<< cfg_mouse_div));
		ps2_btn_in   = ps2_mouse[0];
		ps2_btn_edge = ps2_mse_stb && (ps2_btn_in != mse_last_btn);
		ps2_has_mot  = ps2_mse_stb && ((ps2_dx_ext != 11'sd0) || (ps2_dy_ext != 11'sd0));

		next_cmd_w      = {cmd_byte[6:0], (low_ticks < timer)};
		adb_reset_pulse = ce_1m9584 && (adb_state == ADB_ATTN_LOW) && adb_host_drive_low && (timer == T_RESET_MIN);
		adb_cmd_fire    = ce_1m9584 && (adb_state == ADB_CMD_HIGH) && adb_host_drive_low && (bit_cnt == 4'd7);
		adb_send_reset  = adb_cmd_fire && (next_cmd_w[3:2] == 2'b00);

		adb_kbd_clr     = adb_reset_pulse || adb_send_reset ||
		                  (adb_cmd_fire && (next_cmd_w[3:2] == 2'b01) && (next_cmd_w[7:4] == kbd_addr));
		adb_kbd_pop_cnt = (adb_cmd_fire && (next_cmd_w[3:2] == 2'b11) && (next_cmd_w[7:4] == kbd_addr) &&
		                   (next_cmd_w[1:0] == 2'd0) && kbd_has_data)
		                ? ((kbd_count >= 5'd2) ? 5'd2 : 5'd1)
		                : 5'd0;
		kbd_push_ok     = ps2_key_push_raw && !adb_kbd_clr && ((kbd_count < 5'd16) || (adb_kbd_pop_cnt != 5'd0));

		adb_mse_clr     = adb_reset_pulse || adb_send_reset ||
		                  (adb_cmd_fire && (next_cmd_w[3:2] == 2'b01) && (next_cmd_w[7:4] == mse_addr));
		adb_mse_talk0   = adb_cmd_fire && (next_cmd_w[3:2] == 2'b11) && (next_cmd_w[7:4] == mse_addr) &&
		                  (next_cmd_w[1:0] == 2'd0) && mse_has_data;

		mse_tail_ptr    = mse_wr_ptr - 3'd1;
		mse_coal_dx     = $signed({mse_q_dx[mse_tail_ptr][10], mse_q_dx[mse_tail_ptr]}) +
		                  $signed({ps2_dx_ext[10], ps2_dx_ext});
		mse_coal_dy     = $signed({mse_q_dy[mse_tail_ptr][10], mse_q_dy[mse_tail_ptr]}) +
		                  $signed({ps2_dy_ext[10], ps2_dy_ext});

		if (mse_coal_dx > 12'sd511)       mse_coal_dx_sat = 11'sd511;
		else if (mse_coal_dx < -12'sd512) mse_coal_dx_sat = -11'sd512;
		else                              mse_coal_dx_sat = mse_coal_dx[10:0];

		if (mse_coal_dy > 12'sd511)       mse_coal_dy_sat = 11'sd511;
		else if (mse_coal_dy < -12'sd512) mse_coal_dy_sat = -11'sd512;
		else                              mse_coal_dy_sat = mse_coal_dy[10:0];

		mse_pop          = adb_mse_talk0 && mse_head_drained;
		mse_can_push     = (mse_cnt < 4'd8) || mse_pop;
		mse_tail_busy    = adb_mse_talk0 && (mse_cnt == 4'd1);
		mse_do_coalesce  = !adb_mse_clr && !ps2_btn_edge && ps2_has_mot &&
		                   (mse_cnt != 4'd0) && !mse_tail_busy &&
		                   (!mse_q_edge[mse_tail_ptr] || !mse_can_push);
		mse_do_push      = !adb_mse_clr && !mse_do_coalesce && (ps2_btn_edge || ps2_has_mot) && mse_can_push;
		mse_full_ovf_mot = !adb_mse_clr && !mse_do_coalesce && !mse_do_push && ps2_has_mot &&
		                   (mse_cnt != 4'd0) && !mse_tail_busy;
	end

	always_ff @(posedge clk_40) begin
		if (reset) begin
			adb_dev_drive_low <= 1'b0;
			adb_state         <= ADB_IDLE;
			timer             <= 14'd0;
			low_ticks         <= 14'd0;
			cmd_byte          <= 8'h00;
			bit_cnt           <= 4'd0;
			tx_shift          <= 16'h0000;
			tx_bits_left      <= 5'd0;
			tx_cur_bit        <= 1'b0;
			rx_shift          <= 13'h0000;
			rx_bit_idx        <= 5'd0;
			srq_active        <= 1'b0;
			talk_pending      <= 1'b0;
			listen_pending    <= 1'b0;

			kbd_addr          <= 4'h2;
			kbd_handler       <= 8'h02;
			kbd_srq_en        <= 1'b1;
			kbd_reg2          <= 16'hFFFF;
			kbd_wr_ptr        <= 4'd0;
			kbd_rd_ptr        <= 4'd0;
			kbd_count         <= 5'd0;

			mse_addr          <= 4'h3;
			mse_handler       <= 8'h01;
			mse_srq_en        <= 1'b1;
			mse_rd_ptr        <= 3'd0;
			mse_wr_ptr        <= 3'd0;
			mse_cnt           <= 4'd0;
			mse_last_btn      <= ps2_mouse[0];
			mse_rem_acc_x     <= 4'sd0;
			mse_rem_acc_y     <= 4'sd0;
			mse_div_prev      <= cfg_mouse_div;
			for (int i = 0; i < 8; i++) begin
				mse_q_btn[i]  <= 1'b0;
				mse_q_edge[i] <= 1'b0;
				mse_q_dx[i]   <= 11'sd0;
				mse_q_dy[i]   <= 11'sd0;
			end

			rand_lfsr         <= 4'h5;
			ps2_key_stb_d     <= ps2_key[10];
			ps2_mouse_stb_d   <= ps2_mouse[24];
		end else begin
			// 4-bit LFSR for collision-free Talk Reg 3 random ID
			rand_lfsr <= {rand_lfsr[2:0], rand_lfsr[3] ^ rand_lfsr[2]};

			// ----------------------------------------------------------------
			// Arbitrated Keyboard FIFO & Reg 2 Updates
			// ----------------------------------------------------------------
			ps2_key_stb_d <= ps2_key[10];
			if (adb_kbd_clr) begin
				kbd_wr_ptr <= 4'd0;
				kbd_rd_ptr <= 4'd0;
				kbd_count  <= 5'd0;
			end else begin
				if (kbd_push_ok) begin
					kbd_fifo[kbd_wr_ptr] <= {~ps2_key[9], ps2_mapped[6:0]};
					kbd_wr_ptr           <= kbd_wr_ptr + 4'd1;
				end
				if (adb_kbd_pop_cnt != 5'd0) begin
					kbd_rd_ptr <= kbd_rd_ptr + adb_kbd_pop_cnt[3:0];
				end
				if (kbd_push_ok || (adb_kbd_pop_cnt != 5'd0)) begin
					kbd_count <= kbd_count + (kbd_push_ok ? 5'd1 : 5'd0) - adb_kbd_pop_cnt;
				end
			end

			if (adb_reset_pulse || adb_send_reset) begin
				kbd_reg2 <= 16'hFFFF;
			end else if (ps2_key_push_raw) begin
				logic is_down;
				is_down = ps2_key[9];
				case (ps2_mapped[6:0])
					7'h37: kbd_reg2[15] <= ~is_down; // Command
					7'h38: kbd_reg2[14] <= ~is_down; // Shift
					7'h3A: kbd_reg2[13] <= ~is_down; // Option
					7'h36: kbd_reg2[11] <= ~is_down; // Control
					7'h39: kbd_reg2[10] <= ~is_down; // Caps Lock
					7'h33: kbd_reg2[12] <= ~is_down; // Delete
					default: ;
				endcase
			end

			// ----------------------------------------------------------------
			// Ordered Mouse Motion & Button Event Queue
			// ----------------------------------------------------------------
			ps2_mouse_stb_d <= ps2_mouse[24];
			mse_div_prev    <= cfg_mouse_div;
			if (adb_mse_clr || (cfg_mouse_div != mse_div_prev)) begin
				mse_rem_acc_x <= 4'sd0;
				mse_rem_acc_y <= 4'sd0;
			end else if (ps2_mse_stb) begin
				mse_rem_acc_x <= mse_rem_next_x;
				mse_rem_acc_y <= mse_rem_next_y;
			end
			if (adb_mse_clr) begin
				mse_rd_ptr <= 3'd0;
				mse_wr_ptr <= 3'd0;
				mse_cnt    <= 4'd0;
				if (adb_reset_pulse || adb_send_reset)
					mse_last_btn <= 1'b0;
			end else begin
				if (adb_mse_talk0) begin
					if (mse_head_drained) begin
						mse_rd_ptr <= mse_rd_ptr + 3'd1;
					end else begin
						mse_q_dx[mse_rd_ptr] <= mse_rem_dx;
						mse_q_dy[mse_rd_ptr] <= mse_rem_dy;
					end
				end

				if (mse_do_coalesce || mse_full_ovf_mot) begin
					mse_q_dx[mse_tail_ptr] <= mse_coal_dx_sat;
					mse_q_dy[mse_tail_ptr] <= mse_coal_dy_sat;
				end else if (mse_do_push) begin
					mse_q_btn[mse_wr_ptr]  <= ps2_btn_in;
					mse_q_edge[mse_wr_ptr] <= ps2_btn_edge;
					mse_q_dx[mse_wr_ptr]   <= ps2_dx_ext;
					mse_q_dy[mse_wr_ptr]   <= ps2_dy_ext;
					mse_wr_ptr             <= mse_wr_ptr + 3'd1;
					if (ps2_btn_edge)
						mse_last_btn <= ps2_btn_in;
				end

				if (mse_do_push != mse_pop) begin
					mse_cnt <= mse_do_push ? (mse_cnt + 4'd1) : (mse_cnt - 4'd1);
				end
			end

			// ----------------------------------------------------------------
			// ADB Bus State Machine (timed by ce_1m9584)
			// ----------------------------------------------------------------
			if (ce_1m9584) begin
				case (adb_state)
					ADB_IDLE: begin
						adb_dev_drive_low <= 1'b0;
						srq_active        <= 1'b0;
						talk_pending      <= 1'b0;
						listen_pending    <= 1'b0;
						if (adb_host_drive_low) begin
							timer     <= 14'd1;
							adb_state <= ADB_ATTN_LOW;
						end
					end

					ADB_ATTN_LOW: begin
						if (adb_host_drive_low) begin
							if (timer < 14'd16383)
								timer <= timer + 14'd1;
							if (timer == T_RESET_MIN) begin
								// Global ADB Reset pulse (>= 2.6 ms low)
								kbd_addr    <= 4'h2;
								kbd_handler <= 8'h02;
								kbd_srq_en  <= 1'b1;

								mse_addr    <= 4'h3;
								mse_handler <= 8'h01;
								mse_srq_en  <= 1'b1;
							end
						end else begin
							// Rising edge after Attention or Reset
							if (timer >= T_ATTN_MIN && timer <= T_ATTN_MAX) begin
								timer     <= 14'd1;
								adb_state <= ADB_SYNC_HIGH;
							end else begin
								adb_state <= ADB_IDLE;
							end
						end
					end

					ADB_SYNC_HIGH: begin
						if (adb_host_drive_low) begin
							if (timer >= T_SYNC_MIN && timer <= T_SYNC_MAX) begin
								timer     <= 14'd1;
								bit_cnt   <= 4'd0;
								cmd_byte  <= 8'h00;
								adb_state <= ADB_CMD_LOW;
							end else begin
								timer     <= 14'd1;
								adb_state <= ADB_ATTN_LOW;
							end
						end else begin
							if (timer >= T_SYNC_MAX)
								adb_state <= ADB_IDLE;
							else
								timer <= timer + 14'd1;
						end
					end

					ADB_CMD_LOW: begin
						if (adb_host_drive_low) begin
							if (timer >= T_ATTN_MIN) begin
								// Host restarted an Attention/Reset pulse mid-stream
								adb_state <= ADB_ATTN_LOW;
							end
							timer <= timer + 14'd1;
						end else begin
							low_ticks <= timer;
							timer     <= 14'd1;
							adb_state <= ADB_CMD_HIGH;
						end
					end

					ADB_CMD_HIGH: begin
						if (adb_host_drive_low) begin
							// Falling edge of next bit (or Stop bit after bit 7)
							logic [7:0] next_cmd;
							next_cmd = next_cmd_w;
							cmd_byte <= next_cmd;
							timer    <= 14'd1;

							if (bit_cnt == 4'd7) begin
								// 8 command bits received; host is now driving Stop bit low
								logic [3:0] c_addr;
								logic [1:0] c_op;
								logic [1:0] c_reg;
								logic       want_srq;

								c_addr = next_cmd[7:4];
								c_op   = next_cmd[3:2];
								c_reg  = next_cmd[1:0];

								// SRQ asserted by any unaddressed device with pending data
								want_srq = (c_op != 2'b00) && (
									(kbd_srq_en && kbd_has_data && (c_addr != kbd_addr)) ||
									(mse_srq_en && mse_has_data && (c_addr != mse_addr))
								);
								srq_active        <= want_srq;
								adb_dev_drive_low <= want_srq;

								talk_pending   <= 1'b0;
								listen_pending <= 1'b0;

								// Decode command immediately
								case (c_op)
									2'b00: begin // SendReset
										kbd_addr    <= 4'h2;
										kbd_handler <= 8'h02;
										kbd_srq_en  <= 1'b1;

										mse_addr    <= 4'h3;
										mse_handler <= 8'h01;
										mse_srq_en  <= 1'b1;
									end

									2'b01: ; // Flush handled by arbitrated block above

									2'b10: begin // Listen
										if (c_addr == kbd_addr || c_addr == mse_addr)
											listen_pending <= 1'b1;
									end

									2'b11: begin // Talk
										if (c_addr == kbd_addr) begin
											case (c_reg)
												2'd0: begin
													if (kbd_has_data) begin
														logic [7:0] k0, k1;
														k0 = kbd_fifo[kbd_rd_ptr];
														k1 = (kbd_count >= 5'd2) ? kbd_fifo[kbd_rd_ptr + 4'd1] : 8'hFF;
														tx_shift     <= {k0, k1};
														talk_pending <= 1'b1;
													end
												end
												2'd2: begin
													tx_shift     <= kbd_reg2;
													talk_pending <= 1'b1;
												end
												2'd3: begin
													tx_shift     <= {1'b0, 1'b0, kbd_srq_en, 1'b0, rand_lfsr, kbd_handler};
													talk_pending <= 1'b1;
												end
												default: ;
											endcase
										end else if (c_addr == mse_addr) begin
											case (c_reg)
												2'd0: begin
													if (mse_has_data) begin
														tx_shift     <= {~mse_head_btn, mse_dy_clamp, 1'b1, mse_dx_clamp};
														talk_pending <= 1'b1;
													end
												end
												2'd3: begin
													tx_shift     <= {1'b0, 1'b0, mse_srq_en, 1'b0, rand_lfsr, mse_handler};
													talk_pending <= 1'b1;
												end
												default: ;
											endcase
										end
									end
								endcase

								adb_state <= ADB_STOP_SRQ;
							end else begin
								bit_cnt   <= bit_cnt + 4'd1;
								adb_state <= ADB_CMD_LOW;
							end
						end else begin
							if (timer >= T_BIT_TIMEOUT)
								adb_state <= ADB_IDLE;
							else
								timer <= timer + 14'd1;
						end
					end

					ADB_STOP_SRQ: begin
						if (srq_active && timer >= T_SRQ_LEN) begin
							adb_dev_drive_low <= 1'b0;
							srq_active        <= 1'b0;
						end
						if (adb_host_drive_low && timer >= T_ATTN_MIN) begin
							// Host held Stop low into a new Attention/Reset pulse
							adb_dev_drive_low <= 1'b0;
							srq_active        <= 1'b0;
							talk_pending      <= 1'b0;
							listen_pending    <= 1'b0;
							timer             <= timer + 14'd1;
							adb_state         <= ADB_ATTN_LOW;
						end else if (!adb_host_drive_low && !adb_dev_drive_low) begin
							// Wait until both host Stop bit and device SRQ have released bus
							timer <= 14'd1;
							if (talk_pending)
								adb_state <= ADB_TALK_TLT;
							else if (listen_pending) begin
								rx_bit_idx <= 5'd0;
								rx_shift   <= 13'h0000;
								adb_state  <= ADB_LISTEN_TLT;
							end else
								adb_state <= ADB_IDLE;
						end else if (timer < 14'd16383) begin
							timer <= timer + 14'd1;
						end
					end

					// --------------------------------------------------------
					// Talk Data Transmission (Tlt -> Start '1' -> 16 bits -> Stop '0')
					// --------------------------------------------------------
					ADB_TALK_TLT: begin
						if (adb_host_drive_low) begin
							// Host aborted Talk with new pulse
							timer     <= 14'd1;
							adb_state <= ADB_ATTN_LOW;
						end else if (timer >= T_TLT_WAIT) begin
							// Begin Start bit ('1')
							adb_dev_drive_low <= 1'b1;
							tx_cur_bit        <= 1'b1;
							tx_bits_left      <= 5'd17; // 1 start + 16 data
							timer             <= 14'd1;
							adb_state         <= ADB_TALK_LOW;
						end else begin
							timer <= timer + 14'd1;
						end
					end

					ADB_TALK_LOW: begin
						if (timer >= (tx_cur_bit ? T_BIT1_LOW : T_BIT0_LOW)) begin
							adb_dev_drive_low <= 1'b0;
							timer             <= 14'd1;
							adb_state         <= ADB_TALK_HIGH;
						end else begin
							timer <= timer + 14'd1;
						end
					end

					ADB_TALK_HIGH: begin
						if (timer >= (tx_cur_bit ? T_BIT1_HIGH : T_BIT0_HIGH)) begin
							timer <= 14'd1;
							if (tx_bits_left == 5'd1) begin
								// All 17 bits sent -> transmit Stop bit ('0')
								adb_dev_drive_low <= 1'b1;
								adb_state         <= ADB_TALK_STOP;
							end else begin
								tx_cur_bit        <= tx_shift[15];
								tx_shift          <= {tx_shift[14:0], 1'b0};
								tx_bits_left      <= tx_bits_left - 5'd1;
								adb_dev_drive_low <= 1'b1;
								adb_state         <= ADB_TALK_LOW;
							end
						end else begin
							timer <= timer + 14'd1;
						end
					end

					ADB_TALK_STOP: begin
						if (timer >= T_STOP_LOW) begin
							adb_dev_drive_low <= 1'b0;
							adb_state         <= ADB_IDLE;
						end else begin
							timer <= timer + 14'd1;
						end
					end

					// --------------------------------------------------------
					// Listen Data Reception (Tlt -> Start -> 16 data bits -> Stop)
					// --------------------------------------------------------
					ADB_LISTEN_TLT: begin
						if (adb_host_drive_low) begin
							timer     <= 14'd1;
							adb_state <= ADB_LISTEN_LOW;
						end else if (timer >= 14'd800) begin
							adb_state <= ADB_IDLE;
						end else begin
							timer <= timer + 14'd1;
						end
					end

					ADB_LISTEN_LOW: begin
						if (adb_host_drive_low) begin
							if (timer >= T_ATTN_MIN)
								adb_state <= ADB_ATTN_LOW;
							timer <= timer + 14'd1;
						end else begin
							low_ticks <= timer;
							timer     <= 14'd1;
							adb_state <= ADB_LISTEN_HIGH;
						end
					end

					ADB_LISTEN_HIGH: begin
						if (adb_host_drive_low) begin
							// Falling edge of next bit or Stop bit
							logic        bit_in;
							logic [13:0] next_rx;
							bit_in  = (low_ticks < timer);
							next_rx = {rx_shift[12:0], bit_in};
							timer   <= 14'd1;

							if (rx_bit_idx == 5'd0) begin
								// Start bit consumed
								rx_bit_idx <= 5'd1;
								adb_state  <= ADB_LISTEN_LOW;
							end else if (rx_bit_idx == 5'd16) begin
								// 16 data bits received! Apply Listen command
								if (cmd_addr == kbd_addr) begin
									if (cmd_reg == 2'd2) begin
										kbd_reg2[2:0] <= next_rx[2:0];
									end else if (cmd_reg == 2'd3) begin
										case (next_rx[7:0])
											8'h00: begin
												kbd_addr   <= next_rx[11:8];
												kbd_srq_en <= next_rx[13];
											end
											8'hFE: kbd_addr    <= next_rx[11:8];
											8'h02, 8'h03: kbd_handler <= next_rx[7:0];
											default: ;
										endcase
									end
								end else if (cmd_addr == mse_addr) begin
									if (cmd_reg == 2'd3) begin
										case (next_rx[7:0])
											8'h00: begin
												mse_addr   <= next_rx[11:8];
												mse_srq_en <= next_rx[13];
											end
											8'hFE: mse_addr    <= next_rx[11:8];
											8'h01, 8'h02: mse_handler <= next_rx[7:0];
											default: ;
										endcase
									end
								end
								adb_state <= ADB_LISTEN_STOP;
							end else begin
								rx_shift   <= next_rx[12:0];
								rx_bit_idx <= rx_bit_idx + 5'd1;
								adb_state  <= ADB_LISTEN_LOW;
							end
						end else begin
							if (timer >= T_BIT_TIMEOUT)
								adb_state <= ADB_IDLE;
							else
								timer <= timer + 14'd1;
						end
					end

					ADB_LISTEN_STOP: begin
						if (!adb_host_drive_low)
							adb_state <= ADB_IDLE;
					end

					default: adb_state <= ADB_IDLE;
				endcase
			end
		end
	end

endmodule
