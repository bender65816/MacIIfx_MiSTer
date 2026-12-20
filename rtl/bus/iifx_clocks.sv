// Exact zero-ppm clock-enable generator for Macintosh IIfx (clk_40 = 40.000000 MHz).
module iifx_clocks
	import iifx_pkg::*;
(
	input  wire      clk_40,
	input  wire      reset,
	output iifx_ce_t ce
);
	logic  [1:0] div4;

	logic [11:0] acc_15m6;
	logic  [2:0] div_15m6_8;
	logic  [4:0] div_via_e;
	logic  [9:0] div_asc_22k25;

	logic [11:0] acc_3m6864;

	logic [11:0] acc_16m9344;
	logic  [8:0] div_asc_44k1;
	logic        div_asc_22k05_tog;

	logic [19:0] cnt_60hz;
	logic  [1:0] phase_60hz;

	logic [16:0] acc_32k768;
	logic [14:0] div_1hz;

	logic [11:0] acc_48k;

	// Rational accumulator next-value wires
	wire [12:0] next_15m6    = {1'b0, acc_15m6}    + 13'd1224;
	wire        pulse_15m6   = (next_15m6 >= 13'd3125);
	wire [12:0] sub_15m6     = next_15m6 - 13'd3125;

	wire [12:0] next_3m6864  = {1'b0, acc_3m6864}  + 13'd288;
	wire        pulse_3m6864 = (next_3m6864 >= 13'd3125);
	wire [12:0] sub_3m6864   = next_3m6864 - 13'd3125;

	wire [12:0] next_16m9344  = {1'b0, acc_16m9344} + 13'd1323;
	wire        pulse_16m9344 = (next_16m9344 >= 13'd3125);
	wire [12:0] sub_16m9344   = next_16m9344 - 13'd3125;

	wire [17:0] next_32k768  = {1'b0, acc_32k768}  + 18'd64;
	wire        pulse_32k768 = (next_32k768 >= 18'd78125);
	wire [17:0] sub_32k768   = next_32k768 - 18'd78125;

	wire [12:0] next_48k     = {1'b0, acc_48k}     + 13'd3;
	wire        pulse_48k    = (next_48k >= 13'd2500);
	wire [12:0] sub_48k      = next_48k - 13'd2500;

	// Exact 60.000000 Hz: 666667, 666667, 666666 cycle pattern (2,000,000 / 3)
	wire [19:0] limit_60hz   = (phase_60hz == 2'd2) ? 20'd666665 : 20'd666666;
	wire        pulse_60hz   = (cnt_60hz == limit_60hz);

	always_ff @(posedge clk_40) begin
		if (reset) begin
			div4              <= 2'd0;
			acc_15m6          <= 12'd0;
			div_15m6_8        <= 3'd0;
			div_via_e         <= 5'd0;
			div_asc_22k25     <= 10'd0;
			acc_3m6864        <= 12'd0;
			acc_16m9344       <= 12'd0;
			div_asc_44k1      <= 9'd0;
			div_asc_22k05_tog <= 1'b0;
			cnt_60hz          <= 20'd0;
			phase_60hz        <= 2'd0;
			acc_32k768        <= 17'd0;
			div_1hz           <= 15'd0;
			acc_48k           <= 12'd0;
			ce                <= '0;
		end else begin
			// 20 MHz & 10 MHz
			div4      <= div4 + 2'd1;
			ce.ce_20m <= div4[0];
			ce.ce_10m <= (div4 == 2'd3);

			// 15.667200 MHz and derived enables
			acc_15m6      <= pulse_15m6 ? sub_15m6[11:0] : next_15m6[11:0];
			ce.ce_15m6    <= pulse_15m6;
			ce.ce_7m8336  <= 1'b0;
			ce.ce_3m9168  <= 1'b0;
			ce.ce_1m9584  <= 1'b0;
			ce.ce_via_e   <= 1'b0;
			ce.ce_asc_22k25 <= 1'b0;
			if (pulse_15m6) begin
				div_15m6_8   <= div_15m6_8 + 3'd1;
				ce.ce_7m8336 <= div_15m6_8[0];
				ce.ce_3m9168 <= (div_15m6_8[1:0] == 2'd3);
				ce.ce_1m9584 <= (div_15m6_8 == 3'd7);

				if (div_via_e == 5'd19) begin
					div_via_e   <= 5'd0;
					ce.ce_via_e <= 1'b1;
				end else begin
					div_via_e <= div_via_e + 5'd1;
				end

				if (div_asc_22k25 == 10'd703) begin
					div_asc_22k25   <= 10'd0;
					ce.ce_asc_22k25 <= 1'b1;
				end else begin
					div_asc_22k25 <= div_asc_22k25 + 10'd1;
				end
			end

			// 3.686400 MHz (SCC RTxC)
			acc_3m6864   <= pulse_3m6864 ? sub_3m6864[11:0] : next_3m6864[11:0];
			ce.ce_3m6864 <= pulse_3m6864;

			// 16.934400 MHz and ASC 44.1 / 22.05 kHz
			acc_16m9344     <= pulse_16m9344 ? sub_16m9344[11:0] : next_16m9344[11:0];
			ce.ce_16m9344   <= pulse_16m9344;
			ce.ce_asc_44k1  <= 1'b0;
			ce.ce_asc_22k05 <= 1'b0;
			if (pulse_16m9344) begin
				if (div_asc_44k1 == 9'd383) begin
					div_asc_44k1      <= 9'd0;
					ce.ce_asc_44k1    <= 1'b1;
					div_asc_22k05_tog <= ~div_asc_22k05_tog;
					ce.ce_asc_22k05   <= div_asc_22k05_tog;
				end else begin
					div_asc_44k1 <= div_asc_44k1 + 9'd1;
				end
			end

			// 60.000000 Hz OSS timer
			ce.ce_60hz <= pulse_60hz;
			if (pulse_60hz) begin
				cnt_60hz   <= 20'd0;
				phase_60hz <= (phase_60hz == 2'd2) ? 2'd0 : (phase_60hz + 2'd1);
			end else begin
				cnt_60hz <= cnt_60hz + 20'd1;
			end

			// 32.768000 kHz RTC crystal and 1.000000 Hz
			acc_32k768   <= pulse_32k768 ? sub_32k768[16:0] : next_32k768[16:0];
			ce.ce_32k768 <= pulse_32k768;
			ce.ce_1hz    <= 1'b0;
			if (pulse_32k768) begin
				div_1hz   <= div_1hz + 15'd1;
				ce.ce_1hz <= (div_1hz == 15'd32767);
			end

			// 48.000000 kHz MiSTer audio sample clock
			acc_48k         <= pulse_48k ? sub_48k[11:0] : next_48k[11:0];
			ce.ce_audio_48k <= pulse_48k;
		end
	end

	wire _unused_ok = &{1'b0, sub_15m6[12], sub_3m6864[12], sub_16m9344[12],
		sub_32k768[17], sub_48k[12]};
endmodule
