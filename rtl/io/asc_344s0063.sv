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
	assign asc_dout = 8'h00;
	assign asc_irq  = 1'b0;
	assign audio_l  = 16'sd0;
	assign audio_r  = 16'sd0;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_asc_22k25, ce_asc_22k05, ce_asc_44k1,
		ce_audio_48k, snd_mute, asc_cs, asc_we, asc_addr, asc_din};
endmodule
