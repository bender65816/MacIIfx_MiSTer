// Testbench wrapper instantiating iifx_via1_rtc, iifx_scc_wrap, and asc_344s0063.
module io_smoke_top (
	input  wire               clk_40,
	input  wire               reset,
	input  wire               cold_reset,

	// Clock enables
	input  wire               ce_via_e,
	input  wire               ce_32k768,
	input  wire               ce_1hz,
	input  wire               ce_7m8336,
	input  wire               ce_3m9168,
	input  wire               ce_3m6864,
	input  wire               ce_asc_22k25,
	input  wire               ce_asc_22k05,
	input  wire               ce_asc_44k1,
	input  wire               ce_audio_48k,

	// VIA1 + RTC ports
	input  wire        [32:0] host_timestamp,
	input  wire               via_cs,
	input  wire               cpu_as_n,
	input  wire               cpu_ds_n,
	input  wire               cpu_rw,
	input  wire         [3:0] via_rs,
	input  wire         [7:0] via_din,
	output wire         [7:0] via_dout,
	output wire               via_dsack0_n,
	input  wire         [7:0] nvram_ext_addr,
	input  wire               nvram_ext_we,
	input  wire         [7:0] nvram_ext_wdata,
	output wire         [7:0] nvram_ext_rdata,
	input  wire               nvram_dirty_clr,
	output wire               nvram_dirty,
	output wire               nvram_we_stb,
	output wire               snd_mute,
	output wire               via1_irq,
	output wire               rtc_1hz_irq,

	// SCC wrapper ports
	input  wire         [7:0] scc_ctl_in,
	input  wire               scc_cs,
	input  wire               scc_rd,
	input  wire               scc_wr,
	input  wire         [3:0] scc_addr,
	input  wire         [7:0] scc_wdata,
	output wire         [7:0] scc_rdata,
	output wire               scc_irq,
	output wire               scc_wreq_a,
	output wire               scc_wreq_b,
	input  wire               uart_rxd,
	output wire               uart_txd,
	input  wire               uart_cts,
	output wire               uart_rts,

	// ASC ports
	input  wire               asc_mute_override,
	input  wire               asc_mute_val,
	input  wire               asc_cs,
	input  wire               asc_we,
	input  wire        [11:0] asc_addr,
	input  wire         [7:0] asc_din,
	output wire         [7:0] asc_dout,
	output wire               asc_irq,
	output wire signed [15:0] audio_l,
	output wire signed [15:0] audio_r
);

	iifx_via1_rtc u_via1_rtc (
		.clk_40          (clk_40),
		.reset           (reset),
		.cold_reset      (cold_reset),
		.ce_via_e        (ce_via_e),
		.ce_32k768       (ce_32k768),
		.ce_1hz          (ce_1hz),
		.host_timestamp  (host_timestamp),
		.via_cs          (via_cs),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_rw          (cpu_rw),
		.via_rs          (via_rs),
		.via_din         (via_din),
		.via_dout        (via_dout),
		.via_dsack0_n    (via_dsack0_n),
		.nvram_ext_addr  (nvram_ext_addr),
		.nvram_ext_we    (nvram_ext_we),
		.nvram_ext_wdata (nvram_ext_wdata),
		.nvram_ext_rdata (nvram_ext_rdata),
		.nvram_dirty_clr (nvram_dirty_clr),
		.nvram_dirty     (nvram_dirty),
		.nvram_we_stb    (nvram_we_stb),
		.snd_mute        (snd_mute),
		.via1_irq        (via1_irq),
		.rtc_1hz_irq     (rtc_1hz_irq)
	);

	iifx_scc_wrap u_scc (
		.clk_40       (clk_40),
		.reset        (reset),
		.ce_7m8336    (ce_7m8336),
		.ce_3m9168    (ce_3m9168),
		.ce_3m6864    (ce_3m6864),
		.scc_ctl_in   (scc_ctl_in),
		.periph_cs    (scc_cs),
		.periph_rd    (scc_rd),
		.periph_wr    (scc_wr),
		.periph_addr  (scc_addr),
		.periph_wdata (scc_wdata),
		.periph_rdata (scc_rdata),
		.scc_irq      (scc_irq),
		.scc_wreq_a   (scc_wreq_a),
		.scc_wreq_b   (scc_wreq_b),
		.uart_rxd     (uart_rxd),
		.uart_txd     (uart_txd),
		.uart_cts     (uart_cts),
		.uart_rts     (uart_rts)
	);

	wire asc_snd_mute = asc_mute_override ? asc_mute_val : snd_mute;

	asc_344s0063 u_asc (
		.clk_40       (clk_40),
		.reset        (reset),
		.ce_asc_22k25 (ce_asc_22k25),
		.ce_asc_22k05 (ce_asc_22k05),
		.ce_asc_44k1  (ce_asc_44k1),
		.ce_audio_48k (ce_audio_48k),
		.snd_mute     (asc_snd_mute),
		.asc_cs       (asc_cs),
		.asc_we       (asc_we),
		.asc_addr     (asc_addr),
		.asc_din      (asc_din),
		.asc_dout     (asc_dout),
		.asc_irq      (asc_irq),
		.audio_l      (audio_l),
		.audio_r      (audio_r)
	);

endmodule
