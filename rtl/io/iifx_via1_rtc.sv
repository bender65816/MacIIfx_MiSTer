// VIA1 (65C22 @ $50F0_0000, 783.36 kHz E-clock) + Custom CMOS RTC & 256-Byte XPRAM (343-0042-B).
module iifx_via1_rtc (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        cold_reset,
	input  wire        ce_via_e,
	input  wire        ce_32k768,
	input  wire        ce_1hz,
	input  wire [32:0] host_timestamp,   // MiSTer UNIX seconds since 1970-01-01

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
	input  wire  [7:0] nvram_ext_wdata,
	output wire  [7:0] nvram_ext_rdata,
	output wire        nvram_dirty,

	// Outputs
	output wire        snd_mute,         // VIA1 PB7 (vSndEnb: 1 = mute)
	output wire        via1_irq,         // active-high to OSS bit 11
	output wire        rtc_1hz_irq       // active-high to OSS bit 12
);
	assign via_dout        = 8'h00;
	assign via_dsack0_n    = 1'b1;
	assign nvram_ext_rdata = 8'h00;
	assign nvram_dirty     = 1'b0;
	assign snd_mute        = 1'b0;
	assign via1_irq        = 1'b0;
	assign rtc_1hz_irq     = 1'b0;
	wire _unused_ok = &{1'b0, clk_40, reset, cold_reset, ce_via_e, ce_32k768, ce_1hz,
		host_timestamp, via_cs, cpu_as_n, cpu_ds_n, cpu_rw, via_rs, via_din,
		nvram_ext_addr, nvram_ext_we, nvram_ext_wdata};
endmodule
