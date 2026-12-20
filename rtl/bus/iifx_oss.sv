// Apple OSS (344S0076-A) Operating System Support ASIC ($50F1_A000).
module iifx_oss
	import iifx_pkg::*;
(
	input  wire          clk_40,
	input  wire          reset,
	input  wire          ce_20m,
	input  wire          ce_15m6,
	input  wire          ce_60hz,

	// CPU address decode ($5000_0000..$53FF_FFFF & undecoded space BERR check)
	input  wire   [31:0] cpu_addr,
	input  wire    [2:0] cpu_fc,
	input  wire          cpu_as_n,
	input  wire          cpu_ds_n,
	input  wire          cpu_rw,
	input  wire          rpu_present,
	output iifx_io_sel_t io_sel,
	output wire          undecoded_berr,

	// OSS local register port ($50F1_A000..$50F1_BFFF, 8-bit on D31:24)
	input  wire          oss_cs,
	input  wire          oss_we,
	input  wire   [12:0] oss_addr,
	input  wire    [7:0] oss_din,
	output logic   [7:0] oss_dout,
	output wire          oss_dsack0_n,

	// OSS outputs & control signals
	output wire          rom_overlay_map0, // 1 on reset (MAP1=0), 0 when MAP1=1
	output wire    [2:0] rom_wait_cfg,     // OSSRomCntl[2:0]
	output wire          power_off_req,    // latched write of 1 to OSSRomCntl[7]

	// Raw active-high interrupt requests
	input  wire    [5:0] irq_nubus_slots,  // [0]=Slot9 .. [5]=SlotE
	input  wire          irq_swim_iop,     // bit 6
	input  wire          irq_scc_iop,      // bit 7
	input  wire          irq_asc,          // bit 8
	input  wire          irq_scsi,         // bit 9
	input  wire          irq_via1,         // bit 11
	input  wire          irq_rtc_1hz,      // bit 12
	input  wire          irq_rpu,          // bit 14
	input  wire          irq_pds,          // bit 15
	input  wire          ext_audio_jack,   // OSSInpStat bit 0 (1=stereo jack)
	input  wire          scc_wr_req_pin,   // OSSInpStat bit 1 (0=normal boot)

	// Encoded active-low interrupt priority to MC68030
	output wire    [2:0] cpu_ipl_n
);
	assign io_sel           = '0;
	assign undecoded_berr   = 1'b0;
	assign oss_dout         = 8'h00;
	assign oss_dsack0_n     = 1'b1;
	assign rom_overlay_map0 = 1'b1;
	assign rom_wait_cfg     = 3'd5;
	assign power_off_req    = 1'b0;
	assign cpu_ipl_n        = 3'b111;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_20m, ce_15m6, ce_60hz, cpu_addr, cpu_fc,
		cpu_as_n, cpu_ds_n, cpu_rw, rpu_present, oss_cs, oss_we, oss_addr, oss_din,
		irq_nubus_slots, irq_swim_iop, irq_scc_iop, irq_asc, irq_scsi, irq_via1,
		irq_rtc_1hz, irq_rpu, irq_pds, ext_audio_jack, scc_wr_req_pin};
endmodule
