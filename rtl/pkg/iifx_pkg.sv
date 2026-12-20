// Macintosh IIfx (820-0318-A) shared architectural constants and bus contracts.
// Frozen in Wave 0 — subagents must not modify this file without orchestrator review.

package iifx_pkg;

	// HPS DDR3 64-bit word base addresses (byte_addr[31:3]), above ascal 0x2000_0000..0x207F_FFFF
	localparam logic [28:0] DDR3_VRAM_WORD_BASE = 29'h0480_0000; // 0x2400_0000 (1 MB NuBus 8-24 VRAM)
	localparam logic [28:0] DDR3_ROM_WORD_BASE  = 29'h0490_0000; // 0x2480_0000 (512 KB System ROM)
	localparam logic [28:0] DDR3_FLP0_WORD_BASE = 29'h0492_0000; // 0x2490_0000 (2 MB FDHD Drive 1 cache)
	localparam logic [28:0] DDR3_FLP1_WORD_BASE = 29'h0496_0000; // 0x24B0_0000 (2 MB FDHD Drive 2 cache)

	// Authentic 64-pin SIMM Bank A + Bank B population presets
	localparam logic [2:0] RAM_CFG_4MB   = 3'd0; // Bank A =  4 MB (4x1MB),  Bank B = empty
	localparam logic [2:0] RAM_CFG_8MB   = 3'd1; // Bank A =  4 MB (4x1MB),  Bank B =  4 MB (4x1MB)
	localparam logic [2:0] RAM_CFG_16MB  = 3'd2; // Bank A = 16 MB (4x4MB),  Bank B = empty
	localparam logic [2:0] RAM_CFG_32MB  = 3'd3; // Bank A = 16 MB (4x4MB),  Bank B = 16 MB (4x4MB)
	localparam logic [2:0] RAM_CFG_64MB  = 3'd4; // Bank A = 64 MB (4x16MB), Bank B = empty
	localparam logic [2:0] RAM_CFG_128MB = 3'd5; // Bank A = 64 MB (4x16MB), Bank B = 64 MB (4x16MB)

	// OSD Monitor Sense selections for Slot $9 Macintosh Display Card 8-24 (JMFB v1.2)
	localparam logic [2:0] MON_13_640x480   = 3'd0; // Direct sense 110 (66.7 Hz RGB, 1-24 bpp)
	localparam logic [2:0] MON_16_832x624   = 3'd1; // Ext sense 10_11_01 ($2D, 75 Hz RGB, 1-8 bpp)
	localparam logic [2:0] MON_21_1152x870  = 3'd2; // Direct sense 000 (75 Hz Two-Page RGB, 1-8 bpp)
	localparam logic [2:0] MON_15_640x870BW = 3'd3; // Direct sense 001 (75 Hz Portrait B&W, 1-8 bpp)
	localparam logic [2:0] MON_12_512x384   = 3'd4; // Direct sense 010 (60.15 Hz RGB, 1-24 bpp)
	localparam logic [2:0] MON_21_1152x870B = 3'd5; // Direct sense 011 (75 Hz Two-Page B&W, 1-8 bpp)
	localparam logic [2:0] MON_NTSC_640x480 = 3'd6; // Direct sense 100 (59.94 Hz Interlaced, 1-24 bpp)
	localparam logic [2:0] MON_PAL_768x576  = 3'd7; // Ext sense 00_00_00 ($00, 50 Hz Interlaced)

	// OSS 16 interrupt source bit positions in OSSIntStat ($50F1_A202) and mask regs ($50F1_A000..00F)
	localparam int OSS_IRQ_SLOT9    = 0;
	localparam int OSS_IRQ_SLOTA    = 1;
	localparam int OSS_IRQ_SLOTB    = 2;
	localparam int OSS_IRQ_SLOTC    = 3;
	localparam int OSS_IRQ_SLOTD    = 4;
	localparam int OSS_IRQ_SLOTE    = 5;
	localparam int OSS_IRQ_SWIM_IOP = 6;
	localparam int OSS_IRQ_SCC_IOP  = 7;
	localparam int OSS_IRQ_ASC      = 8;
	localparam int OSS_IRQ_SCSI     = 9;
	localparam int OSS_IRQ_60HZ     = 10;
	localparam int OSS_IRQ_VIA1     = 11;
	localparam int OSS_IRQ_RTC_1HZ  = 12;
	localparam int OSS_IRQ_ADB      = 13;
	localparam int OSS_IRQ_RPU      = 14;
	localparam int OSS_IRQ_PDS      = 15;

	// Exact zero-ppm synchronous clock enables in clk_40 (40.000000 MHz) domain
	typedef struct packed {
		logic ce_20m;       // 20.000000 MHz (1 / 2)
		logic ce_10m;       // 10.000000 MHz (1 / 4)
		logic ce_15m6;      // 15.667200 MHz (1224 / 3125)
		logic ce_7m8336;    //  7.833600 MHz (ce_15m6 / 2)
		logic ce_3m9168;    //  3.916800 MHz (ce_15m6 / 4)
		logic ce_1m9584;    //  1.958400 MHz (ce_15m6 / 8)
		logic ce_via_e;     //    783.36 kHz (ce_15m6 / 20)
		logic ce_3m6864;    //  3.686400 MHz (288 / 3125)
		logic ce_16m9344;   // 16.934400 MHz (1323 / 3125)
		logic ce_asc_22k25; // 22.254545 kHz (ce_15m6 / 704)
		logic ce_asc_22k05; // 22.050000 kHz (ce_16m9344 / 768)
		logic ce_asc_44k1;  // 44.100000 kHz (ce_16m9344 / 384)
		logic ce_60hz;      //     60.00 Hz  (clk_40 / 666667 exact OSS 60.00 Hz)
		logic ce_32k768;    // 32.768000 kHz (64 / 78125)
		logic ce_1hz;       //  1.000000 Hz  (clk_40 / 40000000)
		logic ce_audio_48k; // 48.000000 kHz (3 / 2500)
	} iifx_ce_t;

	// OSS on-board I/O chip-select bundle ($5000_0000..$53FF_FFFF, mirrored every $40000)
	typedef struct packed {
		logic sel_via1;      // $0_0000..$0_1FFF (/SELVIA)
		logic sel_clocksel;  // $0_2000..$0_3FFF (/CLOCKSEL, unused DSACK0)
		logic sel_iop0_scc;  // $0_4000..$0_5FFF (/SELSCC, IOP 0)
		logic sel_scsi_dma;  // $0_8000..$0_FFFF (/SELSCSI + /SCSIDACK, 344S0064-C)
		logic sel_asc;       // $1_0000..$1_1FFF (/SELDSC, ASC 344S0063)
		logic sel_iop1_swim; // $1_2000..$1_3FFF (/SELSWIM, IOP 1)
		logic sel_adbsel;    // $1_6000..$1_7FFF (/ADBSEL, unused DSACK0)
		logic sel_biu30;     // $1_8000..$1_9FFF (/SELNUBUS, BIU30)
		logic sel_oss;       // $1_A000..$1_BFFF (OSS internal regs)
		logic sel_fmc;       // $1_C000..$1_DFFF (/EXP0SEL = /SELMC, FMC)
		logic sel_rpu;       // $1_E000..$1_FFFF (/EXP1SEL, optional RPU)
		logic sel_io_berr;   // Undecoded I/O slot -> /BERR
	} iifx_io_sel_t;

endpackage
