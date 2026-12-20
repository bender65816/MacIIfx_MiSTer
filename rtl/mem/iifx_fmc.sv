// Apple FMC (344S1028-A) Fast Memory Controller + 32 KB Direct-Mapped Write-Through L2 Cache.
module iifx_fmc
	import iifx_pkg::*;
(
	input  wire        clk_80,           // 2x in-phase clock for S1->S2 M10K cache tag/data read
	input  wire        clk_40,           // 1x 40 MHz MC68030 bus clock
	input  wire        reset,

	// SIMM population & OSS ROM overlay / wait configuration
	input  wire  [2:0] cfg_ram_size_sel, // RAM_CFG_4MB .. RAM_CFG_128MB
	input  wire        rom_overlay_map0, // 1 = map ROM over $0000_0000..$3FFF_FFFF
	input  wire  [2:0] rom_wait_cfg,     // OSSRomCntl[2:0]

	// FMC configuration serial shift register ($50F1_C000 D24 shift, +$10 latch)
	input  wire        fmc_io_cs,
	input  wire        fmc_io_we,
	input  wire  [4:0] fmc_io_addr,
	input  wire        fmc_io_din_d24,
	output wire        fmc_io_dout_d24,
	output wire        fmc_parity_en,    // active latched FMCConfig bit 4

	// MC68030 Fast-Bus Slave ($0000_0000..$4FFF_FFFF, fc != 3'b111)
	input  wire        cpu_mem_sel,
	input  wire [31:0] cpu_addr,
	input  wire  [1:0] cpu_siz,
	input  wire        cpu_rw,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_cbreq_n,
	input  wire        cpu_ciout_n,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] cpu_rdata,
	output wire        cpu_sterm_n,
	output wire        cpu_cback_n,
	output wire        cpu_berr_n,
	output wire        cpu_halt_n,

	// SCSI Bus-Master DMA Slave (reads/writes DRAM & snoops/updates L2 cache on hit)
	input  wire        dma_req,
	input  wire        dma_we,
	input  wire [31:0] dma_addr,
	input  wire  [3:0] dma_be,           // [3]=D31:24 .. [0]=D7:0
	input  wire [31:0] dma_wdata,
	output wire [31:0] dma_rdata,
	output wire        dma_ack,
	output wire        dma_berr,

	// RPU Parity Unit memory commit hooks
	output wire        rpu_rd_stb,
	output wire        rpu_wr_stb,
	output wire [26:2] rpu_word_addr,
	output wire  [3:0] rpu_be,

	// MiSTer 128 MB SDRAM Backend (clk_80 domain, 16-byte burst read / 32-bit write)
	output wire        sdram_rd_req,
	output wire        sdram_wr_req,
	output wire [26:2] sdram_addr,       // 32-bit word address (burst reads align to [26:4])
	output wire  [3:0] sdram_be,
	output wire [31:0] sdram_wdata,
	input  wire        sdram_ack,
	input  wire        sdram_rvalid,
	input  wire  [1:0] sdram_rword_idx,
	input  wire [31:0] sdram_rdata,

	// HPS DDR3 ROM Backend (clk_80 domain, 512 KB @ DDR3_ROM_WORD_BASE, 2x64b = 16B line burst)
	output wire        rom_rd_req,
	output wire [18:4] rom_line_addr,    // 16-byte line index within 512 KB ROM
	input  wire        rom_rd_valid,
	input  wire        rom_rd_beat,      // 0 = words 0..1 (bytes 0..7), 1 = words 2..3 (bytes 8..15)
	input  wire [63:0] rom_rd_data
);
	assign fmc_io_dout_d24 = 1'b0;
	assign fmc_parity_en   = 1'b0;
	assign cpu_rdata       = 32'h0;
	assign cpu_sterm_n     = 1'b1;
	assign cpu_cback_n     = 1'b1;
	assign cpu_berr_n      = 1'b1;
	assign cpu_halt_n      = 1'b1;
	assign dma_rdata       = 32'h0;
	assign dma_ack         = 1'b0;
	assign dma_berr        = 1'b0;
	assign rpu_rd_stb      = 1'b0;
	assign rpu_wr_stb      = 1'b0;
	assign rpu_word_addr   = 25'h0;
	assign rpu_be          = 4'h0;
	assign sdram_rd_req    = 1'b0;
	assign sdram_wr_req    = 1'b0;
	assign sdram_addr      = 25'h0;
	assign sdram_be        = 4'h0;
	assign sdram_wdata     = 32'h0;
	assign rom_rd_req      = 1'b0;
	assign rom_line_addr   = 15'h0;
	wire _unused_ok = &{1'b0, clk_80, clk_40, reset, cfg_ram_size_sel, rom_overlay_map0,
		rom_wait_cfg, fmc_io_cs, fmc_io_we, fmc_io_addr, fmc_io_din_d24, cpu_mem_sel,
		cpu_addr, cpu_siz, cpu_rw, cpu_as_n, cpu_ds_n, cpu_cbreq_n, cpu_ciout_n, cpu_wdata,
		dma_req, dma_we, dma_addr, dma_be, dma_wdata, sdram_ack, sdram_rvalid,
		sdram_rword_idx, sdram_rdata, rom_rd_valid, rom_rd_beat, rom_rd_data};
endmodule
