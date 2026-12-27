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
	// Phase alignment detector: clk_80 is 2x phase-aligned to clk_40.
	//   ph_posedge40 = 1 at the posedge clk_80 coinciding with posedge clk_40
	//   ph_negedge40 = 1 at the posedge clk_80 coinciding with negedge clk_40
	logic clk40_tog;
	logic clk40_tog_d;

	initial begin
		clk40_tog   = 1'b0;
		clk40_tog_d = 1'b0;
	end

	always @(posedge clk_40) begin
		clk40_tog <= ~clk40_tog;
	end

	always @(posedge clk_80) begin
		clk40_tog_d <= clk40_tog;
	end

	wire ph_negedge40 = (clk40_tog != clk40_tog_d);
	wire ph_posedge40 = (clk40_tog == clk40_tog_d);

	// FMC Serial Configuration Shift Register ($50F1_C000 D24 shift, +$10 latch)
	localparam logic [15:0] FMC_CFG_DEFAULT = 16'hF3EF;

	logic [15:0] shift_reg;
	logic [15:0] active_cfg;
	logic        fmc_io_cs_d;
	logic        fmc_dout_lat;

	initial begin
		shift_reg    = FMC_CFG_DEFAULT;
		active_cfg   = FMC_CFG_DEFAULT;
		fmc_io_cs_d  = 1'b0;
		fmc_dout_lat = FMC_CFG_DEFAULT[0];
	end

	always @(posedge clk_40) begin
		if (reset) begin
			shift_reg    <= FMC_CFG_DEFAULT;
			active_cfg   <= FMC_CFG_DEFAULT;
			fmc_io_cs_d  <= 1'b0;
			fmc_dout_lat <= FMC_CFG_DEFAULT[0];
		end else begin
			fmc_io_cs_d <= fmc_io_cs;
			if (fmc_io_cs && !fmc_io_cs_d) begin
				if (!fmc_io_addr[4]) begin
					if (fmc_io_we) begin
						shift_reg <= {fmc_io_din_d24, shift_reg[15:1]};
					end else begin
						fmc_dout_lat <= shift_reg[0];
						shift_reg    <= {shift_reg[0], shift_reg[15:1]};
					end
				end else if (fmc_io_we) begin
					active_cfg <= shift_reg;
				end
			end
		end
	end

	assign fmc_io_dout_d24 = (fmc_io_cs_d && !fmc_io_we) ? fmc_dout_lat : shift_reg[0];
	assign fmc_parity_en   = active_cfg[4];

	// MC68030 big-endian byte-lane decoder ([3]=D31:24 @ +0 .. [0]=D7:0 @ +3)
	function automatic logic [3:0] m68k_byte_en(input logic [1:0] siz, input logic [1:0] off);
		case ({siz, off})
			// SIZ = 01 (1 byte)
			4'b01_00: m68k_byte_en = 4'b1000;
			4'b01_01: m68k_byte_en = 4'b0100;
			4'b01_10: m68k_byte_en = 4'b0010;
			4'b01_11: m68k_byte_en = 4'b0001;
			// SIZ = 10 (2 bytes)
			4'b10_00: m68k_byte_en = 4'b1100;
			4'b10_01: m68k_byte_en = 4'b0110;
			4'b10_10: m68k_byte_en = 4'b0011;
			4'b10_11: m68k_byte_en = 4'b0001;
			// SIZ = 11 (3 bytes)
			4'b11_00: m68k_byte_en = 4'b1110;
			4'b11_01: m68k_byte_en = 4'b0111;
			4'b11_10: m68k_byte_en = 4'b0011;
			4'b11_11: m68k_byte_en = 4'b0001;
			// SIZ = 00 (4 bytes)
			4'b00_00: m68k_byte_en = 4'b1111;
			4'b00_01: m68k_byte_en = 4'b0111;
			4'b00_10: m68k_byte_en = 4'b0011;
			default:  m68k_byte_en = 4'b0001;
		endcase
	endfunction

	// 64-Pin SIMM Bank A + Bank B physical address decoder (128 MB aperture)
	// Operates on 32-bit word offset ram_word[26:2]; returns {populated, sdram_word_addr[26:2]}
	function automatic logic [25:0] decode_ram_addr(
		input logic [26:2] ram_word,
		input logic  [2:0] ram_sel,
		input logic  [1:0] bbase_sel
	);
		logic [24:0] bank_b_base_w;
		logic [24:0] bank_a_size_w;
		logic [24:0] bank_a_mask_w;
		logic        bank_b_pres;
		logic [24:0] bank_b_mask_w;
		logic [24:0] phys_a_w;
		logic [24:0] rel_b_w;
		logic [24:0] sum_b_w;
		begin
			case (bbase_sel)
				2'b00:   bank_b_base_w = 25'h010_0000; //  4 MB in 32-bit words
				2'b01:   bank_b_base_w = 25'h020_0000; //  8 MB in 32-bit words
				2'b10:   bank_b_base_w = 25'h040_0000; // 16 MB in 32-bit words
				default: bank_b_base_w = 25'h100_0000; // 64 MB in 32-bit words
			endcase

			case (ram_sel)
				RAM_CFG_4MB: begin
					bank_a_size_w = 25'h010_0000;
					bank_a_mask_w = 25'h00F_FFFF;
					bank_b_pres   = 1'b0;
					bank_b_mask_w = 25'h000_0000;
				end
				RAM_CFG_8MB: begin
					bank_a_size_w = 25'h010_0000;
					bank_a_mask_w = 25'h00F_FFFF;
					bank_b_pres   = 1'b1;
					bank_b_mask_w = 25'h00F_FFFF;
				end
				RAM_CFG_16MB: begin
					bank_a_size_w = 25'h040_0000;
					bank_a_mask_w = 25'h03F_FFFF;
					bank_b_pres   = 1'b0;
					bank_b_mask_w = 25'h000_0000;
				end
				RAM_CFG_32MB: begin
					bank_a_size_w = 25'h040_0000;
					bank_a_mask_w = 25'h03F_FFFF;
					bank_b_pres   = 1'b1;
					bank_b_mask_w = 25'h03F_FFFF;
				end
				RAM_CFG_64MB: begin
					bank_a_size_w = 25'h100_0000;
					bank_a_mask_w = 25'h0FF_FFFF;
					bank_b_pres   = 1'b0;
					bank_b_mask_w = 25'h000_0000;
				end
				default: begin // RAM_CFG_128MB
					bank_a_size_w = 25'h100_0000;
					bank_a_mask_w = 25'h0FF_FFFF;
					bank_b_pres   = 1'b1;
					bank_b_mask_w = 25'h0FF_FFFF;
				end
			endcase

			phys_a_w = ram_word & bank_a_mask_w;
			rel_b_w  = ram_word - bank_b_base_w;
			sum_b_w  = bank_a_size_w + (rel_b_w & bank_b_mask_w);

			if (ram_word < bank_b_base_w) begin
				decode_ram_addr = {1'b1, phys_a_w};
			end else if (!bank_b_pres) begin
				decode_ram_addr = {1'b0, 25'h0};
			end else begin
				decode_ram_addr = {1'b1, sum_b_w};
			end
		end
	endfunction

	// 32 KB Direct-Mapped Write-Through L2 Cache (36 M10Ks on clk_80)
	//   2048 lines x 16 bytes (4 longwords):
	//     line_idx = addr[14:4], word_idx = addr[3:2], tag = addr[31:15] (17b)
	(* ramstyle = "M10K" *) logic  [7:0] l2_data_b3 [0:8191];
	(* ramstyle = "M10K" *) logic  [7:0] l2_data_b2 [0:8191];
	(* ramstyle = "M10K" *) logic  [7:0] l2_data_b1 [0:8191];
	(* ramstyle = "M10K" *) logic  [7:0] l2_data_b0 [0:8191];
	(* ramstyle = "M10K" *) logic [24:0] l2_tag_ram [0:2047];

	logic   [7:0]  l2_cur_gen;
	logic          l2_reset_d;
	logic          l2_scrub_busy;
	logic  [10:0]  l2_scrub_idx;

	logic  [12:0]  l2_data_raddr;
	logic  [12:0]  l2_data_waddr;
	logic   [3:0]  l2_data_we;
	logic  [31:0]  l2_data_wdata;
	logic  [31:0]  l2_data_q;

	logic  [10:0]  l2_tag_raddr;
	logic  [10:0]  l2_tag_waddr;
	logic          l2_tag_we;
	logic  [24:0]  l2_tag_wdata;
	logic  [24:0]  l2_tag_q;

	// Reset-free M10K inference blocks
	always @(posedge clk_80) begin
		if (l2_data_we[3]) l2_data_b3[l2_data_waddr] <= l2_data_wdata[31:24];
		l2_data_q[31:24] <= l2_data_b3[l2_data_raddr];
	end

	always @(posedge clk_80) begin
		if (l2_data_we[2]) l2_data_b2[l2_data_waddr] <= l2_data_wdata[23:16];
		l2_data_q[23:16] <= l2_data_b2[l2_data_raddr];
	end

	always @(posedge clk_80) begin
		if (l2_data_we[1]) l2_data_b1[l2_data_waddr] <= l2_data_wdata[15:8];
		l2_data_q[15:8] <= l2_data_b1[l2_data_raddr];
	end

	always @(posedge clk_80) begin
		if (l2_data_we[0]) l2_data_b0[l2_data_waddr] <= l2_data_wdata[7:0];
		l2_data_q[7:0] <= l2_data_b0[l2_data_raddr];
	end

	always @(posedge clk_80) begin
		if (l2_tag_we) l2_tag_ram[l2_tag_waddr] <= l2_tag_wdata;
		l2_tag_q <= l2_tag_ram[l2_tag_raddr];
	end

	// Main FMC Controller FSM & Datapath (clk_80)
	typedef enum logic [3:0] {
		FMC_IDLE        = 4'd0,
		FMC_HIT_S2      = 4'd1,
		FMC_WR_CAPTURE  = 4'd2,
		FMC_WAIT_AS_HI  = 4'd3,
		FMC_MISS_RETRY  = 4'd4,
		FMC_RETRY_SERVE = 4'd5,
		FMC_SINGLE_END  = 4'd6,
		FMC_BERR_WAIT   = 4'd7,
		FMC_DMA_LOOKUP  = 4'd8,
		FMC_DMA_MEM     = 4'd9,
		FMC_DMA_DONE    = 4'd10
	} fmc_state_t;

	fmc_state_t  state;
	logic [12:0] m10k_last_raddr;
	logic        m10k_raddr_valid;

	// CPU response registers
	logic [31:0] rdata_hold;
	logic        sterm_r;
	logic        cback_r;
	logic        berr_r;
	logic        halt_r;

	// CPU latched write cycle (S2 -> S3 capture)
	logic [14:2] wr_addr_lat;
	logic  [3:0] wr_be_lat;
	logic        wr_is_rom_lat;
	logic        wr_ram_pop_lat;
	logic [26:2] wr_sdram_addr_lat;
	logic        wr_l2_hit_lat;

	// 4-longword (128-bit) circular write buffer FIFO
	(* ramstyle = "logic" *) logic [26:2] wbuf_sdram_addr [0:3];
	(* ramstyle = "logic" *) logic  [3:0] wbuf_be         [0:3];
	(* ramstyle = "logic" *) logic [31:0] wbuf_wdata      [0:3];
	logic  [1:0] wbuf_rd_ptr;
	logic  [1:0] wbuf_wr_ptr;
	logic  [2:0] wbuf_cnt;

	// 16-byte (4-longword) miss fill buffer
	logic        fill_valid;
	logic        fill_latched;
	logic  [3:0] fill_word_avail;
	logic        fill_ready;
	logic [31:4] fill_line_addr;
	logic        fill_line_rom;
	logic        fill_ram_pop;
	logic [26:2] fill_sdram_base;
	logic [31:0] fill_buf [0:3];
	logic        fill_sdram_pend;
	logic        fill_sdram_inflight;
	logic        fill_rom_pend;
	logic        fill_rom_done;
	logic  [2:0] rom_wait_cnt;

	// Retried CPU read delivery parameters
	logic [31:4] ret_cpu_addr;
	logic  [1:0] ret_word_idx;
	logic  [1:0] ret_siz;
	logic  [1:0] ret_addr_lo;
	logic        ret_burst;
	logic        ret_is_rom;
	logic        ret_ram_pop;
	logic [26:2] ret_sdram_addr;
	logic  [1:0] burst_beat;

	// SCSI Bus-Master DMA transaction
	logic        dma_we_lat;
	logic [31:2] dma_addr_lat;
	logic  [3:0] dma_be_lat;
	logic [31:0] dma_wdata_lat;
	logic [26:2] dma_sdram_addr_lat;
	logic        dma_lookup_ready;
	logic        dma_sdram_wr_pend;
	logic        dma_sdram_rd_pend;
	logic        dma_sdram_rd_inflight;
	logic        dma_err_flag;
	logic        dma_pulse_sent;
	logic [31:0] dma_rdata_r;
	logic        dma_ack_r;
	logic        dma_berr_r;

	// clk_40-aligned RPU memory commit pulse stretcher
	logic        rpu_rd_r;
	logic        rpu_wr_r;
	logic [26:2] rpu_addr_r;
	logic  [3:0] rpu_be_r;

	initial begin
		for (int ti = 0; ti < 2048; ti++)
			l2_tag_ram[ti] = 25'd0;
		l2_cur_gen            = 8'd1;
		l2_reset_d            = 1'b1;
		l2_scrub_busy         = 1'b0;
		l2_scrub_idx          = 11'd0;
		state                 = FMC_IDLE;
		m10k_last_raddr       = 13'h0;
		m10k_raddr_valid      = 1'b0;
		rdata_hold            = 32'h0;
		sterm_r               = 1'b0;
		cback_r               = 1'b0;
		berr_r                = 1'b0;
		halt_r                = 1'b0;
		wr_addr_lat           = 13'h0;
		wr_be_lat             = 4'h0;
		wr_is_rom_lat         = 1'b0;
		wr_ram_pop_lat        = 1'b0;
		wr_sdram_addr_lat     = 25'h0;
		wr_l2_hit_lat         = 1'b0;
		for (int wi = 0; wi < 4; wi++) begin
			wbuf_sdram_addr[wi] = 25'h0;
			wbuf_be[wi]         = 4'h0;
			wbuf_wdata[wi]      = 32'h0;
		end
		wbuf_rd_ptr           = 2'd0;
		wbuf_wr_ptr           = 2'd0;
		wbuf_cnt              = 3'd0;
		fill_valid            = 1'b0;
		fill_latched          = 1'b0;
		fill_word_avail       = 4'h0;
		fill_ready            = 1'b0;
		fill_line_addr        = 28'h0;
		fill_line_rom         = 1'b0;
		fill_ram_pop          = 1'b0;
		fill_sdram_base       = 25'h0;
		fill_buf[0]           = 32'h0;
		fill_buf[1]           = 32'h0;
		fill_buf[2]           = 32'h0;
		fill_buf[3]           = 32'h0;
		fill_sdram_pend       = 1'b0;
		fill_sdram_inflight   = 1'b0;
		fill_rom_pend         = 1'b0;
		fill_rom_done         = 1'b0;
		rom_wait_cnt          = 3'd0;
		ret_cpu_addr          = 28'h0;
		ret_word_idx          = 2'b00;
		ret_siz               = 2'b00;
		ret_addr_lo           = 2'b00;
		ret_burst             = 1'b0;
		ret_is_rom            = 1'b0;
		ret_ram_pop           = 1'b0;
		ret_sdram_addr        = 25'h0;
		burst_beat            = 2'd0;
		dma_we_lat            = 1'b0;
		dma_addr_lat          = 30'h0;
		dma_be_lat            = 4'h0;
		dma_wdata_lat         = 32'h0;
		dma_sdram_addr_lat    = 25'h0;
		dma_lookup_ready      = 1'b0;
		dma_sdram_wr_pend     = 1'b0;
		dma_sdram_rd_pend     = 1'b0;
		dma_sdram_rd_inflight = 1'b0;
		dma_err_flag          = 1'b0;
		dma_pulse_sent        = 1'b0;
		dma_rdata_r           = 32'h0;
		dma_ack_r             = 1'b0;
		dma_berr_r            = 1'b0;
		rpu_rd_r              = 1'b0;
		rpu_wr_r              = 1'b0;
		rpu_addr_r            = 25'h0;
		rpu_be_r              = 4'h0;
	end

	// CPU address decode
	wire        cpu_in_ram_win = (cpu_addr[31:30] == 2'b00);
	wire        cpu_in_rom_win = (cpu_addr[31:28] == 4'h4);
	wire        fmc_addr_ok    = cpu_in_ram_win || cpu_in_rom_win;
	wire        req_is_rom     = cpu_in_rom_win || (cpu_in_ram_win && rom_overlay_map0);

	wire [25:0] cpu_ram_dec    = decode_ram_addr(cpu_addr[26:2], cfg_ram_size_sel, active_cfg[7:6]);
	wire        req_ram_pop    = cpu_ram_dec[25];
	wire [26:2] req_sdram_addr = cpu_ram_dec[24:0];

	wire [25:0] dma_ram_dec    = decode_ram_addr(dma_addr[26:2], cfg_ram_size_sel, active_cfg[7:6]);
	wire        dma_ram_pop    = dma_ram_dec[25];
	wire [26:2] dma_sdram_dec  = dma_ram_dec[24:0];

	wire        dma_pending    = dma_req && !dma_ack_r && !dma_berr_r;
	wire        cpu_cyc_active = cpu_mem_sel && !cpu_as_n;

	wire        req_wants_burst   = (!cpu_cbreq_n && cpu_ciout_n);
	wire        fill_busy         = fill_sdram_pend || fill_sdram_inflight || fill_rom_pend || fill_rom_done;
	wire        fill_active_retry = fill_valid && !fill_latched;
	wire        fill_matches      = fill_valid && fmc_addr_ok && cpu_rw &&
	                                (cpu_addr[31:4] == fill_line_addr) && (req_is_rom == fill_line_rom) &&
	                                (!fill_latched || (!req_wants_burst && fill_word_avail[cpu_addr[3:2]]));

	wire        m10k_hit_ready = !l2_scrub_busy && m10k_raddr_valid && (m10k_last_raddr == cpu_addr[14:2]);
	wire        l2_tag_match   = (l2_tag_q == {l2_cur_gen, cpu_addr[31:15]});

	wire        wbuf_empty     = (wbuf_cnt == 3'd0);
	wire        wbuf_full      = wbuf_cnt[2];

	// Fast 2-clock (S1 -> S2) read hit and write buffer accept signals
	wire        fast_rd_hit = !reset && (state == FMC_IDLE) && cpu_cyc_active && fmc_addr_ok &&
	                          cpu_rw && (!fill_valid || (fill_latched && !fill_matches)) &&
	                          cpu_ciout_n && m10k_hit_ready && l2_tag_match &&
	                          (req_is_rom || req_ram_pop);

	wire        fast_wr_ok  = !reset && (state == FMC_IDLE) && cpu_cyc_active && fmc_addr_ok &&
	                          !cpu_rw && (!fill_valid || (fill_latched && !fill_busy)) &&
	                          !wbuf_full && m10k_hit_ready;

	// M10K address & write-port muxes
	wire  [1:0] fill_word_cur   = ret_word_idx + burst_beat;
	wire  [3:0] fill_next_avail = fill_word_avail & ~(4'b0001 << ret_word_idx);

	always_comb begin
		if (state == FMC_DMA_LOOKUP) begin
			l2_tag_raddr  = dma_addr_lat[14:4];
			l2_data_raddr = dma_addr_lat[14:2];
		end else begin
			l2_tag_raddr  = cpu_addr[14:4];
			l2_data_raddr = cpu_addr[14:2];
		end

		l2_data_we    = 4'h0;
		l2_data_waddr = 13'h0;
		l2_data_wdata = 32'h0;
		l2_tag_we     = 1'b0;
		l2_tag_waddr  = 11'h0;
		l2_tag_wdata  = 25'h0;

		if (l2_scrub_busy) begin
			l2_tag_we    = 1'b1;
			l2_tag_waddr = l2_scrub_idx;
			l2_tag_wdata = 25'd0;
		end else if (!reset) begin
			if (state == FMC_WR_CAPTURE && ph_negedge40) begin
				if (wr_l2_hit_lat) begin
					l2_data_we    = wr_be_lat;
					l2_data_waddr = wr_addr_lat[14:2];
					l2_data_wdata = cpu_wdata;
				end else if (!wr_is_rom_lat && wr_ram_pop_lat) begin
					// Invalidate aliased L2 line on RAM write-miss
					l2_tag_we     = 1'b1;
					l2_tag_waddr  = wr_addr_lat[14:4];
					l2_tag_wdata  = 25'd0;
				end
			end else if ((state == FMC_RETRY_SERVE) && ph_negedge40 && fill_ready &&
			             ret_burst && !cpu_as_n && (ret_is_rom || ret_ram_pop)) begin
				l2_data_we    = 4'b1111;
				l2_data_waddr = {ret_cpu_addr[14:4], fill_word_cur};
				l2_data_wdata = fill_buf[fill_word_cur];
				if (burst_beat == 2'd0) begin
					l2_tag_we    = 1'b1;
					l2_tag_waddr = ret_cpu_addr[14:4];
					l2_tag_wdata = 25'd0;
				end else if (burst_beat == 2'd3) begin
					l2_tag_we    = 1'b1;
					l2_tag_waddr = ret_cpu_addr[14:4];
					l2_tag_wdata = {l2_cur_gen, ret_cpu_addr[31:15]};
				end
			end else if ((state == FMC_DMA_LOOKUP) && dma_lookup_ready && wbuf_empty &&
			             !fill_busy && dma_we_lat) begin
				if (l2_tag_q == {l2_cur_gen, dma_addr_lat[31:15]}) begin
					l2_data_we    = dma_be_lat;
					l2_data_waddr = dma_addr_lat[14:2];
					l2_data_wdata = dma_wdata_lat;
				end else begin
					// Invalidate aliased L2 line on DMA RAM write-miss
					l2_tag_we     = 1'b1;
					l2_tag_waddr  = dma_addr_lat[14:4];
					l2_tag_wdata  = 25'd0;
				end
			end
		end
	end

	// SDRAM backend request mux (1: wbuf drain, 2: CPU line fill, 3: DMA)
	wire sdram_busy_inflight = fill_sdram_inflight || dma_sdram_rd_inflight;
	wire sdram_drive_wbuf    = !reset && !wbuf_empty && !sdram_busy_inflight;
	wire sdram_drive_fill    = !reset && wbuf_empty && fill_sdram_pend && !sdram_busy_inflight;
	wire sdram_drive_dma_wr  = !reset && wbuf_empty && !fill_sdram_pend && dma_sdram_wr_pend && !sdram_busy_inflight;
	wire sdram_drive_dma_rd  = !reset && wbuf_empty && !fill_sdram_pend && !dma_sdram_wr_pend && dma_sdram_rd_pend && !sdram_busy_inflight;

	assign sdram_wr_req = sdram_drive_wbuf || sdram_drive_dma_wr;
	assign sdram_rd_req = sdram_drive_fill || sdram_drive_dma_rd;
	assign sdram_addr   = sdram_drive_wbuf   ? wbuf_sdram_addr[wbuf_rd_ptr] :
	                      sdram_drive_fill   ? fill_sdram_base :
	                      sdram_drive_dma_wr ? dma_sdram_addr_lat :
	                                           {dma_sdram_addr_lat[26:4], 2'b00};
	assign sdram_be     = sdram_drive_wbuf ? wbuf_be[wbuf_rd_ptr]    : dma_be_lat;
	assign sdram_wdata  = sdram_drive_wbuf ? wbuf_wdata[wbuf_rd_ptr] : dma_wdata_lat;

	assign rom_rd_req    = !reset && fill_rom_pend;
	assign rom_line_addr = fill_line_addr[18:4];

	// CPU bus outputs
	assign cpu_rdata   = fast_rd_hit ? l2_data_q : rdata_hold;
	assign cpu_sterm_n = ~(fast_rd_hit | fast_wr_ok | sterm_r);
	assign cpu_cback_n = ~cback_r;
	assign cpu_berr_n  = ~berr_r;
	assign cpu_halt_n  = ~halt_r;

	// DMA outputs
	assign dma_rdata = dma_rdata_r;
	assign dma_ack   = dma_ack_r;
	assign dma_berr  = dma_berr_r;

	// RPU outputs
	assign rpu_rd_stb    = rpu_rd_r;
	assign rpu_wr_stb    = rpu_wr_r;
	assign rpu_word_addr = rpu_addr_r;
	assign rpu_be        = rpu_be_r;

	// Combinational RPU event generator
	logic        rpu_fire_rd;
	logic        rpu_fire_wr;
	logic [26:2] rpu_fire_addr;
	logic  [3:0] rpu_fire_be;

	always_comb begin
		rpu_fire_rd   = 1'b0;
		rpu_fire_wr   = 1'b0;
		rpu_fire_addr = 25'h0;
		rpu_fire_be   = 4'h0;

		if (!reset) begin
			case (state)
				FMC_IDLE: begin
					if (!(dma_pending && !cpu_cyc_active && !fill_active_retry && !fill_busy) &&
					    cpu_cyc_active && ph_posedge40 &&
					    fmc_addr_ok && fast_rd_hit && !req_is_rom && req_ram_pop) begin
						rpu_fire_rd   = 1'b1;
						rpu_fire_addr = req_sdram_addr;
						rpu_fire_be   = m68k_byte_en(cpu_siz, cpu_addr[1:0]);
					end
				end
				FMC_WR_CAPTURE: begin
					if (ph_negedge40 && !wr_is_rom_lat && wr_ram_pop_lat) begin
						rpu_fire_wr   = 1'b1;
						rpu_fire_addr = wr_sdram_addr_lat;
						rpu_fire_be   = wr_be_lat;
					end
				end
				FMC_RETRY_SERVE: begin
					if (!cpu_as_n && ph_negedge40 && fill_ready && !ret_is_rom && ret_ram_pop) begin
						rpu_fire_rd   = 1'b1;
						rpu_fire_addr = ret_burst ? {ret_sdram_addr[26:4], fill_word_cur} : ret_sdram_addr;
						rpu_fire_be   = ret_burst ? 4'b1111 : m68k_byte_en(ret_siz, ret_addr_lo);
					end
				end
				FMC_DMA_LOOKUP: begin
					if (dma_lookup_ready && wbuf_empty && !fill_busy) begin
						rpu_fire_wr   = dma_we_lat;
						rpu_fire_rd   = ~dma_we_lat;
						rpu_fire_addr = dma_sdram_addr_lat;
						rpu_fire_be   = dma_be_lat;
					end
				end
				default: ;
			endcase
		end
	end

	wire wbuf_push = !reset && (state == FMC_WR_CAPTURE) && ph_negedge40 &&
	                 !wr_is_rom_lat && wr_ram_pop_lat && !wbuf_full;
	wire wbuf_pop  = !reset && sdram_drive_wbuf && sdram_ack;

	always @(posedge clk_80) begin
		l2_reset_d <= reset;

		if (l2_scrub_busy) begin
			if (l2_scrub_idx == 11'h7FF) begin
				l2_scrub_busy <= 1'b0;
				l2_scrub_idx  <= 11'd0;
			end else begin
				l2_scrub_idx <= l2_scrub_idx + 11'd1;
			end
		end

		if (reset) begin
			if (!l2_reset_d) begin
				if (l2_cur_gen == 8'hFF) begin
					l2_cur_gen    <= 8'd1;
					l2_scrub_busy <= 1'b1;
					l2_scrub_idx  <= 11'd0;
				end else begin
					l2_cur_gen <= l2_cur_gen + 8'd1;
				end
			end
			state                 <= FMC_IDLE;
			m10k_last_raddr       <= 13'h0;
			m10k_raddr_valid      <= 1'b0;
			rdata_hold            <= 32'h0;
			sterm_r               <= 1'b0;
			cback_r               <= 1'b0;
			berr_r                <= 1'b0;
			halt_r                <= 1'b0;
			wr_addr_lat           <= 13'h0;
			wr_be_lat             <= 4'h0;
			wr_is_rom_lat         <= 1'b0;
			wr_ram_pop_lat        <= 1'b0;
			wr_sdram_addr_lat     <= 25'h0;
			wr_l2_hit_lat         <= 1'b0;
			for (int wi = 0; wi < 4; wi++) begin
				wbuf_sdram_addr[wi] <= 25'h0;
				wbuf_be[wi]         <= 4'h0;
				wbuf_wdata[wi]      <= 32'h0;
			end
			wbuf_rd_ptr           <= 2'd0;
			wbuf_wr_ptr           <= 2'd0;
			wbuf_cnt              <= 3'd0;
			fill_valid            <= 1'b0;
			fill_latched          <= 1'b0;
			fill_word_avail       <= 4'h0;
			fill_ready            <= 1'b0;
			fill_line_addr        <= 28'h0;
			fill_line_rom         <= 1'b0;
			fill_ram_pop          <= 1'b0;
			fill_sdram_base       <= 25'h0;
			fill_sdram_pend       <= 1'b0;
			fill_sdram_inflight   <= 1'b0;
			fill_rom_pend         <= 1'b0;
			fill_rom_done         <= 1'b0;
			rom_wait_cnt          <= 3'd0;
			ret_cpu_addr          <= 28'h0;
			ret_word_idx          <= 2'b00;
			ret_siz               <= 2'b00;
			ret_addr_lo           <= 2'b00;
			ret_burst             <= 1'b0;
			ret_is_rom            <= 1'b0;
			ret_ram_pop           <= 1'b0;
			ret_sdram_addr        <= 25'h0;
			burst_beat            <= 2'd0;
			dma_we_lat            <= 1'b0;
			dma_addr_lat          <= 30'h0;
			dma_be_lat            <= 4'h0;
			dma_wdata_lat         <= 32'h0;
			dma_sdram_addr_lat    <= 25'h0;
			dma_lookup_ready      <= 1'b0;
			dma_sdram_wr_pend     <= 1'b0;
			dma_sdram_rd_pend     <= 1'b0;
			dma_sdram_rd_inflight <= 1'b0;
			dma_err_flag          <= 1'b0;
			dma_pulse_sent        <= 1'b0;
			dma_rdata_r           <= 32'h0;
			dma_ack_r             <= 1'b0;
			dma_berr_r            <= 1'b0;
			rpu_rd_r              <= 1'b0;
			rpu_wr_r              <= 1'b0;
			rpu_addr_r            <= 25'h0;
			rpu_be_r              <= 4'h0;
		end else begin

			if ((l2_data_we != 4'h0) || l2_tag_we || (state == FMC_DMA_LOOKUP)) begin
				m10k_raddr_valid <= 1'b0;
			end else begin
				m10k_raddr_valid <= 1'b1;
				m10k_last_raddr  <= l2_data_raddr;
			end

			// Background 4-longword write buffer FIFO & line-fill completion handlers
			if (wbuf_push) begin
				wbuf_sdram_addr[wbuf_wr_ptr] <= wr_sdram_addr_lat;
				wbuf_be[wbuf_wr_ptr]         <= wr_be_lat;
				wbuf_wdata[wbuf_wr_ptr]      <= cpu_wdata;
				wbuf_wr_ptr                  <= wbuf_wr_ptr + 2'd1;
			end
			if (wbuf_pop) begin
				wbuf_rd_ptr <= wbuf_rd_ptr + 2'd1;
			end
			case ({wbuf_push, wbuf_pop})
				2'b10:   wbuf_cnt <= wbuf_cnt + 3'd1;
				2'b01:   wbuf_cnt <= wbuf_cnt - 3'd1;
				default: ;
			endcase

			if (sdram_drive_fill && sdram_ack) begin
				fill_sdram_pend     <= 1'b0;
				fill_sdram_inflight <= 1'b1;
			end

			if (fill_sdram_inflight && sdram_rvalid) begin
				fill_buf[sdram_rword_idx] <= sdram_rdata;
				if (sdram_rword_idx == 2'd3) begin
					fill_sdram_inflight <= 1'b0;
					fill_ready          <= 1'b1;
				end
			end

			if (rom_wait_cnt != 3'd0) begin
				rom_wait_cnt <= rom_wait_cnt - 3'd1;
			end

			if (fill_rom_pend && rom_rd_valid) begin
				// 64-bit big-endian ROM word: [63:32] = even word (+0/+8), [31:0] = odd word (+4/+12)
				if (!rom_rd_beat) begin
					fill_buf[0] <= rom_rd_data[63:32];
					fill_buf[1] <= rom_rd_data[31:0];
				end else begin
					fill_buf[2]   <= rom_rd_data[63:32];
					fill_buf[3]   <= rom_rd_data[31:0];
					fill_rom_pend <= 1'b0;
					if (rom_wait_cnt <= 3'd1) begin
						fill_ready <= 1'b1;
					end else begin
						fill_rom_done <= 1'b1;
					end
				end
			end else if (fill_rom_done && (rom_wait_cnt == 3'd0)) begin
				fill_rom_done <= 1'b0;
				fill_ready    <= 1'b1;
			end

			if (sdram_drive_dma_wr && sdram_ack) begin
				dma_sdram_wr_pend <= 1'b0;
			end

			if (sdram_drive_dma_rd && sdram_ack) begin
				dma_sdram_rd_pend     <= 1'b0;
				dma_sdram_rd_inflight <= 1'b1;
			end

			if (dma_sdram_rd_inflight && sdram_rvalid) begin
				if (sdram_rword_idx == dma_addr_lat[3:2]) begin
					dma_rdata_r <= sdram_rdata;
				end
				if (sdram_rword_idx == 2'd3) begin
					dma_sdram_rd_inflight <= 1'b0;
				end
			end

			// Main FSM
			case (state)
				FMC_IDLE: begin
					sterm_r <= 1'b0;
					cback_r <= 1'b0;
					berr_r  <= 1'b0;
					halt_r  <= 1'b0;

					if (dma_pending && !cpu_cyc_active && !fill_active_retry && !fill_busy) begin
						fill_valid         <= 1'b0;
						fill_latched       <= 1'b0;
						dma_we_lat         <= dma_we;
						dma_addr_lat       <= dma_addr[31:2];
						dma_be_lat         <= dma_be;
						dma_wdata_lat      <= dma_wdata;
						dma_sdram_addr_lat <= dma_sdram_dec;
						dma_lookup_ready   <= 1'b0;
						dma_pulse_sent     <= 1'b0;
						if (dma_addr[31:30] != 2'b00) begin
							dma_err_flag <= 1'b1;
							state        <= FMC_DMA_DONE;
						end else if (!dma_ram_pop) begin
							dma_rdata_r  <= 32'h0000_0000;
							dma_err_flag <= 1'b0;
							state        <= FMC_DMA_DONE;
						end else begin
							state <= FMC_DMA_LOOKUP;
						end
					end else if (cpu_cyc_active && ph_posedge40) begin
						if (fill_active_retry && !fill_matches) begin
							// CPU changed address/direction after retry: discard fill once idle
							if (!fill_busy) begin
								fill_valid   <= 1'b0;
								fill_latched <= 1'b0;
							end
						end else if (fill_valid && fill_matches) begin
							ret_cpu_addr   <= cpu_addr[31:4];
							ret_word_idx   <= cpu_addr[3:2];
							ret_siz        <= cpu_siz;
							ret_addr_lo    <= cpu_addr[1:0];
							ret_burst      <= (!cpu_cbreq_n && cpu_ciout_n);
							ret_is_rom     <= req_is_rom;
							ret_ram_pop    <= req_ram_pop;
							ret_sdram_addr <= req_sdram_addr;
							burst_beat     <= 2'd0;
							state          <= FMC_RETRY_SERVE;
						end else if (!fmc_addr_ok) begin
							fill_valid   <= 1'b0;
							fill_latched <= 1'b0;
							berr_r       <= 1'b1;
							halt_r       <= 1'b0;
							state        <= FMC_BERR_WAIT;
						end else if (fast_rd_hit) begin
							fill_valid   <= 1'b0;
							fill_latched <= 1'b0;
							rdata_hold   <= l2_data_q;
							state        <= FMC_HIT_S2;
						end else if (fast_wr_ok) begin
							fill_valid        <= 1'b0;
							fill_latched      <= 1'b0;
							wr_addr_lat       <= cpu_addr[14:2];
							wr_be_lat         <= m68k_byte_en(cpu_siz, cpu_addr[1:0]);
							wr_is_rom_lat     <= req_is_rom;
							wr_ram_pop_lat    <= req_ram_pop;
							wr_sdram_addr_lat <= req_sdram_addr;
							wr_l2_hit_lat     <= (!req_is_rom && req_ram_pop && l2_tag_match);
							state             <= FMC_WR_CAPTURE;
						end else if (cpu_rw && m10k_hit_ready && !fill_busy) begin
							// Read miss or cache-inhibited read: assert /BERR + /HALT retry and prefetch line
							fill_valid      <= 1'b1;
							fill_latched    <= 1'b0;
							fill_word_avail <= 4'b1111;
							fill_ready      <= 1'b0;
							fill_line_addr  <= cpu_addr[31:4];
							fill_line_rom   <= req_is_rom;
							fill_ram_pop    <= req_ram_pop;
							fill_sdram_base <= {req_sdram_addr[26:4], 2'b00};
							if (req_is_rom) begin
								fill_rom_pend <= 1'b1;
								fill_rom_done <= 1'b0;
								rom_wait_cnt  <= rom_wait_cfg;
							end else if (!req_ram_pop) begin
								fill_buf[0] <= 32'h0000_0000;
								fill_buf[1] <= 32'h0000_0000;
								fill_buf[2] <= 32'h0000_0000;
								fill_buf[3] <= 32'h0000_0000;
								fill_ready  <= 1'b1;
							end else begin
								fill_sdram_pend <= 1'b1;
							end
							berr_r <= 1'b1;
							halt_r <= 1'b1;
							state  <= FMC_MISS_RETRY;
						end else if (fill_latched && !fill_matches) begin
							fill_valid   <= 1'b0;
							fill_latched <= 1'b0;
						end
					end
				end

				FMC_HIT_S2: begin
					if (cpu_as_n) begin
						state <= FMC_IDLE;
					end
				end

				FMC_WR_CAPTURE: begin
					if (ph_negedge40) begin
						if (cpu_as_n) begin
							state <= FMC_IDLE;
						end else begin
							state <= FMC_WAIT_AS_HI;
						end
					end
				end

				FMC_WAIT_AS_HI: begin
					if (cpu_as_n) begin
						state <= FMC_IDLE;
					end
				end

				FMC_MISS_RETRY: begin
					if (ph_posedge40) begin
						berr_r <= 1'b0;
						halt_r <= 1'b0;
						if (cpu_as_n) begin
							state <= FMC_IDLE;
						end else begin
							state <= FMC_WAIT_AS_HI;
						end
					end
				end

				FMC_BERR_WAIT: begin
					if (ph_posedge40) begin
						berr_r <= 1'b0;
						if (cpu_as_n) begin
							state <= FMC_IDLE;
						end else begin
							state <= FMC_WAIT_AS_HI;
						end
					end
				end

				FMC_RETRY_SERVE: begin
					if (cpu_as_n) begin
						sterm_r         <= 1'b0;
						cback_r         <= 1'b0;
						fill_valid      <= 1'b0;
						fill_latched    <= 1'b0;
						fill_word_avail <= 4'h0;
						state           <= FMC_IDLE;
					end else if (ph_negedge40 && fill_ready) begin
						if (!ret_burst) begin
							rdata_hold      <= fill_buf[ret_word_idx];
							sterm_r         <= 1'b1;
							cback_r         <= 1'b0;
							fill_word_avail <= fill_next_avail;
							if (!ret_is_rom && ret_ram_pop && (fill_next_avail != 4'h0)) begin
								fill_latched <= 1'b1;
							end else begin
								fill_valid   <= 1'b0;
								fill_latched <= 1'b0;
							end
							state <= FMC_SINGLE_END;
						end else begin
							rdata_hold <= fill_buf[fill_word_cur];
							sterm_r    <= 1'b1;
							cback_r    <= (burst_beat != 2'd3);
							if (burst_beat == 2'd0) begin
								burst_beat <= 2'd1;
							end else if (burst_beat == 2'd3) begin
								fill_valid      <= 1'b0;
								fill_latched    <= 1'b0;
								fill_word_avail <= 4'h0;
								state           <= FMC_SINGLE_END;
							end else begin
								burst_beat <= burst_beat + 2'd1;
							end
						end
					end
				end

				FMC_SINGLE_END: begin
					if (ph_negedge40) begin
						sterm_r <= 1'b0;
						cback_r <= 1'b0;
						if (cpu_as_n) begin
							state <= FMC_IDLE;
						end else begin
							state <= FMC_WAIT_AS_HI;
						end
					end
				end

				FMC_DMA_LOOKUP: begin
					dma_lookup_ready <= 1'b1;
					if (dma_lookup_ready && wbuf_empty && !fill_busy) begin
						if (dma_we_lat) begin
							dma_sdram_wr_pend <= 1'b1;
						end else begin
							dma_sdram_rd_pend <= 1'b1;
						end
						state <= FMC_DMA_MEM;
					end
				end

				FMC_DMA_MEM: begin
					if (dma_we_lat) begin
						if (!dma_sdram_wr_pend) begin
							dma_err_flag <= 1'b0;
							state        <= FMC_DMA_DONE;
						end
					end else begin
						if (!dma_sdram_rd_pend && !dma_sdram_rd_inflight) begin
							dma_err_flag <= 1'b0;
							state        <= FMC_DMA_DONE;
						end
					end
				end

				FMC_DMA_DONE: begin
					if (ph_posedge40) begin
						if (!dma_pulse_sent) begin
							if (dma_err_flag) begin
								dma_berr_r <= 1'b1;
							end else begin
								dma_ack_r <= 1'b1;
							end
							dma_pulse_sent <= 1'b1;
						end else begin
							dma_ack_r      <= 1'b0;
							dma_berr_r     <= 1'b0;
							dma_pulse_sent <= 1'b0;
							state          <= FMC_IDLE;
						end
					end
				end

				default: state <= FMC_IDLE;
			endcase

			// Present 1-clk_80-cycle RPU pulses synchronously to clk_80 RPU
			rpu_rd_r <= rpu_fire_rd;
			rpu_wr_r <= rpu_fire_wr;
			if (rpu_fire_rd || rpu_fire_wr) begin
				rpu_addr_r <= rpu_fire_addr;
				rpu_be_r   <= rpu_fire_be;
			end
		end
	end

	wire _unused_ok = &{1'b0, fmc_io_addr[3:0], cpu_ds_n, dma_addr[1:0], fill_ram_pop,
		active_cfg[15:8], active_cfg[5], active_cfg[3:0]};
endmodule
