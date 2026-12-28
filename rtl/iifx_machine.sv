// Macintosh IIfx (820-0318-A) top-level logic board interconnect.
module iifx_machine
	import iifx_pkg::*;
#(
	parameter [24:0] NVR_COALESCE_CLKS = 25'd20_000_000
)
(
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               clk_ram_ph,
	input  wire               clk_vid_100,
	input  wire               reset,
	input  wire               cold_reset,

	// Configuration & host sync
	input  wire         [2:0] cfg_ram_size_sel,
	input  wire         [2:0] cfg_monitor_sense,
	input  wire               cfg_rpu_enable,
	input  wire               cfg_addr32_en
`ifdef VERILATOR
	                                        = 1'b0
`endif
	,
	input  wire               nvram_save_req
`ifdef VERILATOR
	                                         = 1'b0
`endif
	,
	input  wire               nvram_wipe_req
`ifdef VERILATOR
	                                         = 1'b0
`endif
	,
	input  wire               osd_status
`ifdef VERILATOR
	                                     = 1'b0
`endif
	,
	input  wire               cfg_nubus_fast
`ifdef VERILATOR
	                                         = 1'b0
`endif
	,
	input  wire         [1:0] cfg_mouse_div
`ifdef VERILATOR
	                                        = 2'd0
`endif
	,
	input  wire               nmi_req_trig
`ifdef VERILATOR
	                                       = 1'b0
`endif
	,
	output wire               nvram_load_busy,
	input  wire        [32:0] host_timestamp,

	// ROM loader (clk_40 domain: boot.rom 512 KB System ROM)
	input  wire               ioctl_download,
	input  wire        [15:0] ioctl_index,
	input  wire               ioctl_wr,
	input  wire        [26:0] ioctl_addr,
	input  wire        [15:0] ioctl_dout,
	output wire               ioctl_wait,

	// Input & Serial
	input  wire        [10:0] ps2_key,
	input  wire        [24:0] ps2_mouse,
	input  wire               uart_rxd,
	output wire               uart_txd,
	input  wire               uart_cts,
	output wire               uart_rts,

	// MiSTer hps_io WIDE=1 block interface (Slots 0..1 Floppy, Slots 2..5 SCSI, Slot 6 XPRAM)
	input  wire         [6:0] img_mounted,
	input  wire               img_readonly,
	input  wire        [63:0] img_size,
	output wire        [31:0] sd_lba[7],
	output wire         [5:0] sd_blk_cnt[7],
	output wire         [6:0] sd_rd,
	output wire         [6:0] sd_wr,
	input  wire         [6:0] sd_ack,
	input  wire        [12:0] sd_buff_addr,
	input  wire        [15:0] sd_buff_dout,
	output wire        [15:0] sd_buff_din[7],
	input  wire               sd_buff_wr,

	// Physical MiSTer 128 MB SDRAM
	inout  wire        [15:0] SDRAM_DQ,
	output wire        [12:0] SDRAM_A,
	output wire               SDRAM_DQML,
	output wire               SDRAM_DQMH,
	output wire         [1:0] SDRAM_BA,
	output wire               SDRAM_nCS,
	output wire               SDRAM_nWE,
	output wire               SDRAM_nRAS,
	output wire               SDRAM_nCAS,
	output wire               SDRAM_CKE,
	output wire               SDRAM_CLK,

	// MiSTer HPS DDR3
	output wire               DDRAM_CLK,
	input  wire               DDRAM_BUSY,
	output wire         [7:0] DDRAM_BURSTCNT,
	output wire        [28:0] DDRAM_ADDR,
	input  wire        [63:0] DDRAM_DOUT,
	input  wire               DDRAM_DOUT_READY,
	output wire               DDRAM_RD,
	output wire        [63:0] DDRAM_DIN,
	output wire         [7:0] DDRAM_BE,
	output wire               DDRAM_WE,

	// Video & Audio outputs
	output wire               ce_pixel,
	output wire         [7:0] vga_r,
	output wire         [7:0] vga_g,
	output wire         [7:0] vga_b,
	output wire               vga_hs,
	output wire               vga_vs,
	output wire               vga_de,
	output wire               new_vmode,
	output wire signed [15:0] audio_l,
	output wire signed [15:0] audio_r,
	output wire               power_off_req,
	output wire        [31:0] dbg_pc
);

	// -------------------------------------------------------------------------
	// 1. Exact Zero-PPM Synchronous Clock-Enable Tree (clk_40 = 40.000000 MHz)
	// -------------------------------------------------------------------------
	iifx_ce_t ce;
	iifx_clocks u_clocks (
		.clk_40 (clk_40),
		.reset  (reset),
		.ce     (ce)
	);

	wire  oss_power_off_req;
	logic power_off;
	initial power_off = 1'b0;

	always @(posedge clk_40) begin
		if (cold_reset || reset)
			power_off <= 1'b0;
		else if (oss_power_off_req)
			power_off <= 1'b1;
	end

	wire mach_reset      = reset | power_off;
	assign power_off_req = power_off;

	// -------------------------------------------------------------------------
	// 2. ROM Download Engine (boot.rom 512 KB System ROM -> DDR3; 8-24 DeclROM baked into M10K)
	// -------------------------------------------------------------------------
	wire is_sysrom_dl  = ioctl_download && (ioctl_index[5:0] == 6'd0) && (ioctl_addr < 27'h008_0000);
	wire is_declrom_dl = ioctl_download && (ioctl_index[5:0] == 6'd1);

	// DeclROM 16-bit WIDE=1 -> two 8-bit M10K byte writes
	logic        decl_pend_hi;
	logic [13:0] decl_hi_addr;
	logic  [7:0] decl_hi_byte;
	logic        declrom_wr;
	logic [13:0] declrom_addr;
	logic  [7:0] declrom_wdata;

	// System ROM 16-bit WIDE=1 -> clk_80 DDR3 64-bit word write (big-endian byte packing)
	logic        rom_ld_busy;
	logic        rom_ld_tog_40;
	logic [15:0] rom_ld_word_addr;
	logic  [7:0] rom_ld_be;
	logic [63:0] rom_ld_data;

	logic        rom_done_tog_80;
	logic        rom_done_meta, rom_done_sync, rom_done_prev;
	wire         rom_done_40 = (rom_done_sync != rom_done_prev);

	initial begin
		decl_pend_hi     = 1'b0;
		decl_hi_addr     = 14'h0;
		decl_hi_byte     = 8'h00;
		declrom_wr       = 1'b0;
		declrom_addr     = 14'h0;
		declrom_wdata    = 8'h00;
		rom_ld_busy      = 1'b0;
		rom_ld_tog_40    = 1'b0;
		rom_ld_word_addr = 16'h0;
		rom_ld_be        = 8'h00;
		rom_ld_data      = 64'h0;
		rom_done_meta    = 1'b0;
		rom_done_sync    = 1'b0;
		rom_done_prev    = 1'b0;
	end

	wire [15:0] ioctl_be16 = {ioctl_dout[7:0], ioctl_dout[15:8]};

	always @(posedge clk_40) begin
		rom_done_meta <= rom_done_tog_80;
		rom_done_sync <= rom_done_meta;
		rom_done_prev <= rom_done_sync;

		declrom_wr <= 1'b0;

		if (cold_reset) begin
			decl_pend_hi <= 1'b0;
			rom_ld_busy  <= 1'b0;
		end else begin
			if (rom_done_40) begin
				rom_ld_busy <= 1'b0;
			end

			if (decl_pend_hi) begin
				declrom_wr    <= 1'b1;
				declrom_addr  <= decl_hi_addr;
				declrom_wdata <= decl_hi_byte;
				decl_pend_hi  <= 1'b0;
			end else if (ioctl_wr && is_declrom_dl) begin
				declrom_wr    <= 1'b1;
				declrom_addr  <= {ioctl_addr[13:1], 1'b0};
				declrom_wdata <= ioctl_dout[7:0];
				decl_pend_hi  <= 1'b1;
				decl_hi_addr  <= {ioctl_addr[13:1], 1'b1};
				decl_hi_byte  <= ioctl_dout[15:8];
			end else if (ioctl_wr && is_sysrom_dl && !rom_ld_busy) begin
				rom_ld_busy      <= 1'b1;
				rom_ld_word_addr <= ioctl_addr[18:3];
				rom_ld_data      <= {4{ioctl_be16}};
				case (ioctl_addr[2:1])
					2'b00: rom_ld_be <= 8'b1100_0000;
					2'b01: rom_ld_be <= 8'b0011_0000;
					2'b10: rom_ld_be <= 8'b0000_1100;
					2'b11: rom_ld_be <= 8'b0000_0011;
				endcase
				rom_ld_tog_40    <= ~rom_ld_tog_40;
			end
		end
	end

	assign ioctl_wait = rom_ld_busy | decl_pend_hi;

	// clk_80 side of System ROM DDR3 loader
	logic        rom_tog_meta, rom_tog_sync, rom_tog_prev;
	logic        rom_wr_req_80;
	wire         rom_wr_ack_80;

	initial begin
		rom_tog_meta    = 1'b0;
		rom_tog_sync    = 1'b0;
		rom_tog_prev    = 1'b0;
		rom_wr_req_80   = 1'b0;
		rom_done_tog_80 = 1'b0;
	end

	always @(posedge clk_80) begin
		rom_tog_meta <= rom_ld_tog_40;
		rom_tog_sync <= rom_tog_meta;
		rom_tog_prev <= rom_tog_sync;

		if (cold_reset) begin
			rom_wr_req_80 <= 1'b0;
		end else begin
			if (rom_tog_sync != rom_tog_prev) begin
				rom_wr_req_80 <= 1'b1;
			end else if (rom_wr_req_80 && rom_wr_ack_80) begin
				rom_wr_req_80   <= 1'b0;
				rom_done_tog_80 <= ~rom_done_tog_80;
			end
		end
	end

	// -------------------------------------------------------------------------
	// 3. Slot 6 XPRAM (256-Byte NVRAM) Load & Auto-Save Controller (clk_40)
	// -------------------------------------------------------------------------
	typedef enum logic [2:0] {
		NVR_IDLE     = 3'd0,
		NVR_RD_REQ   = 3'd1,
		NVR_RD_WAIT  = 3'd2,
		NVR_RD_APPLY = 3'd3,
		NVR_WR_FILL  = 3'd4,
		NVR_WR_FLUSH = 3'd5,
		NVR_WR_REQ   = 3'd6,
		NVR_WR_WAIT  = 3'd7
	} nvr_state_t;

	nvr_state_t  nvr_state;
	logic        nvr_mounted;
	logic        nvr_ro;
	logic        nvr_mount_pend;
	logic        nvr_mount_has_data;
	logic        nvr_load_ok;
	logic        nvr_img_prev;
	logic        nvr_save_req_prev;
	logic        nvr_wipe_req_prev;
	logic        nvr_osd_prev;
	logic        nvr_pend_save;
	logic        nvr_wiping;
	logic  [7:0] nvr_wipe_idx;
	logic [24:0] nvr_save_timer;
	logic [27:0] nvr_load_tmo;
	logic        nvr_rd_nonempty;
	logic        nvr_apply_valid;
	logic  [7:0] nvr_scan_idx;
	logic        nvr_fill_valid;
	logic  [7:0] nvr_fill_idx;
	logic        nvr_ext_we;
	logic        nvr_ext_wipe;
	logic  [7:0] nvr_ext_addr;
	logic  [7:0] nvr_ext_wdata;
	logic        nvr_dirty_clr;
	wire   [7:0] nvr_ext_rdata;
	wire         nvram_dirty;
	wire         nvram_we_stb;
	(* ramstyle = "M10K" *) logic [7:0] nvr_buf_lo [0:127];
	(* ramstyle = "M10K" *) logic [7:0] nvr_buf_hi [0:127];
	logic  [7:0] nvr_q_lo, nvr_q_hi;
	logic        sd_rd_6, sd_wr_6;

	function automatic [7:0] xpram_factory_byte(input [7:0] addr, input addr32);
		case (addr)
			8'h08:   xpram_factory_byte = 8'h17;
			8'h09:   xpram_factory_byte = 8'h88;
			8'h0B:   xpram_factory_byte = 8'h4C;
			8'h0C:   xpram_factory_byte = 8'h4E; // 'N'
			8'h0D:   xpram_factory_byte = 8'h75; // 'u'
			8'h0E:   xpram_factory_byte = 8'h4D; // 'M'
			8'h0F:   xpram_factory_byte = 8'h63; // 'c'
			8'h10:   xpram_factory_byte = 8'hA8; // SPValid
			8'h14:   xpram_factory_byte = 8'hCC;
			8'h15:   xpram_factory_byte = 8'h0A;
			8'h16:   xpram_factory_byte = 8'hCC;
			8'h17:   xpram_factory_byte = 8'h0A;
			8'h1D:   xpram_factory_byte = 8'h02;
			8'h1E:   xpram_factory_byte = 8'h63;
			8'h77:   xpram_factory_byte = 8'h01; // osDefault = 1
			8'h78:   xpram_factory_byte = 8'hFF; // bootDefault
			8'h79:   xpram_factory_byte = 8'hFF;
			8'h7A:   xpram_factory_byte = 8'hFF;
			8'h7B:   xpram_factory_byte = 8'hDF;
			8'h8A:   xpram_factory_byte = addr32 ? 8'h05 : 8'h00;
			default: xpram_factory_byte = 8'h00;
		endcase
	endfunction

	initial begin
		nvr_state          = NVR_IDLE;
		nvr_mounted        = 1'b0;
		nvr_ro             = 1'b1;
		nvr_mount_pend     = 1'b0;
		nvr_mount_has_data = 1'b0;
		nvr_load_ok        = 1'b0;
		nvr_img_prev       = 1'b0;
		nvr_save_req_prev  = 1'b0;
		nvr_wipe_req_prev  = 1'b0;
		nvr_osd_prev       = 1'b0;
		nvr_pend_save      = 1'b0;
		nvr_wiping         = 1'b0;
		nvr_wipe_idx       = 8'd0;
		nvr_save_timer     = 25'd0;
		nvr_load_tmo       = 28'd0;
		nvr_rd_nonempty    = 1'b0;
		nvr_apply_valid    = 1'b0;
		nvr_scan_idx       = 8'd0;
		nvr_fill_valid     = 1'b0;
		nvr_fill_idx       = 8'd0;
		nvr_ext_we         = 1'b0;
		nvr_ext_wipe       = 1'b0;
		nvr_ext_addr       = 8'd0;
		nvr_ext_wdata      = 8'h00;
		nvr_dirty_clr      = 1'b0;
		sd_rd_6            = 1'b0;
		sd_wr_6            = 1'b0;
	end

	wire       nvr_can_save   = nvr_mounted && !nvr_ro && nvr_load_ok && !nvr_mount_pend;
	wire       nvr_rd_word_we = (nvr_state == NVR_RD_WAIT) && sd_buff_wr && (sd_buff_addr < 13'd128);
	wire       nvr_buf_lo_we  = nvr_rd_word_we || (nvr_fill_valid && !nvr_fill_idx[0]);
	wire       nvr_buf_hi_we  = nvr_rd_word_we || (nvr_fill_valid &&  nvr_fill_idx[0]);
	wire [6:0] nvr_buf_waddr  = (nvr_state == NVR_RD_WAIT) ? sd_buff_addr[6:0] : nvr_fill_idx[7:1];
	wire [7:0] nvr_buf_lo_w   = (nvr_state == NVR_RD_WAIT) ? sd_buff_dout[7:0]  : nvr_ext_rdata;
	wire [7:0] nvr_buf_hi_w   = (nvr_state == NVR_RD_WAIT) ? sd_buff_dout[15:8] : nvr_ext_rdata;
	wire [6:0] nvr_buf_raddr  = (nvr_state == NVR_RD_APPLY) ? nvr_scan_idx[7:1] : sd_buff_addr[6:0];

	always @(posedge clk_40) begin
		if (nvr_buf_lo_we)
			nvr_buf_lo[nvr_buf_waddr] <= nvr_buf_lo_w;
		nvr_q_lo <= nvr_buf_lo[nvr_buf_raddr];
	end

	always @(posedge clk_40) begin
		if (nvr_buf_hi_we)
			nvr_buf_hi[nvr_buf_waddr] <= nvr_buf_hi_w;
		nvr_q_hi <= nvr_buf_hi[nvr_buf_raddr];
	end

	assign sd_lba[6]       = 32'd0;
	assign sd_blk_cnt[6]   = 6'd0;
	assign sd_rd[6]        = sd_rd_6;
	assign sd_wr[6]        = sd_wr_6;
	assign sd_buff_din[6]  = (sd_buff_addr < 13'd128) ? {nvr_q_hi, nvr_q_lo} : 16'h0000;
	assign nvram_load_busy = nvr_wiping || nvr_mount_pend ||
	                         ((nvr_state == NVR_RD_REQ) && (nvr_load_tmo != 28'd0)) ||
	                         (nvr_state == NVR_RD_WAIT) || (nvr_state == NVR_RD_APPLY) ||
	                         nvr_apply_valid || nvr_ext_we;

	always @(posedge clk_40) begin
		nvr_ext_we        <= 1'b0;
		nvr_ext_wipe      <= 1'b0;
		nvr_fill_valid    <= 1'b0;
		nvr_apply_valid   <= 1'b0;
		nvr_dirty_clr     <= 1'b0;
		nvr_img_prev      <= img_mounted[6];
		nvr_save_req_prev <= nvram_save_req;
		nvr_wipe_req_prev <= nvram_wipe_req;
		nvr_osd_prev      <= osd_status;

		if (img_mounted[6] && !nvr_img_prev) begin
			nvr_mounted        <= !img_readonly || (img_size >= 64'd256);
			nvr_ro             <= img_readonly;
			nvr_mount_has_data <= (img_size >= 64'd256);
			nvr_mount_pend     <= !img_readonly || (img_size >= 64'd256);
			nvr_load_ok        <= 1'b0;
			nvr_pend_save      <= 1'b0;
		end else if (cold_reset && nvr_mounted && nvr_mount_has_data) begin
			nvr_mount_pend     <= 1'b1;
			nvr_load_ok        <= 1'b0;
		end

		if (cold_reset) begin
			nvr_state       <= NVR_IDLE;
			nvr_pend_save   <= 1'b0;
			nvr_wiping      <= 1'b0;
			nvr_wipe_idx    <= 8'd0;
			nvr_save_timer  <= 25'd0;
			nvr_load_tmo    <= 28'd0;
			nvr_rd_nonempty <= 1'b0;
			nvr_apply_valid <= 1'b0;
			nvr_fill_valid  <= 1'b0;
			nvr_dirty_clr   <= 1'b0;
			sd_rd_6         <= 1'b0;
			sd_wr_6         <= 1'b0;
		end else begin
			if (nvr_load_tmo != 28'd0)
				nvr_load_tmo <= nvr_load_tmo - 28'd1;

			if (nvram_wipe_req && !nvr_wipe_req_prev) begin
				nvr_wiping   <= 1'b1;
				nvr_wipe_idx <= 8'd0;
			end else if (nvr_wiping) begin
				nvr_ext_we    <= 1'b1;
				nvr_ext_wipe  <= 1'b1;
				nvr_ext_addr  <= nvr_wipe_idx;
				nvr_ext_wdata <= xpram_factory_byte(nvr_wipe_idx, cfg_addr32_en);
				if (nvr_wipe_idx == 8'd255) begin
					nvr_wiping <= 1'b0;
					if (nvr_mounted && !nvr_ro) begin
						nvr_load_ok    <= 1'b1;
						nvr_pend_save  <= 1'b1;
						nvr_save_timer <= 25'd0;
					end
				end else begin
					nvr_wipe_idx <= nvr_wipe_idx + 8'd1;
				end
			end else if (nvr_apply_valid) begin
				nvr_ext_we    <= 1'b1;
				nvr_ext_addr  <= nvr_fill_idx;
				nvr_ext_wdata <= nvr_fill_idx[0] ? nvr_q_hi : nvr_q_lo;
			end

			if (((nvram_save_req && !nvr_save_req_prev) ||
			     (osd_status && !nvr_osd_prev && (nvr_pend_save || nvram_dirty)) ||
			     (oss_power_off_req && !power_off && (nvr_pend_save || nvram_dirty))) &&
			    nvr_can_save) begin
				nvr_pend_save  <= 1'b1;
				nvr_save_timer <= 25'd0;
			end else if (nvram_we_stb && nvr_can_save) begin
				nvr_pend_save  <= 1'b1;
				nvr_save_timer <= NVR_COALESCE_CLKS;
			end else if (nvr_save_timer != 25'd0) begin
				nvr_save_timer <= nvr_save_timer - 25'd1;
			end

			case (nvr_state)
				NVR_IDLE: begin
					nvr_load_tmo <= 28'd0;
					if (nvr_mount_pend && !ioctl_download) begin
						nvr_mount_pend <= 1'b0;
						if (nvr_mount_has_data) begin
							sd_rd_6         <= 1'b1;
							nvr_rd_nonempty <= 1'b0;
							nvr_load_tmo    <= 28'd120_000_000;
							nvr_state       <= NVR_RD_REQ;
						end else begin
							nvr_load_ok <= 1'b1;
							if (!nvr_ro) begin
								nvr_pend_save  <= 1'b1;
								nvr_save_timer <= NVR_COALESCE_CLKS;
							end
						end
					end else if ((nvr_pend_save || (nvram_dirty && nvr_can_save)) &&
					             (nvr_save_timer == 25'd0) && !reset && !nvr_apply_valid && !nvr_wiping && nvr_can_save) begin
						nvr_pend_save <= 1'b0;
						nvr_dirty_clr <= 1'b1;
						nvr_scan_idx  <= 8'd0;
						nvr_ext_addr  <= 8'd0;
						nvr_state     <= NVR_WR_FILL;
					end
				end

				NVR_RD_REQ: begin
					if (sd_ack[6]) begin
						sd_rd_6   <= 1'b0;
						nvr_state <= NVR_RD_WAIT;
					end else if (nvr_load_tmo == 28'd0) begin
						sd_rd_6   <= 1'b0;
						nvr_state <= NVR_IDLE;
					end
				end

				NVR_RD_WAIT: begin
					if (nvr_rd_word_we && (sd_buff_dout != 16'h0000))
						nvr_rd_nonempty <= 1'b1;
					if (!sd_ack[6]) begin
						if (nvr_rd_nonempty) begin
							nvr_scan_idx <= 8'd0;
							nvr_state    <= NVR_RD_APPLY;
						end else begin
							nvr_load_ok <= 1'b1;
							if (!nvr_ro) begin
								nvr_pend_save  <= 1'b1;
								nvr_save_timer <= NVR_COALESCE_CLKS;
							end
							nvr_state <= NVR_IDLE;
						end
					end
				end

				NVR_RD_APPLY: begin
					nvr_apply_valid <= 1'b1;
					nvr_fill_idx    <= nvr_scan_idx;
					if (nvr_scan_idx == 8'd255) begin
						nvr_load_ok <= 1'b1;
						nvr_state   <= NVR_IDLE;
					end else begin
						nvr_scan_idx <= nvr_scan_idx + 8'd1;
					end
				end

				NVR_WR_FILL: begin
					nvr_fill_valid <= 1'b1;
					nvr_fill_idx   <= nvr_scan_idx;
					if (nvr_scan_idx == 8'd255) begin
						nvr_state <= NVR_WR_FLUSH;
					end else begin
						nvr_scan_idx <= nvr_scan_idx + 8'd1;
						nvr_ext_addr <= nvr_scan_idx + 8'd1;
					end
				end

				NVR_WR_FLUSH: begin
					sd_wr_6   <= 1'b1;
					nvr_state <= NVR_WR_REQ;
				end

				NVR_WR_REQ: begin
					if (sd_ack[6]) begin
						sd_wr_6   <= 1'b0;
						nvr_state <= NVR_WR_WAIT;
					end
				end

				NVR_WR_WAIT: begin
					if (!sd_ack[6]) begin
						nvr_state <= NVR_IDLE;
					end
				end

				default: nvr_state <= NVR_IDLE;
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// 4. MC68030 CPU @ 40 MHz + MC68882 FPU @ 40 MHz
	// -------------------------------------------------------------------------
	wire [31:0] cpu_a, cpu_do;
	logic [31:0] cpu_di;
	wire  [2:0] cpu_fc, cpu_ipl_n;
	wire  [1:0] cpu_siz;
	wire        cpu_rw, cpu_rmc_n, cpu_as_n, cpu_ds_n, cpu_cbreq_n, cpu_ciout_n;
	logic       cpu_dsack0_n, cpu_dsack1_n, cpu_sterm_n, cpu_berr_n, cpu_halt_n, cpu_avec_n, cpu_cback_n;
	wire        cpu_reset_oe;

	// Stretch software RESET instruction to reset on-board peripherals cleanly
	// and split high-fanout clk_40 / clk_80 synchronous resets for Cyclone V STA.
	logic [5:0] soft_rst_cnt;
	(* preserve *) logic reset_fmc_q;
	(* preserve *) logic periph_reset_q;
	(* preserve *) logic reset_rpu_80;
	(* preserve *) logic cold_reset_80;
	logic          [2:0] cfg_ram_size_sel_q;
	logic          [2:0] cfg_monitor_sense_q;
	logic                cfg_rpu_enable_q;
	logic                cfg_addr32_en_q;
	(* preserve *) logic cfg_rpu_enable_80;
	initial begin
		soft_rst_cnt        = 6'd0;
		reset_fmc_q         = 1'b1;
		periph_reset_q      = 1'b1;
		reset_rpu_80        = 1'b1;
		cold_reset_80       = 1'b1;
		cfg_ram_size_sel_q  = RAM_CFG_128MB;
		cfg_monitor_sense_q = 3'd0;
		cfg_rpu_enable_q    = 1'b0;
		cfg_addr32_en_q     = 1'b0;
		cfg_rpu_enable_80   = 1'b0;
	end
	wire sys_periph_rst = mach_reset | cpu_reset_oe | (soft_rst_cnt != 6'd0);
	always @(posedge clk_40) begin
		reset_fmc_q     <= sys_periph_rst;
		periph_reset_q  <= sys_periph_rst;
		cfg_addr32_en_q <= cfg_addr32_en;
		if (mach_reset) begin
			soft_rst_cnt        <= 6'd0;
			cfg_ram_size_sel_q  <= cfg_ram_size_sel;
			cfg_monitor_sense_q <= cfg_monitor_sense;
			cfg_rpu_enable_q    <= cfg_rpu_enable;
		end else if (cpu_reset_oe) begin
			soft_rst_cnt        <= 6'd63;
			cfg_ram_size_sel_q  <= cfg_ram_size_sel;
			cfg_monitor_sense_q <= cfg_monitor_sense;
			cfg_rpu_enable_q    <= cfg_rpu_enable;
		end else if (soft_rst_cnt != 6'd0) begin
			soft_rst_cnt        <= soft_rst_cnt - 6'd1;
			cfg_ram_size_sel_q  <= cfg_ram_size_sel;
			cfg_monitor_sense_q <= cfg_monitor_sense;
			cfg_rpu_enable_q    <= cfg_rpu_enable;
		end
	end
	always @(posedge clk_80) begin
		reset_rpu_80  <= reset_fmc_q;
		cold_reset_80 <= cold_reset;
		if (reset_rpu_80)
			cfg_rpu_enable_80 <= cfg_rpu_enable_q;
	end
	wire periph_reset = periph_reset_q;

	// Programmer's interrupt switch (Level-7 NMI, autovectored to Vector 31 $007C)
	logic        nmi_trig_prev;
	logic        nmi_latch;
	logic [15:0] nmi_tmo;
	logic  [2:0] cpu_ipl_n_q;
	initial begin
		nmi_trig_prev = 1'b0;
		nmi_latch     = 1'b0;
		nmi_tmo       = 16'd0;
		cpu_ipl_n_q   = 3'b111;
	end
	wire nmi_iack_hit = !cpu_as_n && (cpu_fc == 3'b111) && (cpu_a[19:16] == 4'b1111) && (cpu_a[3:1] == 3'b111);
	always @(posedge clk_40) begin
		nmi_trig_prev <= nmi_req_trig;
		if (periph_reset_q) begin
			nmi_latch   <= 1'b0;
			nmi_tmo     <= 16'd0;
			cpu_ipl_n_q <= 3'b111;
		end else begin
			if (nmi_req_trig && !nmi_trig_prev) begin
				nmi_latch <= 1'b1;
				nmi_tmo   <= 16'hFFFF;
			end else if (nmi_latch) begin
				if (nmi_iack_hit || (nmi_tmo == 16'd0))
					nmi_latch <= 1'b0;
				else
					nmi_tmo <= nmi_tmo - 16'd1;
			end
			cpu_ipl_n_q <= nmi_latch ? 3'b000 : cpu_ipl_n;
		end
	end

	mc68030_top #(
		.CPU_MODEL           (2),
		.ENABLE_PMMU         (1'b1),
		.ENABLE_DCACHE       (1'b1),
		.PCREL_PROGRAM_SPACE (1'b1)
	) cpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.ce           (1'b1),
		.reset_n_i    (~mach_reset),
		.reset_n_oe   (cpu_reset_oe),
		.a            (cpu_a),
		.fc           (cpu_fc),
		.siz          (cpu_siz),
		.rw           (cpu_rw),
		.rmc_n        (cpu_rmc_n),
		.as_n         (cpu_as_n),
		.ds_n         (cpu_ds_n),
		.dben_n       (),
		.ecs_n        (),
		.ocs_n        (),
		.ciout_n      (cpu_ciout_n),
		.cbreq_n      (cpu_cbreq_n),
		.bus_oe       (),
		.d_o          (cpu_do),
		.d_oe         (),
		.d_i          (cpu_di),
		.dsack0_n     (cpu_dsack0_n),
		.dsack1_n     (cpu_dsack1_n),
		.sterm_n      (cpu_sterm_n),
		.berr_n       (cpu_berr_n),
		.halt_n       (cpu_halt_n),
		.avec_n       (cpu_avec_n),
		.ciin_n       (1'b1),
		.cback_n      (cpu_cback_n),
		.br_n         (1'b1),
		.bg_n         (),
		.bgack_n      (1'b1),
		.ipl_n        (cpu_ipl_n_q),
		.ipend_n      (),
		.cdis_n       (1'b1),
		.mmudis_n     (1'b1),
		.refill_n     (),
		.status_n     (),
		.snoop_we     (1'b0),
		.snoop_addr   (32'h0),
		.dbg_pc       (dbg_pc),
		.dbg_sr       (),
		.dbg_halted   (),
		.retire_valid (),
		.retire_pc    (),
		.retire_ir    (),
		.retire_sr    (),
		.retire_regs  ()
	);

	// CPU-Space & Aperture Decodes
	wire is_cpu_space  = (cpu_fc == 3'b111);
	wire is_iack       = is_cpu_space && (cpu_a[19:16] == 4'b1111);
	wire is_fpu_space  = is_cpu_space && (cpu_a[19:16] == 4'b0010) && (cpu_a[15:13] == 3'b001);
	wire is_cpuspc_err = is_cpu_space && !is_iack && !is_fpu_space;

	wire is_fmc_space   = !is_cpu_space && ((cpu_a[31:30] == 2'b00) || (cpu_a[31:28] == 4'h4));
	wire is_nubus_space = !is_cpu_space && (cpu_a[31:28] >= 4'h9);

	wire [31:0] fpu_rdata;
	wire        fpu_dsack0_n, fpu_dsack1_n;

	mc68882_top fpu (
		.clk_80       (clk_80),
		.clk_40       (clk_40),
		.reset        (periph_reset),
		.fpu_cs       (is_fpu_space && !cpu_as_n),
		.cpu_as_n     (cpu_as_n),
		.cpu_ds_n     (cpu_ds_n),
		.cpu_rw       (cpu_rw),
		.cpu_siz      (cpu_siz),
		.cpu_addr     (cpu_a[4:0]),
		.cpu_wdata    (cpu_do),
		.fpu_rdata    (fpu_rdata),
		.fpu_dsack0_n (fpu_dsack0_n),
		.fpu_dsack1_n (fpu_dsack1_n)
	);

	// -------------------------------------------------------------------------
	// 5. OSS (344S0076-A) & BIU30 (344S0074-A)
	// -------------------------------------------------------------------------
	iifx_io_sel_t io_sel;
	wire          undecoded_berr;
	wire    [7:0] oss_dout;
	wire          oss_dsack0_n;
	wire          rom_overlay_map0;
	wire    [2:0] rom_wait_cfg;
	wire          slot9_nmrq, iop1_irq, iop0_irq, asc_irq, scsi_irq, via1_irq, rtc_1hz_irq, rpu_irq;

	iifx_oss oss (
		.clk_40           (clk_40),
		.reset            (periph_reset),
		.ce_20m           (ce.ce_20m),
		.ce_15m6          (ce.ce_15m6),
		.ce_60hz          (ce.ce_60hz),
		.cpu_addr         (cpu_a),
		.cpu_fc           (cpu_fc),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_rw           (cpu_rw),
		.rpu_present      (cfg_rpu_enable_q),
		.io_sel           (io_sel),
		.undecoded_berr   (undecoded_berr),
		.oss_cs           (io_sel.sel_oss),
		.oss_we           (~cpu_rw),
		.oss_addr         (cpu_a[12:0]),
		.oss_din          (cpu_do[31:24]),
		.oss_dout         (oss_dout),
		.oss_dsack0_n     (oss_dsack0_n),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.power_off_req    (oss_power_off_req),
		.irq_nubus_slots  ({5'b00000, slot9_nmrq}),
		.irq_swim_iop     (iop1_irq),
		.irq_scc_iop      (iop0_irq),
		.irq_asc          (asc_irq),
		.irq_scsi         (scsi_irq),
		.irq_via1         (via1_irq),
		.irq_rtc_1hz      (rtc_1hz_irq),
		.irq_rpu          (rpu_irq),
		.irq_pds          (1'b0),
		.ext_audio_jack   (1'b1),
		.scc_wr_req_pin   (1'b0),
		.cpu_ipl_n        (cpu_ipl_n)
	);

	wire        slot9_req, slot9_we, slot9_ack, slot9_berr;
	wire [23:0] slot9_addr;
	wire  [3:0] slot9_be;
	wire [31:0] slot9_wdata, slot9_rdata;
	wire  [1:0] biu_reg_dout;
	wire        biu_reg_sterm_n;
	wire [31:0] biu_cpu_rdata;
	wire        biu_dsack0_n, biu_dsack1_n, biu_berr_n;

	iifx_biu30 biu30 (
		.clk_40          (clk_40),
		.reset           (periph_reset),
		.ce_10m          (ce.ce_10m),
		.cfg_nubus_fast  (cfg_nubus_fast),
		.reg_cs          (io_sel.sel_biu30),
		.reg_as_n        (cpu_as_n),
		.reg_ds_n        (cpu_ds_n),
		.reg_rw          (cpu_rw),
		.reg_din_d25_24  (cpu_do[25:24]),
		.reg_dout_d25_24 (biu_reg_dout),
		.reg_sterm_n     (biu_reg_sterm_n),
		.cpu_nubus_sel   (is_nubus_space && !cpu_as_n),
		.cpu_addr        (cpu_a),
		.cpu_siz         (cpu_siz),
		.cpu_rw          (cpu_rw),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_wdata       (cpu_do),
		.cpu_rdata       (biu_cpu_rdata),
		.cpu_dsack0_n    (biu_dsack0_n),
		.cpu_dsack1_n    (biu_dsack1_n),
		.cpu_berr_n      (biu_berr_n),
		.slot9_req       (slot9_req),
		.slot9_we        (slot9_we),
		.slot9_addr      (slot9_addr),
		.slot9_be        (slot9_be),
		.slot9_wdata     (slot9_wdata),
		.slot9_rdata     (slot9_rdata),
		.slot9_ack       (slot9_ack),
		.slot9_berr      (slot9_berr)
	);

	// -------------------------------------------------------------------------
	// 6. FMC (344S1028-A) + 32 KB L2 Cache, RPU, 128 MB SDRAM & DDR3 Arbiter
	// -------------------------------------------------------------------------
	wire        fmc_io_dout_d24, fmc_parity_en;
	wire [31:0] fmc_cpu_rdata;
	wire        fmc_sterm_n, fmc_cback_n, fmc_berr_n, fmc_halt_n;
	wire        rpu_io_dout_d24, rpu_rd_stb, rpu_wr_stb;
	wire [26:2] rpu_word_addr;
	wire  [3:0] rpu_be;
	wire        sdram_rd_req, sdram_wr_req, sdram_ack, sdram_rvalid;
	wire [26:2] sdram_addr;
	wire  [3:0] sdram_be;
	wire [31:0] sdram_wdata, sdram_rdata;
	wire  [1:0] sdram_rword_idx;
	wire        rom_rd_req, rom_rd_valid, rom_rd_beat;
	wire [18:4] rom_line_addr;
	wire [63:0] rom_rd_data;
	wire        dma_req, dma_we, dma_ack, dma_berr;
	wire [31:0] dma_addr, dma_wdata, dma_rdata;
	wire  [3:0] dma_be;

	wire fmc_io_active = io_sel.sel_fmc && !cpu_ds_n;
	wire rpu_io_active = io_sel.sel_rpu && !cpu_ds_n;

	iifx_fmc fmc (
		.clk_80           (clk_80),
		.clk_40           (clk_40),
		.reset            (reset_fmc_q),
		.cfg_ram_size_sel (cfg_ram_size_sel_q),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (rom_wait_cfg),
		.fmc_io_cs        (fmc_io_active),
		.fmc_io_we        (~cpu_rw),
		.fmc_io_addr      (cpu_a[4:0]),
		.fmc_io_din_d24   (cpu_do[24]),
		.fmc_io_dout_d24  (fmc_io_dout_d24),
		.fmc_parity_en    (fmc_parity_en),
		.cpu_mem_sel      (is_fmc_space),
		.cpu_addr         (cpu_a),
		.cpu_siz          (cpu_siz),
		.cpu_rw           (cpu_rw),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_cbreq_n      (cpu_cbreq_n),
		.cpu_ciout_n      (cpu_ciout_n),
		.cpu_wdata        (cpu_do),
		.cpu_rdata        (fmc_cpu_rdata),
		.cpu_sterm_n      (fmc_sterm_n),
		.cpu_cback_n      (fmc_cback_n),
		.cpu_berr_n       (fmc_berr_n),
		.cpu_halt_n       (fmc_halt_n),
		.dma_req          (dma_req),
		.dma_we           (dma_we),
		.dma_addr         (dma_addr),
		.dma_be           (dma_be),
		.dma_wdata        (dma_wdata),
		.dma_rdata        (dma_rdata),
		.dma_ack          (dma_ack),
		.dma_berr         (dma_berr),
		.rpu_rd_stb       (rpu_rd_stb),
		.rpu_wr_stb       (rpu_wr_stb),
		.rpu_word_addr    (rpu_word_addr),
		.rpu_be           (rpu_be),
		.sdram_rd_req     (sdram_rd_req),
		.sdram_wr_req     (sdram_wr_req),
		.sdram_addr       (sdram_addr),
		.sdram_be         (sdram_be),
		.sdram_wdata      (sdram_wdata),
		.sdram_ack        (sdram_ack),
		.sdram_rvalid     (sdram_rvalid),
		.sdram_rword_idx  (sdram_rword_idx),
		.sdram_rdata      (sdram_rdata),
		.rom_rd_req       (rom_rd_req),
		.rom_line_addr    (rom_line_addr),
		.rom_rd_valid     (rom_rd_valid),
		.rom_rd_beat      (rom_rd_beat),
		.rom_rd_data      (rom_rd_data)
	);

	iifx_rpu rpu (
		.clk_40        (clk_80),
		.reset         (reset_rpu_80),
		.rpu_enable    (cfg_rpu_enable_80),
		.fmc_parity_en (fmc_parity_en),
		.io_cs         (rpu_io_active),
		.io_we         (~cpu_rw),
		.io_addr       (cpu_a[4:0]),
		.io_din_d24    (cpu_do[24]),
		.io_dout_d24   (rpu_io_dout_d24),
		.mem_rd_stb    (rpu_rd_stb),
		.mem_wr_stb    (rpu_wr_stb),
		.mem_word_addr (rpu_word_addr),
		.mem_be        (rpu_be),
		.rpu_irq       (rpu_irq)
	);

	iifx_sdram sdram (
		.clk_80     (clk_80),
		.clk_ram_ph (clk_ram_ph),
		.init       (cold_reset_80),
		.SDRAM_DQ   (SDRAM_DQ),
		.SDRAM_A    (SDRAM_A),
		.SDRAM_DQML (SDRAM_DQML),
		.SDRAM_DQMH (SDRAM_DQMH),
		.SDRAM_BA   (SDRAM_BA),
		.SDRAM_nCS  (SDRAM_nCS),
		.SDRAM_nWE  (SDRAM_nWE),
		.SDRAM_nRAS (SDRAM_nRAS),
		.SDRAM_nCAS (SDRAM_nCAS),
		.SDRAM_CKE  (SDRAM_CKE),
		.SDRAM_CLK  (SDRAM_CLK),
		.rd_req     (sdram_rd_req),
		.wr_req     (sdram_wr_req),
		.addr       (sdram_addr),
		.be         (sdram_be),
		.wdata      (sdram_wdata),
		.ack        (sdram_ack),
		.rvalid     (sdram_rvalid),
		.rword_idx  (sdram_rword_idx),
		.rdata      (sdram_rdata),
		.ready      ()
	);

	wire        vscan_rd_req, vscan_rd_ack, vscan_rd_valid;
	wire [16:0] vscan_word_addr;
	wire  [3:0] vscan_burst_len;
	wire [63:0] vscan_rd_data;
	wire        vcpu_req, vcpu_we, vcpu_ack, vcpu_rvalid;
	wire [16:0] vcpu_word_addr;
	wire  [7:0] vcpu_be;
	wire [63:0] vcpu_wdata, vcpu_rdata;
	wire        flp_ddr_req, flp_ddr_we, flp_ddr_ack, flp_ddr_rvalid;
	wire [18:0] flp_ddr_word_addr;
	wire  [7:0] flp_ddr_be;
	wire [63:0] flp_ddr_wdata, flp_ddr_rdata;

	iifx_ddram_arb ddram_arb (
		.clk_80           (clk_80),
		.reset            (cold_reset_80),
		.soft_reset       (reset_rpu_80),
		.DDRAM_CLK        (DDRAM_CLK),
		.DDRAM_BUSY       (DDRAM_BUSY),
		.DDRAM_BURSTCNT   (DDRAM_BURSTCNT),
		.DDRAM_ADDR       (DDRAM_ADDR),
		.DDRAM_DOUT       (DDRAM_DOUT),
		.DDRAM_DOUT_READY (DDRAM_DOUT_READY),
		.DDRAM_RD         (DDRAM_RD),
		.DDRAM_DIN        (DDRAM_DIN),
		.DDRAM_BE         (DDRAM_BE),
		.DDRAM_WE         (DDRAM_WE),
		.vscan_rd_req     (vscan_rd_req),
		.vscan_word_addr  (vscan_word_addr),
		.vscan_burst_len  (vscan_burst_len),
		.vscan_rd_ack     (vscan_rd_ack),
		.vscan_rd_valid   (vscan_rd_valid),
		.vscan_rd_data    (vscan_rd_data),
		.rom_wr_req       (rom_wr_req_80),
		.rom_wr_word_addr (rom_ld_word_addr),
		.rom_wr_be        (rom_ld_be),
		.rom_wr_data      (rom_ld_data),
		.rom_wr_ack       (rom_wr_ack_80),
		.rom_rd_req       (rom_rd_req),
		.rom_line_addr    (rom_line_addr),
		.rom_rd_valid     (rom_rd_valid),
		.rom_rd_beat      (rom_rd_beat),
		.rom_rd_data      (rom_rd_data),
		.vcpu_req         (vcpu_req),
		.vcpu_we          (vcpu_we),
		.vcpu_word_addr   (vcpu_word_addr),
		.vcpu_be          (vcpu_be),
		.vcpu_wdata       (vcpu_wdata),
		.vcpu_ack         (vcpu_ack),
		.vcpu_rvalid      (vcpu_rvalid),
		.vcpu_rdata       (vcpu_rdata),
		.flp_req          (flp_ddr_req),
		.flp_we           (flp_ddr_we),
		.flp_word_addr    (flp_ddr_word_addr),
		.flp_be           (flp_ddr_be),
		.flp_wdata        (flp_ddr_wdata),
		.flp_ack          (flp_ddr_ack),
		.flp_rvalid       (flp_ddr_rvalid),
		.flp_rdata        (flp_ddr_rdata)
	);

	// -------------------------------------------------------------------------
	// 7. Dual 65C02 IOPs (IOP 0 = SCC @ $50F0_4000, IOP 1 = SWIM/ADB @ $50F1_2000)
	// -------------------------------------------------------------------------
	wire       scc_p_cs, scc_p_rd, scc_p_wr, scc_irq, scc_wreq_a, scc_wreq_b;
	wire [3:0] scc_p_addr;
	wire [7:0] scc_p_wdata, scc_p_rdata, scc_ctl;
	wire [7:0] iop0_dout;
	wire       iop0_dsack0_n, iop0_berr_n;

	iifx_iop_344s1021 iop0_scc (
		.clk_40        (clk_40),
		.reset         (periph_reset),
		.ce_15m6       (ce.ce_15m6),
		.ce_1m9584     (ce.ce_1m9584),
		.host_cs       (io_sel.sel_iop0_scc),
		.host_as_n     (cpu_as_n),
		.host_ds_n     (cpu_ds_n),
		.host_rw       (cpu_rw),
		.host_addr     (cpu_a[5:0]),
		.host_din      (cpu_do[31:24]),
		.host_dout     (iop0_dout),
		.host_dsack0_n (iop0_dsack0_n),
		.host_berr_n   (iop0_berr_n),
		.host_irq      (iop0_irq),
		.periph_cs     (scc_p_cs),
		.periph_rd     (scc_p_rd),
		.periph_wr     (scc_p_wr),
		.periph_addr   (scc_p_addr),
		.periph_wdata  (scc_p_wdata),
		.periph_rdata  (scc_p_rdata),
		.periph_irq    (scc_irq),
		.periph_dreq1  (scc_wreq_a),
		.periph_dreq2  (scc_wreq_b),
		.scc_ctl_out   (scc_ctl),
		.gpout0        (),
		.gpin0         (1'b1),
		.gpin1         (1'b1),
		.crsns1        (1'b0),
		.crsns2        (1'b0)
	);

	iifx_scc_wrap scc (
		.clk_40       (clk_40),
		.reset        (periph_reset),
		.ce_7m8336    (ce.ce_7m8336),
		.ce_3m9168    (ce.ce_3m9168),
		.ce_3m6864    (ce.ce_3m6864),
		.scc_ctl_in   (scc_ctl),
		.periph_cs    (scc_p_cs),
		.periph_rd    (scc_p_rd),
		.periph_wr    (scc_p_wr),
		.periph_addr  (scc_p_addr),
		.periph_wdata (scc_p_wdata),
		.periph_rdata (scc_p_rdata),
		.scc_irq      (scc_irq),
		.scc_wreq_a   (scc_wreq_a),
		.scc_wreq_b   (scc_wreq_b),
		.uart_rxd     (uart_rxd),
		.uart_txd     (uart_txd),
		.uart_cts     (uart_cts),
		.uart_rts     (uart_rts)
	);

	wire       swim_p_cs, swim_p_rd, swim_p_wr, swim_dat1byte, adb_drive_low, adb_bus_high;
	wire [3:0] swim_p_addr;
	wire [7:0] swim_p_wdata, swim_p_rdata_raw;
	logic      swim_p_cs_prev;
	logic [7:0] swim_p_rdata_hold;
	initial begin
		swim_p_cs_prev    = 1'b0;
		swim_p_rdata_hold = 8'hFF;
	end
	wire       swim_p_cs_pulse = swim_p_cs && !swim_p_cs_prev;
	wire [7:0] swim_p_rdata    = swim_p_cs_prev ? swim_p_rdata_hold : swim_p_rdata_raw;
	always @(posedge clk_40) begin
		if (periph_reset) begin
			swim_p_cs_prev    <= 1'b0;
			swim_p_rdata_hold <= 8'hFF;
		end else begin
			swim_p_cs_prev <= swim_p_cs;
			if (swim_p_cs_pulse)
				swim_p_rdata_hold <= swim_p_rdata_raw;
		end
	end
	wire [7:0] iop1_dout;
	wire       iop1_dsack0_n, iop1_berr_n;

	iifx_iop_344s1021 iop1_swim (
		.clk_40        (clk_40),
		.reset         (periph_reset),
		.ce_15m6       (ce.ce_15m6),
		.ce_1m9584     (ce.ce_1m9584),
		.host_cs       (io_sel.sel_iop1_swim),
		.host_as_n     (cpu_as_n),
		.host_ds_n     (cpu_ds_n),
		.host_rw       (cpu_rw),
		.host_addr     (cpu_a[5:0]),
		.host_din      (cpu_do[31:24]),
		.host_dout     (iop1_dout),
		.host_dsack0_n (iop1_dsack0_n),
		.host_berr_n   (iop1_berr_n),
		.host_irq      (iop1_irq),
		.periph_cs     (swim_p_cs),
		.periph_rd     (swim_p_rd),
		.periph_wr     (swim_p_wr),
		.periph_addr   (swim_p_addr),
		.periph_wdata  (swim_p_wdata),
		.periph_rdata  (swim_p_rdata),
		.periph_irq    (1'b0),
		.periph_dreq1  (swim_dat1byte),
		.periph_dreq2  (1'b0),
		.scc_ctl_out   (),
		.gpout0        (adb_drive_low),
		.gpin0         (adb_bus_high),
		.gpin1         (1'b1),
		.crsns1        (1'b0),
		.crsns2        (1'b0)
	);

	iifx_adb_devices adb (
		.clk_40             (clk_40),
		.reset              (periph_reset),
		.ce_1m9584          (ce.ce_1m9584),
		.cfg_mouse_div      (cfg_mouse_div),
		.ps2_key            (ps2_key),
		.ps2_mouse          (ps2_mouse),
		.adb_host_drive_low (adb_drive_low),
		.adb_bus_high       (adb_bus_high)
	);

	iifx_floppy_subsys floppy (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.reset             (periph_reset),
		.cold_reset        (cold_reset),
		.ce_15m6           (ce.ce_15m6),
		.periph_cs         (swim_p_cs_pulse),
		.periph_rd         (swim_p_rd),
		.periph_wr         (swim_p_wr),
		.periph_addr       (swim_p_addr),
		.periph_wdata      (swim_p_wdata),
		.periph_rdata      (swim_p_rdata_raw),
		.swim_dat1byte     (swim_dat1byte),
		.img_mounted       (img_mounted[1:0]),
		.img_readonly      (img_readonly),
		.img_size          (img_size),
		.sd_lba_0          (sd_lba[0]),
		.sd_lba_1          (sd_lba[1]),
		.sd_blk_cnt_0      (sd_blk_cnt[0]),
		.sd_blk_cnt_1      (sd_blk_cnt[1]),
		.sd_rd             (sd_rd[1:0]),
		.sd_wr             (sd_wr[1:0]),
		.sd_ack            (sd_ack[1:0]),
		.sd_buff_addr      (sd_buff_addr),
		.sd_buff_dout      (sd_buff_dout),
		.sd_buff_din_0     (sd_buff_din[0]),
		.sd_buff_din_1     (sd_buff_din[1]),
		.sd_buff_wr        (sd_buff_wr),
		.flp_ddr_req       (flp_ddr_req),
		.flp_ddr_we        (flp_ddr_we),
		.flp_ddr_word_addr (flp_ddr_word_addr),
		.flp_ddr_be        (flp_ddr_be),
		.flp_ddr_wdata     (flp_ddr_wdata),
		.flp_ddr_ack       (flp_ddr_ack),
		.flp_ddr_rvalid    (flp_ddr_rvalid),
		.flp_ddr_rdata     (flp_ddr_rdata)
	);

	// -------------------------------------------------------------------------
	// 8. VIA1 + 343-0042-B RTC/XPRAM ($50F0_0000) & ASC ($50F1_0000)
	// -------------------------------------------------------------------------
	wire [7:0] via_dout;
	wire       via_dsack0_n, snd_mute;

	iifx_via1_rtc via1_rtc (
		.clk_40          (clk_40),
		.reset           (periph_reset),
		.cold_reset      (cold_reset),
		.ce_via_e        (ce.ce_via_e),
		.ce_32k768       (ce.ce_32k768),
		.ce_1hz          (ce.ce_1hz),
		.host_timestamp  (host_timestamp),
		.cfg_addr32_en   (cfg_addr32_en_q),
		.via_cs          (io_sel.sel_via1),
		.cpu_as_n        (cpu_as_n),
		.cpu_ds_n        (cpu_ds_n),
		.cpu_rw          (cpu_rw),
		.via_rs          (cpu_a[12:9]),
		.via_din         (cpu_do[31:24]),
		.via_dout        (via_dout),
		.via_dsack0_n    (via_dsack0_n),
		.nvram_ext_addr  (nvr_ext_addr),
		.nvram_ext_we    (nvr_ext_we),
		.nvram_ext_wipe  (nvr_ext_wipe),
		.nvram_ext_wdata (nvr_ext_wdata),
		.nvram_ext_rdata (nvr_ext_rdata),
		.nvram_dirty_clr (nvr_dirty_clr),
		.nvram_dirty     (nvram_dirty),
		.nvram_we_stb    (nvram_we_stb),
		.snd_mute        (snd_mute),
		.via1_irq        (via1_irq),
		.rtc_1hz_irq     (rtc_1hz_irq)
	);

	wire  [7:0] asc_dout;
	wire        asc_active = io_sel.sel_asc && !cpu_ds_n;
	logic       asc_ack_r;
	wire signed [15:0] asc_audio_l, asc_audio_r;
	initial asc_ack_r = 1'b0;
	always @(posedge clk_40) begin
		if (mach_reset || !asc_active)
			asc_ack_r <= 1'b0;
		else
			asc_ack_r <= 1'b1; // 1-cycle M10K read turnaround for $000..$7FF
	end

	asc_344s0063 asc (
		.clk_40       (clk_40),
		.reset        (periph_reset),
		.ce_asc_22k25 (ce.ce_asc_22k25),
		.ce_asc_22k05 (ce.ce_asc_22k05),
		.ce_asc_44k1  (ce.ce_asc_44k1),
		.ce_audio_48k (ce.ce_audio_48k),
		.snd_mute     (1'b0),
		.asc_cs       (asc_active),
		.asc_we       (~cpu_rw),
		.asc_addr     (cpu_a[11:0]),
		.asc_din      (cpu_do[31:24]),
		.asc_dout     (asc_dout),
		.asc_irq      (asc_irq),
		.audio_l      (asc_audio_l),
		.audio_r      (asc_audio_r)
	);

	assign audio_l = power_off ? 16'sd0 : asc_audio_l;
	assign audio_r = power_off ? 16'sd0 : asc_audio_r;

	// -------------------------------------------------------------------------
	// 9. SCSI DMA (344S0064-C @ $50F0_8000) + Multi-Target SCSI Engine
	// -------------------------------------------------------------------------
	wire        scsi_bus_rst, scsi_bus_sel, scsi_bus_bsy_i, scsi_bus_atn, scsi_bus_ack, scsi_bus_doe;
	wire        scsi_bus_bsy_t, scsi_bus_req_t, scsi_bus_msg_t, scsi_bus_cd_t, scsi_bus_io_t;
	wire  [7:0] scsi_bus_di, scsi_bus_dt;
	wire [31:0] scsi_rdata;
	wire        scsi_dsack0_n, scsi_dsack1_n, scsi_berr_n;

	scsi_dma_344s0064 scsi_dma (
		.clk_40        (clk_40),
		.reset         (periph_reset),
		.ce_20m        (ce.ce_20m),
		.ce_10m        (ce.ce_10m),
		.scsi_cs       (io_sel.sel_scsi_dma),
		.cpu_as_n      (cpu_as_n),
		.cpu_ds_n      (cpu_ds_n),
		.cpu_rw        (cpu_rw),
		.cpu_siz       (cpu_siz),
		.cpu_addr      (cpu_a[14:0]),
		.cpu_wdata     (cpu_do),
		.scsi_rdata    (scsi_rdata),
		.scsi_dsack0_n (scsi_dsack0_n),
		.scsi_dsack1_n (scsi_dsack1_n),
		.scsi_berr_n   (scsi_berr_n),
		.scsi_irq      (scsi_irq),
		.dma_req       (dma_req),
		.dma_we        (dma_we),
		.dma_addr      (dma_addr),
		.dma_be        (dma_be),
		.dma_wdata     (dma_wdata),
		.dma_rdata     (dma_rdata),
		.dma_ack       (dma_ack),
		.dma_berr      (dma_berr),
		.bus_rst       (scsi_bus_rst),
		.bus_sel       (scsi_bus_sel),
		.bus_bsy_i     (scsi_bus_bsy_i),
		.bus_atn       (scsi_bus_atn),
		.bus_ack       (scsi_bus_ack),
		.bus_data_i    (scsi_bus_di),
		.bus_data_oe   (scsi_bus_doe),
		.bus_bsy_t     (scsi_bus_bsy_t),
		.bus_req_t     (scsi_bus_req_t),
		.bus_msg_t     (scsi_bus_msg_t),
		.bus_cd_t      (scsi_bus_cd_t),
		.bus_io_t      (scsi_bus_io_t),
		.bus_data_t    (scsi_bus_dt)
	);

	scsi_targets scsi_devs (
		.clk_40        (clk_40),
		.reset         (cold_reset),
		.bus_rst       (scsi_bus_rst | periph_reset),
		.bus_sel       (scsi_bus_sel),
		.bus_bsy_i     (scsi_bus_bsy_i),
		.bus_atn       (scsi_bus_atn),
		.bus_ack       (scsi_bus_ack),
		.bus_data_i    (scsi_bus_di),
		.bus_data_oe   (scsi_bus_doe),
		.bus_bsy_t     (scsi_bus_bsy_t),
		.bus_req_t     (scsi_bus_req_t),
		.bus_msg_t     (scsi_bus_msg_t),
		.bus_cd_t      (scsi_bus_cd_t),
		.bus_io_t      (scsi_bus_io_t),
		.bus_data_t    (scsi_bus_dt),
		.img_mounted   (img_mounted[5:2]),
		.img_readonly  (img_readonly),
		.img_size      (img_size),
		.sd_lba_0      (sd_lba[2]),
		.sd_lba_1      (sd_lba[3]),
		.sd_lba_2      (sd_lba[4]),
		.sd_lba_3      (sd_lba[5]),
		.sd_blk_cnt_0  (sd_blk_cnt[2]),
		.sd_blk_cnt_1  (sd_blk_cnt[3]),
		.sd_blk_cnt_2  (sd_blk_cnt[4]),
		.sd_blk_cnt_3  (sd_blk_cnt[5]),
		.sd_rd         (sd_rd[5:2]),
		.sd_wr         (sd_wr[5:2]),
		.sd_ack        (sd_ack[5:2]),
		.sd_buff_addr  (sd_buff_addr),
		.sd_buff_dout  (sd_buff_dout),
		.sd_buff_din_0 (sd_buff_din[2]),
		.sd_buff_din_1 (sd_buff_din[3]),
		.sd_buff_din_2 (sd_buff_din[4]),
		.sd_buff_din_3 (sd_buff_din[5]),
		.sd_buff_wr    (sd_buff_wr)
	);

	// -------------------------------------------------------------------------
	// 10. NuBus Slot $9 Apple Macintosh Display Card 8-24 (JMFB)
	// -------------------------------------------------------------------------
	wire [7:0] vid_vga_r, vid_vga_g, vid_vga_b;
	logic      poff_vid_meta, poff_vid_sync;
	initial begin
		poff_vid_meta = 1'b0;
		poff_vid_sync = 1'b0;
	end
	always @(posedge clk_vid_100) begin
		poff_vid_meta <= power_off;
		poff_vid_sync <= poff_vid_meta;
	end

	nubus_jmfb_824 video_824 (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.clk_vid_100       (clk_vid_100),
		.reset             (periph_reset),
		.cfg_monitor_sense (cfg_monitor_sense_q),
		.declrom_wr        (declrom_wr),
		.declrom_addr      (declrom_addr),
		.declrom_wdata     (declrom_wdata),
		.slot_req          (slot9_req),
		.slot_we           (slot9_we),
		.slot_addr         (slot9_addr),
		.slot_be           (slot9_be),
		.slot_wdata        (slot9_wdata),
		.slot_rdata        (slot9_rdata),
		.slot_ack          (slot9_ack),
		.slot_berr         (slot9_berr),
		.slot_nmrq         (slot9_nmrq),
		.vcpu_req          (vcpu_req),
		.vcpu_we           (vcpu_we),
		.vcpu_word_addr    (vcpu_word_addr),
		.vcpu_be           (vcpu_be),
		.vcpu_wdata        (vcpu_wdata),
		.vcpu_ack          (vcpu_ack),
		.vcpu_rvalid       (vcpu_rvalid),
		.vcpu_rdata        (vcpu_rdata),
		.vscan_rd_req      (vscan_rd_req),
		.vscan_word_addr   (vscan_word_addr),
		.vscan_burst_len   (vscan_burst_len),
		.vscan_rd_ack      (vscan_rd_ack),
		.vscan_rd_valid    (vscan_rd_valid),
		.vscan_rd_data     (vscan_rd_data),
		.ce_pixel          (ce_pixel),
		.vga_r             (vid_vga_r),
		.vga_g             (vid_vga_g),
		.vga_b             (vid_vga_b),
		.vga_hs            (vga_hs),
		.vga_vs            (vga_vs),
		.vga_de            (vga_de),
		.new_vmode         (new_vmode)
	);

	assign vga_r = poff_vid_sync ? 8'h00 : vid_vga_r;
	assign vga_g = poff_vid_sync ? 8'h00 : vid_vga_g;
	assign vga_b = poff_vid_sync ? 8'h00 : vid_vga_b;

	// -------------------------------------------------------------------------
	// 11. MC68030 Master Data & Bus-Control Response Multiplexer
	// -------------------------------------------------------------------------
	always_comb begin
		cpu_di       = 32'h0000_0000;
		cpu_dsack0_n = 1'b1;
		cpu_dsack1_n = 1'b1;
		cpu_sterm_n  = 1'b1;
		cpu_cback_n  = 1'b1;
		cpu_berr_n   = 1'b1;
		cpu_halt_n   = 1'b1;
		cpu_avec_n   = 1'b1;

		if (!cpu_as_n) begin
			if (is_iack) begin
				cpu_avec_n = 1'b0;
			end else if (is_fpu_space) begin
				cpu_di       = fpu_rdata;
				cpu_dsack0_n = fpu_dsack0_n;
				cpu_dsack1_n = fpu_dsack1_n;
			end else if (is_cpuspc_err) begin
				cpu_berr_n = 1'b0;
			end else if (is_fmc_space) begin
				cpu_di      = fmc_cpu_rdata;
				cpu_sterm_n = fmc_sterm_n;
				cpu_cback_n = fmc_cback_n;
				cpu_berr_n  = fmc_berr_n;
				cpu_halt_n  = fmc_halt_n;
			end else if (is_nubus_space) begin
				cpu_di       = biu_cpu_rdata;
				cpu_dsack0_n = biu_dsack0_n;
				cpu_dsack1_n = biu_dsack1_n;
				cpu_berr_n   = biu_berr_n;
			end else if (undecoded_berr) begin
				cpu_berr_n = 1'b0;
			end else if (io_sel.sel_via1) begin
				cpu_di       = {via_dout, 24'h0};
				cpu_dsack0_n = via_dsack0_n;
			end else if (io_sel.sel_clocksel || io_sel.sel_adbsel) begin
				cpu_di       = 32'hFF00_0000;
				cpu_dsack0_n = cpu_ds_n;
			end else if (io_sel.sel_iop0_scc) begin
				cpu_di       = {iop0_dout, 24'h0};
				cpu_dsack0_n = iop0_dsack0_n;
				cpu_berr_n   = iop0_berr_n;
			end else if (io_sel.sel_scsi_dma) begin
				cpu_di       = scsi_rdata;
				cpu_dsack0_n = scsi_dsack0_n;
				cpu_dsack1_n = scsi_dsack1_n;
				cpu_berr_n   = scsi_berr_n;
			end else if (io_sel.sel_asc) begin
				cpu_di       = {asc_dout, 24'h0};
				cpu_dsack0_n = ~asc_ack_r;
			end else if (io_sel.sel_iop1_swim) begin
				cpu_di       = {iop1_dout, 24'h0};
				cpu_dsack0_n = iop1_dsack0_n;
				cpu_berr_n   = iop1_berr_n;
			end else if (io_sel.sel_biu30) begin
				cpu_di      = {6'b0, biu_reg_dout, 24'h0};
				cpu_sterm_n = biu_reg_sterm_n;
			end else if (io_sel.sel_oss) begin
				cpu_di       = {oss_dout, 24'h0};
				cpu_dsack0_n = oss_dsack0_n;
			end else if (io_sel.sel_fmc) begin
				cpu_di       = {7'b0, fmc_io_dout_d24, 24'h0};
				cpu_dsack0_n = ~fmc_io_active;
			end else if (io_sel.sel_rpu) begin
				cpu_di       = {7'b0, rpu_io_dout_d24, 24'h0};
				cpu_dsack0_n = ~rpu_io_active;
			end
		end
	end

	wire _unused_ok = &{1'b0, ioctl_index[15:6], ioctl_addr[0], cpu_rmc_n,
		ce.ce_16m9344, io_sel.sel_io_berr, snd_mute};

endmodule
