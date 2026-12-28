// NuBus Slot $9 Apple Macintosh Display Card 8-24 (JMFB / Stopwatch / AC842 / Endeavor, BoardID $0027).
// References: Apple 341-0868 DeclROM, US Patent 5,162,788 (24-bpp chunky-planar VRAM),
// Apple Designing Cards and Drivers for the Macintosh Family.
module nubus_jmfb_824
	import iifx_pkg::*;
#(
	parameter DECLROM_HEX = "rtl/nubus/rom/jmfb_824_declrom.memh"
)
(
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        clk_vid_100,
	input  wire        reset,

	// OSD Monitor Sense configuration (MON_13_640x480 .. MON_PAL_768x576)
	input  wire  [2:0] cfg_monitor_sense,

	// 16 KB Declaration ROM (341-0868 v1.2) ioctl loader (clk_40 domain)
	input  wire        declrom_wr,
	input  wire [13:0] declrom_addr,
	input  wire  [7:0] declrom_wdata,

	// NuBus Standard Slot $9 Slave ($F900_0000..$F9FF_FFFF, clk_40 domain)
	input  wire        slot_req,
	input  wire        slot_we,
	input  wire [23:0] slot_addr,
	input  wire  [3:0] slot_be,          // [3]=D31:24 (byte +0) .. [0]=D7:0 (byte +3)
	input  wire [31:0] slot_wdata,
	output wire [31:0] slot_rdata,
	output wire        slot_ack,
	output wire        slot_berr,
	output wire        slot_nmrq,        // active-high VBL interrupt to OSS bit 0 (Slot 9)

	// HPS DDR3 Port 2: CPU VRAM read/write (clk_80 domain, 1 MB @ DDR3_VRAM_WORD_BASE)
	output wire        vcpu_req,
	output wire        vcpu_we,
	output wire [16:0] vcpu_word_addr,
	output wire  [7:0] vcpu_be,
	output wire [63:0] vcpu_wdata,
	input  wire        vcpu_ack,
	input  wire        vcpu_rvalid,
	input  wire [63:0] vcpu_rdata,

	// HPS DDR3 Port 0: Scanline burst reader (clk_80 domain)
	output wire        vscan_rd_req,
	output wire [16:0] vscan_word_addr,
	output wire  [3:0] vscan_burst_len,
	input  wire        vscan_rd_ack,
	input  wire        vscan_rd_valid,
	input  wire [63:0] vscan_rd_data,

	// MiSTer Video Output (clk_vid_100 domain)
	output wire        ce_pixel,
	output wire  [7:0] vga_r,
	output wire  [7:0] vga_g,
	output wire  [7:0] vga_b,
	output wire        vga_hs,
	output wire        vga_vs,
	output wire        vga_de,
	output wire        new_vmode
);

	// -------------------------------------------------------------------------
	// 1. Reset Synchronizers (clk_80 and clk_vid_100)
	// -------------------------------------------------------------------------
	reg rst80_meta, rst80_sync;
	always @(posedge clk_80) begin
		rst80_meta <= reset;
		rst80_sync <= rst80_meta;
	end

	reg rstvid_meta, rstvid_sync;
	always @(posedge clk_vid_100) begin
		rstvid_meta <= reset;
		rstvid_sync <= rstvid_meta;
	end

	// -------------------------------------------------------------------------
	// 2. 16 KB Declaration ROM (341-0868 v1.2, M10K, Byte Lane 3, $78)
	// -------------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [7:0] declrom [0:16383];
	reg [7:0] declrom_q;

	initial begin
`ifdef VERILATOR
		int fd;
		fd = $fopen(DECLROM_HEX, "r");
		if (fd != 0) begin
			$fclose(fd);
			$readmemh(DECLROM_HEX, declrom);
		end else begin
			fd = $fopen("../../../rtl/nubus/rom/jmfb_824_declrom.memh", "r");
			if (fd != 0) begin
				$fclose(fd);
				$readmemh("../../../rtl/nubus/rom/jmfb_824_declrom.memh", declrom);
			end else begin
				$readmemh("../../rtl/nubus/rom/jmfb_824_declrom.memh", declrom);
			end
		end
`else
`ifdef OOC_MEMH_FLAT
		$readmemh("rtl/jmfb_824_declrom.memh", declrom);
`else
		$readmemh(DECLROM_HEX, declrom);
`endif
`endif
	end

	always @(posedge clk_40) begin
		if (declrom_wr)
			declrom[declrom_addr] <= declrom_wdata;
		declrom_q <= declrom[slot_addr[15:2]];
	end

	// -------------------------------------------------------------------------
	// 3. AC/DC AC842 256x24 CLUT (3 x 256x8 dual-clock M10Ks for 24-bpp gamma)
	// -------------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [7:0] clut_r_mem [0:255];
	(* ramstyle = "M10K" *) reg [7:0] clut_g_mem [0:255];
	(* ramstyle = "M10K" *) reg [7:0] clut_b_mem [0:255];

	reg [7:0] clut_addr;
	reg [1:0] clut_phase;
	reg       clut_wr_r, clut_wr_g, clut_wr_b;
	reg [7:0] clut_wr_addr;
	reg [7:0] clut_wr_data;
	reg [7:0] clut_r_cpu_q, clut_g_cpu_q, clut_b_cpu_q;

	always @(posedge clk_40) begin
		if (clut_wr_r) clut_r_mem[clut_wr_addr] <= clut_wr_data;
		if (clut_wr_g) clut_g_mem[clut_wr_addr] <= clut_wr_data;
		if (clut_wr_b) clut_b_mem[clut_wr_addr] <= clut_wr_data;
		clut_r_cpu_q <= clut_r_mem[clut_addr];
		clut_g_cpu_q <= clut_g_mem[clut_addr];
		clut_b_cpu_q <= clut_b_mem[clut_addr];
	end

	// -------------------------------------------------------------------------
	// 4. Control ASIC Registers (clk_40 domain)
	// -------------------------------------------------------------------------
	// JMFB ($20_0000..$20_000C)
	reg [15:0] jmfb_csr;        // [15]=VRSTB [13]=PIXSEL1 [11:9]=SENSE_DRV [6]=VIDGO [4]=INTERLACE [2]=MODE24
	reg  [7:0] jmfb_lsr;
	reg [14:0] jmfb_video_base;
	reg  [9:0] jmfb_row_words;

	// Stopwatch ($20_0100..$20_013C)
	reg [15:0] sw_reg [0:14];
	reg  [2:0] swic_reg;        // [0]=SRST [1]=/ENVERTI [2]=/ENLINEI

	// AC842 ($20_0208)
	reg  [7:0] clut_pbcr;       // [6:5]=mux_sel [4:3]=depth_sel [1]=direct24 [0]=conv_en

	// Endeavor ($20_0300..$20_0308)
	reg  [7:0] end_m;
	reg  [7:0] end_n;
	reg        end_extclk;

	// Direct & Extended Apple Monitor Sense matrix (JMFBCSR[11:9])
	// Writing 1 to JMFBCSR[11:9] pulls Sense[A:C] LOW (open-drain).
	wire drv_a = jmfb_csr[11];
	wire drv_b = jmfb_csr[10];
	wire drv_c = jmfb_csr[9];
	reg  [2:0] sense_live;

	always @* begin
		case (cfg_monitor_sense)
			MON_13_640x480:   sense_live = 3'b110 & ~{drv_a, drv_b, drv_c}; // Direct 110
			MON_16_832x624:   sense_live = {~(drv_a | drv_c), ~drv_b, ~(drv_a | drv_c)}; // Ext $2D (A-C short)
			MON_21_1152x870:  sense_live = 3'b000;                          // Direct 000
			MON_15_640x870BW: sense_live = 3'b001 & ~{drv_a, drv_b, drv_c}; // Direct 001
			MON_12_512x384:   sense_live = 3'b010 & ~{drv_a, drv_b, drv_c}; // Direct 010
			MON_21_1152x870B: sense_live = 3'b011 & ~{drv_a, drv_b, drv_c}; // Direct 011
			MON_NTSC_640x480: sense_live = 3'b100 & ~{drv_a, drv_b, drv_c}; // Direct 100
			MON_PAL_768x576:  sense_live = {3{~(drv_a | drv_b | drv_c)}};   // Ext $00 (A-B-C short)
			default:          sense_live = 3'b110 & ~{drv_a, drv_b, drv_c};
		endcase
	end

	wire [15:0] jmfb_csr_rd = {jmfb_csr[15:12], sense_live, jmfb_csr[8:0]};

	// Video -> clk_40 status & VBL interrupt CDC
	reg vbl_toggle_vid;
	reg in_vfp_vid, in_vsync_vid;

	reg vbl_tog_meta, vbl_tog_sync, vbl_tog_prev;
	reg in_vfp_meta, in_vfp_sync;
	reg in_vsync_meta, in_vsync_sync;
	reg vbl_irq_pend;
	reg slot_nmrq_r;

	always @(posedge clk_40) begin
		if (reset) begin
			vbl_tog_meta  <= 1'b0;
			vbl_tog_sync  <= 1'b0;
			vbl_tog_prev  <= 1'b0;
			in_vfp_meta   <= 1'b0;
			in_vfp_sync   <= 1'b0;
			in_vsync_meta <= 1'b0;
			in_vsync_sync <= 1'b0;
			slot_nmrq_r   <= 1'b0;
		end else begin
			vbl_tog_meta  <= vbl_toggle_vid;
			vbl_tog_sync  <= vbl_tog_meta;
			vbl_tog_prev  <= vbl_tog_sync;
			in_vfp_meta   <= in_vfp_vid;
			in_vfp_sync   <= in_vfp_meta;
			in_vsync_meta <= in_vsync_vid;
			in_vsync_sync <= in_vsync_meta;
			slot_nmrq_r   <= vbl_irq_pend & ~swic_reg[1] & swic_reg[0] & jmfb_csr[15];
		end
	end

	wire vbl_edge_40 = vbl_tog_sync ^ vbl_tog_prev;
	assign slot_nmrq = slot_nmrq_r;

	// -------------------------------------------------------------------------
	// 5. NuBus Slot $9 Slave FSM (clk_40) + CPU VRAM Bridge Handshake
	// -------------------------------------------------------------------------
	localparam [2:0] SLOT_IDLE     = 3'd0;
	localparam [2:0] SLOT_ROM_RD   = 3'd1;
	localparam [2:0] SLOT_CLUT_RD  = 3'd2;
	localparam [2:0] SLOT_VRAM_REQ = 3'd3;

	reg  [2:0] slot_state;
	reg [31:0] slot_rdata_r;
	reg        slot_ack_r;

	assign slot_rdata = slot_rdata_r;
	assign slot_ack   = slot_ack_r;
	assign slot_berr  = 1'b0;

	// Synchronous 1:2 phase detector (clk_80 is 2x phase-aligned to clk_40)
	reg clk40_tog;
	reg clk40_tog_d;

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

	// Latched CPU VRAM transaction for synchronous clk_40 <-> clk_80 bridge
	reg        vcpu_req_40;
	reg        vcpu_lat_we;
	reg        vcpu_lat_mode24;
	reg [20:2] vcpu_lat_addr;
	reg  [3:0] vcpu_lat_be;
	reg [31:0] vcpu_lat_wdata;

	reg        vcpu_done_80;
	reg [31:0] vcpu_rdata_80;

	// Address decode regions within 16 MB Slot $9 space
	wire hit_vram    = (slot_addr[23:21] == 3'b000);                         // +$00_0000..+$1F_FFFF
	wire hit_ctrl    = (slot_addr[23:10] == 14'h0800);                       // +$20_0000..+$20_03FF
	wire hit_declrom = (slot_addr[23:16] == 8'hFF);                          // +$FF_0000..+$FF_FFFF

	integer sw_i;

	always @(posedge clk_40) begin
		if (reset) begin
			slot_state      <= SLOT_IDLE;
			slot_rdata_r    <= 32'h0;
			slot_ack_r      <= 1'b0;
			jmfb_csr        <= 16'h0000;
			jmfb_lsr        <= 8'h00;
			jmfb_video_base <= 15'h0000;
			jmfb_row_words  <= 10'h000;
			for (sw_i = 0; sw_i < 15; sw_i = sw_i + 1)
				sw_reg[sw_i] <= 16'h0000;
			swic_reg        <= 3'b000;
			clut_addr       <= 8'h00;
			clut_phase      <= 2'd0;
			clut_wr_r       <= 1'b0;
			clut_wr_g       <= 1'b0;
			clut_wr_b       <= 1'b0;
			clut_wr_addr    <= 8'h00;
			clut_wr_data    <= 8'h00;
			clut_pbcr       <= 8'h00;
			end_m           <= 8'h00;
			end_n           <= 8'h00;
			end_extclk      <= 1'b0;
			vbl_irq_pend    <= 1'b0;
			vcpu_req_40     <= 1'b0;
			vcpu_lat_we     <= 1'b0;
			vcpu_lat_mode24 <= 1'b0;
			vcpu_lat_addr   <= 19'h0;
			vcpu_lat_be     <= 4'h0;
			vcpu_lat_wdata  <= 32'h0;
		end else begin
			slot_ack_r <= 1'b0;
			clut_wr_r  <= 1'b0;
			clut_wr_g  <= 1'b0;
			clut_wr_b  <= 1'b0;

			if (!jmfb_csr[15]) begin
				for (sw_i = 0; sw_i < 15; sw_i = sw_i + 1)
					sw_reg[sw_i] <= 16'h0000;
				swic_reg     <= 3'b000;
				vbl_irq_pend <= 1'b0;
			end else if (!swic_reg[0]) begin
				vbl_irq_pend <= 1'b0;
			end else if (vbl_edge_40) begin
				vbl_irq_pend <= 1'b1;
			end

			case (slot_state)
				SLOT_IDLE: begin
					if (slot_req && !slot_ack_r) begin
						if (hit_vram) begin
							if (!jmfb_csr[2] && slot_addr[20]) begin
								// Linear mode above 1 MB physical VRAM
								slot_rdata_r <= 32'h0;
								slot_ack_r   <= 1'b1;
							end else if (jmfb_csr[2] && slot_we && (slot_be[2:0] == 3'b000)) begin
								// 24-bpp pad byte (+0) write ignored
								slot_ack_r <= 1'b1;
							end else begin
								vcpu_lat_we     <= slot_we;
								vcpu_lat_mode24 <= jmfb_csr[2];
								vcpu_lat_addr   <= slot_addr[20:2];
								vcpu_lat_be     <= slot_be;
								vcpu_lat_wdata  <= slot_wdata;
								vcpu_req_40     <= 1'b1;
								slot_state      <= SLOT_VRAM_REQ;
							end
						end else if (hit_declrom) begin
							if (slot_we) begin
								slot_ack_r <= 1'b1;
							end else begin
								slot_state <= SLOT_ROM_RD;
							end
						end else if (hit_ctrl) begin
							case (slot_addr[9:8])
								2'b00: begin // JMFB ($20_0000..$20_00FF)
									slot_ack_r <= 1'b1;
									if (slot_we) begin
										case (slot_addr[3:2])
											2'd0: jmfb_csr        <= slot_wdata[15:0];
											2'd1: jmfb_lsr        <= slot_wdata[7:0];
											2'd2: jmfb_video_base <= slot_wdata[14:0];
											2'd3: jmfb_row_words  <= slot_wdata[9:0];
										endcase
									end else begin
										case (slot_addr[3:2])
											2'd0: slot_rdata_r <= {16'h0, jmfb_csr_rd};
											2'd1: slot_rdata_r <= {24'h0, jmfb_lsr};
											2'd2: slot_rdata_r <= {17'h0, jmfb_video_base};
											2'd3: slot_rdata_r <= {22'h0, jmfb_row_words};
										endcase
									end
								end

								2'b01: begin // Stopwatch ($20_0100..$20_01FF)
									slot_ack_r <= 1'b1;
									if (slot_addr[7:6] == 2'b11) begin
										// SWStatusReg mirrored across +$20_01C0..+$20_01FF
										if (!slot_we)
											slot_rdata_r <= {28'h0, in_vfp_sync, in_vsync_sync, 2'b00};
									end else if (slot_addr[7:6] == 2'b00) begin
										if (slot_addr[5:2] == 4'hF) begin
											// +$20_013C SWICReg
											if (slot_we) begin
												if (jmfb_csr[15])
													swic_reg <= slot_wdata[2:0];
											end else begin
												slot_rdata_r <= {29'h0, swic_reg};
											end
										end else begin
											// +$20_0100..+$20_0138 timing regs (0..14)
											if (slot_we) begin
												if (jmfb_csr[15])
													sw_reg[slot_addr[5:2]] <= slot_wdata[15:0];
											end else begin
												slot_rdata_r <= {16'h0, sw_reg[slot_addr[5:2]]};
											end
										end
									end else if (slot_addr[7:2] == 6'h12) begin
										// +$20_0148 SWClrVInt
										if (slot_we)
											vbl_irq_pend <= 1'b0;
										else
											slot_rdata_r <= 32'h0;
									end else begin
										if (!slot_we)
											slot_rdata_r <= 32'h0;
									end
								end

								2'b10: begin // AC/DC AC842 ($20_0200..$20_02FF)
									case (slot_addr[3:2])
										2'd0: begin // +$20_0200 CLUTAddrReg
											slot_ack_r <= 1'b1;
											if (slot_we) begin
												clut_addr  <= slot_wdata[7:0];
												clut_phase <= 2'd0;
											end else begin
												slot_rdata_r <= {24'h0, clut_addr};
											end
										end
										2'd1: begin // +$20_0204 CLUTDataReg (R->G->B auto-inc)
											if (slot_we) begin
												slot_ack_r   <= 1'b1;
												clut_wr_addr <= clut_addr;
												clut_wr_data <= slot_wdata[7:0];
												case (clut_phase)
													2'd0: begin
														clut_wr_r  <= 1'b1;
														clut_phase <= 2'd1;
													end
													2'd1: begin
														clut_wr_g  <= 1'b1;
														clut_phase <= 2'd2;
													end
													default: begin
														clut_wr_b  <= 1'b1;
														clut_phase <= 2'd0;
														clut_addr  <= clut_addr + 8'd1;
													end
												endcase
											end else begin
												slot_state <= SLOT_CLUT_RD;
											end
										end
										2'd2: begin // +$20_0208 CLUTPBCR
											slot_ack_r <= 1'b1;
											if (slot_we)
												clut_pbcr <= slot_wdata[7:0];
											else
												slot_rdata_r <= {24'h0, clut_pbcr};
										end
										default: begin
											slot_ack_r <= 1'b1;
											if (!slot_we)
												slot_rdata_r <= 32'h0;
										end
									endcase
								end

								2'b11: begin // Endeavor ($20_0300..$20_030C)
									slot_ack_r <= 1'b1;
									if (slot_we) begin
										case (slot_addr[3:2])
											2'd0: end_m      <= slot_wdata[7:0];
											2'd1: end_n      <= slot_wdata[7:0];
											2'd2: end_extclk <= slot_wdata[0];
											default: ;
										endcase
									end else begin
										case (slot_addr[3:2])
											2'd0: slot_rdata_r <= {24'h0, end_m};
											2'd1: slot_rdata_r <= {24'h0, end_n};
											2'd2: slot_rdata_r <= {31'h0, end_extclk};
											default: slot_rdata_r <= 32'h0;
										endcase
									end
								end
							endcase
						end else begin
							// Unmapped offset in Slot $9
							slot_rdata_r <= 32'h0;
							slot_ack_r   <= 1'b1;
						end
					end
				end

				SLOT_ROM_RD: begin
					slot_rdata_r <= {24'h0, declrom_q};
					slot_ack_r   <= 1'b1;
					slot_state   <= SLOT_IDLE;
				end

				SLOT_CLUT_RD: begin
					case (clut_phase)
						2'd0: begin
							slot_rdata_r <= {24'h0, clut_r_cpu_q};
							clut_phase   <= 2'd1;
						end
						2'd1: begin
							slot_rdata_r <= {24'h0, clut_g_cpu_q};
							clut_phase   <= 2'd2;
						end
						default: begin
							slot_rdata_r <= {24'h0, clut_b_cpu_q};
							clut_phase   <= 2'd0;
							clut_addr    <= clut_addr + 8'd1;
						end
					endcase
					slot_ack_r <= 1'b1;
					slot_state <= SLOT_IDLE;
				end

				SLOT_VRAM_REQ: begin
					if (vcpu_done_80) begin
						slot_rdata_r <= vcpu_rdata_80;
						slot_ack_r   <= 1'b1;
						vcpu_req_40  <= 1'b0;
						slot_state   <= SLOT_IDLE;
					end
				end

				default: slot_state <= SLOT_IDLE;
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// 6. CPU VRAM Bridge FSM (clk_80): Linear & 24-bpp Chunky-Planar (US 5,162,788)
	// -------------------------------------------------------------------------
	function automatic [7:0] pick_byte64(input [63:0] w, input [2:0] idx);
		case (idx)
			3'd0: pick_byte64 = w[63:56];
			3'd1: pick_byte64 = w[55:48];
			3'd2: pick_byte64 = w[47:40];
			3'd3: pick_byte64 = w[39:32];
			3'd4: pick_byte64 = w[31:24];
			3'd5: pick_byte64 = w[23:16];
			3'd6: pick_byte64 = w[15:8];
			3'd7: pick_byte64 = w[7:0];
		endcase
	endfunction

	function automatic [3:0] lane_mask4(input [1:0] lane);
		case (lane)
			2'd0: lane_mask4 = 4'b1000;
			2'd1: lane_mask4 = 4'b0100;
			2'd2: lane_mask4 = 4'b0010;
			2'd3: lane_mask4 = 4'b0001;
		endcase
	endfunction

	wire vcpu_start_80 = vcpu_req_40 && !vcpu_done_80 && ph_negedge40;

	// Precompute 24-bpp chunky-planar 64-bit word addresses (phys_base = 12 * k)
	wire [16:0] cp_k          = vcpu_lat_addr[20:4];
	wire  [1:0] cp_lane       = vcpu_lat_addr[3:2];
	wire [20:0] cp_phys_base  = {1'b0, cp_k, 3'b000} + {2'b00, cp_k, 2'b00};
	wire [17:0] cp_w0_addr    = cp_phys_base[20:3];
	wire [17:0] cp_w1_addr    = cp_w0_addr + 18'd1;
	wire  [3:0] cp_lmask      = lane_mask4(cp_lane);
	wire  [7:0] cp_r_byte     = vcpu_lat_wdata[23:16];
	wire  [7:0] cp_g_byte     = vcpu_lat_wdata[15:8];
	wire  [7:0] cp_b_byte     = vcpu_lat_wdata[7:0];

	wire  [7:0] cp_w0_be = cp_k[0] ?
		{4'b0000, (vcpu_lat_be[2] ? cp_lmask : 4'b0000)} :
		{(vcpu_lat_be[2] ? cp_lmask : 4'b0000), (vcpu_lat_be[1] ? cp_lmask : 4'b0000)};
	wire  [7:0] cp_w1_be = cp_k[0] ?
		{(vcpu_lat_be[1] ? cp_lmask : 4'b0000), (vcpu_lat_be[0] ? cp_lmask : 4'b0000)} :
		{(vcpu_lat_be[0] ? cp_lmask : 4'b0000), 4'b0000};

	wire [63:0] cp_w0_wdata = cp_k[0] ?
		{32'h0, {4{cp_r_byte}}} :
		{{4{cp_r_byte}}, {4{cp_g_byte}}};
	wire [63:0] cp_w1_wdata = cp_k[0] ?
		{{4{cp_g_byte}}, {4{cp_b_byte}}} :
		{{4{cp_b_byte}}, 32'h0};

	localparam [2:0] VCPU_IDLE   = 3'd0;
	localparam [2:0] VCPU_REQ0   = 3'd1;
	localparam [2:0] VCPU_WAIT0  = 3'd2;
	localparam [2:0] VCPU_REQ1   = 3'd3;
	localparam [2:0] VCPU_WAIT1  = 3'd4;
	localparam [2:0] VCPU_FINISH = 3'd5;

	reg  [2:0] vcpu_state;
	reg        vcpu_req_r;
	reg        vcpu_we_r;
	reg [16:0] vcpu_word_addr_r;
	reg  [7:0] vcpu_be_r;
	reg [63:0] vcpu_wdata_r;
	reg [63:0] vcpu_d0;
	reg [63:0] vcpu_d1;
	reg        vcpu_need_w1;

	assign vcpu_req       = vcpu_req_r;
	assign vcpu_we        = vcpu_we_r;
	assign vcpu_word_addr = vcpu_word_addr_r;
	assign vcpu_be        = vcpu_be_r;
	assign vcpu_wdata     = vcpu_wdata_r;

	wire cp_w0_valid = !cp_w0_addr[17] && (!vcpu_lat_we || (cp_w0_be != 8'h00));
	wire cp_w1_valid = !cp_w1_addr[17] && (!vcpu_lat_we || (cp_w1_be != 8'h00));

	always @(posedge clk_80) begin
		if (rst80_sync) begin
			vcpu_state       <= VCPU_IDLE;
			vcpu_req_r       <= 1'b0;
			vcpu_we_r        <= 1'b0;
			vcpu_word_addr_r <= 17'h0;
			vcpu_be_r        <= 8'h0;
			vcpu_wdata_r     <= 64'h0;
			vcpu_d0          <= 64'h0;
			vcpu_d1          <= 64'h0;
			vcpu_need_w1     <= 1'b0;
			vcpu_rdata_80    <= 32'h0;
			vcpu_done_80     <= 1'b0;
		end else begin
			if (ph_negedge40 && !vcpu_req_40)
				vcpu_done_80 <= 1'b0;

			case (vcpu_state)
				VCPU_IDLE: begin
					if (vcpu_start_80) begin
						vcpu_d0 <= 64'h0;
						vcpu_d1 <= 64'h0;
						if (!vcpu_lat_mode24) begin
							// Linear 1/2/4/8-bpp mode (single 64-bit word)
							vcpu_req_r       <= 1'b1;
							vcpu_we_r        <= vcpu_lat_we;
							vcpu_word_addr_r <= vcpu_lat_addr[19:3];
							vcpu_be_r        <= vcpu_lat_addr[2] ? {4'b0000, vcpu_lat_be} : {vcpu_lat_be, 4'b0000};
							vcpu_wdata_r     <= {vcpu_lat_wdata, vcpu_lat_wdata};
							vcpu_need_w1     <= 1'b0;
							vcpu_state       <= VCPU_REQ0;
						end else begin
							// 24-bpp Chunky-Planar mode (1 or 2 64-bit words)
							if (cp_w0_valid) begin
								vcpu_req_r       <= 1'b1;
								vcpu_we_r        <= vcpu_lat_we;
								vcpu_word_addr_r <= cp_w0_addr[16:0];
								vcpu_be_r        <= vcpu_lat_we ? cp_w0_be : 8'hFF;
								vcpu_wdata_r     <= cp_w0_wdata;
								vcpu_need_w1     <= cp_w1_valid;
								vcpu_state       <= VCPU_REQ0;
							end else if (cp_w1_valid) begin
								vcpu_req_r       <= 1'b1;
								vcpu_we_r        <= vcpu_lat_we;
								vcpu_word_addr_r <= cp_w1_addr[16:0];
								vcpu_be_r        <= vcpu_lat_we ? cp_w1_be : 8'hFF;
								vcpu_wdata_r     <= cp_w1_wdata;
								vcpu_need_w1     <= 1'b0;
								vcpu_state       <= VCPU_REQ1;
							end else begin
								vcpu_state <= VCPU_FINISH;
							end
						end
					end
				end

				VCPU_REQ0: begin
					if (vcpu_ack) begin
						vcpu_req_r <= 1'b0;
						if (vcpu_we_r) begin
							if (vcpu_need_w1) begin
								vcpu_req_r       <= 1'b1;
								vcpu_word_addr_r <= cp_w1_addr[16:0];
								vcpu_be_r        <= cp_w1_be;
								vcpu_wdata_r     <= cp_w1_wdata;
								vcpu_state       <= VCPU_REQ1;
							end else begin
								vcpu_state <= VCPU_FINISH;
							end
						end else if (vcpu_rvalid) begin
							vcpu_d0 <= vcpu_rdata;
							if (vcpu_need_w1) begin
								vcpu_req_r       <= 1'b1;
								vcpu_word_addr_r <= cp_w1_addr[16:0];
								vcpu_be_r        <= 8'hFF;
								vcpu_wdata_r     <= 64'h0;
								vcpu_state       <= VCPU_REQ1;
							end else begin
								vcpu_state <= VCPU_FINISH;
							end
						end else begin
							vcpu_state <= VCPU_WAIT0;
						end
					end
				end

				VCPU_WAIT0: begin
					if (vcpu_rvalid) begin
						vcpu_d0 <= vcpu_rdata;
						if (vcpu_need_w1) begin
							vcpu_req_r       <= 1'b1;
							vcpu_word_addr_r <= cp_w1_addr[16:0];
							vcpu_be_r        <= 8'hFF;
							vcpu_wdata_r     <= 64'h0;
							vcpu_state       <= VCPU_REQ1;
						end else begin
							vcpu_state <= VCPU_FINISH;
						end
					end
				end

				VCPU_REQ1: begin
					if (vcpu_ack) begin
						vcpu_req_r <= 1'b0;
						if (vcpu_we_r) begin
							vcpu_state <= VCPU_FINISH;
						end else if (vcpu_rvalid) begin
							vcpu_d1    <= vcpu_rdata;
							vcpu_state <= VCPU_FINISH;
						end else begin
							vcpu_state <= VCPU_WAIT1;
						end
					end
				end

				VCPU_WAIT1: begin
					if (vcpu_rvalid) begin
						vcpu_d1    <= vcpu_rdata;
						vcpu_state <= VCPU_FINISH;
					end
				end

				VCPU_FINISH: begin
					if (ph_negedge40) begin
						if (!vcpu_lat_we) begin
							if (!vcpu_lat_mode24) begin
								vcpu_rdata_80 <= vcpu_lat_addr[2] ? vcpu_d0[31:0] : vcpu_d0[63:32];
							end else begin
								// D31:24 pad byte always returns 8'h00 (US 5,162,788 mux 90)
								if (!cp_k[0]) begin
									vcpu_rdata_80 <= {
										8'h00,
										pick_byte64(vcpu_d0, {1'b0, cp_lane}),
										pick_byte64(vcpu_d0, {1'b1, cp_lane}),
										pick_byte64(vcpu_d1, {1'b0, cp_lane})
									};
								end else begin
									vcpu_rdata_80 <= {
										8'h00,
										pick_byte64(vcpu_d0, {1'b1, cp_lane}),
										pick_byte64(vcpu_d1, {1'b0, cp_lane}),
										pick_byte64(vcpu_d1, {1'b1, cp_lane})
									};
								end
							end
						end
						vcpu_done_80 <= 1'b1;
						vcpu_state   <= VCPU_IDLE;
					end
				end

				default: vcpu_state <= VCPU_IDLE;
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// 7. Dual-Clock Ping-Pong M10K Scanline Buffer (2 x 512 x 64-bit = 8 KB)
	// -------------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [63:0] linebuf [0:1023];

	reg        lb_wr_en;
	reg  [9:0] lb_wr_addr;
	reg [63:0] lb_wr_data;

	always @(posedge clk_80) begin
		if (lb_wr_en)
			linebuf[lb_wr_addr] <= lb_wr_data;
	end

	// -------------------------------------------------------------------------
	// 8. Scanline Burst Prefetcher (clk_80 -> DDR3 Port 0 vscan_*)
	// -------------------------------------------------------------------------
	// Synchronize video prefetch trigger and JMFB scan parameters into clk_80
	reg        prefetch_tog_vid;
	reg [10:0] prefetch_y_vid;

	reg        pf_tog_meta, pf_tog_sync, pf_tog_prev;
	reg [14:0] vbase_meta80, vbase_80;
	reg  [9:0] rwords_meta80, rwords_80;
	reg        mode24_meta80, mode24_80;

	always @(posedge clk_80) begin
		if (rst80_sync) begin
			pf_tog_meta   <= 1'b0;
			pf_tog_sync   <= 1'b0;
			pf_tog_prev   <= 1'b0;
			vbase_meta80  <= 15'h0;
			vbase_80      <= 15'h0;
			rwords_meta80 <= 10'h0;
			rwords_80     <= 10'h0;
			mode24_meta80 <= 1'b0;
			mode24_80     <= 1'b0;
		end else begin
			pf_tog_meta   <= prefetch_tog_vid;
			pf_tog_sync   <= pf_tog_meta;
			pf_tog_prev   <= pf_tog_sync;
			vbase_meta80  <= jmfb_video_base;
			vbase_80      <= vbase_meta80;
			rwords_meta80 <= jmfb_row_words;
			rwords_80     <= rwords_meta80;
			mode24_meta80 <= jmfb_csr[2];
			mode24_80     <= mode24_meta80;
		end
	end

	reg [10:0] pf_y_meta80, pf_y_80;
	reg [20:0] pf_prod_80;

	always @(posedge clk_80) begin
		if (rst80_sync) begin
			pf_y_meta80 <= 11'd0;
			pf_y_80     <= 11'd0;
			pf_prod_80  <= 21'd0;
		end else begin
			pf_y_meta80 <= prefetch_y_vid;
			pf_y_80     <= pf_y_meta80;
			pf_prod_80  <= pf_y_80 * rwords_80;
		end
	end

	wire pf_start_80 = pf_tog_sync ^ pf_tog_prev;

	localparam [1:0] VSCAN_IDLE = 2'd0;
	localparam [1:0] VSCAN_REQ  = 2'd1;
	localparam [1:0] VSCAN_DATA = 2'd2;
	localparam [1:0] VSCAN_PREP = 2'd3;

	reg  [1:0] vscan_state;
	reg        vscan_rd_req_r;
	reg [16:0] vscan_word_addr_r;
	reg  [3:0] vscan_burst_len_r;
	reg        vscan_bank;
	reg  [8:0] vscan_wr_idx;
	reg  [9:0] vscan_words_rem;
	reg  [3:0] vscan_beats_rem;
	reg        pf_prep_d1;

	assign vscan_rd_req    = vscan_rd_req_r;
	assign vscan_word_addr = vscan_word_addr_r;
	assign vscan_burst_len = vscan_burst_len_r;

	wire [20:0] pf_stride_lin  = {pf_prod_80[18:0], 2'b00};
	wire [20:0] pf_stride_24   = {pf_prod_80[17:0], 3'b000};
	wire [20:0] pf_byte_addr   = mode24_80 ?
		({vbase_80, 6'b000000} + pf_stride_24) :
		({1'b0, vbase_80, 5'b00000} + pf_stride_lin);
	wire [10:0] pf_words_lin   = ({1'b0, rwords_80} + {10'd0, pf_byte_addr[2]} + 11'd1) >> 1;
	wire [10:0] pf_words_raw   = mode24_80 ? {1'b0, rwords_80} : pf_words_lin;
	wire  [9:0] pf_words_clamp = (pf_words_raw > 11'd512) ? 10'd512 : pf_words_raw[9:0];

	always @(posedge clk_80) begin
		if (rst80_sync) begin
			vscan_state       <= VSCAN_IDLE;
			vscan_rd_req_r    <= 1'b0;
			vscan_word_addr_r <= 17'h0;
			vscan_burst_len_r <= 4'd8;
			vscan_bank        <= 1'b0;
			vscan_wr_idx      <= 9'd0;
			vscan_words_rem   <= 10'd0;
			vscan_beats_rem   <= 4'd0;
			pf_prep_d1        <= 1'b0;
			lb_wr_en          <= 1'b0;
			lb_wr_addr        <= 10'd0;
			lb_wr_data        <= 64'h0;
		end else begin
			lb_wr_en <= 1'b0;

			case (vscan_state)
				VSCAN_IDLE: begin
					if (pf_start_80) begin
						pf_prep_d1  <= 1'b0;
						vscan_state <= VSCAN_PREP;
					end
				end

				VSCAN_PREP: begin
					if (!pf_prep_d1) begin
						pf_prep_d1 <= 1'b1;
					end else if (pf_words_clamp != 10'd0) begin
						vscan_bank        <= pf_y_80[0];
						vscan_wr_idx      <= 9'd0;
						vscan_word_addr_r <= pf_byte_addr[19:3];
						vscan_words_rem   <= pf_words_clamp;
						vscan_burst_len_r <= (pf_words_clamp >= 10'd8) ? 4'd8 : pf_words_clamp[3:0];
						vscan_rd_req_r    <= 1'b1;
						vscan_state       <= VSCAN_REQ;
					end else begin
						vscan_state <= VSCAN_IDLE;
					end
				end

				VSCAN_REQ: begin
					if (vscan_rd_ack) begin
						vscan_rd_req_r <= 1'b0;
						if (vscan_rd_valid) begin
							lb_wr_en     <= 1'b1;
							lb_wr_addr   <= {vscan_bank, vscan_wr_idx};
							lb_wr_data   <= vscan_rd_data;
							vscan_wr_idx <= vscan_wr_idx + 9'd1;
							if (vscan_burst_len_r == 4'd1) begin
								if (vscan_words_rem <= {6'd0, vscan_burst_len_r}) begin
									vscan_state <= VSCAN_IDLE;
								end else begin
									vscan_words_rem   <= vscan_words_rem - {6'd0, vscan_burst_len_r};
									vscan_word_addr_r <= vscan_word_addr_r + {13'd0, vscan_burst_len_r};
									vscan_burst_len_r <= ((vscan_words_rem - {6'd0, vscan_burst_len_r}) >= 10'd8) ?
										4'd8 : (vscan_words_rem[3:0] - vscan_burst_len_r);
									vscan_rd_req_r    <= 1'b1;
									vscan_state       <= VSCAN_REQ;
								end
							end else begin
								vscan_beats_rem <= vscan_burst_len_r - 4'd1;
								vscan_state     <= VSCAN_DATA;
							end
						end else begin
							vscan_beats_rem <= vscan_burst_len_r;
							vscan_state     <= VSCAN_DATA;
						end
					end
				end

				VSCAN_DATA: begin
					if (vscan_rd_valid) begin
						lb_wr_en     <= 1'b1;
						lb_wr_addr   <= {vscan_bank, vscan_wr_idx};
						lb_wr_data   <= vscan_rd_data;
						vscan_wr_idx <= vscan_wr_idx + 9'd1;
						if (vscan_beats_rem == 4'd1) begin
							if (vscan_words_rem <= {6'd0, vscan_burst_len_r}) begin
								vscan_state <= VSCAN_IDLE;
							end else begin
								vscan_words_rem   <= vscan_words_rem - {6'd0, vscan_burst_len_r};
								vscan_word_addr_r <= vscan_word_addr_r + {13'd0, vscan_burst_len_r};
								vscan_burst_len_r <= ((vscan_words_rem - {6'd0, vscan_burst_len_r}) >= 10'd8) ?
									4'd8 : (vscan_words_rem[3:0] - vscan_burst_len_r);
								vscan_rd_req_r    <= 1'b1;
								vscan_state       <= VSCAN_REQ;
							end
						end else begin
							vscan_beats_rem <= vscan_beats_rem - 4'd1;
						end
					end
				end

				default: vscan_state <= VSCAN_IDLE;
			endcase
		end
	end

	// -------------------------------------------------------------------------
	// 9. Dynamic Multi-Resolution Scanout Engine (clk_vid_100 domain)
	// -------------------------------------------------------------------------
	// 2-FF *_meta synchronizers for clk_40 control registers -> clk_vid_100
	reg  [3:0] csr_meta_v, csr_v;   // {VRSTB, VIDGO, INTERLACE, MODE24}
	reg        swic_meta_v, swic_v; // SRST
	reg  [4:0] pbcr_meta_v, pbcr_v; // {mux_sel[1:0], depth_sel[1:0], conv_en}
	reg  [7:0] end_m_meta_v, end_m_v;
	reg  [7:0] end_n_meta_v, end_n_v;
	reg        extclk_meta_v, extclk_v;
	reg  [2:0] sense_meta_v, sense_v;
	reg        rwords0_meta_v, rwords0_v;
	reg [15:0] hal_meta_v, hal_v;
	reg [15:0] hfp_meta_v, hfp_v;
	reg [15:0] hsp_meta_v, hsp_v;
	reg [15:0] hbp_meta_v, hbp_v;
	reg [15:0] val_meta_v, val_v;
	reg [15:0] vbp_meta_v, vbp_v;
	reg [15:0] vsp_meta_v, vsp_v;
	reg [15:0] vfp_meta_v, vfp_v;

	always @(posedge clk_vid_100) begin
		if (rstvid_sync) begin
			csr_meta_v     <= 4'h0;  csr_v     <= 4'h0;
			swic_meta_v    <= 1'b0;  swic_v    <= 1'b0;
			pbcr_meta_v    <= 5'h0;  pbcr_v    <= 5'h0;
			end_m_meta_v   <= 8'h0;  end_m_v   <= 8'h0;
			end_n_meta_v   <= 8'h0;  end_n_v   <= 8'h0;
			extclk_meta_v  <= 1'b0;  extclk_v  <= 1'b0;
			sense_meta_v   <= 3'h0;  sense_v   <= 3'h0;
			rwords0_meta_v <= 1'b0;  rwords0_v <= 1'b0;
			hal_meta_v     <= 16'h0; hal_v     <= 16'h0;
			hfp_meta_v     <= 16'h0; hfp_v     <= 16'h0;
			hsp_meta_v     <= 16'h0; hsp_v     <= 16'h0;
			hbp_meta_v     <= 16'h0; hbp_v     <= 16'h0;
			val_meta_v     <= 16'h0; val_v     <= 16'h0;
			vbp_meta_v     <= 16'h0; vbp_v     <= 16'h0;
			vsp_meta_v     <= 16'h0; vsp_v     <= 16'h0;
			vfp_meta_v     <= 16'h0; vfp_v     <= 16'h0;
		end else begin
			csr_meta_v     <= {jmfb_csr[15], jmfb_csr[6], jmfb_csr[4], jmfb_csr[2]};
			csr_v          <= csr_meta_v;
			swic_meta_v    <= swic_reg[0];
			swic_v         <= swic_meta_v;
			pbcr_meta_v    <= {clut_pbcr[6:3], clut_pbcr[0]};
			pbcr_v         <= pbcr_meta_v;
			end_m_meta_v   <= end_m;             end_m_v   <= end_m_meta_v;
			end_n_meta_v   <= end_n;             end_n_v   <= end_n_meta_v;
			extclk_meta_v  <= end_extclk;        extclk_v  <= extclk_meta_v;
			sense_meta_v   <= cfg_monitor_sense; sense_v   <= sense_meta_v;
			rwords0_meta_v <= jmfb_row_words[0]; rwords0_v <= rwords0_meta_v;
			hal_meta_v     <= sw_reg[3];         hal_v     <= hal_meta_v;
			hfp_meta_v     <= sw_reg[4];         hfp_v     <= hfp_meta_v;
			hsp_meta_v     <= sw_reg[5];         hsp_v     <= hsp_meta_v;
			hbp_meta_v     <= sw_reg[6];         hbp_v     <= hbp_meta_v;
			val_meta_v     <= sw_reg[9];         val_v     <= val_meta_v;
			vbp_meta_v     <= sw_reg[10];        vbp_v     <= vbp_meta_v;
			vsp_meta_v     <= sw_reg[11];        vsp_v     <= vsp_meta_v;
			vfp_meta_v     <= sw_reg[12];        vfp_v     <= vfp_meta_v;
		end
	end

	// Compute active Stopwatch timing (progressive; interlaced scanned full-frame progressively)
	wire [1:0] mux_sh = pbcr_v[0] ? 2'd0 : pbcr_v[4:3];

	wire [15:0] sw_h_act_full = (hal_v + 16'd2) << mux_sh;
	wire [15:0] sw_hfp_full   = (hfp_v + 16'd2) << mux_sh;
	wire [15:0] sw_hsp_full   = (hsp_v + 16'd2) << mux_sh;
	wire [15:0] sw_hbp_full   = (hbp_v + 16'd2) << mux_sh;

	wire [15:0] sw_v_act_full = csr_v[1] ? ((val_v + 16'd1) & 16'hFFFE) : (val_v >> 1);
	wire [15:0] sw_vbp_full   = vbp_v >> 1;
	wire [15:0] sw_vsp_full   = (vsp_v + 16'd1) >> 1;
	wire [15:0] sw_vfp_full   = (vfp_v + 16'd1) >> 1;

	// Stage A: register shifted Stopwatch limits before cascading adders (100 MHz STA)
	reg [15:0] sw_h_act_q, sw_hfp_q, sw_hsp_q, sw_hbp_q;
	reg [15:0] sw_v_act_q, sw_vfp_q, sw_vsp_q, sw_vbp_q;
	reg        csr3_q, csr2_q, swic_q;

	always @(posedge clk_vid_100) begin
		if (rstvid_sync) begin
			sw_h_act_q <= 16'd640; sw_hfp_q <= 16'd16; sw_hsp_q <= 16'd96; sw_hbp_q <= 16'd48;
			sw_v_act_q <= 16'd480; sw_vfp_q <= 16'd10; sw_vsp_q <= 16'd2;  sw_vbp_q <= 16'd33;
			csr3_q     <= 1'b0;    csr2_q   <= 1'b0;   swic_q   <= 1'b0;
		end else begin
			sw_h_act_q <= sw_h_act_full;
			sw_hfp_q   <= sw_hfp_full;
			sw_hsp_q   <= sw_hsp_full;
			sw_hbp_q   <= sw_hbp_full;
			sw_v_act_q <= sw_v_act_full;
			sw_vfp_q   <= sw_vfp_full;
			sw_vsp_q   <= sw_vsp_full;
			sw_vbp_q   <= sw_vbp_full;
			csr3_q     <= csr_v[3];
			csr2_q     <= csr_v[2];
			swic_q     <= swic_v;
		end
	end

	wire timing_valid_c = csr3_q & swic_q &
		(sw_h_act_q >= 16'd64) & (sw_h_act_q <= 16'd2048) &
		(sw_v_act_q >= 16'd64) & (sw_v_act_q <= 16'd1536);
	wire vid_active_c   = timing_valid_c & csr2_q;

	wire [11:0] eff_h_act_c = timing_valid_c ? sw_h_act_q[11:0] : 12'd640;
	wire [11:0] eff_hfp_c   = timing_valid_c ? ((sw_hfp_q[11:0] != 12'd0) ? sw_hfp_q[11:0] : 12'd16) : 12'd16;
	wire [11:0] eff_hsp_c   = timing_valid_c ? ((sw_hsp_q[11:0] != 12'd0) ? sw_hsp_q[11:0] : 12'd64) : 12'd96;
	wire [11:0] eff_hbp_c   = timing_valid_c ? ((sw_hbp_q[11:0] >= 12'd8) ? sw_hbp_q[11:0] : 12'd16) : 12'd48;

	wire [10:0] eff_v_act_c = timing_valid_c ? sw_v_act_q[10:0] : 11'd480;
	wire [10:0] eff_vfp_c   = timing_valid_c ? ((sw_vfp_q[10:0] != 11'd0) ? sw_vfp_q[10:0] : 11'd2) : 11'd10;
	wire [10:0] eff_vsp_c   = timing_valid_c ? ((sw_vsp_q[10:0] != 11'd0) ? sw_vsp_q[10:0] : 11'd3) : 11'd2;
	wire [10:0] eff_vbp_c   = timing_valid_c ? ((sw_vbp_q[10:0] != 11'd0) ? sw_vbp_q[10:0] : 11'd8) : 11'd33;

	// Endeavor fractional Bresenham pixel clock enable (clk_vid_100 = 100.000 MHz)
	// f_dot = 80.0 MHz * M / N -> ratio = (4 * M) / (5 * N)
	wire [11:0] bres_num_end = {2'b00, end_m_v, 2'b00};
	wire [11:0] bres_den_end = {2'b00, end_n_v, 2'b00} + {4'b0000, end_n_v};
	wire        use_ext_14m  = extclk_v || (end_m_v == 8'd0) || (end_n_v == 8'd0);
	wire [11:0] bres_num_c   = !timing_valid_c ? 12'd1 : (use_ext_14m ? 12'd59  : bres_num_end);
	wire [11:0] bres_den_c   = !timing_valid_c ? 12'd4 : (use_ext_14m ? 12'd400 : bres_den_end);

	// 3-stage mode-timing pipeline on 100 MHz clk_vid_100 (mux -> pairwise add -> final total)
	reg        timing_valid_m, timing_valid_p, timing_valid;
	reg        vid_active_m,   vid_active_p,   vid_active;
	reg [11:0] eff_h_act_m, eff_hfp_m, eff_hsp_m, eff_hbp_m;
	reg [10:0] eff_v_act_m, eff_vfp_m, eff_vsp_m, eff_vbp_m;
	reg [11:0] bres_num_m,  bres_den_m;

	reg [11:0] eff_h_act_p, eff_h_hs0_p, eff_hsp_p, eff_h_back_m3_p, eff_h_back_m2_p, eff_h_back_m1_p;
	reg [10:0] eff_v_act_p, eff_v_vs0_p, eff_vsp_p, eff_v_back_m1_p;
	reg [11:0] bres_num_p,  bres_den_p;

	reg [11:0] eff_h_act, eff_h_hs0, eff_h_hs1, eff_h_tot_m3, eff_h_tot_m2, eff_h_tot_m1;
	reg [10:0] eff_v_act, eff_v_act_m1, eff_v_vs0, eff_v_vs1, eff_v_tot_m1;
	reg [11:0] bres_num, bres_den;

	initial begin
		timing_valid = 1'b0;
		vid_active   = 1'b0;
		eff_h_act    = 12'd640;
		eff_h_hs0    = 12'd656;
		eff_h_hs1    = 12'd752;
		eff_h_tot_m3 = 12'd797;
		eff_h_tot_m2 = 12'd798;
		eff_h_tot_m1 = 12'd799;
		eff_v_act    = 11'd480;
		eff_v_act_m1 = 11'd479;
		eff_v_vs0    = 11'd490;
		eff_v_vs1    = 11'd492;
		eff_v_tot_m1 = 11'd524;
		bres_num     = 12'd1;
		bres_den     = 12'd4;
	end

	always @(posedge clk_vid_100) begin
		if (rstvid_sync) begin
			timing_valid_m  <= 1'b0;
			vid_active_m    <= 1'b0;
			eff_h_act_m     <= 12'd640;
			eff_hfp_m       <= 12'd16;
			eff_hsp_m       <= 12'd96;
			eff_hbp_m       <= 12'd48;
			eff_v_act_m     <= 11'd480;
			eff_vfp_m       <= 11'd10;
			eff_vsp_m       <= 11'd2;
			eff_vbp_m       <= 11'd33;
			bres_num_m      <= 12'd1;
			bres_den_m      <= 12'd4;

			timing_valid_p  <= 1'b0;
			vid_active_p    <= 1'b0;
			eff_h_act_p     <= 12'd640;
			eff_h_hs0_p     <= 12'd656;
			eff_hsp_p       <= 12'd96;
			eff_h_back_m3_p <= 12'd141;
			eff_h_back_m2_p <= 12'd142;
			eff_h_back_m1_p <= 12'd143;
			eff_v_act_p     <= 11'd480;
			eff_v_vs0_p     <= 11'd490;
			eff_vsp_p       <= 11'd2;
			eff_v_back_m1_p <= 11'd34;
			bres_num_p      <= 12'd1;
			bres_den_p      <= 12'd4;

			timing_valid    <= 1'b0;
			vid_active      <= 1'b0;
			eff_h_act       <= 12'd640;
			eff_h_hs0       <= 12'd656;
			eff_h_hs1       <= 12'd752;
			eff_h_tot_m3    <= 12'd797;
			eff_h_tot_m2    <= 12'd798;
			eff_h_tot_m1    <= 12'd799;
			eff_v_act       <= 11'd480;
			eff_v_act_m1    <= 11'd479;
			eff_v_vs0       <= 11'd490;
			eff_v_vs1       <= 11'd492;
			eff_v_tot_m1    <= 11'd524;
			bres_num        <= 12'd1;
			bres_den        <= 12'd4;
		end else begin
			timing_valid_m  <= timing_valid_c;
			vid_active_m    <= vid_active_c;
			eff_h_act_m     <= eff_h_act_c;
			eff_hfp_m       <= eff_hfp_c;
			eff_hsp_m       <= eff_hsp_c;
			eff_hbp_m       <= eff_hbp_c;
			eff_v_act_m     <= eff_v_act_c;
			eff_vfp_m       <= eff_vfp_c;
			eff_vsp_m       <= eff_vsp_c;
			eff_vbp_m       <= eff_vbp_c;
			bres_num_m      <= bres_num_c;
			bres_den_m      <= bres_den_c;

			timing_valid_p  <= timing_valid_m;
			vid_active_p    <= vid_active_m;
			eff_h_act_p     <= eff_h_act_m;
			eff_h_hs0_p     <= eff_h_act_m + eff_hfp_m;
			eff_hsp_p       <= eff_hsp_m;
			eff_h_back_m3_p <= eff_hsp_m + eff_hbp_m - 12'd3;
			eff_h_back_m2_p <= eff_hsp_m + eff_hbp_m - 12'd2;
			eff_h_back_m1_p <= eff_hsp_m + eff_hbp_m - 12'd1;
			eff_v_act_p     <= eff_v_act_m;
			eff_v_vs0_p     <= eff_v_act_m + eff_vfp_m;
			eff_vsp_p       <= eff_vsp_m;
			eff_v_back_m1_p <= eff_vsp_m + eff_vbp_m - 11'd1;
			bres_num_p      <= bres_num_m;
			bres_den_p      <= bres_den_m;

			timing_valid    <= timing_valid_p;
			vid_active      <= vid_active_p;
			eff_h_act       <= eff_h_act_p;
			eff_h_hs0       <= eff_h_hs0_p;
			eff_h_hs1       <= eff_h_hs0_p + eff_hsp_p;
			eff_h_tot_m3    <= eff_h_hs0_p + eff_h_back_m3_p;
			eff_h_tot_m2    <= eff_h_hs0_p + eff_h_back_m2_p;
			eff_h_tot_m1    <= eff_h_hs0_p + eff_h_back_m1_p;
			eff_v_act       <= eff_v_act_p;
			eff_v_act_m1    <= eff_v_act_p - 11'd1;
			eff_v_vs0       <= eff_v_vs0_p;
			eff_v_vs1       <= eff_v_vs0_p + eff_vsp_p;
			eff_v_tot_m1    <= eff_v_vs0_p + eff_v_back_m1_p;
			bres_num        <= bres_num_p;
			bres_den        <= bres_den_p;
		end
	end

	reg [11:0] pix_acc;
	reg        ce_pixel_r;
	initial begin
		pix_acc    = 12'd0;
		ce_pixel_r = 1'b0;
	end
	assign ce_pixel = ce_pixel_r;

	always @(posedge clk_vid_100) begin
		if ((bres_num >= bres_den) || (pix_acc >= bres_den)) begin
			pix_acc    <= 12'd0;
			ce_pixel_r <= 1'b1;
		end else if (pix_acc + bres_num >= bres_den) begin
			pix_acc    <= pix_acc + bres_num - bres_den;
			ce_pixel_r <= 1'b1;
		end else begin
			pix_acc    <= pix_acc + bres_num;
			ce_pixel_r <= 1'b0;
		end
	end

	// Raster counters & mode change detector (free-run 640x480@60Hz black sync during reset/power-off)
	reg [11:0] h_cnt;
	reg [10:0] v_cnt;
	reg [11:0] prev_h_act;
	reg [10:0] prev_v_act;
	reg [11:0] prev_h_tot;
	reg [10:0] prev_v_tot;
	reg [11:0] prev_bres_num;
	reg        prev_tvalid;
	reg        new_vmode_r;

	initial begin
		h_cnt         = 12'd0;
		v_cnt         = 11'd0;
		prev_h_act    = 12'd640;
		prev_v_act    = 11'd480;
		prev_h_tot    = 12'd799;
		prev_v_tot    = 11'd524;
		prev_bres_num = 12'd1;
		prev_tvalid   = 1'b0;
		new_vmode_r   = 1'b0;
	end

	assign new_vmode = new_vmode_r;

	wire mode24_v   = csr_v[0];
	wire [1:0] depth_v = pbcr_v[2:1];
	wire mono_mode_v = (sense_v == MON_15_640x870BW) || (sense_v == MON_21_1152x870B);

	// Line buffer read address (shared for Linear and 24-bpp Chunky-Planar)
	wire        rd_bank_cur  = v_cnt[0];
	wire        rd_bank_next = (v_cnt >= eff_v_tot_m1) ? 1'b0 : ~v_cnt[0];
	wire  [2:0] lin_byte_off = {(!mode24_v & rwords0_v & v_cnt[0]), 2'b00};

	reg  [11:0] lin_byte_idx;
	always @* begin
		case (depth_v)
			2'b00:   lin_byte_idx = {9'd0, lin_byte_off} + {3'd0, h_cnt[11:3]};
			2'b01:   lin_byte_idx = {9'd0, lin_byte_off} + {2'd0, h_cnt[11:2]};
			2'b10:   lin_byte_idx = {9'd0, lin_byte_off} + {1'd0, h_cnt[11:1]};
			default: lin_byte_idx = {9'd0, lin_byte_off} + h_cnt;
		endcase
	end

	// 24-bpp Chunky-Planar block prefetch address inside linebuf (12 bytes per 4 pixels)
	wire [9:0] cp_blk_next = h_cnt[11:2] + 10'd1;
	wire [13:0] cp_nb_bytes = {1'b0, cp_blk_next, 3'b000} + {2'b00, cp_blk_next, 2'b00};
	wire [8:0] cp_nb_w0     = cp_nb_bytes[11:3];
	wire [8:0] cp_nb_w1     = cp_nb_w0 + 9'd1;

	reg [9:0] linebuf_rd_addr;
	always @* begin
		if (!mode24_v) begin
			linebuf_rd_addr = {rd_bank_cur, lin_byte_idx[11:3]};
		end else if (h_cnt == eff_h_tot_m3) begin
			linebuf_rd_addr = {rd_bank_next, 9'd0};
		end else if (h_cnt == eff_h_tot_m2) begin
			linebuf_rd_addr = {rd_bank_next, 9'd1};
		end else if (h_cnt[1:0] == 2'd0) begin
			linebuf_rd_addr = {rd_bank_cur, cp_nb_w0};
		end else begin
			linebuf_rd_addr = {rd_bank_cur, cp_nb_w1};
		end
	end

	// Reset-free M10K scanline read port (advances on ce_pixel_r)
	reg [63:0] linebuf_q;
	always @(posedge clk_vid_100) begin
		if (ce_pixel_r)
			linebuf_q <= linebuf[linebuf_rd_addr];
	end

	// 24-bpp block shift registers (updated on ce_pixel_r)
	reg [63:0] cp_next_w0;
	reg [63:0] cp_next_w1;
	reg [31:0] cp_cur_r;
	reg [31:0] cp_cur_g;
	reg [31:0] cp_cur_b;

	function automatic [7:0] pick_byte32(input [31:0] w, input [1:0] lane);
		case (lane)
			2'd0: pick_byte32 = w[31:24];
			2'd1: pick_byte32 = w[23:16];
			2'd2: pick_byte32 = w[15:8];
			2'd3: pick_byte32 = w[7:0];
		endcase
	endfunction

	// Pipeline stage 1 registers
	reg        st1_de, st1_hs, st1_vs;
	reg  [2:0] st1_byte_sel;
	reg  [2:0] st1_x_low;
	reg  [7:0] st1_r24, st1_g24, st1_b24;

	// Stage 1 linear pixel unpack (MSB-first, right-justified index 0..1/3/15/255)
	wire [7:0] st1_byte = pick_byte64(linebuf_q, st1_byte_sel);
	reg  [7:0] st1_lin_idx;
	always @* begin
		case (depth_v)
			2'b00:   st1_lin_idx = {7'd0, st1_byte[3'd7 - st1_x_low]};
			2'b01: begin
				case (st1_x_low[1:0])
					2'd0: st1_lin_idx = {6'd0, st1_byte[7:6]};
					2'd1: st1_lin_idx = {6'd0, st1_byte[5:4]};
					2'd2: st1_lin_idx = {6'd0, st1_byte[3:2]};
					2'd3: st1_lin_idx = {6'd0, st1_byte[1:0]};
				endcase
			end
			2'b10:   st1_lin_idx = st1_x_low[0] ? {4'd0, st1_byte[3:0]} : {4'd0, st1_byte[7:4]};
			default: st1_lin_idx = st1_byte;
		endcase
	end

	wire [7:0] clut_r_vaddr = mode24_v ? st1_r24 : st1_lin_idx;
	wire [7:0] clut_g_vaddr = mode24_v ? st1_g24 : st1_lin_idx;
	wire [7:0] clut_b_vaddr = mode24_v ? st1_b24 : st1_lin_idx;

	// Reset-free M10K CLUT video read ports (advances on ce_pixel_r)
	reg [7:0] clut_r_vid_q, clut_g_vid_q, clut_b_vid_q;
	always @(posedge clk_vid_100) begin
		if (ce_pixel_r) begin
			clut_r_vid_q <= clut_r_mem[clut_r_vaddr];
			clut_g_vid_q <= clut_g_mem[clut_g_vaddr];
			clut_b_vid_q <= clut_b_mem[clut_b_vaddr];
		end
	end

	// Pipeline stage 2 registers
	reg st2_de, st2_hs, st2_vs;
	initial begin
		st1_de = 1'b0;
		st1_hs = 1'b0;
		st1_vs = 1'b0;
		st2_de = 1'b0;
		st2_hs = 1'b0;
		st2_vs = 1'b0;
	end

	wire de_0 = (h_cnt < eff_h_act) && (v_cnt < eff_v_act);
	wire hs_0 = (h_cnt >= eff_h_hs0) && (h_cnt < eff_h_hs1);
	wire vs_0 = (v_cnt >= eff_v_vs0) && (v_cnt < eff_v_vs1);

	always @(posedge clk_vid_100) begin
		if (ce_pixel_r) begin
			st1_de <= de_0;
			st1_hs <= hs_0;
			st1_vs <= vs_0;
			st2_de <= st1_de;
			st2_hs <= st1_hs;
			st2_vs <= st1_vs;

			// Mode change notification at start of frame
			if (h_cnt == 12'd0 && v_cnt == 11'd0) begin
				if (eff_h_act != prev_h_act || eff_v_act != prev_v_act ||
				    eff_h_tot_m1 != prev_h_tot || eff_v_tot_m1 != prev_v_tot ||
				    bres_num != prev_bres_num || timing_valid != prev_tvalid) begin
					prev_h_act    <= eff_h_act;
					prev_v_act    <= eff_v_act;
					prev_h_tot    <= eff_h_tot_m1;
					prev_v_tot    <= eff_v_tot_m1;
					prev_bres_num <= bres_num;
					prev_tvalid   <= timing_valid;
					new_vmode_r   <= ~new_vmode_r;
				end
			end

			// Advance raster counters
			if (h_cnt >= eff_h_tot_m1) begin
				h_cnt <= 12'd0;
				if (v_cnt >= eff_v_tot_m1)
					v_cnt <= 11'd0;
				else
					v_cnt <= v_cnt + 11'd1;
			end else begin
				h_cnt <= h_cnt + 12'd1;
			end
		end

		if (rstvid_sync) begin
			vbl_toggle_vid   <= 1'b0;
			in_vfp_vid       <= 1'b0;
			in_vsync_vid     <= 1'b0;
			prefetch_tog_vid <= 1'b0;
			prefetch_y_vid   <= 11'd0;
			cp_next_w0       <= 64'h0;
			cp_next_w1       <= 64'h0;
			cp_cur_r         <= 32'h0;
			cp_cur_g         <= 32'h0;
			cp_cur_b         <= 32'h0;
			st1_byte_sel     <= 3'd0;
			st1_x_low        <= 3'd0;
			st1_r24          <= 8'h0;
			st1_g24          <= 8'h0;
			st1_b24          <= 8'h0;
		end else if (ce_pixel_r) begin
			st1_byte_sel <= lin_byte_idx[2:0];
			st1_x_low    <= h_cnt[2:0];
			st1_r24      <= pick_byte32(cp_cur_r, h_cnt[1:0]);
			st1_g24      <= pick_byte32(cp_cur_g, h_cnt[1:0]);
			st1_b24      <= pick_byte32(cp_cur_b, h_cnt[1:0]);

			// 24-bpp block prefetch shift registers
			if (h_cnt == eff_h_tot_m2) begin
				cp_next_w0 <= linebuf_q;
			end else if (h_cnt == eff_h_tot_m1) begin
				cp_cur_r <= cp_next_w0[63:32];
				cp_cur_g <= cp_next_w0[31:0];
				cp_cur_b <= linebuf_q[63:32];
			end else if (h_cnt < eff_h_act) begin
				if (h_cnt[1:0] == 2'd1)
					cp_next_w0 <= linebuf_q;
				else if (h_cnt[1:0] == 2'd2)
					cp_next_w1 <= linebuf_q;
				else if (h_cnt[1:0] == 2'd3) begin
					if (!cp_blk_next[0]) begin
						cp_cur_r <= cp_next_w0[63:32];
						cp_cur_g <= cp_next_w0[31:0];
						cp_cur_b <= cp_next_w1[63:32];
					end else begin
						cp_cur_r <= cp_next_w0[31:0];
						cp_cur_g <= cp_next_w1[63:32];
						cp_cur_b <= cp_next_w1[31:0];
					end
				end
			end

			// Trigger next scanline prefetch at h_cnt == 0
			if (h_cnt == 12'd0 && vid_active) begin
				if (v_cnt >= eff_v_tot_m1) begin
					prefetch_y_vid   <= 11'd0;
					prefetch_tog_vid <= ~prefetch_tog_vid;
				end else if (v_cnt < eff_v_act_m1) begin
					prefetch_y_vid   <= v_cnt + 11'd1;
					prefetch_tog_vid <= ~prefetch_tog_vid;
				end
			end

			// VFP / VSync status and VBL IRQ pulse at start of VFP
			in_vfp_vid   <= (v_cnt >= eff_v_act) && (v_cnt < eff_v_vs0);
			in_vsync_vid <= (v_cnt >= eff_v_vs0) && (v_cnt < eff_v_vs1);
			if (h_cnt == 12'd0 && v_cnt == eff_v_act && timing_valid)
				vbl_toggle_vid <= ~vbl_toggle_vid;
		end
	end

	assign vga_de = st2_de;
	assign vga_hs = st2_hs;
	assign vga_vs = st2_vs;
	assign vga_r  = (st2_de && vid_active) ? (mono_mode_v ? clut_b_vid_q : clut_r_vid_q) : 8'h00;
	assign vga_g  = (st2_de && vid_active) ? (mono_mode_v ? clut_b_vid_q : clut_g_vid_q) : 8'h00;
	assign vga_b  = (st2_de && vid_active) ? clut_b_vid_q : 8'h00;

	wire _unused_ok = &{1'b0, ph_posedge40, slot_addr[1:0], slot_wdata[31:16], cp_phys_base[2:0],
		pf_byte_addr[20], pf_byte_addr[1:0], pf_prod_80[20:19], sw_h_act_q[15:12], sw_hfp_q[15:12],
		sw_hsp_q[15:12], sw_hbp_q[15:12], sw_v_act_q[15:11], sw_vbp_q[15:11],
		sw_vsp_q[15:11], sw_vfp_q[15:11], cp_nb_bytes[13:12], cp_nb_bytes[2:0]};

endmodule
