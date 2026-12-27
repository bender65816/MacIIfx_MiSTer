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
	// Address & chip-select decode ($5000_0000..$53FF_FFFF, 256 KB mirror)
	wire cpu_valid = (cpu_fc != 3'b111) && !cpu_as_n;
	wire io_space  = cpu_valid && (cpu_addr[31:26] == 6'b0101_00);
	wire [4:0] slot5 = cpu_addr[17:13];

	always_comb begin
		io_sel = '0;
		if (io_space) begin
			case (slot5)
				5'h00: io_sel.sel_via1      = 1'b1;
				5'h01: io_sel.sel_clocksel  = 1'b1;
				5'h02: io_sel.sel_iop0_scc  = 1'b1;
				5'h04,
				5'h05,
				5'h06,
				5'h07: io_sel.sel_scsi_dma  = 1'b1;
				5'h08: io_sel.sel_asc       = 1'b1;
				5'h09: io_sel.sel_iop1_swim = 1'b1;
				5'h0B: io_sel.sel_adbsel    = 1'b1;
				5'h0C: io_sel.sel_biu30     = 1'b1;
				5'h0D: io_sel.sel_oss       = 1'b1;
				5'h0E: io_sel.sel_fmc       = 1'b1;
				5'h0F: begin
					if (rpu_present)
						io_sel.sel_rpu     = 1'b1;
					else
						io_sel.sel_io_berr = 1'b1;
				end
				default: io_sel.sel_io_berr = 1'b1;
			endcase
		end
	end

	// $5400_0000..$8FFF_FFFF (6'h15..6'h23) and undecoded I/O slots assert BERR
	wire undecoded_space = (cpu_addr[31:26] >= 6'h15) && (cpu_addr[31:26] <= 6'h23);
	assign undecoded_berr = cpu_valid && (io_sel.sel_io_berr || undecoded_space);

	// OSS internal state
	logic  [2:0] msk [0:15];
	logic  [4:0] rom_cntl;
	logic        power_off_req_r;
	logic  [1:0] cntr_cntl;
	logic        irq_60hz_latch;
	logic [55:0] counter_56;
	logic [55:0] counter_hold_reg;
	logic  [2:0] oss_ack_cnt;
	logic        oss_cyc_done;

	wire oss_active = oss_cs && !cpu_ds_n;

	assign rom_overlay_map0 = ~rom_cntl[3];
	assign rom_wait_cfg     = rom_cntl[2:0];
	assign power_off_req    = power_off_req_r;
	assign oss_dsack0_n     = !(oss_active && (oss_ack_cnt == 3'd4));

	wire [15:0] raw_pend = {
		irq_pds,         // 15
		irq_rpu,         // 14
		1'b0,            // 13 (ADB unused on IIfx OSS)
		irq_rtc_1hz,     // 12
		irq_via1,        // 11
		irq_60hz_latch,  // 10
		irq_scsi,        // 9
		irq_asc,         // 8
		irq_scc_iop,     // 7
		irq_swim_iop,    // 6
		irq_nubus_slots  // 5:0
	};

	wire [3:0] reg_idx = oss_addr[3:0];

	always_ff @(posedge clk_40) begin
		if (reset) begin
			for (int i = 0; i < 16; i++)
				msk[i] <= 3'd0;
			rom_cntl         <= 5'd0;
			power_off_req_r  <= 1'b0;
			cntr_cntl        <= 2'd0;
			irq_60hz_latch   <= 1'b0;
			counter_56       <= 56'd0;
			counter_hold_reg <= 56'd0;
			oss_ack_cnt      <= 3'd0;
			oss_cyc_done     <= 1'b0;
		end else begin
			// 56-bit upper counter ticks on 15.6672 MHz (bit 1 selects 4-bit parallel test)
			if (ce_15m6) begin
				if (cntr_cntl[1]) begin
					for (int n = 0; n < 14; n++)
						counter_56[n*4 +: 4] <= counter_56[n*4 +: 4] + 4'd1;
				end else begin
					counter_56 <= counter_56 + 56'd1;
				end
			end

			if (ce_60hz)
				irq_60hz_latch <= 1'b1;

			if (!oss_active) begin
				oss_ack_cnt  <= 3'd0;
				oss_cyc_done <= 1'b0;
			end else begin
				oss_cyc_done <= 1'b1;
				if (ce_20m && (oss_ack_cnt != 3'd4))
					oss_ack_cnt <= oss_ack_cnt + 3'd1;
			end

			if (oss_active && !oss_cyc_done) begin
				if (!oss_addr[9]) begin
					if (oss_we)
						msk[reg_idx] <= oss_din[2:0];
				end else begin
					case (reg_idx)
						4'h4: begin
							if (oss_we) begin
								rom_cntl <= oss_din[4:0];
								if (oss_din[7])
									power_off_req_r <= 1'b1;
							end
						end
						4'h5: begin
							if (oss_we) begin
								if (!cntr_cntl[0] && oss_din[0])
									counter_hold_reg <= counter_56;
								cntr_cntl <= oss_din[1:0];
							end
						end
						4'h7: begin
							// Either read or write acknowledges 60 Hz latch
							irq_60hz_latch <= 1'b0;
						end
						default: ;
					endcase
				end
			end
		end
	end

	wire [55:0] cntr_view = cntr_cntl[0] ? counter_hold_reg : counter_56;

	always_comb begin
		oss_dout = 8'h00;
		if (!oss_addr[9]) begin
			oss_dout = {5'b00000, msk[reg_idx]};
		end else begin
			case (reg_idx)
				4'h0: oss_dout = 8'h00;
				4'h1: oss_dout = 8'h00;
				4'h2: oss_dout = raw_pend[15:8];
				4'h3: oss_dout = raw_pend[7:0];
				4'h4: oss_dout = {3'b000, rom_cntl};
				4'h5: oss_dout = {6'b000000, cntr_cntl};
				4'h6: oss_dout = {6'b000000, scc_wr_req_pin, ext_audio_jack};
				4'h7: oss_dout = 8'h00;
				4'h8: oss_dout = cntr_view[55:48];
				4'h9: oss_dout = cntr_view[47:40];
				4'hA: oss_dout = cntr_view[39:32];
				4'hB: oss_dout = cntr_view[31:24];
				4'hC: oss_dout = cntr_view[23:16];
				4'hD: oss_dout = cntr_view[15:8];
				4'hE: oss_dout = cntr_view[7:0];
				4'hF: oss_dout = 8'h00;
			endcase
		end
	end

	// Priority encoder across all 16 interrupt sources
	logic [2:0] max_lvl;
	always_comb begin
		max_lvl = 3'd0;
		for (int i = 0; i < 16; i++) begin
			if (raw_pend[i] && (msk[i] > max_lvl))
				max_lvl = msk[i];
		end
	end
	assign cpu_ipl_n = ~max_lvl;

	wire _unused_ok = &{1'b0, cpu_rw, cpu_addr[25:18], cpu_addr[12:0],
		oss_addr[12:10], oss_addr[8:4], oss_din[6:5]};
endmodule
