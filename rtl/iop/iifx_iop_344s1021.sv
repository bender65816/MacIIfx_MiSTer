// Apple IOP (344S1021-A / 343S0099) I/O Processor (65C02 + 32 KB M10K SRAM + 2-ch DMA).
module iifx_iop_344s1021 (
	input  wire       clk_40,
	input  wire       reset,
	input  wire       ce_15m6,
	input  wire       ce_1m9584,

	// 68030 Host Port (8-bit on D31:24; +$00..+$0B host regs, +$20..+$3E bypass window)
	input  wire       host_cs,
	input  wire       host_as_n,
	input  wire       host_ds_n,
	input  wire       host_rw,
	input  wire [5:0] host_addr,
	input  wire [7:0] host_din,
	output wire [7:0] host_dout,
	output wire       host_dsack0_n,
	output wire       host_berr_n,
	output wire       host_irq,          // active-high to OSS (bit 7 SCC IOP / bit 6 SWIM IOP)

	// Peripheral Bus ($F040..$F04F internal / +$20..+$3E bypass)
	output wire       periph_cs,
	output wire       periph_rd,
	output wire       periph_wr,
	output wire [3:0] periph_addr,
	output wire [7:0] periph_wdata,
	input  wire [7:0] periph_rdata,
	input  wire       periph_irq,        // active-high PINT (e.g. ~scc_int_n)
	input  wire       periph_dreq1,      // active-high REQA (SCC WREQA or SWIM DAT1BYTE)
	input  wire       periph_dreq2,      // active-high REQB (SCC WREQB)

	// Internal control & GPIO pins ($F030 SCCControlReg, $F032 TimerDPLLctl)
	output wire [7:0] scc_ctl_out,
	output wire       gpout0,            // $F032 bit 1 (/FDBO ADB drive low on IOP 1)
	input  wire       gpin0,             // $F032 bit 2 (FDBI ADB sense high on IOP 1)
	input  wire       gpin1,             // $F032 bit 3
	input  wire       crsns1,            // $F032 bit 5
	input  wire       crsns2             // $F032 bit 7
);

	// ------------------------------------------------------------------------
	// 32 KB Shared SRAM (32 M10K blocks, reset-free read on clk_40)
	// ------------------------------------------------------------------------
	(* ramstyle = "M10K" *) logic [7:0] sram [0:32767];
	logic [14:0] sram_addr;
	logic        sram_we;
	logic  [7:0] sram_wdata;
	logic  [7:0] sram_rdata;

	always_ff @(posedge clk_40) begin
		if (sram_we)
			sram[sram_addr] <= sram_wdata;
		sram_rdata <= sram[sram_addr];
	end

	// ------------------------------------------------------------------------
	// 65C02 CPU Core
	// ------------------------------------------------------------------------
	logic        iop_run;
	logic        iop_inc_en;
	logic [14:0] iop_ram_addr;

	wire  [15:0] cpu_addr;
	wire         cpu_we;
	wire   [7:0] cpu_dout;
	logic  [7:0] cpu_din;
	wire         cpu_sync;
	logic        cpu_irq_n;

	wire cpu_reset = reset | ~iop_run;
	wire cpu_ce;

	cpu65c02_cmos u_cpu (
		.clk   (clk_40),
		.reset (cpu_reset),
		.ce    (cpu_ce),
		.irq_n (cpu_irq_n),
		.nmi_n (1'b1),
		.addr  (cpu_addr),
		.we    (cpu_we),
		.dout  (cpu_dout),
		.din   (cpu_din),
		.sync  (cpu_sync)
	);

	wire _unused_ok = &{1'b0, cpu_sync, host_addr[0]};

	// Address decode for 65C02: $F000..$F0FF internal I/O, all else 32 KB SRAM alias
	wire cpu_sel_io     = (cpu_addr[15:8] == 8'hF0);
	wire cpu_sel_periph = cpu_sel_io && (cpu_addr[7:4] == 4'h4);
	wire cpu_sel_sram   = ~cpu_sel_io;

	// ------------------------------------------------------------------------
	// IOP Control, Interrupt, Timer & DMA Registers
	// ------------------------------------------------------------------------
	logic  [7:0] scc_ctl_reg;    // $F030 (bit 0 = BYPASS, resets to 1)
	logic  [7:0] io_ctrl_reg;    // $F031 ([7:4] delay, [3:0] duration in ce_15m6)
	logic        tmr_cont;       // $F032[0]
	logic        gpout0_reg;     // $F032[1]
	logic        dpll1_en;       // $F032[4]
	logic        dpll2_en;       // $F032[6]
	logic  [5:1] int_mask;       // $F033[5:1]

	logic        tmr_int_pend;   // $F034[5]
	logic        hst_int_pend;   // $F034[4]
	logic        dma2_int_pend;  // $F034[2]
	logic        dma1_int_pend;  // $F034[1]

	logic        int0_active;    // $F035[2] / iopStatCtl[4]
	logic        int1_active;    // $F035[3] / iopStatCtl[5]

	wire bypass_en = scc_ctl_reg[0];
	assign scc_ctl_out = scc_ctl_reg;
	assign gpout0      = gpout0_reg;
	assign host_irq    = int0_active | int1_active | (bypass_en & periph_irq);

	wire [7:0] int_raw    = {2'b00, tmr_int_pend, hst_int_pend, (~bypass_en & periph_irq), dma2_int_pend, dma1_int_pend, 1'b0};
	wire [7:0] int_masked = int_raw & {2'b00, int_mask[5:1], 1'b0};
	assign cpu_irq_n      = ~(|int_masked);

	// 16-bit Timer ($F010..$F013)
	logic [15:0] tmr_cnt;
	logic [15:0] tmr_latch;
	logic        tmr_running;

	// 2-Channel DMA ($F020..$F024 DMA1, $F028..$F02C DMA2)
	logic  [3:0] dma1_ioa, dma2_ioa;
	logic        dma1_chain, dma2_chain; // DEN1ON2 / DEN2ON1
	logic        dma1_dir, dma2_dir;     // 1 = Periph->SRAM, 0 = SRAM->Periph
	logic        dma1_en, dma2_en;
	logic [15:0] dma1_addr, dma2_addr;
	logic [15:0] dma1_cnt, dma2_cnt;

	// ------------------------------------------------------------------------
	// Peripheral Bus Controller (shared by 68030 Bypass, 65C02 $F04x, DMA1/2)
	// ------------------------------------------------------------------------
	typedef enum logic [1:0] {
		PB_IDLE  = 2'd0,
		PB_DELAY = 2'd1,
		PB_STROBE = 2'd2,
		PB_DONE  = 2'd3
	} pb_state_t;

	typedef enum logic [1:0] {
		PBO_HOST = 2'd0,
		PBO_CPU  = 2'd1,
		PBO_DMA  = 2'd2
	} pb_owner_t;

	pb_state_t  pb_state;
	pb_owner_t  pb_owner;
	logic       pb_is_wr;
	logic [3:0] pb_addr_r;
	logic [7:0] pb_wdata_r;
	logic [7:0] pb_rdata_r;
	logic [3:0] pb_cnt;
	logic [3:0] pb_dur_r;

	logic       host_pb_req;
	logic       host_pb_wr;
	logic [3:0] host_pb_addr;
	logic [7:0] host_pb_wdata;
	logic       host_pb_done;

	logic       cpu_pb_rd_req;
	logic       cpu_pb_wr_req;
	logic [3:0] cpu_pb_addr;
	logic [7:0] cpu_pb_wdata;
	logic [7:0] cpu_periph_q;
	logic       cpu_pb_rd_armed;

	logic       dma_pb_req;
	logic       dma_pb_wr;
	logic [3:0] dma_pb_addr;
	logic [7:0] dma_pb_wdata;
	logic       dma_pb_done;

	assign periph_cs    = (pb_state == PB_STROBE);
	assign periph_rd    = (pb_state == PB_STROBE) && !pb_is_wr;
	assign periph_wr    = (pb_state == PB_STROBE) &&  pb_is_wr;
	assign periph_addr  = pb_addr_r;
	assign periph_wdata = pb_wdata_r;

	// ------------------------------------------------------------------------
	// 68030 Host Bus FSM
	// ------------------------------------------------------------------------
	typedef enum logic [2:0] {
		H_IDLE        = 3'd0,
		H_SRAM_RD_REQ = 3'd1,
		H_SRAM_RD_CAP = 3'd2,
		H_SRAM_WR_REQ = 3'd3,
		H_BYPASS_WAIT = 3'd4,
		H_DONE        = 3'd5
	} host_state_t;

	host_state_t host_state;
	logic  [7:0] host_dout_r;
	logic        host_dsack_r;
	logic        host_berr_r;

	assign host_dout     = host_dout_r;
	assign host_dsack0_n = ~host_dsack_r;
	assign host_berr_n   = ~host_berr_r;

	wire host_active = host_cs && !host_as_n && !host_ds_n;

	// ------------------------------------------------------------------------
	// DMA Transfer Engine FSM
	// ------------------------------------------------------------------------
	typedef enum logic [2:0] {
		D_IDLE        = 3'd0,
		D_SRAM_RD_REQ = 3'd1,
		D_SRAM_RD_CAP = 3'd2,
		D_PB_WAIT     = 3'd3,
		D_SRAM_WR_REQ = 3'd4
	} dma_state_t;

	dma_state_t  dma_state;
	logic        dma_cur_ch;   // 0 = DMA1, 1 = DMA2
	logic        dma_last_ch;  // round-robin tie-breaker
	logic  [7:0] dma_buf;
	logic        dma_cur_dir;
	logic [14:0] dma_cur_sram_addr;

	wire dma1_rdy = !bypass_en && dma1_en && periph_dreq1 && (dma1_cnt != 16'd0);
	wire dma2_rdy = !bypass_en && dma2_en && periph_dreq2 && (dma2_cnt != 16'd0);

	// ------------------------------------------------------------------------
	// clk_40 SRAM Arbiter (1-cycle M10K read latency, 0 stalls for 65C02)
	// ------------------------------------------------------------------------
	typedef enum logic [2:0] {
		SOWN_CPU_RD  = 3'd0,
		SOWN_CPU_WR  = 3'd1,
		SOWN_HOST_RD = 3'd2,
		SOWN_HOST_WR = 3'd3,
		SOWN_DMA_RD  = 3'd4,
		SOWN_DMA_WR  = 3'd5
	} sram_owner_t;

	sram_owner_t sram_owner_now;
	sram_owner_t sram_owner_prev;
	logic  [7:0] cpu_sram_q;

	wire cpu_pb_busy      = cpu_pb_rd_req || cpu_pb_wr_req || ((pb_state != PB_IDLE) && (pb_owner == PBO_CPU));
	assign cpu_ce         = ce_1m9584 && !cpu_pb_busy;
	wire cpu_sram_wr_fire = cpu_ce && iop_run && cpu_we && cpu_sel_sram;
	wire host_sram_wr_req = (host_state == H_SRAM_WR_REQ);
	wire host_sram_rd_req = (host_state == H_SRAM_RD_REQ);
	wire dma_sram_wr_req  = (dma_state == D_SRAM_WR_REQ);
	wire dma_sram_rd_req  = (dma_state == D_SRAM_RD_REQ);

	always_comb begin
		sram_we        = 1'b0;
		sram_addr      = cpu_addr[14:0];
		sram_wdata     = cpu_dout;
		sram_owner_now = SOWN_CPU_RD;

		if (cpu_sram_wr_fire) begin
			sram_we        = 1'b1;
			sram_addr      = cpu_addr[14:0];
			sram_wdata     = cpu_dout;
			sram_owner_now = SOWN_CPU_WR;
		end else if (host_sram_wr_req) begin
			sram_we        = 1'b1;
			sram_addr      = iop_ram_addr;
			sram_wdata     = host_din;
			sram_owner_now = SOWN_HOST_WR;
		end else if (host_sram_rd_req) begin
			sram_we        = 1'b0;
			sram_addr      = iop_ram_addr;
			sram_owner_now = SOWN_HOST_RD;
		end else if (dma_sram_wr_req) begin
			sram_we        = 1'b1;
			sram_addr      = dma_cur_sram_addr;
			sram_wdata     = dma_buf;
			sram_owner_now = SOWN_DMA_WR;
		end else if (dma_sram_rd_req) begin
			sram_we        = 1'b0;
			sram_addr      = dma_cur_sram_addr;
			sram_owner_now = SOWN_DMA_RD;
		end
	end

	// ------------------------------------------------------------------------
	// 65C02 Read Data Mux
	// ------------------------------------------------------------------------
	always_comb begin
		if (cpu_sel_sram) begin
			cpu_din = (sram_owner_prev == SOWN_CPU_RD) ? sram_rdata : cpu_sram_q;
		end else if (cpu_sel_periph) begin
			cpu_din = bypass_en ? 8'hFF : cpu_periph_q;
		end else begin
			case (cpu_addr[7:0])
				8'h10:   cpu_din = tmr_cnt[7:0];
				8'h11:   cpu_din = tmr_cnt[15:8];
				8'h12:   cpu_din = tmr_latch[7:0];
				8'h13:   cpu_din = tmr_latch[15:8];

				8'h20:   cpu_din = {dma1_ioa, dma1_chain, dma1_dir, periph_dreq1, dma1_en};
				8'h21:   cpu_din = dma1_addr[7:0];
				8'h22:   cpu_din = dma1_addr[15:8];
				8'h23:   cpu_din = dma1_cnt[7:0];
				8'h24:   cpu_din = dma1_cnt[15:8];

				8'h28:   cpu_din = {dma2_ioa, dma2_chain, dma2_dir, periph_dreq2, dma2_en};
				8'h29:   cpu_din = dma2_addr[7:0];
				8'h2A:   cpu_din = dma2_addr[15:8];
				8'h2B:   cpu_din = dma2_cnt[7:0];
				8'h2C:   cpu_din = dma2_cnt[15:8];

				8'h30:   cpu_din = scc_ctl_reg;
				8'h31:   cpu_din = io_ctrl_reg;
				8'h32:   cpu_din = {crsns2, dpll2_en, crsns1, dpll1_en, gpin1, gpin0, gpout0_reg, tmr_cont};
				8'h33:   cpu_din = {2'b00, int_mask[5:1], 1'b0};
				8'h34:   cpu_din = int_masked;
				8'h35:   cpu_din = {4'b0000, int1_active, int0_active, 2'b00};

				default: cpu_din = 8'hFF;
			endcase
		end
	end

	// ------------------------------------------------------------------------
	// Main Sequential Logic (clk_40)
	// ------------------------------------------------------------------------
	always_ff @(posedge clk_40) begin
		if (reset) begin
			sram_owner_prev <= SOWN_CPU_RD;
			cpu_sram_q      <= 8'h00;

			iop_run         <= 1'b0;
			iop_inc_en      <= 1'b0;
			iop_ram_addr    <= 15'd0;

			scc_ctl_reg     <= 8'h01; // BYPASS = 1 on reset
			io_ctrl_reg     <= 8'h44;
			tmr_cont        <= 1'b0;
			gpout0_reg      <= 1'b0;
			dpll1_en        <= 1'b0;
			dpll2_en        <= 1'b0;
			int_mask        <= 5'b00000;

			tmr_int_pend    <= 1'b0;
			hst_int_pend    <= 1'b0;
			dma2_int_pend   <= 1'b0;
			dma1_int_pend   <= 1'b0;
			int0_active     <= 1'b0;
			int1_active     <= 1'b0;

			tmr_cnt         <= 16'h0000;
			tmr_latch       <= 16'h0000;
			tmr_running     <= 1'b0;

			dma1_ioa        <= 4'h0;
			dma1_chain      <= 1'b0;
			dma1_dir        <= 1'b0;
			dma1_en         <= 1'b0;
			dma1_addr       <= 16'h0000;
			dma1_cnt        <= 16'h0000;

			dma2_ioa        <= 4'h0;
			dma2_chain      <= 1'b0;
			dma2_dir        <= 1'b0;
			dma2_en         <= 1'b0;
			dma2_addr       <= 16'h0000;
			dma2_cnt        <= 16'h0000;

			host_state      <= H_IDLE;
			host_dout_r     <= 8'h00;
			host_dsack_r    <= 1'b0;
			host_berr_r     <= 1'b0;

			host_pb_req     <= 1'b0;
			host_pb_wr      <= 1'b0;
			host_pb_addr    <= 4'h0;
			host_pb_wdata   <= 8'h00;
			host_pb_done    <= 1'b0;

			cpu_pb_rd_req   <= 1'b0;
			cpu_pb_wr_req   <= 1'b0;
			cpu_pb_addr     <= 4'h0;
			cpu_pb_wdata    <= 8'h00;
			cpu_periph_q    <= 8'hFF;
			cpu_pb_rd_armed <= 1'b0;

			dma_state       <= D_IDLE;
			dma_cur_ch      <= 1'b0;
			dma_last_ch     <= 1'b1;
			dma_buf         <= 8'h00;
			dma_cur_dir     <= 1'b0;
			dma_cur_sram_addr <= 15'd0;
			dma_pb_req      <= 1'b0;
			dma_pb_wr       <= 1'b0;
			dma_pb_addr     <= 4'h0;
			dma_pb_wdata    <= 8'h00;
			dma_pb_done     <= 1'b0;

			pb_state        <= PB_IDLE;
			pb_owner        <= PBO_HOST;
			pb_is_wr        <= 1'b0;
			pb_addr_r       <= 4'h0;
			pb_wdata_r      <= 8'h00;
			pb_rdata_r      <= 8'hFF;
			pb_cnt          <= 4'd0;
			pb_dur_r        <= 4'd1;
		end else begin
			// Track prior cycle SRAM owner for 1-cycle M10K read capture
			sram_owner_prev <= sram_owner_now;
			if (sram_owner_prev == SOWN_CPU_RD)
				cpu_sram_q <= sram_rdata;

			// Clear single-cycle completion strobes
			host_pb_done <= 1'b0;
			dma_pb_done  <= 1'b0;

			// ----------------------------------------------------------------
			// 68030 Host Bus FSM
			// ----------------------------------------------------------------
			case (host_state)
				H_IDLE: begin
					host_dsack_r <= 1'b0;
					host_berr_r  <= 1'b0;
					if (host_active) begin
						if (host_addr[5]) begin
							// +$20..+$3F Bypass Window
							if (bypass_en) begin
								host_pb_req   <= 1'b1;
								host_pb_wr    <= ~host_rw;
								host_pb_addr  <= host_addr[4:1];
								host_pb_wdata <= host_din;
								host_state    <= H_BYPASS_WAIT;
							end else begin
								host_berr_r <= 1'b1;
								host_state  <= H_DONE;
							end
						end else if (host_addr[5:2] == 4'b0010) begin
							// +$08..+$0B iopRamData
							if (host_rw)
								host_state <= H_SRAM_RD_REQ;
							else
								host_state <= H_SRAM_WR_REQ;
						end else begin
							// +$00..+$07 Host control & address registers
							case (host_addr[5:1])
								5'b00000: begin // +$00/$01 iopRamAddrH
									if (host_rw)
										host_dout_r <= {1'b0, iop_ram_addr[14:8]};
									else
										iop_ram_addr[14:8] <= host_din[6:0];
								end
								5'b00001: begin // +$02/$03 iopRamAddrL
									if (host_rw)
										host_dout_r <= iop_ram_addr[7:0];
									else
										iop_ram_addr[7:0] <= host_din;
								end
								5'b00010: begin // +$04/$05 iopStatCtl
									if (host_rw) begin
										host_dout_r <= {
											~(periph_dreq1 | periph_dreq2),
											(bypass_en & periph_irq),
											int1_active,
											int0_active,
											1'b0,
											iop_run,
											iop_inc_en,
											bypass_en
										};
									end else begin
										// bit 0 (bypass_en) is RO to 68030
										iop_inc_en <= host_din[1];
										iop_run    <= host_din[2];
										if (host_din[3]) hst_int_pend <= 1'b1;
										if (host_din[4]) int0_active  <= 1'b0; // W1C
										if (host_din[5]) int1_active  <= 1'b0; // W1C
									end
								end
								default: begin
									if (host_rw) host_dout_r <= 8'h00;
								end
							endcase
							host_dsack_r <= 1'b1;
							host_state   <= H_DONE;
						end
					end
				end

				H_SRAM_RD_REQ: begin
					if (sram_owner_now == SOWN_HOST_RD)
						host_state <= H_SRAM_RD_CAP;
				end

				H_SRAM_RD_CAP: begin
					host_dout_r  <= sram_rdata;
					if (iop_inc_en)
						iop_ram_addr <= iop_ram_addr + 15'd1;
					host_dsack_r <= 1'b1;
					host_state   <= H_DONE;
				end

				H_SRAM_WR_REQ: begin
					if (sram_owner_now == SOWN_HOST_WR) begin
						if (iop_inc_en)
							iop_ram_addr <= iop_ram_addr + 15'd1;
						host_dsack_r <= 1'b1;
						host_state   <= H_DONE;
					end
				end

				H_BYPASS_WAIT: begin
					if (host_pb_done) begin
						host_dout_r  <= pb_rdata_r;
						host_dsack_r <= 1'b1;
						host_state   <= H_DONE;
					end
				end

				H_DONE: begin
					if (!host_active) begin
						host_dsack_r <= 1'b0;
						host_berr_r  <= 1'b0;
						host_state   <= H_IDLE;
					end
				end

				default: host_state <= H_IDLE;
			endcase

			// ----------------------------------------------------------------
			// 16-bit Timer Tick (on 1.9584 MHz ce_1m9584)
			// ----------------------------------------------------------------
			if (ce_1m9584 && tmr_running) begin
				if (tmr_cnt == 16'h0000) begin
					tmr_int_pend <= 1'b1;
					if (tmr_cont) begin
						tmr_cnt <= tmr_latch;
					end else begin
						tmr_cnt     <= 16'hFFFF;
						tmr_running <= 1'b0;
					end
				end else begin
					tmr_cnt <= tmr_cnt - 16'd1;
				end
			end

			// ----------------------------------------------------------------
			// 65C02 Internal Register & Peripheral Accesses (stretched via cpu_ce)
			// ----------------------------------------------------------------
			if (cpu_ce) begin
				// Arm 65C02 peripheral read for the next 65C02 cycle
				cpu_pb_rd_armed <= 1'b1;

				// 65C02 Internal Register & Peripheral Writes
				if (iop_run && cpu_we && cpu_sel_io) begin
					if (cpu_sel_periph) begin
						if (!bypass_en) begin
							cpu_pb_wr_req <= 1'b1;
							cpu_pb_addr   <= cpu_addr[3:0];
							cpu_pb_wdata  <= cpu_dout;
						end
					end else begin
						case (cpu_addr[7:0])
							8'h10: tmr_latch[7:0]  <= cpu_dout;
							8'h11: begin
								tmr_latch[15:8] <= cpu_dout;
								tmr_cnt         <= {cpu_dout, tmr_latch[7:0]};
								tmr_running     <= 1'b1;
								tmr_int_pend    <= 1'b0;
							end
							8'h12: tmr_latch[7:0]  <= cpu_dout;
							8'h13: tmr_latch[15:8] <= cpu_dout;

							8'h20: begin
								dma1_ioa   <= cpu_dout[7:4];
								dma1_chain <= cpu_dout[3];
								dma1_dir   <= cpu_dout[2];
								dma1_en    <= cpu_dout[0];
							end
							8'h21: dma1_addr[7:0]  <= cpu_dout;
							8'h22: dma1_addr[15:8] <= cpu_dout;
							8'h23: dma1_cnt[7:0]   <= cpu_dout;
							8'h24: dma1_cnt[15:8]  <= cpu_dout;

							8'h28: begin
								dma2_ioa   <= cpu_dout[7:4];
								dma2_chain <= cpu_dout[3];
								dma2_dir   <= cpu_dout[2];
								dma2_en    <= cpu_dout[0];
							end
							8'h29: dma2_addr[7:0]  <= cpu_dout;
							8'h2A: dma2_addr[15:8] <= cpu_dout;
							8'h2B: dma2_cnt[7:0]   <= cpu_dout;
							8'h2C: dma2_cnt[15:8]  <= cpu_dout;

							8'h30: scc_ctl_reg <= cpu_dout;
							8'h31: io_ctrl_reg <= cpu_dout;
							8'h32: begin
								tmr_cont   <= cpu_dout[0];
								gpout0_reg <= cpu_dout[1];
								dpll1_en   <= cpu_dout[4];
								dpll2_en   <= cpu_dout[6];
							end
							8'h33: int_mask <= cpu_dout[5:1];
							8'h34: begin // W1C
								if (cpu_dout[5]) tmr_int_pend  <= 1'b0;
								if (cpu_dout[4]) hst_int_pend  <= 1'b0;
								if (cpu_dout[2]) dma2_int_pend <= 1'b0;
								if (cpu_dout[1]) dma1_int_pend <= 1'b0;
							end
							8'h35: begin // W1S (writing 0 must not clear)
								if (cpu_dout[2]) int0_active <= 1'b1;
								if (cpu_dout[3]) int1_active <= 1'b1;
							end
							default: ;
						endcase
					end
				end
			end else if (cpu_pb_rd_armed) begin
				// Issue 65C02 peripheral read once per 65C02 cycle, right after cpu_addr settles
				cpu_pb_rd_armed <= 1'b0;
				if (iop_run && !cpu_we && cpu_sel_periph && !bypass_en) begin
					cpu_pb_rd_req <= 1'b1;
					cpu_pb_addr   <= cpu_addr[3:0];
				end
			end

			// ----------------------------------------------------------------
			// 2-Channel DMA Engine
			// ----------------------------------------------------------------
			case (dma_state)
				D_IDLE: begin
					if (dma1_rdy || dma2_rdy) begin
						logic sel_ch;
						if (dma1_rdy && dma2_rdy)
							sel_ch = ~dma_last_ch;
						else
							sel_ch = dma2_rdy;

						dma_cur_ch  <= sel_ch;
						dma_last_ch <= sel_ch;

						if (!sel_ch) begin
							dma_cur_dir       <= dma1_dir;
							dma_cur_sram_addr <= dma1_addr[14:0];
							if (dma1_dir) begin
								// Periph -> SRAM
								dma_pb_req   <= 1'b1;
								dma_pb_wr    <= 1'b0;
								dma_pb_addr  <= dma1_ioa;
								dma_pb_wdata <= 8'h00;
								dma_state    <= D_PB_WAIT;
							end else begin
								// SRAM -> Periph
								dma_state <= D_SRAM_RD_REQ;
							end
						end else begin
							dma_cur_dir       <= dma2_dir;
							dma_cur_sram_addr <= dma2_addr[14:0];
							if (dma2_dir) begin
								dma_pb_req   <= 1'b1;
								dma_pb_wr    <= 1'b0;
								dma_pb_addr  <= dma2_ioa;
								dma_pb_wdata <= 8'h00;
								dma_state    <= D_PB_WAIT;
							end else begin
								dma_state <= D_SRAM_RD_REQ;
							end
						end
					end
				end

				D_SRAM_RD_REQ: begin
					if (sram_owner_now == SOWN_DMA_RD)
						dma_state <= D_SRAM_RD_CAP;
				end

				D_SRAM_RD_CAP: begin
					dma_buf      <= sram_rdata;
					dma_pb_req   <= 1'b1;
					dma_pb_wr    <= 1'b1;
					dma_pb_addr  <= dma_cur_ch ? dma2_ioa : dma1_ioa;
					dma_pb_wdata <= sram_rdata;
					dma_state    <= D_PB_WAIT;
				end

				D_PB_WAIT: begin
					if (dma_pb_done) begin
						if (dma_cur_dir) begin
							dma_buf   <= pb_rdata_r;
							dma_state <= D_SRAM_WR_REQ;
						end else begin
							// SRAM -> Periph byte complete
							if (!dma_cur_ch) begin
								dma1_addr <= dma1_addr + 16'd1;
								dma1_cnt  <= dma1_cnt - 16'd1;
								if (dma1_cnt == 16'd1) begin
									dma1_en       <= 1'b0;
									dma1_int_pend <= 1'b1;
									if (dma2_chain) dma2_en <= 1'b1;
								end
							end else begin
								dma2_addr <= dma2_addr + 16'd1;
								dma2_cnt  <= dma2_cnt - 16'd1;
								if (dma2_cnt == 16'd1) begin
									dma2_en       <= 1'b0;
									dma2_int_pend <= 1'b1;
									if (dma1_chain) dma1_en <= 1'b1;
								end
							end
							dma_state <= D_IDLE;
						end
					end
				end

				D_SRAM_WR_REQ: begin
					if (sram_owner_now == SOWN_DMA_WR) begin
						// Periph -> SRAM byte complete
						if (!dma_cur_ch) begin
							dma1_addr <= dma1_addr + 16'd1;
							dma1_cnt  <= dma1_cnt - 16'd1;
							if (dma1_cnt == 16'd1) begin
								dma1_en       <= 1'b0;
								dma1_int_pend <= 1'b1;
								if (dma2_chain) dma2_en <= 1'b1;
							end
						end else begin
							dma2_addr <= dma2_addr + 16'd1;
							dma2_cnt  <= dma2_cnt - 16'd1;
							if (dma2_cnt == 16'd1) begin
								dma2_en       <= 1'b0;
								dma2_int_pend <= 1'b1;
								if (dma1_chain) dma1_en <= 1'b1;
							end
						end
						dma_state <= D_IDLE;
					end
				end

				default: dma_state <= D_IDLE;
			endcase

			// ----------------------------------------------------------------
			// Shared Peripheral Bus FSM (paced by ce_15m6 & IOControlReg)
			// ----------------------------------------------------------------
			case (pb_state)
				PB_IDLE: begin
					if (host_pb_req) begin
						host_pb_req <= 1'b0;
						pb_owner    <= PBO_HOST;
						pb_is_wr    <= host_pb_wr;
						pb_addr_r   <= host_pb_addr;
						pb_wdata_r  <= host_pb_wdata;
						pb_dur_r    <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 : io_ctrl_reg[3:0];
						if (io_ctrl_reg[7:4] != 4'd0) begin
							pb_cnt   <= io_ctrl_reg[7:4];
							pb_state <= PB_DELAY;
						end else begin
							pb_cnt   <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 : io_ctrl_reg[3:0];
							pb_state <= PB_STROBE;
						end
					end else if (cpu_pb_rd_req || cpu_pb_wr_req) begin
						pb_owner   <= PBO_CPU;
						pb_is_wr   <= cpu_pb_wr_req;
						pb_addr_r  <= cpu_pb_addr;
						pb_wdata_r <= cpu_pb_wdata;
						if (cpu_pb_wr_req) cpu_pb_wr_req <= 1'b0;
						else               cpu_pb_rd_req <= 1'b0;
						// Bound 65C02 peripheral cycle within 1 1.9584 MHz cycle (< 8 ce_15m6 ticks)
						pb_dur_r <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 :
						            (io_ctrl_reg[3:0] >  4'd3) ? 4'd3 : io_ctrl_reg[3:0];
						if (io_ctrl_reg[7:4] != 4'd0) begin
							pb_cnt   <= (io_ctrl_reg[7:4] > 4'd2) ? 4'd2 : io_ctrl_reg[7:4];
							pb_state <= PB_DELAY;
						end else begin
							pb_cnt   <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 :
							            (io_ctrl_reg[3:0] >  4'd3) ? 4'd3 : io_ctrl_reg[3:0];
							pb_state <= PB_STROBE;
						end
					end else if (dma_pb_req) begin
						dma_pb_req <= 1'b0;
						pb_owner   <= PBO_DMA;
						pb_is_wr   <= dma_pb_wr;
						pb_addr_r  <= dma_pb_addr;
						pb_wdata_r <= dma_pb_wdata;
						pb_dur_r   <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 : io_ctrl_reg[3:0];
						if (io_ctrl_reg[7:4] != 4'd0) begin
							pb_cnt   <= io_ctrl_reg[7:4];
							pb_state <= PB_DELAY;
						end else begin
							pb_cnt   <= (io_ctrl_reg[3:0] == 4'd0) ? 4'd1 : io_ctrl_reg[3:0];
							pb_state <= PB_STROBE;
						end
					end
				end

				PB_DELAY: begin
					if (ce_15m6) begin
						if (pb_cnt <= 4'd1) begin
							pb_cnt   <= pb_dur_r;
							pb_state <= PB_STROBE;
						end else begin
							pb_cnt <= pb_cnt - 4'd1;
						end
					end
				end

				PB_STROBE: begin
					if (ce_15m6) begin
						if (pb_cnt <= 4'd1) begin
							pb_rdata_r <= periph_rdata;
							pb_state   <= PB_DONE;
						end else begin
							pb_cnt <= pb_cnt - 4'd1;
						end
					end
				end

				PB_DONE: begin
					case (pb_owner)
						PBO_HOST: host_pb_done <= 1'b1;
						PBO_CPU:  if (!pb_is_wr) cpu_periph_q <= pb_rdata_r;
						PBO_DMA:  dma_pb_done  <= 1'b1;
						default: ;
					endcase
					pb_state <= PB_IDLE;
				end

				default: pb_state <= PB_IDLE;
			endcase
		end
	end

endmodule
