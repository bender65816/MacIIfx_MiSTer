// Apple SCSI DMA ASIC (344S0064-C "GDU" @ $50F0_8000..$50F0_FFFF) with embedded NCR 53C80.
// Reference: NCR 53C80 Datasheet, Apple Guide to the Macintosh Family Hardware 2nd Ed. (GMFH2).
module scsi_dma_344s0064 (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_20m,
	input  wire        ce_10m,           // 10 MHz clock for 32-bit sDTIME watchdog

	// 68030 Slave Port ($50F0_8000..$50F0_FFFF)
	input  wire        scsi_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire [14:0] cpu_addr,         // [14:13]=subwindow, [8:0]=reg offset
	input  wire [31:0] cpu_wdata,
	output wire [31:0] scsi_rdata,
	output wire        scsi_dsack0_n,
	output wire        scsi_dsack1_n,
	output wire        scsi_berr_n,
	output wire        scsi_irq,         // active-high to OSS bit 9

	// 32-bit Bus-Master DMA Port to FMC
	output wire        dma_req,
	output wire        dma_we,
	output wire [31:0] dma_addr,
	output wire  [3:0] dma_be,
	output wire [31:0] dma_wdata,
	input  wire [31:0] dma_rdata,
	input  wire        dma_ack,
	input  wire        dma_berr,

	// Internal SCSI Bus to Virtual Targets
	output wire        bus_rst,
	output wire        bus_sel,
	output wire        bus_bsy_i,
	output wire        bus_atn,
	output wire        bus_ack,
	output wire  [7:0] bus_data_i,
	output wire        bus_data_oe,
	input  wire        bus_bsy_t,
	input  wire        bus_req_t,
	input  wire        bus_msg_t,
	input  wire        bus_cd_t,
	input  wire        bus_io_t,
	input  wire  [7:0] bus_data_t
);

	// DMA transfer direction
	localparam [1:0] DIR_NONE = 2'd0;
	localparam [1:0] DIR_TX   = 2'd1; // RAM -> SCSI (sDMAtx)
	localparam [1:0] DIR_RX   = 2'd2; // SCSI -> RAM (sIDMArx / sTDMArx)

	// Sub-window and register decode
	wire [1:0] subwin     = cpu_addr[14:13];
	wire       is_dma_reg = (subwin == 2'b00) && (cpu_addr[8:7] != 2'b00);
	wire [2:0] dma_reg    = cpu_addr[8:6];
	wire [2:0] reg5380    = cpu_addr[6:4];
	wire       bus_active = scsi_cs && !cpu_as_n && !cpu_ds_n;

	// 68030 byte-enable decode for 32-bit DMA register writes ([3]=D31:24 .. [0]=D7:0)
	reg [3:0] cpu_be;
	always @(*) begin
		case (cpu_siz)
			2'b01:   cpu_be = 4'b1000 >> cpu_addr[1:0];
			2'b10:   cpu_be = 4'b1100 >> cpu_addr[1:0];
			2'b11:   cpu_be = 4'b1110 >> cpu_addr[1:0];
			default: cpu_be = 4'b1111 >> cpu_addr[1:0];
		endcase
	end

	// GDU DMA control & status registers
	reg        dctrl_arbiden; // [12] auto-arbitrate with iARBID when sMR.iARB set
	reg  [2:0] dctrl_arbid;   // [11:9] initiator SCSI ID for auto-arb
	reg        dctrl_wonarb;  // [13] RO: won auto-arbitration
	reg        dctrl_dmaberr; // [8]  RO: bus error during bus-master DMA
	reg        dctrl_timep;   // [7]  RO: sDTIME watchdog expired
	reg        dctrl_test;    // [5]  ASIC test mode
	reg        dctrl_hsken;   // [3]  enable DRQ handshaking on slave pDMA
	reg        dctrl_timeen;  // [2]  enable sDTIME watchdog IRQ
	reg        dctrl_intren;  // [1]  enable scsi_irq to OSS
	reg        dctrl_dmaen;   // [0]  enable 32-bit bus-master DMA

	reg [31:0] reg_dcnt;      // +$0C0 remaining byte count
	reg [31:0] reg_daddr;     // +$100 physical RAM address
	reg [31:0] reg_dtime_rld; // +$140 10 MHz watchdog reload value
	reg [31:0] reg_dtime_cnt; // +$140 live watchdog countdown
	reg [31:0] reg_test;      // +$180 test register

	// Embedded NCR 53C80 registers
	reg  [7:0] reg_odr;       // +$00 W Output Data Register
	reg  [7:0] reg_icr;       // +$10   Initiator Command Register
	reg  [7:0] reg_mr;        // +$20   Mode Register
	reg  [3:0] reg_tcr;       // +$30   Target Command Register
	reg        tcr_last_byte; // +$30[7] R: Last Byte Sent
	reg  [7:0] reg_ser;       // +$40 W Select Enable Register

	reg        bsr_end_dma;   // sBSR[7] End of DMA
	reg        bsr_par_err;   // sBSR[5] Parity Error
	reg        bsr_irq;       // sBSR[4] Interrupt Request Active
	reg        bsr_busy_err;  // sBSR[2] Loss of BSY while MonitorBSY set
	reg        icr_aip;       // sICR[6] R: Arbitration In Progress
	reg        icr_la;        // sICR[5] R: Lost Arbitration

	reg  [1:0] dma_dir;
	reg        dma_ack_int;   // internal /ACK driven by pDMA or bus-master DMA
	reg        prev_bus_bsy;
	reg        prev_pm_irq;
	reg        bm_tx_setup;   // 1-cycle setup for bus-master TX data before /ACK
	reg  [7:0] bm_tx_byte;
	reg        tx_odr_full;   // 53C80 1-byte TX ODR prefetch latch full
	reg        tx_drq_armed;  // 53C80 TX DRQ armed once target enters TX phase

	// 4-byte circular DMA FIFO
	reg  [7:0] fifo_mem [0:3];
	reg  [1:0] fifo_rptr;
	reg  [1:0] fifo_wptr;
	reg  [2:0] fifo_cnt;

	// 68030 slave bus response registers
	reg [31:0] rdata_r;
	reg        dsack0_n_r;
	reg        dsack1_n_r;
	reg        berr_n_r;
	reg        bus_done;

	// 32-bit bus-master FMC interface registers
	reg        dma_req_r;
	reg        dma_we_r;
	reg [31:0] dma_addr_r;
	reg  [3:0] dma_be_r;
	reg [31:0] dma_wdata_r;
	reg  [2:0] dma_xfer_bytes; // 1..4 bytes in current FMC transaction

	// Embedded 53C80 status wires
	wire       icr_rst      = reg_icr[7];
	wire       icr_testmode = reg_icr[6];
	wire       icr_ack      = reg_icr[4];
	wire       icr_bsy      = reg_icr[3];
	wire       icr_sel      = reg_icr[2];
	wire       icr_atn      = reg_icr[1];
	wire       icr_dbus     = reg_icr[0];

	wire       mr_eop_int   = reg_mr[3];
	wire       mr_mon_bsy   = reg_mr[2];
	wire       mr_dma       = reg_mr[1];
	wire       mr_arb       = reg_mr[0];

	wire       bus_bsy_any  = bus_bsy_i | bus_bsy_t;
	wire       phase_match  = ({bus_msg_t, bus_cd_t, bus_io_t} == reg_tcr[2:0]);
	wire       pdma_tx_mode = mr_dma && !dctrl_dmaen && (dma_dir == DIR_TX);
	wire       bsr_drq      = pdma_tx_mode
	                        ? ((tx_drq_armed || (phase_match && bus_req_t)) && !tx_odr_full && !dma_ack_int && !bsr_end_dma)
	                        : (mr_dma && (dma_dir != DIR_NONE) && phase_match && bus_req_t && !dma_ack_int && !bsr_end_dma);
	wire       pm_cond      = mr_dma && (dma_dir != DIR_NONE) && bus_req_t && !phase_match;

	// Slave pDMA access decode
	wire       pdma_en_base = mr_dma && !dctrl_dmaen && (dma_dir != DIR_NONE);
	wire       is_dack_win  = (subwin == 2'b10) || (subwin == 2'b11);
	wire       is_pdma_tx   = pdma_en_base && (dma_dir == DIR_TX) && !cpu_rw && !is_dma_reg &&
	                          (is_dack_win || ((subwin == 2'b00) && (reg5380 == 3'd0)));
	wire       is_pdma_rx   = pdma_en_base && (dma_dir == DIR_RX) && cpu_rw && !is_dma_reg &&
	                          (is_dack_win || ((subwin == 2'b00) && ((reg5380 == 3'd0) || (reg5380 == 3'd6))));
	wire       pdma_hsk     = dctrl_hsken && ((subwin == 2'b00) || (subwin == 2'b11));
	wire       pdma_stalled = bus_active && !bus_done && (is_pdma_tx || is_pdma_rx) &&
	                          pdma_hsk && !bsr_drq;

	// Bus-master DMA active flags
	wire       bm_active    = dctrl_dmaen && mr_dma && (dma_dir != DIR_NONE) && !dctrl_dmaberr;
	wire       bm_rx_active = bm_active && (dma_dir == DIR_RX);
	wire       bm_tx_active = bm_active && (dma_dir == DIR_TX);

	// 53C80 register read mux
	wire [7:0] cdr_val = (icr_testmode || bus_data_oe) ? bus_data_i : bus_data_t;
	wire [7:0] icr_rd  = {icr_rst, icr_aip, icr_la, icr_ack, icr_bsy, icr_sel, icr_atn, icr_dbus};
	wire [7:0] csr_rd  = {bus_rst, bus_bsy_any, bus_req_t, bus_msg_t, bus_cd_t, bus_io_t, bus_sel, 1'b0};
	wire [7:0] bsr_rd  = {bsr_end_dma, bsr_drq, bsr_par_err, bsr_irq, phase_match, bsr_busy_err, bus_atn, bus_ack};

	reg [7:0] reg5380_rd;
	always @(*) begin
		case (reg5380)
			3'd0:    reg5380_rd = cdr_val;
			3'd1:    reg5380_rd = icr_rd;
			3'd2:    reg5380_rd = reg_mr;
			3'd3:    reg5380_rd = {tcr_last_byte, 3'b000, reg_tcr};
			3'd4:    reg5380_rd = csr_rd;
			3'd5:    reg5380_rd = bsr_rd;
			3'd6:    reg5380_rd = bus_data_t;
			default: reg5380_rd = 8'h00; // +$70 sRESET
		endcase
	end

	// sDCTRL read value
	wire [1:0] infifo_cnt = (fifo_cnt >= 3'd4) ? 2'd3 : fifo_cnt[1:0];
	wire [31:0] dctrl_rd  = {
		16'h0000,
		infifo_cnt,          // [15:14] iINFIFO
		dctrl_wonarb,        // [13]    bWONARB
		dctrl_arbiden,       // [12]    bARBIDEN
		dctrl_arbid,         // [11:9]  iARBID
		dctrl_dmaberr,       // [8]     bDMABERR
		dctrl_timep,         // [7]     bTIMEP
		bsr_irq,             // [6]     bSCSIP
		dctrl_test,          // [5]     bTEST
		(fifo_cnt != 3'd0),  // [4]     bFIFO (R)
		dctrl_hsken,         // [3]     bHSKEN
		dctrl_timeen,        // [2]     bTIMEEN
		dctrl_intren,        // [1]     bINTREN
		dctrl_dmaen          // [0]     bDMAEN
	};

	reg [31:0] dma_reg_rd;
	always @(*) begin
		case (dma_reg)
			3'b010:  dma_reg_rd = dctrl_rd;      // +$080 sDCTRL
			3'b011:  dma_reg_rd = reg_dcnt;      // +$0C0 sDCNT
			3'b100:  dma_reg_rd = reg_daddr;     // +$100 sDADDR
			3'b101:  dma_reg_rd = reg_dtime_cnt; // +$140 sDTIME
			3'b110:  dma_reg_rd = reg_test;      // +$180 sTEST
			default: dma_reg_rd = 32'h0000_0000;
		endcase
	end

	// Bus-master DMA alignment & byte-count helpers
	wire [2:0]  word_rem    = 3'd4 - {1'b0, reg_daddr[1:0]};
	wire [31:0] tx_need     = (reg_dcnt > {29'd0, fifo_cnt}) ? (reg_dcnt - {29'd0, fifo_cnt}) : 32'd0;
	wire [2:0]  tx_need_cap = (tx_need > 32'd4) ? 3'd4 : tx_need[2:0];
	wire [2:0]  tx_want     = (tx_need_cap < word_rem) ? tx_need_cap : word_rem;
	wire [2:0]  fifo_free   = 3'd4 - fifo_cnt;

	wire        rx_flush_end = (reg_dcnt == 32'd0) || !bus_bsy_t || (bus_req_t && !phase_match);
	wire        rx_can_flush = (fifo_cnt >= word_rem) || (rx_flush_end && (fifo_cnt != 3'd0));
	wire [2:0]  rx_send_n    = (fifo_cnt < word_rem) ? fifo_cnt : word_rem;

	// Build big-endian DMA write word and byte enables from FIFO head
	wire [7:0] fb0 = fifo_mem[fifo_rptr];
	wire [7:0] fb1 = fifo_mem[fifo_rptr + 2'd1];
	wire [7:0] fb2 = fifo_mem[fifo_rptr + 2'd2];
	wire [7:0] fb3 = fifo_mem[fifo_rptr + 2'd3];

	reg [31:0] rx_wdata_mux;
	reg  [3:0] rx_be_mux;
	always @(*) begin
		rx_wdata_mux = 32'h0000_0000;
		rx_be_mux    = 4'b0000;
		case (reg_daddr[1:0])
			2'd0: begin
				rx_wdata_mux = {fb0, fb1, fb2, fb3};
				case (rx_send_n)
					3'd1:    rx_be_mux = 4'b1000;
					3'd2:    rx_be_mux = 4'b1100;
					3'd3:    rx_be_mux = 4'b1110;
					default: rx_be_mux = 4'b1111;
				endcase
			end
			2'd1: begin
				rx_wdata_mux = {8'h00, fb0, fb1, fb2};
				case (rx_send_n)
					3'd1:    rx_be_mux = 4'b0100;
					3'd2:    rx_be_mux = 4'b0110;
					default: rx_be_mux = 4'b0111;
				endcase
			end
			2'd2: begin
				rx_wdata_mux = {16'h0000, fb0, fb1};
				rx_be_mux    = (rx_send_n == 3'd1) ? 4'b0010 : 4'b0011;
			end
			default: begin
				rx_wdata_mux = {24'h000000, fb0};
				rx_be_mux    = 4'b0001;
			end
		endcase
	end

	// Extract bytes from big-endian FMC dma_rdata starting at reg_daddr[1:0]
	reg [7:0] rd_b0, rd_b1, rd_b2, rd_b3;
	always @(*) begin
		case (reg_daddr[1:0])
			2'd0: begin
				rd_b0 = dma_rdata[31:24];
				rd_b1 = dma_rdata[23:16];
				rd_b2 = dma_rdata[15:8];
				rd_b3 = dma_rdata[7:0];
			end
			2'd1: begin
				rd_b0 = dma_rdata[23:16];
				rd_b1 = dma_rdata[15:8];
				rd_b2 = dma_rdata[7:0];
				rd_b3 = 8'h00;
			end
			2'd2: begin
				rd_b0 = dma_rdata[15:8];
				rd_b1 = dma_rdata[7:0];
				rd_b2 = 8'h00;
				rd_b3 = 8'h00;
			end
			default: begin
				rd_b0 = dma_rdata[7:0];
				rd_b1 = 8'h00;
				rd_b2 = 8'h00;
				rd_b3 = 8'h00;
			end
		endcase
	end

	// Watchdog active condition
	wire wd_running = dctrl_timeen || pdma_stalled || (bm_active && (reg_dcnt != 32'd0));

	always @(posedge clk_40) begin
		if (reset) begin
			dctrl_arbiden  <= 1'b0;
			dctrl_arbid    <= 3'd7;
			dctrl_wonarb   <= 1'b0;
			dctrl_dmaberr  <= 1'b0;
			dctrl_timep    <= 1'b0;
			dctrl_test     <= 1'b0;
			dctrl_hsken    <= 1'b0;
			dctrl_timeen   <= 1'b0;
			dctrl_intren   <= 1'b0;
			dctrl_dmaen    <= 1'b0;
			reg_dcnt       <= 32'd0;
			reg_daddr      <= 32'd0;
			reg_dtime_rld  <= 32'hFFFF_FFFF;
			reg_dtime_cnt  <= 32'hFFFF_FFFF;
			reg_test       <= 32'd0;
			reg_odr        <= 8'h00;
			reg_icr        <= 8'h00;
			reg_mr         <= 8'h00;
			reg_tcr        <= 4'h0;
			tcr_last_byte  <= 1'b0;
			reg_ser        <= 8'h00;
			bsr_end_dma    <= 1'b0;
			bsr_par_err    <= 1'b0;
			bsr_irq        <= 1'b0;
			bsr_busy_err   <= 1'b0;
			icr_aip        <= 1'b0;
			icr_la         <= 1'b0;
			dma_dir        <= DIR_NONE;
			dma_ack_int    <= 1'b0;
			prev_bus_bsy   <= 1'b0;
			prev_pm_irq    <= 1'b0;
			bm_tx_setup    <= 1'b0;
			bm_tx_byte     <= 8'h00;
			tx_odr_full    <= 1'b0;
			tx_drq_armed   <= 1'b0;
			fifo_mem[0]    <= 8'h00;
			fifo_mem[1]    <= 8'h00;
			fifo_mem[2]    <= 8'h00;
			fifo_mem[3]    <= 8'h00;
			fifo_rptr      <= 2'd0;
			fifo_wptr      <= 2'd0;
			fifo_cnt       <= 3'd0;
			rdata_r        <= 32'h0000_0000;
			dsack0_n_r     <= 1'b1;
			dsack1_n_r     <= 1'b1;
			berr_n_r       <= 1'b1;
			bus_done       <= 1'b0;
			dma_req_r      <= 1'b0;
			dma_we_r       <= 1'b0;
			dma_addr_r     <= 32'h0000_0000;
			dma_be_r       <= 4'h0;
			dma_wdata_r    <= 32'h0000_0000;
			dma_xfer_bytes <= 3'd0;
		end else begin
			prev_bus_bsy <= bus_bsy_any;
			prev_pm_irq  <= pm_cond;

			if (pdma_tx_mode && phase_match && bus_req_t)
				tx_drq_armed <= 1'b1;

			// Slave pDMA TX 1-byte ODR prefetch -> SCSI /ACK handshake
			if (pdma_tx_mode && tx_odr_full && phase_match && bus_req_t && !dma_ack_int)
				dma_ack_int <= 1'b1;

			// Release internal /ACK once target deasserts /REQ
			if (dma_ack_int && !bus_req_t) begin
				dma_ack_int <= 1'b0;
				if (mr_dma && (dma_dir == DIR_TX)) begin
					tx_odr_full   <= 1'b0;
					tcr_last_byte <= 1'b1;
				end
				// If bus-master TX just finished the final byte, raise End-of-DMA
				if (bm_tx_active && (reg_dcnt == 32'd0) && !bsr_end_dma) begin
					bsr_end_dma <= 1'b1;
					if (mr_eop_int)
						bsr_irq <= 1'b1;
				end
			end

			// 53C80 phase-mismatch IRQ during DMA mode
			if (pm_cond && !prev_pm_irq)
				bsr_irq <= 1'b1;

			// 53C80 MonitorBSY loss-of-BSY detection
			if (mr_mon_bsy && prev_bus_bsy && !bus_bsy_any) begin
				bsr_busy_err  <= 1'b1;
				bsr_irq       <= 1'b1;
				reg_mr[1]     <= 1'b0;
				tcr_last_byte <= 1'b0;
				tx_odr_full   <= 1'b0;
				tx_drq_armed  <= 1'b0;
				dma_dir       <= DIR_NONE;
				dma_ack_int   <= 1'b0;
			end

			// 10 MHz sDTIME watchdog countdown (sDTIME == 0 stops timer)
			if (ce_10m && wd_running && (reg_dtime_cnt != 32'd0)) begin
				if (reg_dtime_cnt == 32'd1) begin
					reg_dtime_cnt <= 32'd0;
					dctrl_timep   <= 1'b1;
				end else begin
					reg_dtime_cnt <= reg_dtime_cnt - 32'd1;
				end
			end

			// 32-bit Bus-Master DMA FMC completion
			if (dma_req_r) begin
				if (dma_berr) begin
					dma_req_r     <= 1'b0;
					dctrl_dmaberr <= 1'b1;
				end else if (dma_ack) begin
					dma_req_r     <= 1'b0;
					reg_dtime_cnt <= reg_dtime_rld;
					reg_daddr     <= reg_daddr + {29'd0, dma_xfer_bytes};
					if (dma_we_r) begin
						// Completed SCSI -> RAM flush
						fifo_rptr <= fifo_rptr + dma_xfer_bytes[1:0];
						fifo_cnt  <= fifo_cnt - dma_xfer_bytes;
						if ((reg_dcnt == 32'd0) && (fifo_cnt == dma_xfer_bytes) && !bsr_end_dma) begin
							bsr_end_dma <= 1'b1;
							if (mr_eop_int)
								bsr_irq <= 1'b1;
						end
					end else begin
						// Completed RAM -> SCSI prefetch
						if (dma_xfer_bytes >= 3'd1) fifo_mem[fifo_wptr]        <= rd_b0;
						if (dma_xfer_bytes >= 3'd2) fifo_mem[fifo_wptr + 2'd1] <= rd_b1;
						if (dma_xfer_bytes >= 3'd3) fifo_mem[fifo_wptr + 2'd2] <= rd_b2;
						if (dma_xfer_bytes >= 3'd4) fifo_mem[fifo_wptr + 2'd3] <= rd_b3;
						fifo_wptr <= fifo_wptr + dma_xfer_bytes[1:0];
						fifo_cnt  <= fifo_cnt + dma_xfer_bytes;
					end
				end
			end else if (bm_active) begin
				// Bus-Master SCSI -> RAM (Data In)
				if (bm_rx_active) begin
					// Start FMC write when aligned word ready or tail/phase-end flush needed
					if (rx_can_flush) begin
						dma_req_r      <= 1'b1;
						dma_we_r       <= 1'b1;
						dma_addr_r     <= {reg_daddr[31:2], 2'b00};
						dma_be_r       <= rx_be_mux;
						dma_wdata_r    <= rx_wdata_mux;
						dma_xfer_bytes <= rx_send_n;
					end else if (bsr_drq && (reg_dcnt != 32'd0) && (fifo_cnt < 3'd4)) begin
						// Handshake one byte from SCSI bus into FIFO
						fifo_mem[fifo_wptr] <= bus_data_t;
						fifo_wptr           <= fifo_wptr + 2'd1;
						fifo_cnt            <= fifo_cnt + 3'd1;
						reg_dcnt            <= reg_dcnt - 32'd1;
						dma_ack_int         <= 1'b1;
					end
				end
				// Bus-Master RAM -> SCSI (Data Out)
				else if (bm_tx_active) begin
					if (bm_tx_setup) begin
						// Data is now stable on bus_data_i; assert /ACK
						bm_tx_setup <= 1'b0;
						dma_ack_int <= 1'b1;
					end else if ((tx_want != 3'd0) && (fifo_free >= tx_want)) begin
						// Prefetch up to word boundary from FMC
						dma_req_r      <= 1'b1;
						dma_we_r       <= 1'b0;
						dma_addr_r     <= {reg_daddr[31:2], 2'b00};
						dma_be_r       <= 4'b1111;
						dma_wdata_r    <= 32'h0000_0000;
						dma_xfer_bytes <= tx_want;
					end else if (bsr_drq && (reg_dcnt != 32'd0) && (fifo_cnt != 3'd0)) begin
						// Present next FIFO byte on SCSI bus, assert /ACK next cycle
						bm_tx_byte    <= fifo_mem[fifo_rptr];
						fifo_rptr     <= fifo_rptr + 2'd1;
						fifo_cnt      <= fifo_cnt - 3'd1;
						reg_dcnt      <= reg_dcnt - 32'd1;
						bm_tx_setup   <= 1'b1;
						tcr_last_byte <= 1'b0;
					end
				end
			end

			// 68030 slave bus cycle
			if (!bus_active) begin
				dsack0_n_r <= 1'b1;
				dsack1_n_r <= 1'b1;
				berr_n_r   <= 1'b1;
				bus_done   <= 1'b0;
			end else if (!bus_done) begin
				if (is_dma_reg) begin
					// 32-bit GDU DMA register access
					dsack0_n_r <= 1'b0;
					dsack1_n_r <= 1'b0;
					bus_done   <= 1'b1;
					if (cpu_rw) begin
						rdata_r <= dma_reg_rd;
					end else begin
						case (dma_reg)
							3'b010: begin // +$080 sDCTRL
								if (cpu_be[1]) begin
									dctrl_arbiden <= cpu_wdata[12];
									dctrl_arbid   <= cpu_wdata[11:9];
									if (!cpu_wdata[12])
										dctrl_wonarb <= 1'b0;
								end
								if (cpu_be[0]) begin
									dctrl_test   <= cpu_wdata[5];
									dctrl_hsken  <= cpu_wdata[3];
									dctrl_timeen <= cpu_wdata[2];
									dctrl_intren <= cpu_wdata[1];
									dctrl_dmaen  <= cpu_wdata[0];
									if (cpu_wdata[4]) begin
										// bRESET: soft-reset DMA engine and FIFO
										dctrl_dmaberr <= 1'b0;
										dctrl_timep   <= 1'b0;
										dma_req_r     <= 1'b0;
										bm_tx_setup   <= 1'b0;
										tx_odr_full   <= 1'b0;
										tx_drq_armed  <= 1'b0;
										fifo_rptr     <= 2'd0;
										fifo_wptr     <= 2'd0;
										fifo_cnt      <= 3'd0;
									end
								end
							end
							3'b011: begin // +$0C0 sDCNT
								if (cpu_be[3]) reg_dcnt[31:24] <= cpu_wdata[31:24];
								if (cpu_be[2]) reg_dcnt[23:16] <= cpu_wdata[23:16];
								if (cpu_be[1]) reg_dcnt[15:8]  <= cpu_wdata[15:8];
								if (cpu_be[0]) reg_dcnt[7:0]   <= cpu_wdata[7:0];
							end
							3'b100: begin // +$100 sDADDR
								if (cpu_be[3]) reg_daddr[31:24] <= cpu_wdata[31:24];
								if (cpu_be[2]) reg_daddr[23:16] <= cpu_wdata[23:16];
								if (cpu_be[1]) reg_daddr[15:8]  <= cpu_wdata[15:8];
								if (cpu_be[0]) reg_daddr[7:0]   <= cpu_wdata[7:0];
							end
							3'b101: begin // +$140 sDTIME (clears bTIMEP)
								if (cpu_be[3]) begin
									reg_dtime_rld[31:24] <= cpu_wdata[31:24];
									reg_dtime_cnt[31:24] <= cpu_wdata[31:24];
								end
								if (cpu_be[2]) begin
									reg_dtime_rld[23:16] <= cpu_wdata[23:16];
									reg_dtime_cnt[23:16] <= cpu_wdata[23:16];
								end
								if (cpu_be[1]) begin
									reg_dtime_rld[15:8]  <= cpu_wdata[15:8];
									reg_dtime_cnt[15:8]  <= cpu_wdata[15:8];
								end
								if (cpu_be[0]) begin
									reg_dtime_rld[7:0]   <= cpu_wdata[7:0];
									reg_dtime_cnt[7:0]   <= cpu_wdata[7:0];
								end
								dctrl_timep <= 1'b0;
							end
							3'b110: begin // +$180 sTEST
								if (cpu_be[3]) reg_test[31:24] <= cpu_wdata[31:24];
								if (cpu_be[2]) reg_test[23:16] <= cpu_wdata[23:16];
								if (cpu_be[1]) reg_test[15:8]  <= cpu_wdata[15:8];
								if (cpu_be[0]) reg_test[7:0]   <= cpu_wdata[7:0];
							end
							default: ;
						endcase
					end
				end else if ((is_pdma_rx || is_pdma_tx) && pdma_hsk) begin
					// Handshaked slave pDMA: wait for DRQ, or /BERR if sDTIME expires
					if (bsr_drq) begin
						dsack0_n_r    <= 1'b0;
						dsack1_n_r    <= 1'b1;
						bus_done      <= 1'b1;
						reg_dtime_cnt <= reg_dtime_rld;
						if (is_pdma_rx) begin
							rdata_r     <= {4{bus_data_t}};
							dma_ack_int <= 1'b1;
						end else begin
							reg_odr       <= cpu_wdata[31:24];
							tx_odr_full   <= 1'b1;
							tcr_last_byte <= 1'b0;
						end
					end else if (dctrl_timep) begin
						berr_n_r    <= 1'b0;
						bus_done    <= 1'b1;
					end
				end else begin
					// 8-bit NCR 53C80 register or unhandshaked /DACK pDMA access
					dsack0_n_r <= 1'b0;
					dsack1_n_r <= 1'b1;
					bus_done   <= 1'b1;
					if (cpu_rw) begin
						if (is_dack_win) begin
							rdata_r <= {4{bus_data_t}};
							if (is_pdma_rx && bus_req_t)
								dma_ack_int <= 1'b1;
						end else begin
							rdata_r <= {4{reg5380_rd}};
							if (reg5380 == 3'd7) begin
								// +$70 sRESET: clear IRQ, parity error, busy error
								bsr_irq      <= 1'b0;
								bsr_par_err  <= 1'b0;
								bsr_busy_err <= 1'b0;
							end else if (is_pdma_rx && bus_req_t) begin
								dma_ack_int <= 1'b1;
							end
						end
					end else begin
						if (is_dack_win) begin
							reg_odr <= cpu_wdata[31:24];
							if (is_pdma_tx) begin
								tx_odr_full   <= 1'b1;
								tcr_last_byte <= 1'b0;
							end
						end else begin
							case (reg5380)
								3'd0: begin // +$00 sODR
									reg_odr <= cpu_wdata[31:24];
									if (is_pdma_tx) begin
										tx_odr_full   <= 1'b1;
										tcr_last_byte <= 1'b0;
									end
								end
								3'd1: begin // +$10 sICR
									reg_icr <= cpu_wdata[31:24];
									if (cpu_wdata[31] && !reg_icr[7]) begin
										// AssertRST rising edge raises IRQ and aborts DMA
										bsr_irq       <= 1'b1;
										bsr_end_dma   <= 1'b0;
										reg_mr[1]     <= 1'b0;
										tcr_last_byte <= 1'b0;
										tx_odr_full   <= 1'b0;
										tx_drq_armed  <= 1'b0;
										dma_dir       <= DIR_NONE;
										dma_ack_int   <= 1'b0;
										bm_tx_setup   <= 1'b0;
									end
								end
								3'd2: begin // +$20 sMR
									reg_mr <= cpu_wdata[31:24];
									if (!cpu_wdata[25]) begin
										// Clearing sMR.iDMA exits DMA mode
										dma_dir       <= DIR_NONE;
										dma_ack_int   <= 1'b0;
										bsr_end_dma   <= 1'b0;
										tcr_last_byte <= 1'b0;
										tx_odr_full   <= 1'b0;
										tx_drq_armed  <= 1'b0;
										bm_tx_setup   <= 1'b0;
									end
									if (cpu_wdata[24]) begin
										// sMR.iARB = 1: start arbitration
										icr_aip <= 1'b1;
										icr_la  <= 1'b0;
										if (dctrl_arbiden)
											dctrl_wonarb <= 1'b1;
									end else begin
										icr_aip      <= 1'b0;
										icr_la       <= 1'b0;
										dctrl_wonarb <= 1'b0;
									end
								end
								3'd3: begin // +$30 sTCR
									reg_tcr <= cpu_wdata[27:24];
								end
								3'd4: begin // +$40 sSER
									reg_ser <= cpu_wdata[31:24];
								end
								3'd5: begin // +$50 sDMAtx
									dma_dir       <= DIR_TX;
									bsr_end_dma   <= 1'b0;
									tcr_last_byte <= 1'b0;
									tx_odr_full   <= 1'b0;
									tx_drq_armed  <= 1'b0;
									bm_tx_setup   <= 1'b0;
								end
								3'd6: begin // +$60 sTDMArx
									dma_dir      <= DIR_RX;
									bsr_end_dma  <= 1'b0;
									tx_odr_full  <= 1'b0;
									tx_drq_armed <= 1'b0;
								end
								3'd7: begin // +$70 sIDMArx
									dma_dir      <= DIR_RX;
									bsr_end_dma  <= 1'b0;
									tx_odr_full  <= 1'b0;
									tx_drq_armed <= 1'b0;
								end
							endcase
						end
					end
				end
			end
		end
	end

	// Outputs
	assign scsi_rdata    = rdata_r;
	assign scsi_dsack0_n = dsack0_n_r;
	assign scsi_dsack1_n = dsack1_n_r;
	assign scsi_berr_n   = berr_n_r;
	assign scsi_irq      = dctrl_intren && (bsr_irq || (dctrl_timeen && dctrl_timep) || dctrl_dmaberr);

	assign dma_req       = dma_req_r;
	assign dma_we        = dma_we_r;
	assign dma_addr      = dma_addr_r;
	assign dma_be        = dma_be_r;
	assign dma_wdata     = dma_wdata_r;

	assign bus_rst       = icr_rst;
	assign bus_sel       = icr_sel;
	assign bus_bsy_i     = icr_bsy | mr_arb;
	assign bus_atn       = icr_atn;
	assign bus_ack       = icr_ack | dma_ack_int;
	assign bus_data_oe   = icr_dbus | mr_arb | (mr_dma && (dma_dir == DIR_TX) && !bus_io_t);
	assign bus_data_i    = (mr_arb && dctrl_arbiden && !icr_sel) ? (8'h01 << dctrl_arbid) :
	                       (bm_tx_active && (bm_tx_setup || dma_ack_int)) ? bm_tx_byte : reg_odr;

	wire _unused_ok = &{1'b0, ce_20m, cpu_addr[12:9], cpu_addr[3:2], reg_icr[5], reg_ser};

endmodule
