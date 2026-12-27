// Apple BIU30 (344S0074-A) NuBus Interface Unit ($50F1_8000 & $9000_0000..$FFFF_FFFF).
module iifx_biu30 (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_10m,
	input  wire        cfg_nubus_fast
`ifdef VERILATOR
	                                  = 1'b0
`endif
	,

	// BIU30 local status/control register ($50F1_8000..$50F1_9FFF, D25:24)
	input  wire        reg_cs,
	input  wire        reg_as_n,
	input  wire        reg_ds_n,
	input  wire        reg_rw,
	input  wire  [1:0] reg_din_d25_24,
	output wire  [1:0] reg_dout_d25_24,
	output wire        reg_sterm_n,

	// CPU -> NuBus space ($9000_0000..$FFFF_FFFF, fc != 3'b111)
	input  wire        cpu_nubus_sel,
	input  wire [31:0] cpu_addr,
	input  wire  [1:0] cpu_siz,
	input  wire        cpu_rw,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] cpu_rdata,
	output wire        cpu_dsack0_n,
	output wire        cpu_dsack1_n,
	output wire        cpu_berr_n,

	// NuBus Slot $9 Standard Slot Port ($F900_0000..$F9FF_FFFF, big-endian byte-lane normalized)
	output wire        slot9_req,
	output wire        slot9_we,
	output wire [23:0] slot9_addr,      // offset within 16 MB slot space ($00_0000..$FF_FFFF)
	output wire  [3:0] slot9_be,        // [3]=cpu D31:24 (byte +0), [0]=cpu D7:0 (byte +3)
	output wire [31:0] slot9_wdata,     // cpu big-endian lane data
	input  wire [31:0] slot9_rdata,     // cpu big-endian lane data
	input  wire        slot9_ack,
	input  wire        slot9_berr
);
	typedef enum logic [2:0] {
		ST_IDLE         = 3'd0,
		ST_SLOT9_WAIT   = 3'd1,
		ST_TIMEOUT_WAIT = 3'd2,
		ST_DONE_ACK     = 3'd3,
		ST_DONE_BERR    = 3'd4,
		ST_PW_ACCEPT    = 3'd5
	} state_t;

	state_t      state;
	logic        bus_lock;
	logic  [1:0] last_tm;       // 00=Complete, 01=Error, 10=Bus Timeout, 11=Try Again
	logic  [2:0] to_cnt;
	logic [31:0] rdata_latched;

	// 1-longword posted Slot $9 write latch & 10 MHz NuBus transaction pacer
	logic        pw_busy;
	logic        pw_req_r;
	logic        pw_ack_seen;
	logic [23:0] pw_addr;
	logic  [3:0] pw_be;
	logic [31:0] pw_wdata;

	logic        rd_req_r;
	logic        rd_ack_seen;
	logic        rd_berr_seen;

	logic  [3:0] nb_ce_cnt;
	logic  [5:0] nb_clk_cnt;
	logic  [3:0] nb_req_ce;
	logic  [5:0] nb_req_clk;

	// Local register ($50F1_8000..$50F1_9FFF): hold status read while posted write is in flight
	assign reg_sterm_n     = !(reg_cs && !reg_as_n && !pw_busy);
	assign reg_dout_d25_24 = last_tm;

	// NuBus slot decode
	wire slot0_sel = (cpu_addr[31:24] == 8'hF0);
	wire slot9_sel = (cpu_addr[31:24] == 8'hF9);
	wire bus_active = cpu_nubus_sel && !cpu_as_n;

	// MC68030 32-bit dynamic bus sizing byte-enable decode
	logic [3:0] be_dec;
	always_comb begin
		case ({cpu_siz, cpu_addr[1:0]})
			// Byte (SIZ = 01)
			4'b01_00: be_dec = 4'b1000;
			4'b01_01: be_dec = 4'b0100;
			4'b01_10: be_dec = 4'b0010;
			4'b01_11: be_dec = 4'b0001;
			// Word (SIZ = 10)
			4'b10_00: be_dec = 4'b1100;
			4'b10_01: be_dec = 4'b0110;
			4'b10_10: be_dec = 4'b0011;
			4'b10_11: be_dec = 4'b0001;
			// 3-Byte (SIZ = 11)
			4'b11_00: be_dec = 4'b1110;
			4'b11_01: be_dec = 4'b0111;
			4'b11_10: be_dec = 4'b0011;
			4'b11_11: be_dec = 4'b0001;
			// Long (SIZ = 00)
			4'b00_00: be_dec = 4'b1111;
			4'b00_01: be_dec = 4'b0111;
			4'b00_10: be_dec = 4'b0011;
			4'b00_11: be_dec = 4'b0001;
		endcase
	end

	// Slot $9 VRAM (+$00_0000..+$1F_FFFF) vs control/CLUT/ROM (+$20_0000..+$FF_FFFF)
	wire       addr_is_vram = (cpu_addr[23:21] == 3'b000);
	wire [3:0] wr_target_ce  = cfg_nubus_fast ? 4'd2 : (addr_is_vram ? 4'd9  : 4'd4);
	wire [5:0] wr_target_clk = cfg_nubus_fast ? 6'd7 : (addr_is_vram ? 6'd35 : 6'd15);
	wire [3:0] rd_target_ce  = cfg_nubus_fast ? 4'd2 : (addr_is_vram ? 4'd12 : 4'd5);
	wire [5:0] rd_target_clk = cfg_nubus_fast ? 6'd7 : (addr_is_vram ? 6'd47 : 6'd19);

	wire [3:0] nb_next_ce   = (nb_ce_cnt == 4'd15) ? 4'd15 : (nb_ce_cnt + {3'b000, ce_10m});
	wire [5:0] nb_next_clk  = (nb_clk_cnt == 6'd63) ? 6'd63 : (nb_clk_cnt + 6'd1);
	wire       nb_pace_done = (nb_next_ce >= nb_req_ce) && (nb_clk_cnt >= nb_req_clk);

	wire       pw_resp_done = pw_ack_seen || (pw_req_r && (slot9_ack || slot9_berr));
	wire       pw_done_now  = pw_busy && pw_resp_done && nb_pace_done;
	wire       pw_can_issue = !pw_busy || (pw_done_now && pw_ack_seen);

	wire       rd_has_ack   = rd_ack_seen  || (rd_req_r && slot9_ack);
	wire       rd_has_berr  = rd_berr_seen || (rd_req_r && slot9_berr);

	assign slot9_req   = pw_busy ? pw_req_r : ((state == ST_SLOT9_WAIT) && rd_req_r);
	assign slot9_we    = pw_busy;
	assign slot9_addr  = pw_busy ? pw_addr  : {cpu_addr[23:2], 2'b00};
	assign slot9_be    = pw_busy ? pw_be    : be_dec;
	assign slot9_wdata = pw_busy ? pw_wdata : cpu_wdata;

	assign cpu_rdata    = rdata_latched;
	assign cpu_dsack0_n = !(bus_active && (state == ST_DONE_ACK));
	assign cpu_dsack1_n = !(bus_active && (state == ST_DONE_ACK));
	assign cpu_berr_n   = !(bus_active && (slot0_sel || (state == ST_DONE_BERR)));

	always_ff @(posedge clk_40) begin
		if (reset) begin
			state         <= ST_IDLE;
			bus_lock      <= 1'b1;
			last_tm       <= 2'b00;
			to_cnt        <= 3'd0;
			rdata_latched <= 32'h0;
			pw_busy       <= 1'b0;
			pw_req_r      <= 1'b0;
			pw_ack_seen   <= 1'b0;
			pw_addr       <= 24'h0;
			pw_be         <= 4'h0;
			pw_wdata      <= 32'h0;
			rd_req_r      <= 1'b0;
			rd_ack_seen   <= 1'b0;
			rd_berr_seen  <= 1'b0;
			nb_ce_cnt     <= 4'd0;
			nb_clk_cnt    <= 6'd0;
			nb_req_ce     <= 4'd2;
			nb_req_clk    <= 6'd7;
		end else begin
			// Local register write: latch Bus Lock (D24) once any posted write finishes
			if (reg_cs && !reg_as_n && !reg_ds_n && !reg_rw && !pw_busy)
				bus_lock <= reg_din_d25_24[0];

			// Background posted write progress & 10 MHz NuBus pacing
			if (pw_busy) begin
				nb_ce_cnt  <= nb_next_ce;
				nb_clk_cnt <= nb_next_clk;
				if (pw_req_r && (slot9_ack || slot9_berr)) begin
					pw_req_r    <= 1'b0;
					pw_ack_seen <= 1'b1;
					if (slot9_ack)
						rdata_latched <= slot9_rdata;
					if (slot9_berr)
						last_tm <= 2'b10;
				end
				if (pw_done_now)
					pw_busy <= 1'b0;
			end

			case (state)
				ST_IDLE: begin
					if (bus_active) begin
						if (slot0_sel) begin
							last_tm <= 2'b01;
							state   <= ST_DONE_BERR;
						end else if (pw_can_issue) begin
							if (slot9_sel) begin
								if (!cpu_ds_n) begin
									if (!cpu_rw) begin
										pw_busy     <= 1'b1;
										pw_req_r    <= 1'b1;
										pw_ack_seen <= 1'b0;
										pw_addr     <= {cpu_addr[23:2], 2'b00};
										pw_be       <= be_dec;
										pw_wdata    <= cpu_wdata;
										nb_ce_cnt   <= 4'd0;
										nb_clk_cnt  <= 6'd0;
										nb_req_ce   <= wr_target_ce;
										nb_req_clk  <= wr_target_clk;
										last_tm     <= 2'b00;
										state       <= cfg_nubus_fast ? ST_DONE_ACK : ST_PW_ACCEPT;
									end else begin
										rd_req_r     <= 1'b1;
										rd_ack_seen  <= 1'b0;
										rd_berr_seen <= 1'b0;
										nb_ce_cnt    <= 4'd0;
										nb_clk_cnt   <= 6'd0;
										nb_req_ce    <= rd_target_ce;
										nb_req_clk   <= rd_target_clk;
										state        <= ST_SLOT9_WAIT;
									end
								end
							end else begin
								to_cnt <= 3'd0;
								state  <= ST_TIMEOUT_WAIT;
							end
						end
					end
				end

				ST_SLOT9_WAIT: begin
					if (!bus_active) begin
						rd_req_r <= 1'b0;
						state    <= ST_IDLE;
					end else begin
						nb_ce_cnt  <= nb_next_ce;
						nb_clk_cnt <= nb_next_clk;
						if (rd_req_r && slot9_ack) begin
							rd_req_r      <= 1'b0;
							rd_ack_seen   <= 1'b1;
							rdata_latched <= slot9_rdata;
						end else if (rd_req_r && slot9_berr) begin
							rd_req_r     <= 1'b0;
							rd_berr_seen <= 1'b1;
						end

						if ((rd_has_ack || rd_has_berr) && nb_pace_done) begin
							if (rd_has_berr) begin
								last_tm <= 2'b10;
								state   <= ST_DONE_BERR;
							end else begin
								last_tm <= 2'b00;
								state   <= ST_DONE_ACK;
							end
						end
					end
				end

				ST_TIMEOUT_WAIT: begin
					if (!bus_active) begin
						state <= ST_IDLE;
					end else if (ce_10m) begin
						if (to_cnt == 3'd3) begin
							last_tm <= 2'b10;
							state   <= ST_DONE_BERR;
						end else begin
							to_cnt <= to_cnt + 3'd1;
						end
					end
				end

				ST_PW_ACCEPT: begin
					state <= bus_active ? ST_DONE_ACK : ST_IDLE;
				end

				ST_DONE_ACK,
				ST_DONE_BERR: begin
					if (!bus_active)
						state <= ST_IDLE;
				end

				default: state <= ST_IDLE;
			endcase
		end
	end

	wire _unused_ok = &{1'b0, bus_lock, reg_din_d25_24[1]};
endmodule
