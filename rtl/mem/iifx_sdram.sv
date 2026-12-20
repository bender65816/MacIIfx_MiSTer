// MiSTer 128 MB SDR SDRAM controller (single- & dual-rank, 80 MHz, burst-8 = 16-byte line read).
module iifx_sdram (
	input  wire        clk_80,
	input  wire        clk_ram_ph,
	input  wire        init,

	// Physical MiSTer SDRAM interface
	inout  wire [15:0] SDRAM_DQ,
	output wire [12:0] SDRAM_A,
	output wire        SDRAM_DQML,
	output wire        SDRAM_DQMH,
	output wire  [1:0] SDRAM_BA,
	output wire        SDRAM_nCS,
	output wire        SDRAM_nWE,
	output wire        SDRAM_nRAS,
	output wire        SDRAM_nCAS,
	output wire        SDRAM_CKE,
	output wire        SDRAM_CLK,

	// FMC client port (16-byte = 4-longword burst read, 32-bit byte-enabled write)
	input  wire        rd_req,
	input  wire        wr_req,
	input  wire [26:2] addr,
	input  wire  [3:0] be,               // [3]=D31:24 .. [0]=D7:0
	input  wire [31:0] wdata,
	output wire        ack,
	output wire        rvalid,
	output wire  [1:0] rword_idx,
	output wire [31:0] rdata,
	output wire        ready
);
	localparam logic [2:0] CMD_NOP          = 3'b111;
	localparam logic [2:0] CMD_ACTIVE       = 3'b011;
	localparam logic [2:0] CMD_READ         = 3'b101;
	localparam logic [2:0] CMD_WRITE        = 3'b100;
	localparam logic [2:0] CMD_PRECHARGE    = 3'b010;
	localparam logic [2:0] CMD_AUTO_REFRESH = 3'b001;
	localparam logic [2:0] CMD_LOAD_MODE    = 3'b000;

	// Mode register: NO_WRITE_BURST=1, OP_MODE=00, CAS_LATENCY=2, SEQUENTIAL=0, BL=8 (011)
	localparam logic [12:0] MODE_REG        = {3'b000, 1'b1, 2'b00, 3'd2, 1'b0, 3'b011};
	localparam logic [13:0] STARTUP_CYCLES  = 14'd8100; // >100 us at 80 MHz
	localparam logic  [9:0] REF_INTERVAL    = 10'd608;  // 7.60 us (< 7.8125 us) at 80 MHz

	(* syn_encoding = "user" *) typedef enum logic [4:0] {
		ST_STARTUP  = 5'd0,
		ST_IDLE     = 5'd1,
		ST_WAIT     = 5'd2,
		ST_RW       = 5'd3,
		ST_WR2      = 5'd4,
		ST_RDWAIT   = 5'd5,
		ST_RPRE_RAS = 5'd6,
		ST_RPRE_1   = 5'd7,
		ST_RPRE_2   = 5'd8,
		ST_RPRE_3   = 5'd9,
		ST_FPRE_RAS = 5'd10,
		ST_FPRE_1   = 5'd11,
		ST_FPRE_2   = 5'd12,
		ST_FPRE_3   = 5'd13,
		ST_FPRE_4   = 5'd14,
		ST_RFSH     = 5'd15,
		ST_IDLE_6   = 5'd16,
		ST_IDLE_5   = 5'd17,
		ST_IDLE_4   = 5'd18,
		ST_IDLE_3   = 5'd19,
		ST_IDLE_2   = 5'd20,
		ST_IDLE_1   = 5'd21
	} sdram_state_t;

	sdram_state_t state;
	logic [13:0]  startup_cnt;
	logic  [9:0]  ref_cnt;
	logic         ref_pend;

	// Pad-facing registers
	logic [15:0]  dq_in;
	logic [15:0]  dq_out;
	logic         dq_oe;
	logic [12:0]  sdram_a_r;
	logic  [1:0]  sdram_ba_r;
	logic  [1:0]  dqm_r;
	logic  [2:0]  cmd_r;
	logic         chip_r;

	// Latched client transaction
	logic         saved_wr;
	logic         saved_chip;
	logic         saved_col9;
	logic  [1:0]  saved_bank;
	logic [12:0]  saved_row;
	logic  [8:1]  saved_col8_1;
	logic  [3:0]  saved_be;
	logic [31:0]  saved_wdata;

	// Burst-8 read assembly
	logic  [3:0]  rd_step;
	logic [15:0]  hi_half;
	logic         wr_ack_r;
	logic         rvalid_r;
	logic  [1:0]  rword_idx_r;
	logic [31:0]  rdata_r;

	// Open-page tracking per {rank, bank} (kept in logic registers, never M10K)
	(* ramstyle = "logic" *) logic  [7:0] row_open;
	(* ramstyle = "logic" *) logic [12:0] open_row [0:7];
	(* ramstyle = "logic" *) logic  [2:0] bank_age [0:7];
	(* ramstyle = "logic" *) logic  [7:0] bank_tras_ready;

	initial begin
		state           = ST_STARTUP;
		startup_cnt     = 14'd0;
		ref_cnt         = 10'd0;
		ref_pend        = 1'b0;
		dq_in           = 16'h0;
		dq_out          = 16'h0;
		dq_oe           = 1'b0;
		sdram_a_r       = 13'h0;
		sdram_ba_r      = 2'b00;
		dqm_r           = 2'b00;
		cmd_r           = CMD_NOP;
		chip_r          = 1'b0;
		saved_wr        = 1'b0;
		saved_chip      = 1'b0;
		saved_col9      = 1'b0;
		saved_bank      = 2'b00;
		saved_row       = 13'h0;
		saved_col8_1    = 8'h0;
		saved_be        = 4'h0;
		saved_wdata     = 32'h0;
		rd_step         = 4'd0;
		hi_half         = 16'h0;
		wr_ack_r        = 1'b0;
		rvalid_r        = 1'b0;
		rword_idx_r     = 2'b00;
		rdata_r         = 32'h0;
		row_open        = 8'h00;
		bank_tras_ready = 8'hFF;
		for (int i = 0; i < 8; i++) begin
			open_row[i] = 13'h0;
			bank_age[i] = 3'd7;
		end
	end

	assign SDRAM_DQ   = dq_oe ? dq_out : 16'hZZZZ;
	assign SDRAM_A    = sdram_a_r;
	assign SDRAM_DQMH = dqm_r[1];
	assign SDRAM_DQML = dqm_r[0];
	assign SDRAM_BA   = sdram_ba_r;
	assign SDRAM_nCS  = chip_r;
	assign SDRAM_nRAS = cmd_r[2];
	assign SDRAM_nCAS = cmd_r[1];
	assign SDRAM_nWE  = cmd_r[0];
	assign SDRAM_CKE  = 1'b1;

`ifdef VERILATOR
	assign SDRAM_CLK = clk_ram_ph;
`else
	altddio_out #(
		.extend_oe_disable("OFF"),
		.intended_device_family("Cyclone V"),
		.invert_output("OFF"),
		.lpm_hint("UNUSED"),
		.lpm_type("altddio_out"),
		.oe_reg("UNREGISTERED"),
		.power_up_high("OFF"),
		.width(1)
	) sdramclk_ddr (
		.datain_h(1'b1),
		.datain_l(1'b0),
		.outclock(clk_ram_ph),
		.dataout(SDRAM_CLK),
		.aclr(1'b0),
		.aset(1'b0),
		.oe(1'b1),
		.outclocken(1'b1),
		.sclr(1'b0),
		.sset(1'b0)
	);
`endif

	wire        req_chip     = addr[26];
	wire        req_col9     = addr[25];
	wire  [1:0] req_bank     = addr[24:23];
	wire [12:0] req_row      = addr[22:10];
	wire  [8:1] req_col8_1   = addr[9:2];
	wire  [2:0] req_bank_idx = {req_chip, req_bank};
	wire  [2:0] sav_bank_idx = {saved_chip, saved_bank};

	wire req_page_hit = row_open[req_bank_idx] && (open_row[req_bank_idx] == req_row);
	wire req_tras_ok  = bank_tras_ready[req_bank_idx];
	wire all_tras_ok  = (!row_open[0] || bank_tras_ready[0]) &&
	                    (!row_open[1] || bank_tras_ready[1]) &&
	                    (!row_open[2] || bank_tras_ready[2]) &&
	                    (!row_open[3] || bank_tras_ready[3]) &&
	                    (!row_open[4] || bank_tras_ready[4]) &&
	                    (!row_open[5] || bank_tras_ready[5]) &&
	                    (!row_open[6] || bank_tras_ready[6]) &&
	                    (!row_open[7] || bank_tras_ready[7]);

	wire can_accept  = !init && (state == ST_IDLE) && !ref_pend;
	wire rd_ack_comb = can_accept && !wr_req && rd_req;

	assign ack       = wr_ack_r | rd_ack_comb;
	assign rvalid    = rvalid_r;
	assign rword_idx = rword_idx_r;
	assign rdata     = rdata_r;
	assign ready     = can_accept;

	// Reset-free dedicated pad input register
	always @(posedge clk_80) begin
		dq_in <= SDRAM_DQ;
	end

	always @(posedge clk_80) begin
		cmd_r    <= CMD_NOP;
		dq_oe    <= 1'b0;
		dqm_r    <= 2'b00;
		wr_ack_r <= 1'b0;
		rvalid_r <= 1'b0;

		for (int i = 0; i < 8; i++) begin
			if (row_open[i] && (bank_age[i] != 3'd7)) begin
				bank_age[i] <= bank_age[i] + 3'd1;
			end
			if (row_open[i] && (bank_age[i] >= 3'd4)) begin
				bank_tras_ready[i] <= 1'b1;
			end
		end

		if (state != ST_STARTUP) begin
			if (ref_cnt == (REF_INTERVAL - 10'd1)) begin
				ref_cnt  <= 10'd0;
				ref_pend <= 1'b1;
			end else begin
				ref_cnt <= ref_cnt + 10'd1;
			end
		end

		case (state)
			ST_STARTUP: begin
				sdram_a_r   <= 13'h0;
				sdram_ba_r  <= 2'b00;
				startup_cnt <= startup_cnt + 14'd1;

				if (startup_cnt == (STARTUP_CYCLES - 14'd64)) chip_r <= 1'b0;
				if (startup_cnt == (STARTUP_CYCLES - 14'd32)) chip_r <= 1'b1;

				if ((startup_cnt == (STARTUP_CYCLES - 14'd63)) ||
				    (startup_cnt == (STARTUP_CYCLES - 14'd31))) begin
					cmd_r      <= CMD_PRECHARGE;
					sdram_a_r  <= 13'h0400;
					sdram_ba_r <= 2'b00;
				end
				if ((startup_cnt == (STARTUP_CYCLES - 14'd55)) ||
				    (startup_cnt == (STARTUP_CYCLES - 14'd23)) ||
				    (startup_cnt == (STARTUP_CYCLES - 14'd47)) ||
				    (startup_cnt == (STARTUP_CYCLES - 14'd15))) begin
					cmd_r <= CMD_AUTO_REFRESH;
				end
				if ((startup_cnt == (STARTUP_CYCLES - 14'd39)) ||
				    (startup_cnt == (STARTUP_CYCLES - 14'd7))) begin
					cmd_r     <= CMD_LOAD_MODE;
					sdram_a_r <= MODE_REG;
				end
				if (startup_cnt == STARTUP_CYCLES) begin
					state    <= ST_IDLE;
					ref_cnt  <= 10'd0;
					ref_pend <= 1'b0;
				end
			end

			ST_IDLE: begin
				if (ref_pend) begin
					ref_pend <= 1'b0;
					chip_r   <= 1'b0;
					if (row_open != 8'h00) begin
						if (all_tras_ok) begin
							cmd_r      <= CMD_PRECHARGE;
							sdram_a_r  <= 13'h0400;
							sdram_ba_r <= 2'b00;
							state      <= ST_FPRE_1;
						end else begin
							state <= ST_FPRE_RAS;
						end
					end else begin
						cmd_r <= CMD_AUTO_REFRESH;
						state <= ST_RFSH;
					end
				end else if (wr_req || rd_req) begin
					saved_wr     <= wr_req;
					saved_chip   <= req_chip;
					saved_col9   <= req_col9;
					saved_bank   <= req_bank;
					saved_row    <= req_row;
					saved_col8_1 <= req_col8_1;
					saved_be     <= be;
					saved_wdata  <= wdata;
					chip_r       <= req_chip;

					if (req_page_hit) begin
						sdram_ba_r <= req_bank;
						state      <= ST_RW;
					end else if (row_open[req_bank_idx]) begin
						if (req_tras_ok) begin
							cmd_r                  <= CMD_PRECHARGE;
							sdram_ba_r             <= req_bank;
							sdram_a_r              <= 13'h0000;
							row_open[req_bank_idx] <= 1'b0;
							state                  <= ST_RPRE_1;
						end else begin
							state <= ST_RPRE_RAS;
						end
					end else begin
						cmd_r                         <= CMD_ACTIVE;
						sdram_ba_r                    <= req_bank;
						sdram_a_r                     <= req_row;
						row_open[req_bank_idx]        <= 1'b1;
						open_row[req_bank_idx]        <= req_row;
						bank_age[req_bank_idx]        <= 3'd0;
						bank_tras_ready[req_bank_idx] <= 1'b0;
						state                         <= ST_WAIT;
					end
				end
			end

			ST_RPRE_RAS: begin
				if (bank_tras_ready[sav_bank_idx]) begin
					cmd_r                  <= CMD_PRECHARGE;
					chip_r                 <= saved_chip;
					sdram_ba_r             <= saved_bank;
					sdram_a_r              <= 13'h0000;
					row_open[sav_bank_idx] <= 1'b0;
					state                  <= ST_RPRE_1;
				end
			end

			ST_RPRE_1: state <= ST_RPRE_2;
			ST_RPRE_2: state <= ST_RPRE_3;
			ST_RPRE_3: begin
				cmd_r                         <= CMD_ACTIVE;
				chip_r                        <= saved_chip;
				sdram_ba_r                    <= saved_bank;
				sdram_a_r                     <= saved_row;
				row_open[sav_bank_idx]        <= 1'b1;
				open_row[sav_bank_idx]        <= saved_row;
				bank_age[sav_bank_idx]        <= 3'd0;
				bank_tras_ready[sav_bank_idx] <= 1'b0;
				state                         <= ST_WAIT;
			end

			ST_FPRE_RAS: begin
				if (all_tras_ok) begin
					cmd_r      <= CMD_PRECHARGE;
					chip_r     <= 1'b0;
					sdram_a_r  <= 13'h0400;
					sdram_ba_r <= 2'b00;
					state      <= ST_FPRE_1;
				end
			end

			ST_FPRE_1: begin
				cmd_r      <= CMD_PRECHARGE;
				chip_r     <= 1'b1;
				sdram_a_r  <= 13'h0400;
				sdram_ba_r <= 2'b00;
				row_open   <= 8'h00;
				state      <= ST_FPRE_2;
			end
			ST_FPRE_2: state <= ST_FPRE_3;
			ST_FPRE_3: state <= ST_FPRE_4;
			ST_FPRE_4: begin
				cmd_r  <= CMD_AUTO_REFRESH;
				chip_r <= 1'b0;
				state  <= ST_RFSH;
			end

			ST_RFSH: begin
				cmd_r  <= CMD_AUTO_REFRESH;
				chip_r <= 1'b1;
				state  <= ST_IDLE_6;
			end

			ST_IDLE_6: state <= ST_IDLE_5;
			ST_IDLE_5: state <= ST_IDLE_4;
			ST_IDLE_4: state <= ST_IDLE_3;
			ST_IDLE_3: state <= ST_IDLE_2;
			ST_IDLE_2: state <= ST_IDLE_1;
			ST_IDLE_1: state <= ST_IDLE;

			ST_WAIT: state <= ST_RW;

			ST_RW: begin
				chip_r     <= saved_chip;
				sdram_ba_r <= saved_bank;
				if (saved_wr) begin
					cmd_r     <= CMD_WRITE;
					sdram_a_r <= {~saved_be[3:2], 1'b0, saved_col9, saved_col8_1, 1'b0};
					dqm_r     <= ~saved_be[3:2];
					dq_out    <= saved_wdata[31:16];
					dq_oe     <= 1'b1;
					state     <= ST_WR2;
				end else begin
					cmd_r     <= CMD_READ;
					sdram_a_r <= {2'b00, 1'b0, saved_col9, saved_col8_1[8:3], 3'b000};
					dqm_r     <= 2'b00;
					rd_step   <= 4'd0;
					state     <= ST_RDWAIT;
				end
			end

			ST_WR2: begin
				cmd_r      <= CMD_WRITE;
				chip_r     <= saved_chip;
				sdram_ba_r <= saved_bank;
				sdram_a_r  <= {~saved_be[1:0], 1'b0, saved_col9, saved_col8_1, 1'b1};
				dqm_r      <= ~saved_be[1:0];
				dq_out     <= saved_wdata[15:0];
				dq_oe      <= 1'b1;
				wr_ack_r   <= 1'b1;
				state      <= ST_IDLE_1;
			end

			ST_RDWAIT: begin
				rd_step <= rd_step + 4'd1;
				case (rd_step)
					4'd3, 4'd5, 4'd7, 4'd9: begin
						hi_half <= dq_in;
					end
					4'd4: begin
						rdata_r     <= {hi_half, dq_in};
						rword_idx_r <= 2'd0;
						rvalid_r    <= 1'b1;
					end
					4'd6: begin
						rdata_r     <= {hi_half, dq_in};
						rword_idx_r <= 2'd1;
						rvalid_r    <= 1'b1;
					end
					4'd8: begin
						rdata_r     <= {hi_half, dq_in};
						rword_idx_r <= 2'd2;
						rvalid_r    <= 1'b1;
					end
					4'd10: begin
						rdata_r     <= {hi_half, dq_in};
						rword_idx_r <= 2'd3;
						rvalid_r    <= 1'b1;
						state       <= ST_IDLE;
					end
					default: ;
				endcase
			end

			default: state <= ST_IDLE;
		endcase

		if (init) begin
			state           <= ST_STARTUP;
			startup_cnt     <= 14'd0;
			ref_cnt         <= 10'd0;
			ref_pend        <= 1'b0;
			cmd_r           <= CMD_NOP;
			dq_oe           <= 1'b0;
			dqm_r           <= 2'b00;
			wr_ack_r        <= 1'b0;
			rvalid_r        <= 1'b0;
			rd_step         <= 4'd0;
			row_open        <= 8'h00;
			bank_tras_ready <= 8'hFF;
			for (int i = 0; i < 8; i++) begin
				bank_age[i] <= 3'd7;
			end
		end
	end
endmodule
