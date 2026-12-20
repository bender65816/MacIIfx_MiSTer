// Cycle-accurate VTI/NCR CMOS 65C02 core (standard 65C02 ISA, gated by ce).
module cpu65c02_cmos (
	input  wire        clk,
	input  wire        reset,
	input  wire        ce,
	input  wire        irq_n,
	input  wire        nmi_n,
	output wire [15:0] addr,
	output wire        we,
	output wire  [7:0] dout,
	input  wire  [7:0] din,
	output wire        sync
);

	typedef enum logic [5:0] {
		S_RST_L      = 6'd0,
		S_RST_H      = 6'd1,
		S_FETCH      = 6'd2,
		S_CYCLE2     = 6'd3,
		S_BR_TAKEN   = 6'd4,
		S_BR_CROSS   = 6'd5,
		S_PUSH       = 6'd6,
		S_PULL_1     = 6'd7,
		S_PULL_2     = 6'd8,
		S_JSR_1      = 6'd9,
		S_JSR_2      = 6'd10,
		S_JSR_3      = 6'd11,
		S_JSR_4      = 6'd12,
		S_RTS_1      = 6'd13,
		S_RTS_2      = 6'd14,
		S_RTS_3      = 6'd15,
		S_RTS_4      = 6'd16,
		S_RTI_1      = 6'd17,
		S_RTI_2      = 6'd18,
		S_RTI_3      = 6'd19,
		S_RTI_4      = 6'd20,
		S_INT_1      = 6'd21,
		S_INT_2      = 6'd22,
		S_INT_3      = 6'd23,
		S_INT_4      = 6'd24,
		S_INT_5      = 6'd25,
		S_INT_6      = 6'd26,
		S_ZP_IDX     = 6'd27,
		S_IND_L      = 6'd28,
		S_IND_H      = 6'd29,
		S_ABS_H      = 6'd30,
		S_IDX_FIX    = 6'd31,
		S_JMP_IND_0  = 6'd32,
		S_JMP_IND_L  = 6'd33,
		S_JMP_IND_H  = 6'd34,
		S_MEM_RW     = 6'd35,
		S_RMW_DUMMY  = 6'd36,
		S_RMW_WRITE  = 6'd37,
		S_BCD_EXTRA  = 6'd38,
		S_NOP_1      = 6'd39,
		S_NOP_2      = 6'd40
	} state_t;

	localparam logic [1:0] INT_BRK = 2'd0;
	localparam logic [1:0] INT_IRQ = 2'd1;
	localparam logic [1:0] INT_NMI = 2'd2;

	(* syn_encoding = "user" *) state_t state;

	logic [15:0] pc;
	logic [15:0] ea;
	logic  [7:0] reg_a, reg_x, reg_y, reg_s;
	logic        p_n, p_v, p_d, p_i, p_z, p_c;
	logic  [7:0] ir;
	logic  [7:0] tmp;
	logic  [7:0] rmw_val;
	logic        idx_carry;
	logic        br_neg;
	logic        br_carry;
	logic  [1:0] int_type;

	logic        nmi_n_d;
	logic        nmi_pend;

	// Opcode classification (combinational from ir)
	logic        is_write;
	logic        is_rmw;
	logic        is_zp_y;
	logic        is_abs_x;
	logic        is_abs_y;
	logic        is_ind_y;
	logic        is_dec_inc_absx;
	logic        is_adc_sbc;

	always_comb begin
		is_write = (ir == 8'h64) || (ir == 8'h74) || (ir == 8'h9C) || (ir == 8'h9E) || // STZ
		           (ir == 8'h81) || (ir == 8'h85) || (ir == 8'h8D) || (ir == 8'h91) ||
		           (ir == 8'h92) || (ir == 8'h95) || (ir == 8'h99) || (ir == 8'h9D) || // STA
		           (ir == 8'h86) || (ir == 8'h8E) || (ir == 8'h96) ||                  // STX
		           (ir == 8'h84) || (ir == 8'h8C) || (ir == 8'h94);                    // STY

		is_rmw   = (ir == 8'h04) || (ir == 8'h0C) || // TSB
		           (ir == 8'h14) || (ir == 8'h1C) || // TRB
		           (ir == 8'h06) || (ir == 8'h0E) || (ir == 8'h16) || (ir == 8'h1E) || // ASL
		           (ir == 8'h26) || (ir == 8'h2E) || (ir == 8'h36) || (ir == 8'h3E) || // ROL
		           (ir == 8'h46) || (ir == 8'h4E) || (ir == 8'h56) || (ir == 8'h5E) || // LSR
		           (ir == 8'h66) || (ir == 8'h6E) || (ir == 8'h76) || (ir == 8'h7E) || // ROR
		           (ir == 8'hC6) || (ir == 8'hCE) || (ir == 8'hD6) || (ir == 8'hDE) || // DEC
		           (ir == 8'hE6) || (ir == 8'hEE) || (ir == 8'hF6) || (ir == 8'hFE);   // INC

		is_zp_y  = (ir == 8'h96) || (ir == 8'hB6); // STX zp,Y / LDX zp,Y

		is_abs_x = (ir == 8'h1D) || (ir == 8'h1E) || (ir == 8'h3C) || (ir == 8'h3D) ||
		           (ir == 8'h3E) || (ir == 8'h5D) || (ir == 8'h5E) || (ir == 8'h7D) ||
		           (ir == 8'h7E) || (ir == 8'h9D) || (ir == 8'h9E) || (ir == 8'hBC) ||
		           (ir == 8'hBD) || (ir == 8'hDD) || (ir == 8'hDE) || (ir == 8'hFD) ||
		           (ir == 8'hFE);

		is_abs_y = (ir == 8'h19) || (ir == 8'h39) || (ir == 8'h59) || (ir == 8'h79) ||
		           (ir == 8'h99) || (ir == 8'hB9) || (ir == 8'hBE) || (ir == 8'hD9) ||
		           (ir == 8'hF9);

		is_ind_y = (ir == 8'h11) || (ir == 8'h31) || (ir == 8'h51) || (ir == 8'h71) ||
		           (ir == 8'h91) || (ir == 8'hB1) || (ir == 8'hD1) || (ir == 8'hF1);

		is_dec_inc_absx = (ir == 8'hDE) || (ir == 8'hFE);

		is_adc_sbc = (ir == 8'h61) || (ir == 8'h65) || (ir == 8'h69) || (ir == 8'h6D) ||
		             (ir == 8'h71) || (ir == 8'h72) || (ir == 8'h75) || (ir == 8'h79) ||
		             (ir == 8'h7D) ||
		             (ir == 8'hE1) || (ir == 8'hE5) || (ir == 8'hE9) || (ir == 8'hED) ||
		             (ir == 8'hF1) || (ir == 8'hF2) || (ir == 8'hF5) || (ir == 8'hF9) ||
		             (ir == 8'hFD);
	end

	// Branch condition evaluation
	logic branch_take;
	always_comb begin
		case (ir)
			8'h10:   branch_take = ~p_n; // BPL
			8'h30:   branch_take =  p_n; // BMI
			8'h50:   branch_take = ~p_v; // BVC
			8'h70:   branch_take =  p_v; // BVS
			8'h80:   branch_take = 1'b1; // BRA (CMOS)
			8'h90:   branch_take = ~p_c; // BCC
			8'hB0:   branch_take =  p_c; // BCS
			8'hD0:   branch_take = ~p_z; // BNE
			8'hF0:   branch_take =  p_z; // BEQ
			default: branch_take = 1'b0;
		endcase
	end

	// CMOS 65C02 ADC / SBC ALU (binary and BCD with valid N/V/Z/C)
	logic [7:0] adc_res, sbc_res;
	logic       adc_c, adc_v, sbc_c, sbc_v;

	always_comb begin : alu_adc_sbc
		logic [8:0] bin_add, bin_sub;
		logic [4:0] lo_add, hi_add;
		logic [4:0] lo_sub, hi_sub;
		logic [3:0] lo_add_adj, hi_add_adj;
		logic [3:0] lo_sub_adj, hi_sub_adj;
		logic       lo_add_c, lo_sub_b;

		// Binary ADC
		bin_add = {1'b0, reg_a} + {1'b0, din} + {8'b0, p_c};
		// BCD ADC
		lo_add = {1'b0, reg_a[3:0]} + {1'b0, din[3:0]} + {4'b0, p_c};
		if (lo_add > 5'd9) begin
			lo_add_adj = lo_add[3:0] + 4'd6;
			lo_add_c   = 1'b1;
		end else begin
			lo_add_adj = lo_add[3:0];
			lo_add_c   = 1'b0;
		end
		hi_add = {1'b0, reg_a[7:4]} + {1'b0, din[7:4]} + {4'b0, lo_add_c};
		if (hi_add > 5'd9) begin
			hi_add_adj = hi_add[3:0] + 4'd6;
		end else begin
			hi_add_adj = hi_add[3:0];
		end

		if (p_d) begin
			adc_res = {hi_add_adj, lo_add_adj};
			adc_c   = (hi_add > 5'd9);
			adc_v   = ~(reg_a[7] ^ din[7]) & (reg_a[7] ^ hi_add[3]);
		end else begin
			adc_res = bin_add[7:0];
			adc_c   = bin_add[8];
			adc_v   = ~(reg_a[7] ^ din[7]) & (reg_a[7] ^ bin_add[7]);
		end

		// Binary SBC
		bin_sub = {1'b0, reg_a} - {1'b0, din} - {8'b0, ~p_c};
		// BCD SBC
		lo_sub = {1'b0, reg_a[3:0]} - {1'b0, din[3:0]} - {4'b0, ~p_c};
		if (lo_sub[4]) begin
			lo_sub_adj = lo_sub[3:0] - 4'd6;
			lo_sub_b   = 1'b1;
		end else begin
			lo_sub_adj = lo_sub[3:0];
			lo_sub_b   = 1'b0;
		end
		hi_sub = {1'b0, reg_a[7:4]} - {1'b0, din[7:4]} - {4'b0, lo_sub_b};
		if (hi_sub[4]) begin
			hi_sub_adj = hi_sub[3:0] - 4'd6;
		end else begin
			hi_sub_adj = hi_sub[3:0];
		end

		if (p_d) begin
			sbc_res = {hi_sub_adj, lo_sub_adj};
			sbc_c   = ~hi_sub[4];
			sbc_v   = (reg_a[7] ^ din[7]) & (reg_a[7] ^ bin_sub[7]);
		end else begin
			sbc_res = bin_sub[7:0];
			sbc_c   = ~bin_sub[8];
			sbc_v   = (reg_a[7] ^ din[7]) & (reg_a[7] ^ bin_sub[7]);
		end
	end

	// Store data mux
	logic [7:0] store_val;
	always_comb begin
		case (ir)
			8'h64, 8'h74, 8'h9C, 8'h9E: store_val = 8'h00; // STZ
			8'h86, 8'h8E, 8'h96:        store_val = reg_x; // STX
			8'h84, 8'h8C, 8'h94:        store_val = reg_y; // STY
			default:                    store_val = reg_a; // STA
		endcase
	end

	// Push data mux
	logic [7:0] push_val;
	always_comb begin
		case (ir)
			8'h08:   push_val = {p_n, p_v, 1'b1, 1'b1, p_d, p_i, p_z, p_c}; // PHP
			8'h5A:   push_val = reg_y; // PHY
			8'hDA:   push_val = reg_x; // PHX
			default: push_val = reg_a; // PHA
		endcase
	end

	// Bus outputs (combinational from current state/regs, constant across each ce cycle)
	logic [15:0] addr_r;
	logic        we_r;
	logic  [7:0] dout_r;

	always_comb begin
		addr_r = pc;
		we_r   = 1'b0;
		dout_r = 8'h00;

		case (state)
			S_RST_L:     addr_r = 16'hFFFC;
			S_RST_H:     addr_r = 16'hFFFD;
			S_FETCH:     addr_r = pc;
			S_CYCLE2:    addr_r = pc;
			S_BR_TAKEN:  addr_r = {pc[15:8], tmp};
			S_BR_CROSS:  addr_r = pc;
			S_PUSH: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = push_val;
			end
			S_PULL_1:    addr_r = {8'h01, reg_s};
			S_PULL_2:    addr_r = {8'h01, reg_s};
			S_JSR_1:     addr_r = {8'h01, reg_s};
			S_JSR_2: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = pc[15:8];
			end
			S_JSR_3: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = pc[7:0];
			end
			S_JSR_4:     addr_r = pc;
			S_RTS_1:     addr_r = {8'h01, reg_s};
			S_RTS_2:     addr_r = {8'h01, reg_s};
			S_RTS_3:     addr_r = {8'h01, reg_s};
			S_RTS_4:     addr_r = pc;
			S_RTI_1:     addr_r = {8'h01, reg_s};
			S_RTI_2:     addr_r = {8'h01, reg_s};
			S_RTI_3:     addr_r = {8'h01, reg_s};
			S_RTI_4:     addr_r = {8'h01, reg_s};
			S_INT_1:     addr_r = pc;
			S_INT_2: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = pc[15:8];
			end
			S_INT_3: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = pc[7:0];
			end
			S_INT_4: begin
				addr_r = {8'h01, reg_s};
				we_r   = 1'b1;
				dout_r = {p_n, p_v, 1'b1, (int_type == INT_BRK), p_d, p_i, p_z, p_c};
			end
			S_INT_5:     addr_r = (int_type == INT_NMI) ? 16'hFFFA : 16'hFFFE;
			S_INT_6:     addr_r = (int_type == INT_NMI) ? 16'hFFFB : 16'hFFFF;
			S_ZP_IDX:    addr_r = ea;
			S_IND_L:     addr_r = ea;
			S_IND_H:     addr_r = {8'h00, ea[7:0] + 8'd1};
			S_ABS_H:     addr_r = pc;
			S_IDX_FIX:   addr_r = ea;
			S_JMP_IND_0: addr_r = ea;
			S_JMP_IND_L: addr_r = ea;
			S_JMP_IND_H: addr_r = ea + 16'd1;
			S_MEM_RW: begin
				addr_r = ea;
				we_r   = is_write;
				dout_r = store_val;
			end
			S_RMW_DUMMY: addr_r = ea;
			S_RMW_WRITE: begin
				addr_r = ea;
				we_r   = 1'b1;
				dout_r = rmw_val;
			end
			S_BCD_EXTRA: addr_r = pc;
			S_NOP_1:     addr_r = pc;
			S_NOP_2:     addr_r = pc;
			default:     addr_r = pc;
		endcase
	end

	assign addr = addr_r;
	assign we   = we_r;
	assign dout = dout_r;
	assign sync = (state == S_FETCH);

	// Read-ALU combinational evaluation (single shared cone for immediate & memory reads)
	logic       rd_upd_a, rd_upd_x, rd_upd_y;
	logic       rd_upd_n, rd_upd_v, rd_upd_z, rd_upd_c;
	logic [7:0] rd_res;
	logic       rd_n, rd_v, rd_z, rd_c;

	always_comb begin : alu_read_op
		logic [8:0] cmp_sub;
		rd_upd_a = 1'b0;
		rd_upd_x = 1'b0;
		rd_upd_y = 1'b0;
		rd_upd_n = 1'b0;
		rd_upd_v = 1'b0;
		rd_upd_z = 1'b0;
		rd_upd_c = 1'b0;
		rd_res   = din;
		rd_n     = p_n;
		rd_v     = p_v;
		rd_z     = p_z;
		rd_c     = p_c;
		cmp_sub  = 9'd0;

		case (ir)
			// ORA
			8'h01, 8'h05, 8'h09, 8'h0D, 8'h11, 8'h12, 8'h15, 8'h19, 8'h1D: begin
				rd_res   = reg_a | din;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = rd_res[7]; rd_z = (rd_res == 8'h00);
			end
			// AND
			8'h21, 8'h25, 8'h29, 8'h2D, 8'h31, 8'h32, 8'h35, 8'h39, 8'h3D: begin
				rd_res   = reg_a & din;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = rd_res[7]; rd_z = (rd_res == 8'h00);
			end
			// EOR
			8'h41, 8'h45, 8'h49, 8'h4D, 8'h51, 8'h52, 8'h55, 8'h59, 8'h5D: begin
				rd_res   = reg_a ^ din;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = rd_res[7]; rd_z = (rd_res == 8'h00);
			end
			// ADC
			8'h61, 8'h65, 8'h69, 8'h6D, 8'h71, 8'h72, 8'h75, 8'h79, 8'h7D: begin
				rd_res   = adc_res;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_v = 1'b1; rd_upd_z = 1'b1; rd_upd_c = 1'b1;
				rd_n     = adc_res[7]; rd_v = adc_v; rd_z = (adc_res == 8'h00); rd_c = adc_c;
			end
			// SBC
			8'hE1, 8'hE5, 8'hE9, 8'hED, 8'hF1, 8'hF2, 8'hF5, 8'hF9, 8'hFD: begin
				rd_res   = sbc_res;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_v = 1'b1; rd_upd_z = 1'b1; rd_upd_c = 1'b1;
				rd_n     = sbc_res[7]; rd_v = sbc_v; rd_z = (sbc_res == 8'h00); rd_c = sbc_c;
			end
			// LDA
			8'hA1, 8'hA5, 8'hA9, 8'hAD, 8'hB1, 8'hB2, 8'hB5, 8'hB9, 8'hBD: begin
				rd_res   = din;
				rd_upd_a = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = din[7]; rd_z = (din == 8'h00);
			end
			// LDX
			8'hA2, 8'hA6, 8'hAE, 8'hB6, 8'hBE: begin
				rd_res   = din;
				rd_upd_x = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = din[7]; rd_z = (din == 8'h00);
			end
			// LDY
			8'hA0, 8'hA4, 8'hAC, 8'hB4, 8'hBC: begin
				rd_res   = din;
				rd_upd_y = 1'b1; rd_upd_n = 1'b1; rd_upd_z = 1'b1;
				rd_n     = din[7]; rd_z = (din == 8'h00);
			end
			// CMP
			8'hC1, 8'hC5, 8'hC9, 8'hCD, 8'hD1, 8'hD2, 8'hD5, 8'hD9, 8'hDD: begin
				cmp_sub  = {1'b0, reg_a} - {1'b0, din};
				rd_upd_n = 1'b1; rd_upd_z = 1'b1; rd_upd_c = 1'b1;
				rd_c     = ~cmp_sub[8]; rd_n = cmp_sub[7]; rd_z = (cmp_sub[7:0] == 8'h00);
			end
			// CPX
			8'hE0, 8'hE4, 8'hEC: begin
				cmp_sub  = {1'b0, reg_x} - {1'b0, din};
				rd_upd_n = 1'b1; rd_upd_z = 1'b1; rd_upd_c = 1'b1;
				rd_c     = ~cmp_sub[8]; rd_n = cmp_sub[7]; rd_z = (cmp_sub[7:0] == 8'h00);
			end
			// CPY
			8'hC0, 8'hC4, 8'hCC: begin
				cmp_sub  = {1'b0, reg_y} - {1'b0, din};
				rd_upd_n = 1'b1; rd_upd_z = 1'b1; rd_upd_c = 1'b1;
				rd_c     = ~cmp_sub[8]; rd_n = cmp_sub[7]; rd_z = (cmp_sub[7:0] == 8'h00);
			end
			// BIT #imm (CMOS: modifies Z only)
			8'h89: begin
				rd_upd_z = 1'b1;
				rd_z     = ((reg_a & din) == 8'h00);
			end
			// BIT memory (zp, abs, zp,X, abs,X)
			8'h24, 8'h2C, 8'h34, 8'h3C: begin
				rd_upd_n = 1'b1; rd_upd_v = 1'b1; rd_upd_z = 1'b1;
				rd_n     = din[7]; rd_v = din[6]; rd_z = ((reg_a & din) == 8'h00);
			end
			default: ;
		endcase
	end

	wire do_read_alu = (state == S_CYCLE2 &&
	                    (ir == 8'h09 || ir == 8'h29 || ir == 8'h49 || ir == 8'h69 ||
	                     ir == 8'h89 || ir == 8'hA0 || ir == 8'hA2 || ir == 8'hA9 ||
	                     ir == 8'hC0 || ir == 8'hC9 || ir == 8'hE0 || ir == 8'hE9)) ||
	                   (state == S_MEM_RW && !is_write && !is_rmw);

	// Main sequential state machine
	always_ff @(posedge clk) begin
		if (reset) begin
			state     <= S_RST_L;
			pc        <= 16'h0000;
			ea        <= 16'h0000;
			reg_a     <= 8'h00;
			reg_x     <= 8'h00;
			reg_y     <= 8'h00;
			reg_s     <= 8'hFD;
			p_n       <= 1'b0;
			p_v       <= 1'b0;
			p_d       <= 1'b0;
			p_i       <= 1'b1;
			p_z       <= 1'b0;
			p_c       <= 1'b0;
			ir        <= 8'hEA;
			tmp       <= 8'h00;
			rmw_val   <= 8'h00;
			idx_carry <= 1'b0;
			br_neg    <= 1'b0;
			br_carry  <= 1'b0;
			int_type  <= INT_BRK;
			nmi_n_d   <= 1'b1;
			nmi_pend  <= 1'b0;
		end else begin
			// Edge-triggered NMI latch
			nmi_n_d <= nmi_n;
			if (nmi_n_d && !nmi_n)
				nmi_pend <= 1'b1;

			if (ce) begin
				if (do_read_alu) begin
					if (rd_upd_a) reg_a <= rd_res;
					if (rd_upd_x) reg_x <= rd_res;
					if (rd_upd_y) reg_y <= rd_res;
					if (rd_upd_n) p_n   <= rd_n;
					if (rd_upd_v) p_v   <= rd_v;
					if (rd_upd_z) p_z   <= rd_z;
					if (rd_upd_c) p_c   <= rd_c;
				end

				case (state)
					S_RST_L: begin
						pc[7:0] <= din;
						state   <= S_RST_H;
					end

					S_RST_H: begin
						pc[15:8] <= din;
						state    <= S_FETCH;
					end

					S_FETCH: begin
						if (nmi_pend) begin
							nmi_pend <= 1'b0;
							int_type <= INT_NMI;
							state    <= S_INT_1;
						end else if (!irq_n && !p_i) begin
							int_type <= INT_IRQ;
							state    <= S_INT_1;
						end else begin
							ir <= din;
							pc <= pc + 16'd1;
							if (din == 8'h00) begin
								int_type <= INT_BRK;
								state    <= S_INT_1;
							end else if ((din[3:0] == 4'h3) || (din[3:0] == 4'hB) ||
							             (din[3:0] == 4'h7) || (din[3:0] == 4'hF)) begin
								// CMOS 1-byte 1-cycle NOPs
								state <= S_FETCH;
							end else begin
								state <= S_CYCLE2;
							end
						end
					end

					S_CYCLE2: begin
						case (ir)
							// Implied / Accumulator (2 cycles)
							8'hEA: state <= S_FETCH; // NOP
							8'h18: begin p_c <= 1'b0; state <= S_FETCH; end // CLC
							8'h38: begin p_c <= 1'b1; state <= S_FETCH; end // SEC
							8'h58: begin p_i <= 1'b0; state <= S_FETCH; end // CLI
							8'h78: begin p_i <= 1'b1; state <= S_FETCH; end // SEI
							8'hB8: begin p_v <= 1'b0; state <= S_FETCH; end // CLV
							8'hD8: begin p_d <= 1'b0; state <= S_FETCH; end // CLD
							8'hF8: begin p_d <= 1'b1; state <= S_FETCH; end // SED
							8'hAA: begin reg_x <= reg_a; p_n <= reg_a[7]; p_z <= (reg_a == 8'h00); state <= S_FETCH; end // TAX
							8'h8A: begin reg_a <= reg_x; p_n <= reg_x[7]; p_z <= (reg_x == 8'h00); state <= S_FETCH; end // TXA
							8'hA8: begin reg_y <= reg_a; p_n <= reg_a[7]; p_z <= (reg_a == 8'h00); state <= S_FETCH; end // TAY
							8'h98: begin reg_a <= reg_y; p_n <= reg_y[7]; p_z <= (reg_y == 8'h00); state <= S_FETCH; end // TYA
							8'hBA: begin reg_x <= reg_s; p_n <= reg_s[7]; p_z <= (reg_s == 8'h00); state <= S_FETCH; end // TSX
							8'h9A: begin reg_s <= reg_x; state <= S_FETCH; end // TXS
							8'hE8: begin reg_x <= reg_x + 8'd1; p_n <= (reg_x + 8'd1) >= 8'h80; p_z <= ((reg_x + 8'd1) == 8'h00); state <= S_FETCH; end // INX
							8'hCA: begin reg_x <= reg_x - 8'd1; p_n <= (reg_x - 8'd1) >= 8'h80; p_z <= ((reg_x - 8'd1) == 8'h00); state <= S_FETCH; end // DEX
							8'hC8: begin reg_y <= reg_y + 8'd1; p_n <= (reg_y + 8'd1) >= 8'h80; p_z <= ((reg_y + 8'd1) == 8'h00); state <= S_FETCH; end // INY
							8'h88: begin reg_y <= reg_y - 8'd1; p_n <= (reg_y - 8'd1) >= 8'h80; p_z <= ((reg_y - 8'd1) == 8'h00); state <= S_FETCH; end // DEY
							8'h1A: begin reg_a <= reg_a + 8'd1; p_n <= (reg_a + 8'd1) >= 8'h80; p_z <= ((reg_a + 8'd1) == 8'h00); state <= S_FETCH; end // INA
							8'h3A: begin reg_a <= reg_a - 8'd1; p_n <= (reg_a - 8'd1) >= 8'h80; p_z <= ((reg_a - 8'd1) == 8'h00); state <= S_FETCH; end // DEA
							8'h0A: begin // ASL A
								p_c   <= reg_a[7];
								reg_a <= {reg_a[6:0], 1'b0};
								p_n   <= reg_a[6];
								p_z   <= ({reg_a[6:0], 1'b0} == 8'h00);
								state <= S_FETCH;
							end
							8'h2A: begin // ROL A
								p_c   <= reg_a[7];
								reg_a <= {reg_a[6:0], p_c};
								p_n   <= reg_a[6];
								p_z   <= ({reg_a[6:0], p_c} == 8'h00);
								state <= S_FETCH;
							end
							8'h4A: begin // LSR A
								p_c   <= reg_a[0];
								reg_a <= {1'b0, reg_a[7:1]};
								p_n   <= 1'b0;
								p_z   <= ({1'b0, reg_a[7:1]} == 8'h00);
								state <= S_FETCH;
							end
							8'h6A: begin // ROR A
								p_c   <= reg_a[0];
								reg_a <= {p_c, reg_a[7:1]};
								p_n   <= p_c;
								p_z   <= ({p_c, reg_a[7:1]} == 8'h00);
								state <= S_FETCH;
							end

							// Stack push (3 cycles)
							8'h08, 8'h48, 8'h5A, 8'hDA: state <= S_PUSH;

							// Stack pull (4 cycles)
							8'h28, 8'h68, 8'h7A, 8'hFA: state <= S_PULL_1;

							// Subroutines / Returns
							8'h20: begin // JSR abs
								ea[7:0] <= din;
								pc      <= pc + 16'd1;
								state   <= S_JSR_1;
							end
							8'h60: state <= S_RTS_1; // RTS
							8'h40: state <= S_RTI_1; // RTI

							// Branches (2/3/4 cycles)
							8'h10, 8'h30, 8'h50, 8'h70, 8'h80, 8'h90, 8'hB0, 8'hD0, 8'hF0: begin
								logic [8:0] bsum;
								pc   <= pc + 16'd1;
								bsum  = {1'b0, pc[7:0] + 8'd1} + {1'b0, din};
								// Note: branch target is (pc + 1) + sign_ext(din)
								tmp      <= bsum[7:0];
								br_carry <= bsum[8];
								br_neg   <= din[7];
								if (branch_take)
									state <= S_BR_TAKEN;
								else
									state <= S_FETCH;
							end

							// Immediate (2 cycles, +1 for BCD ADC/SBC)
							8'h09, 8'h29, 8'h49, 8'h69, 8'h89, 8'hA0, 8'hA2, 8'hA9,
							8'hC0, 8'hC9, 8'hE0, 8'hE9: begin
								pc <= pc + 16'd1;
								if (p_d && is_adc_sbc)
									state <= S_BCD_EXTRA;
								else
									state <= S_FETCH;
							end

							// Zero Page direct
							8'h04, 8'h05, 8'h06, 8'h14, 8'h24, 8'h25, 8'h26, 8'h45,
							8'h46, 8'h64, 8'h65, 8'h66, 8'h84, 8'h85, 8'h86, 8'hA4,
							8'hA5, 8'hA6, 8'hC4, 8'hC5, 8'hC6, 8'hE4, 8'hE5, 8'hE6: begin
								ea    <= {8'h00, din};
								pc    <= pc + 16'd1;
								state <= S_MEM_RW;
							end

							// Zero Page indexed (zp,X / zp,Y) and (zp,X)
							8'h01, 8'h15, 8'h16, 8'h21, 8'h34, 8'h35, 8'h36, 8'h41,
							8'h55, 8'h56, 8'h61, 8'h74, 8'h75, 8'h76, 8'h81, 8'h94,
							8'h95, 8'h96, 8'hA1, 8'hB4, 8'hB5, 8'hB6, 8'hC1, 8'hD5,
							8'hD6, 8'hE1, 8'hF5, 8'hF6: begin
								ea    <= {8'h00, din};
								pc    <= pc + 16'd1;
								state <= S_ZP_IDX;
							end

							// (zp) and (zp),Y
							8'h11, 8'h12, 8'h31, 8'h32, 8'h51, 8'h52, 8'h71, 8'h72,
							8'h91, 8'h92, 8'hB1, 8'hB2, 8'hD1, 8'hD2, 8'hF1, 8'hF2: begin
								ea    <= {8'h00, din};
								pc    <= pc + 16'd1;
								state <= S_IND_L;
							end

							// Absolute, Absolute indexed, JMP abs, JMP (abs), JMP (abs,X), 3-byte NOPs
							8'h0C, 8'h0D, 8'h0E, 8'h19, 8'h1C, 8'h1D, 8'h1E,
							8'h2C, 8'h2D, 8'h2E, 8'h39, 8'h3C, 8'h3D, 8'h3E,
							8'h4C, 8'h4D, 8'h4E, 8'h59, 8'h5C, 8'h5D, 8'h5E,
							8'h6C, 8'h6D, 8'h6E, 8'h79, 8'h7C, 8'h7D, 8'h7E,
							8'h8C, 8'h8D, 8'h8E, 8'h99, 8'h9C, 8'h9D, 8'h9E,
							8'hAC, 8'hAD, 8'hAE, 8'hB9, 8'hBC, 8'hBD, 8'hBE,
							8'hCC, 8'hCD, 8'hCE, 8'hD9, 8'hDC, 8'hDD, 8'hDE,
							8'hEC, 8'hED, 8'hEE, 8'hF9, 8'hFC, 8'hFD, 8'hFE: begin
								ea[7:0] <= din;
								pc      <= pc + 16'd1;
								state   <= S_ABS_H;
							end

							// CMOS 2-byte NOPs
							8'h02, 8'h22, 8'h42, 8'h62, 8'h82, 8'hC2, 8'hE2: begin
								pc    <= pc + 16'd1;
								state <= S_FETCH;
							end
							8'h44: begin
								pc    <= pc + 16'd1;
								state <= S_NOP_1;
							end
							8'h54, 8'hD4, 8'hF4: begin
								pc    <= pc + 16'd1;
								state <= S_NOP_2;
							end

							default: state <= S_FETCH;
						endcase
					end

					S_BR_TAKEN: begin
						pc[7:0] <= tmp;
						if (br_neg != br_carry) begin
							pc[15:8] <= br_neg ? (pc[15:8] - 8'd1) : (pc[15:8] + 8'd1);
							state    <= S_BR_CROSS;
						end else begin
							state <= S_FETCH;
						end
					end

					S_BR_CROSS: state <= S_FETCH;

					S_PUSH: begin
						reg_s <= reg_s - 8'd1;
						state <= S_FETCH;
					end

					S_PULL_1: begin
						reg_s <= reg_s + 8'd1;
						state <= S_PULL_2;
					end

					S_PULL_2: begin
						case (ir)
							8'h28: begin // PLP
								p_n <= din[7];
								p_v <= din[6];
								p_d <= din[3];
								p_i <= din[2];
								p_z <= din[1];
								p_c <= din[0];
							end
							8'h68: begin reg_a <= din; p_n <= din[7]; p_z <= (din == 8'h00); end // PLA
							8'h7A: begin reg_y <= din; p_n <= din[7]; p_z <= (din == 8'h00); end // PLY
							8'hFA: begin reg_x <= din; p_n <= din[7]; p_z <= (din == 8'h00); end // PLX
							default: ;
						endcase
						state <= S_FETCH;
					end

					S_JSR_1: state <= S_JSR_2;
					S_JSR_2: begin reg_s <= reg_s - 8'd1; state <= S_JSR_3; end
					S_JSR_3: begin reg_s <= reg_s - 8'd1; state <= S_JSR_4; end
					S_JSR_4: begin
						pc    <= {din, ea[7:0]};
						state <= S_FETCH;
					end

					S_RTS_1: begin reg_s <= reg_s + 8'd1; state <= S_RTS_2; end
					S_RTS_2: begin pc[7:0]  <= din; reg_s <= reg_s + 8'd1; state <= S_RTS_3; end
					S_RTS_3: begin pc[15:8] <= din; state <= S_RTS_4; end
					S_RTS_4: begin pc <= pc + 16'd1; state <= S_FETCH; end

					S_RTI_1: begin reg_s <= reg_s + 8'd1; state <= S_RTI_2; end
					S_RTI_2: begin
						p_n   <= din[7];
						p_v   <= din[6];
						p_d   <= din[3];
						p_i   <= din[2];
						p_z   <= din[1];
						p_c   <= din[0];
						reg_s <= reg_s + 8'd1;
						state <= S_RTI_3;
					end
					S_RTI_3: begin pc[7:0]  <= din; reg_s <= reg_s + 8'd1; state <= S_RTI_4; end
					S_RTI_4: begin pc[15:8] <= din; state <= S_FETCH; end

					S_INT_1: begin
						if (int_type == INT_BRK)
							pc <= pc + 16'd1;
						state <= S_INT_2;
					end
					S_INT_2: begin reg_s <= reg_s - 8'd1; state <= S_INT_3; end
					S_INT_3: begin reg_s <= reg_s - 8'd1; state <= S_INT_4; end
					S_INT_4: begin
						reg_s <= reg_s - 8'd1;
						p_i   <= 1'b1;
						p_d   <= 1'b0; // CMOS 65C02 clears D on BRK/IRQ/NMI
						state <= S_INT_5;
					end
					S_INT_5: begin pc[7:0]  <= din; state <= S_INT_6; end
					S_INT_6: begin pc[15:8] <= din; state <= S_FETCH; end

					S_ZP_IDX: begin
						ea[7:0] <= ea[7:0] + (is_zp_y ? reg_y : reg_x);
						if (ir[3:0] == 4'h1) // (zp,X)
							state <= S_IND_L;
						else
							state <= S_MEM_RW;
					end

					S_IND_L: begin
						tmp   <= din;
						state <= S_IND_H;
					end

					S_IND_H: begin
						if (is_ind_y) begin
							logic [8:0] ysum;
							ysum       = {1'b0, tmp} + {1'b0, reg_y};
							ea        <= {din, ysum[7:0]};
							idx_carry <= ysum[8];
							if (is_write || ysum[8])
								state <= S_IDX_FIX;
							else
								state <= S_MEM_RW;
						end else begin
							ea    <= {din, tmp};
							state <= S_MEM_RW;
						end
					end

					S_ABS_H: begin
						pc <= pc + 16'd1;
						if (ir == 8'h4C) begin
							pc    <= {din, ea[7:0]};
							state <= S_FETCH;
						end else if (ir == 8'h6C || ir == 8'h7C) begin
							ea[15:8] <= din;
							state    <= S_JMP_IND_0;
						end else if (ir == 8'h5C || ir == 8'hDC || ir == 8'hFC) begin
							state <= S_NOP_1;
						end else if (is_abs_x || is_abs_y) begin
							logic [8:0] xysum;
							xysum      = {1'b0, ea[7:0]} + {1'b0, (is_abs_y ? reg_y : reg_x)};
							ea        <= {din, xysum[7:0]};
							idx_carry <= xysum[8];
							if (is_write || is_dec_inc_absx || xysum[8])
								state <= S_IDX_FIX;
							else
								state <= S_MEM_RW;
						end else begin
							ea[15:8] <= din;
							state    <= S_MEM_RW;
						end
					end

					S_IDX_FIX: begin
						if (idx_carry)
							ea[15:8] <= ea[15:8] + 8'd1;
						state <= S_MEM_RW;
					end

					S_JMP_IND_0: begin
						if (ir == 8'h7C)
							ea <= ea + {8'h00, reg_x};
						state <= S_JMP_IND_L;
					end

					S_JMP_IND_L: begin
						tmp   <= din;
						state <= S_JMP_IND_H;
					end

					S_JMP_IND_H: begin
						pc    <= {din, tmp};
						state <= S_FETCH;
					end

					S_MEM_RW: begin
						if (is_write) begin
							state <= S_FETCH;
						end else if (is_rmw) begin
							tmp   <= din;
							state <= S_RMW_DUMMY;
						end else begin
							if (p_d && is_adc_sbc)
								state <= S_BCD_EXTRA;
							else
								state <= S_FETCH;
						end
					end

					S_RMW_DUMMY: begin
						case (ir)
							8'h04, 8'h0C: begin // TSB
								p_z     <= ((reg_a & tmp) == 8'h00);
								rmw_val <= tmp | reg_a;
							end
							8'h14, 8'h1C: begin // TRB
								p_z     <= ((reg_a & tmp) == 8'h00);
								rmw_val <= tmp & ~reg_a;
							end
							8'h06, 8'h0E, 8'h16, 8'h1E: begin // ASL
								p_c     <= tmp[7];
								rmw_val <= {tmp[6:0], 1'b0};
								p_n     <= tmp[6];
								p_z     <= ({tmp[6:0], 1'b0} == 8'h00);
							end
							8'h26, 8'h2E, 8'h36, 8'h3E: begin // ROL
								p_c     <= tmp[7];
								rmw_val <= {tmp[6:0], p_c};
								p_n     <= tmp[6];
								p_z     <= ({tmp[6:0], p_c} == 8'h00);
							end
							8'h46, 8'h4E, 8'h56, 8'h5E: begin // LSR
								p_c     <= tmp[0];
								rmw_val <= {1'b0, tmp[7:1]};
								p_n     <= 1'b0;
								p_z     <= ({1'b0, tmp[7:1]} == 8'h00);
							end
							8'h66, 8'h6E, 8'h76, 8'h7E: begin // ROR
								p_c     <= tmp[0];
								rmw_val <= {p_c, tmp[7:1]};
								p_n     <= p_c;
								p_z     <= ({p_c, tmp[7:1]} == 8'h00);
							end
							8'hC6, 8'hCE, 8'hD6, 8'hDE: begin // DEC
								rmw_val <= tmp - 8'd1;
								p_n     <= (tmp - 8'd1) >= 8'h80;
								p_z     <= ((tmp - 8'd1) == 8'h00);
							end
							8'hE6, 8'hEE, 8'hF6, 8'hFE: begin // INC
								rmw_val <= tmp + 8'd1;
								p_n     <= (tmp + 8'd1) >= 8'h80;
								p_z     <= ((tmp + 8'd1) == 8'h00);
							end
							default: rmw_val <= tmp;
						endcase
						state <= S_RMW_WRITE;
					end

					S_RMW_WRITE: state <= S_FETCH;
					S_BCD_EXTRA: state <= S_FETCH;
					S_NOP_1:     state <= S_FETCH;
					S_NOP_2:     state <= S_NOP_1;

					default:     state <= S_FETCH;
				endcase
			end
		end
	end

endmodule
