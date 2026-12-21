// Motorola MC68030 2-Read / 1-Write 32x32 MLAB Unified Register File.
// Holds D0..D7 (0..7), A0..A6 (8..14), USP/ISP/MSP (15..17), TMP0..TMP9 (18..27),
// and reserved PMMU table-walk registers MMU0..MMU3 (28..31).
// Uses 1-cycle deferred MLAB writes with combinational bypass to avoid Cyclone V
// async-read MLAB read-during-write hazards.

module mc68030_regfile
	import mc68030_pkg::*;
(
	input  wire               clk,
	input  wire               ce,
	input  wire               reset,

	// Active stack pointer banking flags (SR.S, SR.M)
	input  wire               sr_s,
	input  wire               sr_m,

	// Read Port A
	input  wire         [4:0] a_addr,
	input  wire               a_raw_sp,
	output logic       [31:0] a_rdata,

	// Read Port B
	input  wire         [4:0] b_addr,
	input  wire               b_raw_sp,
	output logic       [31:0] b_rdata,

	// Write Port D
	input  wire               d_we,
	input  wire         [4:0] d_addr,
	input  wire               d_raw_sp,
	input  op_size_t          d_size,
	input  wire               d_is_areg,
	input  wire        [31:0] d_wdata,

	// Simulation-only architectural snapshot {MSP, ISP, USP, A6..A0, D7..D0}
	output logic [18*32-1:0]  dbg_arch_regs
);

	// Replicated 32x32 async-read MLAB banks split into byte/upper-word write lanes.
	(* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] bank_a_b0 [0:31];
	(* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] bank_a_b1 [0:31];
	(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] bank_a_hi [0:31];

	(* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] bank_b_b0 [0:31];
	(* ramstyle = "MLAB, no_rw_check" *) logic  [7:0] bank_b_b1 [0:31];
	(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] bank_b_hi [0:31];

	// 1-cycle deferred write buffer for MLAB read-during-write hazard bypass.
	logic  [2:0] wb_pend_be;
	logic  [4:0] wb_pend_idx;
	logic [31:0] wb_pend_data;

	initial begin
		wb_pend_be   = 3'b000;
		wb_pend_idx  = 5'd0;
		wb_pend_data = 32'd0;
`ifndef SYNTHESIS
`ifndef ALTERA_RESERVED_QIS
		for (int i = 0; i < 32; i++) begin
			bank_a_b0[i] = 8'd0;
			bank_a_b1[i] = 8'd0;
			bank_a_hi[i] = 16'd0;
			bank_b_b0[i] = 8'd0;
			bank_b_b1[i] = 8'd0;
			bank_b_hi[i] = 16'd0;
		end
`endif
`endif
	end

	function automatic logic [4:0] map_sp_idx(
		input logic [4:0] addr,
		input logic       raw_sp,
		input logic       s_flag,
		input logic       m_flag
	);
		if (!raw_sp && (addr == 5'd15))
			return (!s_flag) ? 5'd15 : (!m_flag ? 5'd16 : 5'd17);
		else
			return addr;
	endfunction

	logic  [4:0] a_idx, b_idx, d_idx;
	logic        d_areg_eff;
	logic  [2:0] d_lane_be;
	logic [31:0] d_lane_data;

	always_comb begin
		a_idx = map_sp_idx(a_addr, a_raw_sp, sr_s, sr_m);
		b_idx = map_sp_idx(b_addr, b_raw_sp, sr_s, sr_m);
		d_idx = map_sp_idx(d_addr, d_raw_sp, sr_s, sr_m);

		// Address registers (A0..A6, USP/ISP/MSP) always write full 32 bits,
		// sign-extending SZ_WORD writes. Data/scratch slots merge sub-word lanes.
		d_areg_eff = d_is_areg || ((d_idx >= 5'd8) && (d_idx <= 5'd17));

		if (d_areg_eff) begin
			d_lane_be   = 3'b111;
			d_lane_data = (d_size == SZ_WORD) ? {{16{d_wdata[15]}}, d_wdata[15:0]} : d_wdata;
		end else begin
			d_lane_data = d_wdata;
			case (d_size)
				SZ_BYTE: d_lane_be = 3'b001;
				SZ_WORD: d_lane_be = 3'b011;
				default: d_lane_be = 3'b111;
			endcase
		end

		// Async MLAB reads with combinational bypass from the 1-cycle deferred write buffer.
		a_rdata[7:0]   = (wb_pend_be[0] && (a_idx == wb_pend_idx)) ? wb_pend_data[7:0]   : bank_a_b0[a_idx];
		a_rdata[15:8]  = (wb_pend_be[1] && (a_idx == wb_pend_idx)) ? wb_pend_data[15:8]  : bank_a_b1[a_idx];
		a_rdata[31:16] = (wb_pend_be[2] && (a_idx == wb_pend_idx)) ? wb_pend_data[31:16] : bank_a_hi[a_idx];

		b_rdata[7:0]   = (wb_pend_be[0] && (b_idx == wb_pend_idx)) ? wb_pend_data[7:0]   : bank_b_b0[b_idx];
		b_rdata[15:8]  = (wb_pend_be[1] && (b_idx == wb_pend_idx)) ? wb_pend_data[15:8]  : bank_b_b1[b_idx];
		b_rdata[31:16] = (wb_pend_be[2] && (b_idx == wb_pend_idx)) ? wb_pend_data[31:16] : bank_b_hi[b_idx];
	end

	// Reset-free MLAB write block so Quartus preserves MLAB inference.
	always @(posedge clk) begin
		if (ce && !reset) begin
			if (wb_pend_be[0]) begin
				bank_a_b0[wb_pend_idx] <= wb_pend_data[7:0];
				bank_b_b0[wb_pend_idx] <= wb_pend_data[7:0];
			end
			if (wb_pend_be[1]) begin
				bank_a_b1[wb_pend_idx] <= wb_pend_data[15:8];
				bank_b_b1[wb_pend_idx] <= wb_pend_data[15:8];
			end
			if (wb_pend_be[2]) begin
				bank_a_hi[wb_pend_idx] <= wb_pend_data[31:16];
				bank_b_hi[wb_pend_idx] <= wb_pend_data[31:16];
			end
		end
	end

	always @(posedge clk) begin
		if (reset) begin
			wb_pend_be   <= 3'b000;
			wb_pend_idx  <= 5'd0;
			wb_pend_data <= 32'd0;
		end else if (ce) begin
			if (d_we) begin
				wb_pend_be   <= d_lane_be;
				wb_pend_idx  <= d_idx;
				wb_pend_data <= d_lane_data;
			end else begin
				wb_pend_be   <= 3'b000;
			end
		end
	end

`ifdef SYNTHESIS
	always_comb begin
		dbg_arch_regs = '0;
	end
`elsif ALTERA_RESERVED_QIS
	always_comb begin
		dbg_arch_regs = '0;
	end
`else
	always_comb begin
		for (int i = 0; i < 18; i++) begin
			dbg_arch_regs[i*32 +: 8]      = (wb_pend_be[0] && (wb_pend_idx == 5'(i))) ? wb_pend_data[7:0]   : bank_a_b0[i];
			dbg_arch_regs[i*32 + 8 +: 8]  = (wb_pend_be[1] && (wb_pend_idx == 5'(i))) ? wb_pend_data[15:8]  : bank_a_b1[i];
			dbg_arch_regs[i*32 + 16 +: 16]= (wb_pend_be[2] && (wb_pend_idx == 5'(i))) ? wb_pend_data[31:16] : bank_a_hi[i];
		end
	end
`endif

endmodule
