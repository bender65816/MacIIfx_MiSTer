// Motorola MC68882 FPU @ 40 MHz (FC=7, A[19:16]=4'b0010, CpID=3'b001).
// Implements the MC68882 Coprocessor Interface Register (CIR) bus unit,
// Null ($0000) / Idle ($1F38, 56B) / Busy ($1FD4, 212B) FSAVE/FRESTORE frames,
// core 80-bit IEEE-754 arithmetic (ap040_fpu:fpu_core, PIPE=0, 40 MHz microcycle),
// and full hardware FMOVECR, FINT/FINTRZ/FGETEXP/FGETMAN/FSCALE/FMOD/FREM,
// 19 CORDIC transcendentals (incl. FSINCOS), Packed-Decimal BCD, and denormal support
// per the Motorola MC68881/MC68882 User's Manual.

module mc68882_top (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// MC68030 CPU-Space Coprocessor Bus (/SELFPU)
	input  wire        fpu_cs,           // FC==7 && A[19:16]==4'b0010 && A[15:13]==3'b001
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire  [4:0] cpu_addr,         // CIR register offset $00..$1F
	input  wire [31:0] cpu_wdata,
	output wire [31:0] fpu_rdata,
	output wire        fpu_dsack0_n,
	output wire        fpu_dsack1_n
);

	//----------------------------------------------------------------------
	// CIR byte offsets (MC68881/MC68882 UM Section 7.2, Figure 7-1)
	//----------------------------------------------------------------------
	localparam [4:0]
		CIR_RESPONSE  = 5'h00, // 16-bit R
		CIR_CONTROL   = 5'h02, // 16-bit W
		CIR_SAVE      = 5'h04, // 16-bit R
		CIR_RESTORE   = 5'h06, // 16-bit R/W
		CIR_OPWORD    = 5'h08, // 16-bit W
		CIR_COMMAND   = 5'h0A, // 16-bit W
		CIR_CONDITION = 5'h0E, // 16-bit W
		CIR_OPERAND   = 5'h10, // 32-bit R/W
		CIR_REGSELECT = 5'h14, // 16-bit R
		CIR_INSTADDR  = 5'h18, // 32-bit R/W (FPIAR)
		CIR_OPADDR    = 5'h1C; // 32-bit R/W

	// State frame format words (MC68881/MC68882 UM Section 6.4.2)
	localparam [15:0]
		FMT_NULL      = 16'h0000,
		FMT_NOT_READY = 16'h0100,
		FMT_ERR       = 16'h0200,
		FMT_IDLE_882  = 16'h1F38, // 56 bytes = 14 longwords
		FMT_BUSY_882  = 16'h1FD4; // 212 bytes = 53 longwords

	localparam [31:0] BUSY_MAGIC = 32'h6888_2B59;

	//----------------------------------------------------------------------
	// 1-of-2 40 MHz clock enable for ap040_fpu:fpu_core (matches MacIIfx.sdc)
	//----------------------------------------------------------------------
	reg ce_40m;
	always @(posedge clk_80) begin
		if (reset)
			ce_40m <= 1'b0;
		else
			ce_40m <= ~ce_40m;
	end

	//----------------------------------------------------------------------
	// Helper functions
	//----------------------------------------------------------------------
	function [7:0] fmt_byte_len;
		input [2:0] fmt;
		begin
			case (fmt)
				3'd0: fmt_byte_len = 8'd4;  // .L
				3'd1: fmt_byte_len = 8'd4;  // .S
				3'd2: fmt_byte_len = 8'd12; // .X
				3'd3: fmt_byte_len = 8'd12; // .P
				3'd4: fmt_byte_len = 8'd2;  // .W
				3'd5: fmt_byte_len = 8'd8;  // .D
				3'd6: fmt_byte_len = 8'd1;  // .B
				default: fmt_byte_len = 8'd12; // .P {Dn}
			endcase
		end
	endfunction

	function is_valid_882_op;
		input [6:0] op;
		begin
			case (op)
				7'h00, 7'h01, 7'h02, 7'h03, 7'h04, 7'h06,
				7'h08, 7'h09, 7'h0A, 7'h0C, 7'h0D, 7'h0E, 7'h0F,
				7'h10, 7'h11, 7'h12, 7'h14, 7'h15, 7'h16,
				7'h18, 7'h19, 7'h1A, 7'h1C, 7'h1D, 7'h1E, 7'h1F,
				7'h20, 7'h21, 7'h22, 7'h23, 7'h24, 7'h25, 7'h26, 7'h27, 7'h28,
				7'h30, 7'h31, 7'h32, 7'h33, 7'h34, 7'h35, 7'h36, 7'h37,
				7'h38, 7'h3A:
					is_valid_882_op = 1'b1;
				default:
					is_valid_882_op = 1'b0;
			endcase
		end
	endfunction

	function is_core_hw_op;
		input [6:0] op;
		begin
			case (op)
				7'h00, 7'h04, 7'h18, 7'h1A,
				7'h20, 7'h22, 7'h23, 7'h24, 7'h27, 7'h28,
				7'h38, 7'h3A:
					is_core_hw_op = 1'b1;
				default:
					is_core_hw_op = 1'b0;
			endcase
		end
	endfunction

	function [7:0] fp_exc_vector;
		input [7:2] ex;
		begin
			if      (ex[7]) fp_exc_vector = 8'd48; // BSUN
			else if (ex[6]) fp_exc_vector = 8'd54; // SNAN
			else if (ex[5]) fp_exc_vector = 8'd52; // OPERR
			else if (ex[4]) fp_exc_vector = 8'd53; // OVFL
			else if (ex[3]) fp_exc_vector = 8'd51; // UNFL
			else if (ex[2]) fp_exc_vector = 8'd50; // DZ
			else            fp_exc_vector = 8'd49; // INEX1/INEX2
		end
	endfunction

	// Evaluate all 32 MC68882 conditional predicates (MC68881/MC68882 UM Table 4-11)
	function eval_fpcc;
		input [4:0] cond;
		input       n;
		input       z;
		input       nan;
		begin
			case (cond)
				// IEEE Nonaware ($00..$0F)
				5'h00: eval_fpcc = 1'b0;                // F
				5'h01: eval_fpcc = z;                   // EQ
				5'h02: eval_fpcc = ~(nan | z | n);      // OGT
				5'h03: eval_fpcc = z | ~(nan | n);      // OGE
				5'h04: eval_fpcc = n & ~(nan | z);      // OLT
				5'h05: eval_fpcc = z | (n & ~nan);      // OLE
				5'h06: eval_fpcc = ~(nan | z);          // OGL
				5'h07: eval_fpcc = ~nan;                // OR
				5'h08: eval_fpcc = nan;                 // UN
				5'h09: eval_fpcc = nan | z;             // UEQ
				5'h0A: eval_fpcc = nan | ~(n | z);      // UGT
				5'h0B: eval_fpcc = nan | z | ~n;        // UGE
				5'h0C: eval_fpcc = nan | (n & ~z);      // ULT
				5'h0D: eval_fpcc = nan | z | n;         // ULE
				5'h0E: eval_fpcc = ~z;                  // NE
				5'h0F: eval_fpcc = 1'b1;                // T
				// IEEE Aware / Signaling ($10..$1F)
				5'h10: eval_fpcc = 1'b0;                // SF
				5'h11: eval_fpcc = z;                   // SEQ
				5'h12: eval_fpcc = ~(nan | z | n);      // GT
				5'h13: eval_fpcc = z | ~(nan | n);      // GE
				5'h14: eval_fpcc = n & ~(nan | z);      // LT
				5'h15: eval_fpcc = z | (n & ~nan);      // LE
				5'h16: eval_fpcc = ~(nan | z);          // GL
				5'h17: eval_fpcc = ~nan;                // GLE
				5'h18: eval_fpcc = nan;                 // NGLE
				5'h19: eval_fpcc = nan | z;             // NGL
				5'h1A: eval_fpcc = nan | ~(n | z);      // NLE
				5'h1B: eval_fpcc = nan | (n & ~z);      // NGE
				5'h1C: eval_fpcc = nan | z | ~n;        // NLT
				5'h1D: eval_fpcc = nan | z | n;         // NGT
				5'h1E: eval_fpcc = ~z;                  // SNE
				default: eval_fpcc = 1'b1;              // ST
			endcase
		end
	endfunction

	function [2:0] msb_bit8;
		input [7:1] m;
		begin
			if      (m[7]) msb_bit8 = 3'd7;
			else if (m[6]) msb_bit8 = 3'd6;
			else if (m[5]) msb_bit8 = 3'd5;
			else if (m[4]) msb_bit8 = 3'd4;
			else if (m[3]) msb_bit8 = 3'd3;
			else if (m[2]) msb_bit8 = 3'd2;
			else if (m[1]) msb_bit8 = 3'd1;
			else           msb_bit8 = 3'd0;
		end
	endfunction

	function calc_din_nice;
		input [2:0]  fmt;
		input [94:0] d;
		begin
			case (fmt)
				3'd0, 3'd4, 3'd6: calc_din_nice = 1'b1;
				3'd1: calc_din_nice = (d[94:64] == 31'd0) ||
				                      (d[94:87] >= 8'd67 && d[94:87] <= 8'd187);
				3'd5: calc_din_nice = (d[94:32] == 63'd0) ||
				                      (d[94:84] >= 11'd963 && d[94:84] <= 11'd1083);
				default: calc_din_nice = (d[63:0] == 64'd0) ? (d[94:80] != 15'h7FFF) :
				                         (d[63] && d[94:80] >= 15'd16323 && d[94:80] <= 15'd16443);
			endcase
		end
	endfunction

	function mem_is_denorm_or_unnorm;
		input [2:0]  fmt;
		input [94:0] d;
		begin
			case (fmt)
				3'd1: mem_is_denorm_or_unnorm = (d[94:87] == 8'd0) && (d[86:64] != 23'd0);
				3'd5: mem_is_denorm_or_unnorm = (d[94:84] == 11'd0) && (d[83:32] != 52'd0);
				3'd2: mem_is_denorm_or_unnorm = (d[94:80] != 15'h7FFF) &&
				                                ((!d[63] && d[62:0] != 63'd0) ||
				                                 (d[94:80] != 15'd0 && d[63:0] == 64'd0));
				default: mem_is_denorm_or_unnorm = 1'b0;
			endcase
		end
	endfunction

	//----------------------------------------------------------------------
	// FSAVE / FRESTORE 64 x 32 M10K State Frame RAM
	//----------------------------------------------------------------------
	(* ramstyle = "M10K" *) reg [31:0] sframe_ram [0:63];
	reg        sframe_we;
	reg  [5:0] sframe_waddr;
	reg [31:0] sframe_wdata;
	reg  [5:0] sframe_raddr;
	reg [31:0] sframe_rdata;

	integer sfi;
	initial begin
		for (sfi = 0; sfi < 64; sfi = sfi + 1)
			sframe_ram[sfi] = 32'd0;
	end

	// Reset-free M10K read/write
	always @(posedge clk_80) begin
		if (sframe_we)
			sframe_ram[sframe_waddr] <= sframe_wdata;
		sframe_rdata <= sframe_ram[sframe_raddr];
	end

	//----------------------------------------------------------------------
	// ap040_fpu:fpu_core signals (PIPE = 0)
	//----------------------------------------------------------------------
	reg         core_req;
	reg   [2:0] core_op_class;
	reg   [6:0] core_opmode;
	reg   [2:0] core_src_fmt;
	reg   [2:0] core_src_r;
	reg   [2:0] core_dst_r;
	reg   [2:0] core_src_r_q;
	reg   [2:0] core_dst_r_q;
	reg  [95:0] core_din;
	wire        core_din_nice = calc_din_nice(core_src_fmt, core_din[94:0]);
	wire        core_done;
	wire        core_accepted;
	wire        core_wb_ok;
	wire        core_unimp;
	wire        core_unsupp;
	wire        core_exc_req;
	wire  [7:0] core_exc_vec;
	wire [95:0] core_dout;
	wire  [3:0] core_fpcc;

	reg   [1:0] core_cr_sel;
	reg         core_cr_we;
	reg  [31:0] core_cr_wdata;
	wire [31:0] core_cr_rdata;
	reg         core_bsun_req;
	wire        core_bsun_enable;

	reg         core_ia_we;
	reg  [31:0] core_ia_wdata;

	reg   [2:0] core_fm_sel;
	reg         core_fm_we;
	reg  [95:0] core_fm_wdata;
	wire [95:0] core_fm_rdata;

	wire        core_fpu_used;
	wire        core_pdone;
	wire  [7:0] core_okv_next;
	wire        core_pbusy;
	wire        core_fstate_unimp;
	wire        core_fstate_busy;
	wire [31:0] core_frame_rdata;
	wire  [7:0] core_cur_vec;
	wire        core_frestore_e1_pend;
	wire        core_frestore_resume;
	reg         core_fp_reset;
	reg         core_fsave_ack;

	ap040_fpu #(
		.PIPE(0)
	) fpu_core (
		.clk               (clk_80),
		.nreset            (~reset),
		.ce                (ce_40m),
		.req               (core_req),
		.op_class          (core_op_class),
		.opmode            (core_opmode),
		.src_fmt           (core_src_fmt),
		.src_r             (core_src_r_q),
		.dst_r             (core_dst_r_q),
		.src_r_pre         (core_src_r),
		.dst_r_pre         (core_dst_r),
		.din               (core_din),
		.din_nice          (core_din_nice),
		.done              (core_done),
		.accepted          (core_accepted),
		.wb_ok             (core_wb_ok),
		.unimp             (core_unimp),
		.unsupp            (core_unsupp),
		.exc_req           (core_exc_req),
		.exc_vec           (core_exc_vec),
		.dout              (core_dout),
		.fpcc              (core_fpcc),
		.cr_sel            (core_cr_sel),
		.cr_we             (core_cr_we),
		.cr_wdata          (core_cr_wdata),
		.cr_rdata          (core_cr_rdata),
		.bsun_req          (core_bsun_req),
		.bsun_enable       (core_bsun_enable),
		.ia_we             (core_ia_we),
		.ia_wdata          (core_ia_wdata),
		.fm_sel            (core_fm_sel),
		.fm_we             (core_fm_we),
		.fm_wdata          (core_fm_wdata),
		.fm_rdata          (core_fm_rdata),
		.fpu_used          (core_fpu_used),
		.pdone             (core_pdone),
		.okv_next          (core_okv_next),
		.sel_x             (1'b0),
		.aok_x             (1'b0),
		.bok_x             (1'b0),
		.opmode_n          (7'd0),
		.op_class_n        (3'd0),
		.src_fmt_n         (3'd0),
		.pbusy             (core_pbusy),
		.fstate_unimp      (core_fstate_unimp),
		.fstate_busy       (core_fstate_busy),
		.frame_raddr       (4'd0),
		.frame_rdata       (core_frame_rdata),
		.fsave_ack         (core_fsave_ack),
		.frestore_idle     (1'b0),
		.frestore_unimp    (1'b0),
		.pend_capture      (1'b0),
		.cur_vec           (core_cur_vec),
		.frestore_e1_pend  (core_frestore_e1_pend),
		.frestore_cusavepc (8'd0),
		.frestore_et15     (1'b0),
		.frestore_fpt15    (1'b0),
		.frestore_resume   (core_frestore_resume),
		.frestore_busy     (1'b0),
		.frestore_we       (1'b0),
		.frestore_wf       (4'd0),
		.frestore_wd       (32'd0),
		.fp_reset          (core_fp_reset)
	);

	//----------------------------------------------------------------------
	// mc68882_ext Extension Unit signals
	//----------------------------------------------------------------------
	reg                ext_req;
	reg          [2:0] ext_mode;
	reg          [6:0] ext_opmode;
	reg                ext_is_fmovecr;
	reg          [2:0] ext_fmt_sel;
	reg signed   [6:0] ext_k_factor;
	reg         [79:0] ext_src_a;
	reg         [79:0] ext_dst_b;
	reg         [95:0] ext_din_raw;
	wire               ext_done;
	wire        [79:0] ext_res_a;
	wire               ext_res_a_we;
	wire        [79:0] ext_res_b;
	wire               ext_res_b_we;
	wire        [95:0] ext_dout_raw;
	wire         [3:0] ext_res_cc;
	wire               ext_res_cc_we;
	wire         [7:0] ext_res_quot;
	wire               ext_res_quot_we;
	wire         [7:0] ext_res_exc;
	wire         [4:0] ext_res_aexc;

	reg [31:0] fpcr_shadow;
	reg [31:0] fpiar_shadow;

	mc68882_ext u_ext (
		.clk         (clk_80),
		.reset       (reset),
		.req         (ext_req),
		.req_mode    (ext_mode),
		.opmode      (ext_opmode),
		.is_fmovecr  (ext_is_fmovecr),
		.fmt_sel     (ext_fmt_sel),
		.k_factor    (ext_k_factor),
		.src_a       (ext_src_a),
		.dst_b       (ext_dst_b),
		.din_raw     (ext_din_raw),
		.fpcr_mode   (fpcr_shadow[7:4]),
		.done        (ext_done),
		.res_a       (ext_res_a),
		.res_a_we    (ext_res_a_we),
		.res_b       (ext_res_b),
		.res_b_we    (ext_res_b_we),
		.dout_raw    (ext_dout_raw),
		.res_cc      (ext_res_cc),
		.res_cc_we   (ext_res_cc_we),
		.res_quot    (ext_res_quot),
		.res_quot_we (ext_res_quot_we),
		.res_exc     (ext_res_exc),
		.res_aexc    (ext_res_aexc)
	);

	//----------------------------------------------------------------------
	// BIU & Protocol State Machine
	//----------------------------------------------------------------------
	localparam [4:0]
		BIU_IDLE        = 5'd0,
		BIU_GET_DYN_REG = 5'd1,
		BIU_XFER_IN     = 5'd2,
		BIU_PREP_MEM    = 5'd3,
		BIU_UNPACK_P    = 5'd4,
		BIU_NORM_MEM    = 5'd5,
		BIU_PRE_RD1     = 5'd6,
		BIU_PRE_RD2     = 5'd7,
		BIU_EXEC_CORE   = 5'd8,
		BIU_FALLBACK_1  = 5'd9,
		BIU_FALLBACK_2  = 5'd10,
		BIU_EXEC_EXT    = 5'd11,
		BIU_WB_EXT_B    = 5'd12,
		BIU_WB_EXT_A    = 5'd13,
		BIU_WB_EXT_SR   = 5'd14,
		BIU_XFER_OUT    = 5'd15,
		BIU_CR_WAIT     = 5'd16,
		BIU_FMOVEM_INIT = 5'd17,
		BIU_FMOVEM_XFER = 5'd18,
		BIU_FMOVEM_WAIT = 5'd19,
		BIU_FSAVE_SNAP  = 5'd20,
		BIU_FSAVE_XFER  = 5'd21,
		BIU_FREST_XFER  = 5'd22,
		BIU_FALLBACK_0  = 5'd23,
		BIU_FALLBACK_W  = 5'd24;

	(* syn_encoding = "user" *) reg [4:0] biu_state;
	reg  [4:0] saved_biu_state;

	// Bus handshake registers
	reg        bus_busy;
	reg        bus_ack;
	reg        bus_dsack0_n;
	reg        bus_dsack1_n;
	reg [31:0] bus_rdata;

	assign fpu_rdata    = bus_rdata;
	assign fpu_dsack0_n = (fpu_cs && !cpu_as_n && bus_ack) ? bus_dsack0_n : 1'b1;
	assign fpu_dsack1_n = (fpu_cs && !cpu_as_n && bus_ack) ? bus_dsack1_n : 1'b1;

	// Architectural BIU state
	reg        mc68882_used;
	reg [15:0] cmd_reg;
	reg [15:0] opword_reg;
	reg [31:0] op_addr_reg;
	reg [31:0] last_op_cir;
	reg [95:0] op_buf;
	reg [95:0] res_buf;
	reg  [2:0] eff_fmt;
	reg        force_ext_subnorm;
	reg  [7:0] unpack_exc_acc;
	reg  [4:0] unpack_aexc_acc;
	reg signed [6:0] dyn_k_reg;

	reg  [7:0] xfer_len;
	reg  [7:0] xfer_pos;
	reg  [2:0] xfer_vea;
	reg  [2:0] cr_rem_mask;
	reg        first_pc_pend;
	reg        post_exc_pend;

	// Conditional & Exception state
	reg        cond_pending;
	reg        cond_true;
	reg        bsun_wait_ce;
	reg        exc_pending;
	reg        exc_pre_type; // 1 = $1C00 pre-instruction, 0 = $1D00 mid-instruction
	reg        exc_pc_req;   // 1 = include PC bit ($4000) on exception primitive
	reg  [7:0] exc_vec;

	// FMOVEM state
	reg  [7:0] fmovem_mask;
	reg  [7:0] fmovem_rem_mask;
	reg  [1:0] fmovem_widx;
	reg        fmovem_rd_primed;

	// FSAVE / FRESTORE state
	reg  [1:0] fsave_mode;   // 1 = Idle ($1F38), 2 = Busy ($1FD4)
	reg  [5:0] fsave_idx;
	reg  [3:0] snap_step;
	reg [15:0] restore_resp;
	reg  [1:0] frest_mode;   // 1 = Idle ($1F38), 2 = Busy ($1FD4)
	reg  [5:0] frest_idx;
	reg  [5:0] frest_total;
	reg        frest_magic_ok;

	// Pending writeback latches from mc68882_ext
	reg [79:0] wb_res_a;
	reg        wb_res_a_en;
	reg [79:0] wb_res_b;
	reg [31:0] wb_fpsr_val;
	reg  [7:0] wb_new_exc;

	// Combinational FMOVEM current register index
	wire [2:0] fmovem_bit_hi = msb_bit8(fmovem_rem_mask[7:1]);
	wire [2:0] fmovem_cur_reg = cmd_reg[12] ? (3'd7 - fmovem_bit_hi) : fmovem_bit_hi;
	wire [7:0] fmovem_next_mask = fmovem_rem_mask & ~(8'd1 << fmovem_bit_hi);
	wire [2:0] fmovem_next_bit = msb_bit8(fmovem_next_mask[7:1]);
	wire [2:0] fmovem_next_reg = cmd_reg[12] ? (3'd7 - fmovem_next_bit) : fmovem_next_bit;

	// Combinational Control Register count and ValidEA
	wire [2:0] cmd_cr_mask = cmd_reg[12:10];
	wire [2:0] cmd_cr_cnt  = {2'd0, cmd_cr_mask[2]} + {2'd0, cmd_cr_mask[1]} + {2'd0, cmd_cr_mask[0]};

	// Combinational Response CIR value
	reg [15:0] resp_word_comb;
	always @* begin
		case (biu_state)
			BIU_IDLE: begin
				if (exc_pending) begin
					resp_word_comb = {1'b0, exc_pc_req, 1'b0,
					                  exc_pre_type ? 5'b11100 : 5'b11101,
					                  exc_vec};
				end else if (cond_pending) begin
					resp_word_comb = cond_true ? 16'h0901 : 16'h0900;
				end else begin
					resp_word_comb = 16'h0802; // Null: CA=0, PF=1
				end
			end

			BIU_GET_DYN_REG: begin
				// Transfer single main CPU data register Dn -> Operand CIR
				resp_word_comb = {1'b1, first_pc_pend, 1'b0, 5'b01100, 5'b00000, cmd_reg[6:4]};
			end

			BIU_XFER_IN: begin
				// Evaluate EA and transfer data (<ea> -> Operand CIR)
				resp_word_comb = {1'b1, first_pc_pend, 1'b0, 2'b10, xfer_vea, xfer_len};
			end

			BIU_XFER_OUT: begin
				// Evaluate EA and transfer data (Operand CIR -> <ea>)
				resp_word_comb = {post_exc_pend, first_pc_pend, 1'b1, 2'b10, xfer_vea, xfer_len};
			end

			BIU_FMOVEM_XFER: begin
				// Transfer multiple coprocessor registers (12 bytes each)
				if (cmd_reg[13])
					resp_word_comb = 16'h210C; // DR=1 (FPU -> <ea>), CA=0
				else
					resp_word_comb = 16'h810C; // DR=0 (<ea> -> FPU), CA=1
			end

			default: begin
				// Null with Come-Again & Interrupts Allowed ($8900 / $C900)
				resp_word_comb = {1'b1, first_pc_pend, 1'b0, 5'b01001, 8'h00};
			end
		endcase
	end

	// Combinational remaining chunk size on Operand CIR transfers
	wire [7:0] xfer_rem   = xfer_len - xfer_pos;
	wire [7:0] xfer_chunk = (xfer_rem >= 8'd4) ? 8'd4 : xfer_rem;

	// Combinational live FPSR read (core_cr_sel parked at 2'd1 when !core_cr_we)
	wire [31:0] live_fpsr = core_cr_rdata;

	// Combinational Idle FSAVE word mux (idx 13 down to 0)
	reg [31:0] idle_fsave_word;
	always @* begin
		case (fsave_idx[3:0])
			4'd13: idle_fsave_word = exc_pending ? {4'hB, 1'b1, 3'b000, 16'h0000, exc_vec} : 32'hB000_0000;
			4'd12: idle_fsave_word = last_op_cir;
			4'd11: idle_fsave_word = op_buf[31:0];
			4'd10: idle_fsave_word = op_buf[63:32];
			4'd9:  idle_fsave_word = op_buf[95:64];
			4'd8:  idle_fsave_word = {cmd_reg, 16'h0000};
			default: idle_fsave_word = sframe_rdata;
		endcase
	end

	//----------------------------------------------------------------------
	// Main Sequential Logic (clk_80)
	//----------------------------------------------------------------------
	always @(posedge clk_80) begin
		if (reset) begin
			biu_state         <= BIU_IDLE;
			saved_biu_state   <= BIU_IDLE;
			bus_busy          <= 1'b0;
			bus_ack           <= 1'b0;
			bus_dsack0_n      <= 1'b1;
			bus_dsack1_n      <= 1'b1;
			bus_rdata         <= 32'd0;

			mc68882_used      <= 1'b0;
			cmd_reg           <= 16'd0;
			opword_reg        <= 16'd0;
			op_addr_reg       <= 32'd0;
			last_op_cir       <= 32'd0;
			op_buf            <= 96'd0;
			res_buf           <= 96'd0;
			eff_fmt           <= 3'd0;
			force_ext_subnorm <= 1'b0;
			unpack_exc_acc    <= 8'd0;
			unpack_aexc_acc   <= 5'd0;
			dyn_k_reg         <= 7'sd0;

			xfer_len          <= 8'd0;
			xfer_pos          <= 8'd0;
			xfer_vea          <= 3'd0;
			cr_rem_mask       <= 3'd0;
			first_pc_pend     <= 1'b0;
			post_exc_pend     <= 1'b0;

			cond_pending      <= 1'b0;
			cond_true         <= 1'b0;
			bsun_wait_ce      <= 1'b0;
			exc_pending       <= 1'b0;
			exc_pre_type      <= 1'b0;
			exc_pc_req        <= 1'b0;
			exc_vec           <= 8'd0;

			fmovem_mask       <= 8'd0;
			fmovem_rem_mask   <= 8'd0;
			fmovem_widx       <= 2'd0;
			fmovem_rd_primed  <= 1'b0;

			fsave_mode        <= 2'd0;
			fsave_idx         <= 6'd0;
			snap_step         <= 4'd0;
			restore_resp      <= 16'd0;
			frest_mode        <= 2'd0;
			frest_idx         <= 6'd0;
			frest_total       <= 6'd0;
			frest_magic_ok    <= 1'b0;

			wb_res_a          <= 80'd0;
			wb_res_a_en       <= 1'b0;
			wb_res_b          <= 80'd0;
			wb_fpsr_val       <= 32'd0;
			wb_new_exc        <= 8'd0;

			fpcr_shadow       <= 32'd0;
			fpiar_shadow      <= 32'd0;

			core_req          <= 1'b0;
			core_op_class     <= 3'd0;
			core_opmode       <= 7'd0;
			core_src_fmt      <= 3'd0;
			core_src_r        <= 3'd0;
			core_dst_r        <= 3'd0;
			core_src_r_q      <= 3'd0;
			core_dst_r_q      <= 3'd0;
			core_din          <= 96'd0;
			core_cr_sel       <= 2'd1; // parked on FPSR
			core_cr_we        <= 1'b0;
			core_cr_wdata     <= 32'd0;
			core_bsun_req     <= 1'b0;
			core_ia_we        <= 1'b0;
			core_ia_wdata     <= 32'd0;
			core_fm_sel       <= 3'd0;
			core_fm_we        <= 1'b0;
			core_fm_wdata     <= 96'd0;
			core_fp_reset     <= 1'b0;
			core_fsave_ack    <= 1'b0;

			ext_req           <= 1'b0;
			ext_mode          <= 3'd0;
			ext_opmode        <= 7'd0;
			ext_is_fmovecr    <= 1'b0;
			ext_fmt_sel       <= 3'd0;
			ext_k_factor      <= 7'sd0;
			ext_src_a         <= 80'd0;
			ext_dst_b         <= 80'd0;
			ext_din_raw       <= 96'd0;

			sframe_we         <= 1'b0;
			sframe_waddr      <= 6'd0;
			sframe_wdata      <= 32'd0;
			sframe_raddr      <= 6'd0;
		end else begin
			ext_req   <= 1'b0;
			sframe_we <= 1'b0;

			// Clear ce_40m-qualified pulses to fpu_core once sampled by ce_40m
			if (ce_40m) begin
				core_src_r_q   <= core_src_r;
				core_dst_r_q   <= core_dst_r;
				core_req       <= 1'b0;
				core_bsun_req  <= 1'b0;
				core_ia_we     <= 1'b0;
				core_fm_we     <= 1'b0;
				core_fp_reset  <= 1'b0;
				core_fsave_ack <= 1'b0;
				if (core_cr_we) begin
					core_cr_we  <= 1'b0;
					core_cr_sel <= 2'd1; // park back on FPSR
				end
			end

			if (bsun_wait_ce && ce_40m && !core_bsun_req) begin
				bsun_wait_ce <= 1'b0;
			end

			// Release bus handshake immediately when CPU negates /AS
			if (!fpu_cs || cpu_as_n) begin
				bus_busy <= 1'b0;
				bus_ack  <= 1'b0;
			end

			//--------------------------------------------------------------
			// Background FPU execution & writeback state transitions
			//--------------------------------------------------------------
			case (biu_state)
				BIU_PREP_MEM: begin
					unpack_exc_acc    <= 8'd0;
					unpack_aexc_acc   <= 5'd0;
					force_ext_subnorm <= 1'b0;
					if (cmd_reg[12:10] == 3'd3) begin
						// Unpack 96-bit Packed-Decimal Real (.P) -> 80-bit
						ext_req        <= 1'b1;
						ext_mode       <= 3'd1; // MODE_UNPACK_P
						ext_opmode     <= cmd_reg[6:0];
						ext_is_fmovecr <= 1'b0;
						ext_din_raw    <= op_buf;
						biu_state      <= BIU_UNPACK_P;
					end else if (mem_is_denorm_or_unnorm(cmd_reg[12:10], op_buf[94:0])) begin
						ext_req        <= 1'b1;
						ext_mode       <= 3'd3; // MODE_NORM_MEM
						ext_fmt_sel    <= cmd_reg[12:10];
						ext_is_fmovecr <= 1'b0;
						ext_din_raw    <= op_buf;
						biu_state      <= BIU_NORM_MEM;
					end else begin
						eff_fmt   <= cmd_reg[12:10];
						core_src_r <= (cmd_reg[15:13] == 3'b011) ? cmd_reg[9:7] : cmd_reg[12:10];
						core_dst_r <= cmd_reg[9:7];
						biu_state <= BIU_PRE_RD1;
					end
				end

				BIU_UNPACK_P: begin
					if (ext_done) begin
						op_buf          <= {ext_res_a[79], ext_res_a[78:64], 16'd0, ext_res_a[63:0]};
						eff_fmt         <= 3'd2;
						unpack_exc_acc  <= ext_res_exc;
						unpack_aexc_acc <= ext_res_aexc;
						core_src_r      <= cmd_reg[12:10];
						core_dst_r      <= cmd_reg[9:7];
						biu_state       <= BIU_PRE_RD1;
					end
				end

				BIU_NORM_MEM: begin
					if (ext_done) begin
						op_buf            <= {ext_res_a[79], ext_res_a[78:64], 16'd0, ext_res_a[63:0]};
						eff_fmt           <= 3'd2;
						force_ext_subnorm <= ext_res_b_we;
						core_src_r        <= cmd_reg[12:10];
						core_dst_r        <= cmd_reg[9:7];
						biu_state         <= BIU_PRE_RD1;
					end
				end

				BIU_PRE_RD1: begin
					// Wait 1 ce_40m tick so fpregs M10K reads src_r and dst_r
					if (ce_40m) begin
						biu_state <= BIU_PRE_RD2;
					end
				end

				BIU_PRE_RD2: begin
					if (ce_40m) begin
						if (cmd_reg[15:13] == 3'b011 &&
						    (cmd_reg[12:10] == 3'd3 || cmd_reg[12:10] == 3'd7)) begin
							// FMOVE.P FPm, <ea>{#k}/{Dn}
							ext_req        <= 1'b1;
							ext_mode       <= 3'd2; // MODE_PACK_P
							ext_is_fmovecr <= 1'b0;
							ext_k_factor   <= (cmd_reg[12:10] == 3'd7) ? dyn_k_reg : $signed(cmd_reg[6:0]);
							ext_src_a      <= {core_fm_rdata[95], core_fm_rdata[94:80], core_fm_rdata[63:0]};
							biu_state      <= BIU_EXEC_EXT;
						end else if (cmd_reg[15:13] == 3'b010 && cmd_reg[12:10] == 3'd7) begin
							// FMOVECR #ccc, FPn
							ext_req        <= 1'b1;
							ext_mode       <= 3'd0; // MODE_OP
							ext_opmode     <= cmd_reg[6:0];
							ext_is_fmovecr <= 1'b1;
							biu_state      <= BIU_EXEC_EXT;
						end else if (cmd_reg[15:13] != 3'b011 &&
						             (!is_core_hw_op(cmd_reg[6:0]) || force_ext_subnorm || unpack_exc_acc != 8'd0)) begin
							// Transcendental / FINT..FREM / subnormal / unpacked .P arithmetic:
							// latch source operand now, read destination FPn on next ce_40m
							if (cmd_reg[15:13] == 3'b010)
								ext_src_a <= {op_buf[95], op_buf[94:80], op_buf[63:0]};
							else
								ext_src_a <= {core_fm_rdata[95], core_fm_rdata[94:80], core_fm_rdata[63:0]};
							core_src_r <= cmd_reg[9:7]; // read dst FPn via fm_rdata
							biu_state  <= BIU_FALLBACK_W;
						end else begin
							// Dispatch to ap040_fpu:fpu_core
							core_op_class <= cmd_reg[15:13];
							core_opmode   <= cmd_reg[6:0];
							core_src_fmt  <= eff_fmt;
							core_din      <= op_buf;
							core_req      <= 1'b1;
							biu_state     <= BIU_EXEC_CORE;
						end
					end
				end

				BIU_EXEC_CORE: begin
					if (ce_40m && (core_done || core_exc_req)) begin
						if (cmd_reg[15:13] == 3'b011) begin
							res_buf  <= core_dout;
							xfer_pos <= 8'd0;
							xfer_len <= fmt_byte_len(cmd_reg[12:10]);
							xfer_vea <= (fmt_byte_len(cmd_reg[12:10]) <= 8'd4) ? 3'b001 : 3'b010;
							if (core_exc_req && ((live_fpsr[14:13] & fpcr_shadow[14:13]) != 2'b00)) begin
								// Enabled SNAN or OPERR on store: trap without modifying <ea>
								exc_pending  <= 1'b1;
								exc_pre_type <= 1'b0;
								exc_pc_req   <= 1'b0;
								exc_vec      <= core_exc_vec;
								biu_state    <= BIU_IDLE;
							end else begin
								post_exc_pend <= core_exc_req;
								if (core_exc_req) exc_vec <= core_exc_vec;
								biu_state <= BIU_XFER_OUT;
							end
						end else begin
							if (core_exc_req) begin
								exc_pending  <= 1'b1;
								exc_pre_type <= 1'b0;
								exc_pc_req   <= 1'b0;
								exc_vec      <= core_exc_vec;
							end
							biu_state <= BIU_IDLE;
						end
					end else if (ce_40m && (core_unsupp || core_unimp)) begin
						// Subnormal / unnormal register fallback -> execute in mc68882_ext
						core_fsave_ack <= 1'b1;
						core_src_r     <= (cmd_reg[15:13] == 3'b011) ? cmd_reg[9:7] : cmd_reg[12:10];
						biu_state      <= BIU_FALLBACK_0;
					end
				end

				BIU_FALLBACK_0: begin
					if (ce_40m) begin
						biu_state <= BIU_FALLBACK_1;
					end
				end

				BIU_FALLBACK_1: begin
					if (ce_40m) begin
						if (cmd_reg[15:13] == 3'b010)
							ext_src_a <= {op_buf[95], op_buf[94:80], op_buf[63:0]};
						else
							ext_src_a <= {core_fm_rdata[95], core_fm_rdata[94:80], core_fm_rdata[63:0]};
						core_src_r <= cmd_reg[9:7];
						biu_state  <= BIU_FALLBACK_W;
					end
				end

				BIU_FALLBACK_W: begin
					if (ce_40m) begin
						biu_state <= BIU_FALLBACK_2;
					end
				end

				BIU_FALLBACK_2: begin
					if (ce_40m) begin
						ext_dst_b      <= {core_fm_rdata[95], core_fm_rdata[94:80], core_fm_rdata[63:0]};
						ext_req        <= 1'b1;
						ext_mode       <= (cmd_reg[15:13] == 3'b011) ? 3'd4 : 3'd0;
						ext_opmode     <= cmd_reg[6:0];
						ext_is_fmovecr <= 1'b0;
						ext_fmt_sel    <= cmd_reg[12:10];
						biu_state      <= BIU_EXEC_EXT;
					end
				end

				BIU_EXEC_EXT: begin
					if (ext_done) begin
						wb_new_exc  <= ext_res_exc | unpack_exc_acc;
						wb_fpsr_val <= {4'd0,
						                ext_res_cc_we ? ext_res_cc : live_fpsr[27:24],
						                ext_res_quot_we ? ext_res_quot : live_fpsr[23:16],
						                ext_res_exc | unpack_exc_acc,
						                live_fpsr[7:3] | ext_res_aexc | unpack_aexc_acc,
						                3'b000};
						res_buf     <= ext_dout_raw;

						// Suppress destination FP register writeback on enabled SNAN/OPERR/DZ
						if ((((ext_res_exc | unpack_exc_acc) & fpcr_shadow[15:8]) & 8'b0110_0100) != 8'd0) begin
							wb_res_a_en <= 1'b0;
						end else begin
							wb_res_a_en <= ext_res_a_we;
						end
						wb_res_a <= ext_res_a;
						wb_res_b <= ext_res_b;

						if (ext_res_b_we && (cmd_reg[2:0] != cmd_reg[9:7]) &&
						    ((((ext_res_exc | unpack_exc_acc) & fpcr_shadow[15:8]) & 8'b0110_0100) == 8'd0)) begin
							biu_state <= BIU_WB_EXT_B;
						end else if (ext_res_a_we &&
						             ((((ext_res_exc | unpack_exc_acc) & fpcr_shadow[15:8]) & 8'b0110_0100) == 8'd0)) begin
							biu_state <= BIU_WB_EXT_A;
						end else begin
							biu_state <= BIU_WB_EXT_SR;
						end
					end
				end

				BIU_WB_EXT_B: begin
					if (ce_40m && !core_fm_we) begin
						core_fm_sel   <= cmd_reg[2:0]; // FPc cosine register
						core_fm_wdata <= {wb_res_b[79], wb_res_b[78:64], 16'd0, wb_res_b[63:0]};
						core_fm_we    <= 1'b1;
						biu_state     <= wb_res_a_en ? BIU_WB_EXT_A : BIU_WB_EXT_SR;
					end
				end

				BIU_WB_EXT_A: begin
					if (ce_40m && !core_fm_we) begin
						core_fm_sel   <= cmd_reg[9:7]; // FPn / FPs destination register
						core_fm_wdata <= {wb_res_a[79], wb_res_a[78:64], 16'd0, wb_res_a[63:0]};
						core_fm_we    <= 1'b1;
						biu_state     <= BIU_WB_EXT_SR;
					end
				end

				BIU_WB_EXT_SR: begin
					if (ce_40m && !core_cr_we && !core_fm_we) begin
						core_cr_sel   <= 2'd1; // FPSR
						core_cr_wdata <= wb_fpsr_val;
						core_cr_we    <= 1'b1;

						if (cmd_reg[15:13] == 3'b011) begin
							xfer_pos <= 8'd0;
							xfer_len <= fmt_byte_len(cmd_reg[12:10]);
							xfer_vea <= (fmt_byte_len(cmd_reg[12:10]) <= 8'd4) ? 3'b001 : 3'b010;
							if ((wb_new_exc[6:5] & fpcr_shadow[14:13]) != 2'b00) begin
								exc_pending  <= 1'b1;
								exc_pre_type <= 1'b0;
								exc_pc_req   <= 1'b0;
								exc_vec      <= fp_exc_vector(wb_new_exc[7:2] & fpcr_shadow[15:10]);
								biu_state    <= BIU_IDLE;
							end else begin
								post_exc_pend <= ((wb_new_exc & fpcr_shadow[15:8]) != 8'd0);
								if ((wb_new_exc & fpcr_shadow[15:8]) != 8'd0)
									exc_vec <= fp_exc_vector(wb_new_exc[7:2] & fpcr_shadow[15:10]);
								biu_state <= BIU_XFER_OUT;
							end
						end else begin
							if ((wb_new_exc & fpcr_shadow[15:8]) != 8'd0) begin
								exc_pending  <= 1'b1;
								exc_pre_type <= 1'b0;
								exc_pc_req   <= 1'b0;
								exc_vec      <= fp_exc_vector(wb_new_exc[7:2] & fpcr_shadow[15:10]);
							end
							biu_state <= BIU_IDLE;
						end
					end
				end

				BIU_CR_WAIT: begin
					if (ce_40m && !core_cr_we) begin
						biu_state <= BIU_IDLE;
					end
				end

				BIU_FMOVEM_INIT: begin
					fmovem_widx <= 2'd0;
					if (cmd_reg[13] && fmovem_rem_mask != 8'd0) begin
						core_src_r       <= fmovem_cur_reg;
						fmovem_rd_primed <= 1'b0;
						biu_state        <= BIU_FMOVEM_WAIT;
					end else begin
						biu_state <= BIU_FMOVEM_XFER;
					end
				end

				BIU_FMOVEM_WAIT: begin
					if (ce_40m) begin
						if (!fmovem_rd_primed) begin
							fmovem_rd_primed <= 1'b1;
						end else begin
							res_buf   <= core_fm_rdata;
							biu_state <= BIU_FMOVEM_XFER;
						end
					end
				end

				BIU_FSAVE_SNAP: begin
					// Snapshot live mid-instruction BIU registers into Busy frame slots 40..52
					sframe_we    <= 1'b1;
					sframe_waddr <= 6'd40 + {2'd0, snap_step};
					case (snap_step)
						4'd0:  sframe_wdata <= BUSY_MAGIC;
						4'd1:  sframe_wdata <= {11'd0, saved_biu_state, cmd_reg};
						4'd2:  sframe_wdata <= op_buf[95:64];
						4'd3:  sframe_wdata <= op_buf[63:32];
						4'd4:  sframe_wdata <= op_buf[31:0];
						4'd5:  sframe_wdata <= res_buf[95:64];
						4'd6:  sframe_wdata <= res_buf[63:32];
						4'd7:  sframe_wdata <= res_buf[31:0];
						4'd8:  sframe_wdata <= {xfer_len, xfer_pos, fmovem_mask, fmovem_rem_mask};
						4'd9:  sframe_wdata <= {7'd0, first_pc_pend, post_exc_pend, exc_pending, exc_pre_type, exc_pc_req,
						                        fmovem_widx, cr_rem_mask, xfer_vea, eff_fmt, 2'b00, dyn_k_reg};
						4'd10: sframe_wdata <= {24'd0, exc_vec};
						4'd11: sframe_wdata <= op_addr_reg;
						default: sframe_wdata <= last_op_cir;
					endcase
					if (snap_step == 4'd12) begin
						fsave_mode   <= 2'd2;
						fsave_idx    <= 6'd52;
						sframe_raddr <= 6'd52;
						biu_state    <= BIU_FSAVE_XFER;
					end else begin
						snap_step <= snap_step + 4'd1;
					end
				end

				default: ;
			endcase

			//--------------------------------------------------------------
			// MC68030 CPU-Space Bus Access Handler
			//--------------------------------------------------------------
			if (fpu_cs && !cpu_as_n && !cpu_ds_n && !bus_busy) begin
				// Hold DSACK wait states if a prerequisite ce_40m register commit or M10K read is in progress
				if ((cpu_addr == CIR_RESPONSE && bsun_wait_ce) ||
				    (cpu_addr == CIR_RESPONSE && core_cr_we) ||
				    (cpu_addr == CIR_OPERAND && biu_state == BIU_FMOVEM_WAIT) ||
				    (cpu_addr == CIR_OPERAND && (core_fm_we || core_cr_we)) ||
				    (cpu_addr == CIR_SAVE && biu_state == BIU_FSAVE_SNAP)) begin
					// Wait state (bus_busy and bus_ack remain 0 until ready)
				end else begin
					bus_busy <= 1'b1;
					bus_ack  <= 1'b1;

					// Port size: $10, $18, $1C are 32-bit ({dsack1_n, dsack0_n} = 2'b00);
					// all other CIRs are 16-bit ({dsack1_n, dsack0_n} = 2'b01)
					if (cpu_addr[4:2] == 3'b100 || cpu_addr[4:2] == 3'b110 || cpu_addr[4:2] == 3'b111) begin
						bus_dsack1_n <= 1'b0;
						bus_dsack0_n <= 1'b0;
					end else begin
						bus_dsack1_n <= 1'b0;
						bus_dsack0_n <= 1'b1;
					end

					if (cpu_rw) begin
						//==================================================
						// CIR READS
						//==================================================
						case (cpu_addr & 5'h1E)
							CIR_RESPONSE: begin
								bus_rdata <= {resp_word_comb, resp_word_comb};
								if (biu_state == BIU_IDLE && !exc_pending && cond_pending) begin
									cond_pending <= 1'b0;
								end
								if (biu_state != BIU_IDLE && first_pc_pend) begin
									first_pc_pend <= 1'b0;
								end
							end

							CIR_SAVE: begin
								// Wait with $0100 Not Ready if arithmetic core/ext is mid-loop
								if (biu_state == BIU_PREP_MEM || biu_state == BIU_UNPACK_P ||
								    biu_state == BIU_NORM_MEM || biu_state == BIU_PRE_RD1 ||
								    biu_state == BIU_PRE_RD2  || biu_state == BIU_EXEC_CORE ||
								    biu_state == BIU_FALLBACK_0 || biu_state == BIU_FALLBACK_1 ||
								    biu_state == BIU_FALLBACK_W || biu_state == BIU_FALLBACK_2 ||
								    biu_state == BIU_EXEC_EXT || biu_state == BIU_WB_EXT_B ||
								    biu_state == BIU_WB_EXT_A || biu_state == BIU_WB_EXT_SR ||
								    biu_state == BIU_CR_WAIT) begin
									bus_rdata <= {FMT_NOT_READY, FMT_NOT_READY};
								end else if (biu_state == BIU_FSAVE_XFER) begin
									// Snapshot just completed on prior wait cycles
									bus_rdata <= {FMT_BUSY_882, FMT_BUSY_882};
								end else if (biu_state != BIU_IDLE && biu_state != BIU_FREST_XFER) begin
									// Mid-instruction dialog -> snapshot into 212B Busy frame ($1FD4)
									bus_busy        <= 1'b0;
									bus_ack         <= 1'b0;
									saved_biu_state <= biu_state;
									snap_step       <= 4'd0;
									biu_state       <= BIU_FSAVE_SNAP;
								end else if (!mc68882_used && !exc_pending) begin
									bus_rdata <= {FMT_NULL, FMT_NULL};
								end else begin
									// MC68882 56-byte (14-longword) Idle frame ($1F38)
									bus_rdata    <= {FMT_IDLE_882, FMT_IDLE_882};
									fsave_mode   <= 2'd1;
									fsave_idx    <= 6'd13;
									sframe_raddr <= 6'd7;
									biu_state    <= BIU_FSAVE_XFER;
								end
							end

							CIR_RESTORE: begin
								bus_rdata <= {restore_resp, restore_resp};
							end

							CIR_REGSELECT: begin
								bus_rdata <= {fmovem_mask, 8'h00, fmovem_mask, 8'h00};
								if (biu_state == BIU_FMOVEM_XFER && fmovem_rem_mask == 8'h00) begin
									biu_state <= BIU_IDLE;
								end
							end

							CIR_OPERAND: begin
								if (biu_state == BIU_FSAVE_XFER) begin
									if (fsave_mode == 2'd1) begin
										bus_rdata <= idle_fsave_word;
										if (fsave_idx <= 6'd8 && fsave_idx != 6'd0)
											sframe_raddr <= fsave_idx - 6'd1;
									end else begin
										bus_rdata <= sframe_rdata;
										if (fsave_idx != 6'd0)
											sframe_raddr <= fsave_idx - 6'd1;
									end
									if (fsave_idx == 6'd0) begin
										exc_pending <= 1'b0;
										biu_state   <= BIU_IDLE;
									end else begin
										fsave_idx <= fsave_idx - 6'd1;
									end
								end else if (biu_state == BIU_FMOVEM_XFER && cmd_reg[13]) begin
									bus_rdata   <= res_buf[95:64];
									last_op_cir <= res_buf[95:64];
									res_buf     <= {res_buf[63:0], 32'd0};
									if (fmovem_widx == 2'd2) begin
										fmovem_widx     <= 2'd0;
										fmovem_rem_mask <= fmovem_next_mask;
										if (fmovem_next_mask == 8'd0) begin
											biu_state <= BIU_IDLE;
										end else begin
											core_src_r       <= fmovem_next_reg;
											fmovem_rd_primed <= 1'b0;
											biu_state        <= BIU_FMOVEM_WAIT;
										end
									end else begin
										fmovem_widx <= fmovem_widx + 2'd1;
									end
								end else begin
									// BIU_XFER_OUT (FMOVE.<fmt> FPm, <ea> or FMOVE/M.L FPcr, <ea>)
									bus_rdata   <= res_buf[95:64];
									last_op_cir <= res_buf[95:64];
									res_buf     <= {res_buf[63:0], 32'd0};
									if ((xfer_pos + xfer_chunk) >= xfer_len) begin
										if (post_exc_pend) begin
											exc_pending   <= 1'b1;
											exc_pre_type  <= 1'b0;
											exc_pc_req    <= 1'b0;
											post_exc_pend <= 1'b0;
										end
										biu_state <= BIU_IDLE;
									end else begin
										xfer_pos <= xfer_pos + xfer_chunk;
									end
								end
							end

							CIR_INSTADDR: begin
								bus_rdata <= fpiar_shadow;
							end

							CIR_OPADDR: begin
								bus_rdata <= op_addr_reg;
							end

							default: begin
								bus_rdata <= 32'd0;
							end
						endcase
					end else begin
						//==================================================
						// CIR WRITES
						//==================================================
						case (cpu_addr & 5'h1E)
							CIR_CONTROL: begin
								// Bit 1: Exception Acknowledge; Bit 0: Processing Abort
								if (cpu_wdata[1]) begin
									exc_pending  <= 1'b0;
									exc_pre_type <= 1'b0;
									exc_pc_req   <= 1'b0;
								end
								if (cpu_wdata[0]) begin
									biu_state     <= BIU_IDLE;
									exc_pending   <= 1'b0;
									cond_pending  <= 1'b0;
									post_exc_pend <= 1'b0;
									first_pc_pend <= 1'b0;
								end
							end

							CIR_RESTORE: begin
								if (cpu_wdata[15:8] == 8'h00) begin
									// Null state frame: reset architectural FPU state
									restore_resp  <= FMT_NULL;
									mc68882_used  <= 1'b0;
									fpcr_shadow   <= 32'd0;
									fpiar_shadow  <= 32'd0;
									core_fp_reset <= 1'b1;
									exc_pending   <= 1'b0;
									cond_pending  <= 1'b0;
									post_exc_pend <= 1'b0;
									first_pc_pend <= 1'b0;
									biu_state     <= BIU_IDLE;
								end else if (cpu_wdata[15:0] == FMT_IDLE_882) begin
									restore_resp <= FMT_IDLE_882;
									mc68882_used <= 1'b1;
									frest_mode   <= 2'd1;
									frest_idx    <= 6'd0;
									frest_total  <= 6'd14;
									exc_pending  <= 1'b0;
									cond_pending <= 1'b0;
									biu_state    <= BIU_FREST_XFER;
								end else if (cpu_wdata[15:0] == FMT_BUSY_882) begin
									restore_resp   <= FMT_BUSY_882;
									mc68882_used   <= 1'b1;
									frest_mode     <= 2'd2;
									frest_idx      <= 6'd0;
									frest_total    <= 6'd53;
									frest_magic_ok <= 1'b0;
									exc_pending    <= 1'b0;
									cond_pending   <= 1'b0;
									biu_state      <= BIU_FREST_XFER;
								end else begin
									// Invalid format word -> return $0200 Format Error on Restore CIR read
									restore_resp <= FMT_ERR;
									biu_state    <= BIU_IDLE;
								end
							end

							CIR_OPWORD: begin
								opword_reg <= cpu_wdata[15:0];
							end

							CIR_COMMAND: begin
								mc68882_used  <= 1'b1;
								cmd_reg       <= cpu_wdata[15:0];
								cond_pending  <= 1'b0;
								exc_pending   <= 1'b0;
								post_exc_pend <= 1'b0;

								case (cpu_wdata[15:13])
									3'b000: begin
										// FPm -> FPn register-to-register
										if (!is_valid_882_op(cpu_wdata[6:0])) begin
											exc_pending  <= 1'b1;
											exc_pre_type <= 1'b1;
											exc_pc_req   <= 1'b0;
											exc_vec      <= 8'd11; // F-Line
											biu_state    <= BIU_IDLE;
										end else begin
											first_pc_pend     <= 1'b1;
											eff_fmt           <= 3'd2;
											unpack_exc_acc    <= 8'd0;
											unpack_aexc_acc   <= 5'd0;
											force_ext_subnorm <= 1'b0;
											core_src_r        <= cpu_wdata[12:10];
											core_dst_r        <= cpu_wdata[9:7];
											biu_state         <= BIU_PRE_RD1;
										end
									end

									3'b010: begin
										if (cpu_wdata[12:10] == 3'd7) begin
											// FMOVECR.X #ccc, FPn
											first_pc_pend     <= 1'b1;
											unpack_exc_acc    <= 8'd0;
											unpack_aexc_acc   <= 5'd0;
											force_ext_subnorm <= 1'b0;
											core_dst_r        <= cpu_wdata[9:7];
											biu_state         <= BIU_PRE_RD1;
										end else if (!is_valid_882_op(cpu_wdata[6:0])) begin
											exc_pending  <= 1'b1;
											exc_pre_type <= 1'b1;
											exc_pc_req   <= 1'b0;
											exc_vec      <= 8'd11; // F-Line
											biu_state    <= BIU_IDLE;
										end else begin
											// <ea> -> FPn
											first_pc_pend <= 1'b1;
											xfer_pos      <= 8'd0;
											xfer_len      <= fmt_byte_len(cpu_wdata[12:10]);
											xfer_vea      <= (fmt_byte_len(cpu_wdata[12:10]) <= 8'd4) ? 3'b101 : 3'b110;
											biu_state     <= BIU_XFER_IN;
										end
									end

									3'b011: begin
										// FMOVE.<fmt> FPm, <ea>
										first_pc_pend     <= 1'b1;
										eff_fmt           <= cpu_wdata[12:10];
										unpack_exc_acc    <= 8'd0;
										unpack_aexc_acc   <= 5'd0;
										force_ext_subnorm <= 1'b0;
										core_src_r        <= cpu_wdata[9:7];
										core_dst_r        <= cpu_wdata[9:7];
										if (cpu_wdata[12:10] == 3'd7) begin
											// Dynamic k-factor in Dn (cmd[6:4])
											biu_state <= BIU_GET_DYN_REG;
										end else begin
											biu_state <= BIU_PRE_RD1;
										end
									end

									3'b100: begin
										// FMOVE.L / FMOVEM.L <ea>, FPcr
										if (cpu_wdata[12:10] == 3'b000) begin
											exc_pending  <= 1'b1;
											exc_pre_type <= 1'b1;
											exc_pc_req   <= 1'b0;
											exc_vec      <= 8'd11;
											biu_state    <= BIU_IDLE;
										end else begin
											first_pc_pend <= 1'b0;
											cr_rem_mask   <= cpu_wdata[12:10];
											xfer_pos      <= 8'd0;
											xfer_len      <= ({6'd0, cpu_wdata[12]} + {6'd0, cpu_wdata[11]} + {6'd0, cpu_wdata[10]}) << 2;
											if (cpu_wdata[12:10] == 3'b001)
												xfer_vea <= 3'b111; // FPIAR allows An
											else if (cpu_wdata[12:10] == 3'b100 || cpu_wdata[12:10] == 3'b010)
												xfer_vea <= 3'b101; // Single FPCR/FPSR: Data
											else
												xfer_vea <= 3'b110; // Multiple control regs: Memory/Imm
											biu_state <= BIU_XFER_IN;
										end
									end

									3'b101: begin
										// FMOVE.L / FMOVEM.L FPcr, <ea>
										if (cpu_wdata[12:10] == 3'b000) begin
											exc_pending  <= 1'b1;
											exc_pre_type <= 1'b1;
											exc_pc_req   <= 1'b0;
											exc_vec      <= 8'd11;
											biu_state    <= BIU_IDLE;
										end else begin
											first_pc_pend <= 1'b0;
											post_exc_pend <= 1'b0;
											xfer_pos      <= 8'd0;
											xfer_len      <= ({6'd0, cpu_wdata[12]} + {6'd0, cpu_wdata[11]} + {6'd0, cpu_wdata[10]}) << 2;
											if (cpu_wdata[12:10] == 3'b001)
												xfer_vea <= 3'b011; // FPIAR allows An
											else if (cpu_wdata[12:10] == 3'b100 || cpu_wdata[12:10] == 3'b010)
												xfer_vea <= 3'b001; // Data Alterable
											else
												xfer_vea <= 3'b010; // Memory Alterable

											// Pack selected control registers in ascending order: FPCR, FPSR, FPIAR
											res_buf[95:64] <= cpu_wdata[12] ? fpcr_shadow :
											                  cpu_wdata[11] ? live_fpsr : fpiar_shadow;
											res_buf[63:32] <= (cpu_wdata[12] && cpu_wdata[11]) ? live_fpsr : fpiar_shadow;
											res_buf[31:0]  <= fpiar_shadow;
											biu_state      <= BIU_XFER_OUT;
										end
									end

									3'b110, 3'b111: begin
										// FMOVEM.X <ea>,<list> (110) / <list>,<ea> (111)
										if (cpu_wdata[10:8] != 3'b000) begin
											exc_pending  <= 1'b1;
											exc_pre_type <= 1'b1;
											exc_pc_req   <= 1'b0;
											exc_vec      <= 8'd11;
											biu_state    <= BIU_IDLE;
										end else begin
											first_pc_pend <= 1'b0;
											if (cpu_wdata[11]) begin
												// Dynamic register mask in Dn (cmd[6:4])
												biu_state <= BIU_GET_DYN_REG;
											end else begin
												fmovem_mask     <= cpu_wdata[7:0];
												fmovem_rem_mask <= cpu_wdata[7:0];
												biu_state       <= BIU_FMOVEM_INIT;
											end
										end
									end

									default: begin
										exc_pending  <= 1'b1;
										exc_pre_type <= 1'b1;
										exc_pc_req   <= 1'b0;
										exc_vec      <= 8'd11;
										biu_state    <= BIU_IDLE;
									end
								endcase
							end

							CIR_CONDITION: begin
								// FBcc, FDBcc, FScc, FTRAPcc, FNOP (FBF.W +0)
								mc68882_used <= 1'b1;
								cmd_reg      <= cpu_wdata[15:0];
								biu_state    <= BIU_IDLE;
								if (cpu_wdata[5]) begin
									// Undefined condition predicate ($20..$3F) -> F-Line
									exc_pending  <= 1'b1;
									exc_pre_type <= 1'b1;
									exc_pc_req   <= 1'b0;
									exc_vec      <= 8'd11;
									cond_pending <= 1'b0;
								end else if (cpu_wdata[4] && core_fpcc[0]) begin
									// Signaling predicate with FPSR.NAN == 1 -> set BSUN + AIOP
									core_bsun_req <= 1'b1;
									bsun_wait_ce  <= 1'b1;
									if (core_bsun_enable) begin
										exc_pending  <= 1'b1;
										exc_pre_type <= 1'b1;
										exc_pc_req   <= 1'b1; // update FPIAR via $5C30
										exc_vec      <= 8'd48; // BSUN
										cond_pending <= 1'b0;
									end else begin
										cond_pending <= 1'b1;
										cond_true    <= eval_fpcc(cpu_wdata[4:0], core_fpcc[3], core_fpcc[2], core_fpcc[0]);
									end
								end else begin
									cond_pending <= 1'b1;
									cond_true    <= eval_fpcc(cpu_wdata[4:0], core_fpcc[3], core_fpcc[2], core_fpcc[0]);
								end
							end

							CIR_OPERAND: begin
								last_op_cir <= cpu_wdata;
								if (biu_state == BIU_FREST_XFER) begin
									sframe_we    <= 1'b1;
									sframe_waddr <= frest_idx;
									sframe_wdata <= cpu_wdata;

									if (frest_mode == 2'd1) begin
										// Idle ($1F38) 14-longword restore
										case (frest_idx[3:0])
											4'd8:  cmd_reg        <= cpu_wdata[31:16];
											4'd9:  op_buf[95:64]  <= cpu_wdata;
											4'd10: op_buf[63:32]  <= cpu_wdata;
											4'd11: op_buf[31:0]   <= cpu_wdata;
											4'd12: last_op_cir    <= cpu_wdata;
											4'd13: begin
												if (cpu_wdata[27] && cpu_wdata[7:0] >= 8'd48 && cpu_wdata[7:0] <= 8'd54) begin
													exc_pending  <= 1'b1;
													exc_pre_type <= 1'b0;
													exc_pc_req   <= 1'b0;
													exc_vec      <= cpu_wdata[7:0];
												end else begin
													exc_pending <= 1'b0;
												end
											end
											default: ;
										endcase
									end else begin
										// Busy ($1FD4) 53-longword restore
										case (frest_idx)
											6'd40: frest_magic_ok <= (cpu_wdata == BUSY_MAGIC);
											6'd41: if (frest_magic_ok) begin
												saved_biu_state <= cpu_wdata[20:16];
												cmd_reg         <= cpu_wdata[15:0];
											end
											6'd42: if (frest_magic_ok) op_buf[95:64]  <= cpu_wdata;
											6'd43: if (frest_magic_ok) op_buf[63:32]  <= cpu_wdata;
											6'd44: if (frest_magic_ok) op_buf[31:0]   <= cpu_wdata;
											6'd45: if (frest_magic_ok) res_buf[95:64] <= cpu_wdata;
											6'd46: if (frest_magic_ok) res_buf[63:32] <= cpu_wdata;
											6'd47: if (frest_magic_ok) res_buf[31:0]  <= cpu_wdata;
											6'd48: if (frest_magic_ok) begin
												xfer_len        <= cpu_wdata[31:24];
												xfer_pos        <= cpu_wdata[23:16];
												fmovem_mask     <= cpu_wdata[15:8];
												fmovem_rem_mask <= cpu_wdata[7:0];
											end
											6'd49: if (frest_magic_ok) begin
												first_pc_pend <= cpu_wdata[24];
												post_exc_pend <= cpu_wdata[23];
												exc_pending   <= cpu_wdata[22];
												exc_pre_type  <= cpu_wdata[21];
												exc_pc_req    <= cpu_wdata[20];
												fmovem_widx   <= cpu_wdata[19:18];
												cr_rem_mask   <= cpu_wdata[17:15];
												xfer_vea      <= cpu_wdata[14:12];
												eff_fmt       <= cpu_wdata[11:9];
												dyn_k_reg     <= $signed(cpu_wdata[6:0]);
											end
											6'd50: if (frest_magic_ok) exc_vec     <= cpu_wdata[7:0];
											6'd51: if (frest_magic_ok) op_addr_reg <= cpu_wdata;
											6'd52: if (frest_magic_ok) last_op_cir <= cpu_wdata;
											default: ;
										endcase
									end

									if ((frest_idx + 6'd1) >= frest_total) begin
										if (frest_mode == 2'd2 && frest_magic_ok)
											biu_state <= saved_biu_state;
										else
											biu_state <= BIU_IDLE;
									end else begin
										frest_idx <= frest_idx + 6'd1;
									end
								end else if (biu_state == BIU_GET_DYN_REG) begin
									if (cmd_reg[15:13] == 3'b011) begin
										dyn_k_reg <= $signed(cpu_wdata[6:0]);
										biu_state <= BIU_PRE_RD1;
									end else begin
										fmovem_mask     <= cpu_wdata[7:0];
										fmovem_rem_mask <= cpu_wdata[7:0];
										biu_state       <= BIU_FMOVEM_INIT;
									end
								end else if (biu_state == BIU_FMOVEM_XFER && !cmd_reg[13]) begin
									case (fmovem_widx)
										2'd0: begin
											op_buf[95:64] <= cpu_wdata;
											fmovem_widx   <= 2'd1;
										end
										2'd1: begin
											op_buf[63:32] <= cpu_wdata;
											fmovem_widx   <= 2'd2;
										end
										default: begin
											op_buf[31:0]    <= cpu_wdata;
											fmovem_widx     <= 2'd0;
											core_fm_sel     <= fmovem_cur_reg;
											core_fm_wdata   <= {op_buf[95:32], cpu_wdata};
											core_fm_we      <= 1'b1;
											fmovem_rem_mask <= fmovem_next_mask;
											if (fmovem_next_mask == 8'd0) begin
												biu_state <= BIU_CR_WAIT;
											end
										end
									endcase
								end else if (biu_state == BIU_XFER_IN) begin
									if (cmd_reg[15:13] == 3'b100) begin
										// Write next selected control register: FPCR -> FPSR -> FPIAR
										if (cr_rem_mask[2]) begin
											// MC68882 FPCR masks low 4 bits [3:0] to 0
											fpcr_shadow   <= cpu_wdata & 32'h0000_FFF0;
											core_cr_sel   <= 2'd2;
											core_cr_wdata <= cpu_wdata & 32'h0000_FFF0;
											core_cr_we    <= 1'b1;
											cr_rem_mask[2]<= 1'b0;
										end else if (cr_rem_mask[1]) begin
											core_cr_sel   <= 2'd1;
											core_cr_wdata <= cpu_wdata & 32'h0FFF_FFF8;
											core_cr_we    <= 1'b1;
											cr_rem_mask[1]<= 1'b0;
										end else if (cr_rem_mask[0]) begin
											fpiar_shadow  <= cpu_wdata;
											core_cr_sel   <= 2'd0;
											core_cr_wdata <= cpu_wdata;
											core_cr_we    <= 1'b1;
											cr_rem_mask[0]<= 1'b0;
										end
										if ((xfer_pos + xfer_chunk) >= xfer_len)
											biu_state <= BIU_CR_WAIT;
										else
											xfer_pos <= xfer_pos + xfer_chunk;
									end else begin
										// Data operand transfer (<ea> -> op_buf[95:0])
										case (xfer_pos[3:2])
											2'd0: op_buf[95:64] <= cpu_wdata;
											2'd1: op_buf[63:32] <= cpu_wdata;
											default: op_buf[31:0] <= cpu_wdata;
										endcase
										if ((xfer_pos + xfer_chunk) >= xfer_len)
											biu_state <= BIU_PREP_MEM;
										else
											xfer_pos <= xfer_pos + xfer_chunk;
									end
								end
							end

							CIR_INSTADDR: begin
								fpiar_shadow  <= cpu_wdata;
								core_ia_wdata <= cpu_wdata;
								core_ia_we    <= 1'b1;
							end

							CIR_OPADDR: begin
								op_addr_reg <= cpu_wdata;
							end

							default: ;
						endcase
					end
				end
			end
		end
	end

	wire _unused_ok = &{1'b0, clk_40, cpu_siz, cpu_addr[0], opword_reg, cmd_cr_cnt,
		core_accepted, core_wb_ok, core_fpcc[1], core_fpu_used, core_pdone, core_okv_next,
		core_pbusy, core_fstate_unimp, core_fstate_busy, core_frame_rdata,
		core_cur_vec, core_frestore_e1_pend, core_frestore_resume};

endmodule

`include "mc68882_ext.svh"
