// Clean-sheet MC68882 microcoded 76-bit Arithmetic Processing Unit (APU) & Sequencer.
// Reference: Motorola MC68881UM/AD, IEEE-754.
// Implements shared 88-bit mantissa ALU, single 86-bit bidirectional barrel shifter & LZC,
// 18-bit exponent ALU, IEEE-754 RN/RZ/RM/RP (S/D/X) rounder, dual-port 8x86b MLAB regfile,
// radix-2 mul/div/sqrt/fmod, circular/hyperbolic CORDIC, BCD .P pack/unpack, and $1FD4 snapshot.
// Zero DSP blocks, posedge clk_40 only.

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA" *)
module mc68882_apu
	import mc68882_pkg::*;
(
	input  logic                clk,          // 40 MHz FPU core clock (posedge only)
	input  logic                clk_80,       // 80 MHz synchronous FMOD stepper clock
	input  logic                reset,
	input  logic                abort,        // Pulses on FRESTORE Null/Idle to abort active op

	// Command launch from CIR BIU
	input  logic                cmd_valid,
	input  fpu_cmd_kind_e       cmd_kind,
	input  logic          [6:0] cmd_opmode,   // Command word bits [6:0] (or FMOVECR offset)
	input  logic          [2:0] cmd_fmt,      // External operand format [12:10]
	input  logic          [2:0] cmd_src_fp,   // Source FPm [12:10] when R/M == 0
	input  logic          [2:0] cmd_dst_fp,   // Primary destination FPn [9:7]
	input  logic          [2:0] cmd_cos_fp,   // Secondary cosine FPc [2:0] for FSINCOS
	input  logic                cmd_is_fsincos,
	input  logic signed   [6:0] cmd_k_factor, // Static/dynamic k-factor for .P BCD
	input  logic                biu_op_we,    // 32-bit streamed operand write into cmd_mem_raw_q
	input  logic          [1:0] biu_op_widx,  // 0=[95:64], 1=[63:32], 2=[31:0]
	input  logic         [31:0] biu_op_wdata,
	input  logic          [1:0] fpcr_rnd_mode,
	input  logic          [1:0] fpcr_rnd_prec,

	// Execution status & concurrency hazard mask
	output logic                apu_busy,
	output logic                apu_done,
	output logic          [7:0] apu_dst_mask, // Bitmask of FP0..FP7 registers read/written by active op

	// Converted memory result & FPSR status updates
	input  logic          [1:0] biu_res_widx, // 0=[95:64], 1=[63:32], 2=[31:0]
	output logic         [31:0] apu_res_word,
	output logic          [3:0] res_cc,
	output logic                res_cc_we,
	output logic          [7:0] res_quot,
	output logic                res_quot_we,
	output logic          [7:0] res_exc,
	output logic          [4:0] res_aexc,

	// Unified 256 x 80-bit M10K storage & 1024 x 72-bit MicroROM + ctrl ROM ports
	output logic          [7:0] apu_raddr_a,
	output logic          [7:0] apu_raddr_b,
	input  logic         [79:0] apu_rdata_a,
	input  logic         [79:0] apu_rdata_b,
	input  logic          [7:0] fp_valid_mask,
	output logic          [2:0] apu_we3,
	output logic          [7:0] apu_waddr,
	output logic         [31:0] apu_wdata32,
	output logic                apu_w_copy_a,
	output logic         [10:0] urom_addr,
	input  fpu_uword_t          urom_word,
	input  fpu_uctrl_t          urom_ctrl,

	// $1FD4 Busy FSAVE / FRESTORE 39 x 32-bit indexed state snapshot bus
	input  logic                snap_freeze,  // Holds APU/sequencer frozen while BIU snapshots state
	input  logic                snap_rd_en,   // Active during 4-byte FSAVE Busy read window
	input  logic          [5:0] snap_idx,     // Word index 0..38 inside Busy frame APU region
	input  logic          [1:0] snap_sub,     // Byte sub-index 0..2 inside 8b chunked slot 0..23
	output logic         [31:0] snap_rdata,
	input  logic                snap_we,
	input  logic         [31:0] snap_wdata,
	output logic                apu_can_snap  // High when APU is idle, at substep boundary, or in steady FMOD fast loop
);

	// -----------------------------------------------------------------------
	// Encodings matching tools/ucode/mc68882_uasm.py
	// -----------------------------------------------------------------------
	localparam logic [2:0]
		CLS_NORM = 3'd0,
		CLS_ZERO = 3'd1,
		CLS_INF  = 3'd2,
		CLS_QNAN = 3'd3,
		CLS_SNAN = 3'd4;

	localparam logic [3:0]
		EXP_A_ABS = 4'd4,
		EXP_A_NEG = 4'd5,
		EXP_B_ABS = 4'd6,
		EXP_B_NEG = 4'd7;

	localparam logic [3:0]
		FLG_CC_WE      = 4'd1,
		FLG_QUOT_WE    = 4'd2,
		FLG_CLR_EXC    = 4'd3,
		FLG_FIN_AEXC   = 4'd4,
		FLG_CC_AND_FIN = 4'd5;

	localparam logic [1:0]
		APU_IDLE  = 2'd0,
		APU_FETCH = 2'd1,
		APU_SETUP = 2'd2,
		APU_EXEC  = 2'd3;

	// -----------------------------------------------------------------------
	// Architectural / Datapath State Registers & 8-bit 11-chunk MLAB Regfile
	//   Indices: 0=A, 1=B, 2=C, 3=Z, 4=W, 5=T1, 6=T2, 7=T3 ({reg[2:0], chunk[3:0]})
	// -----------------------------------------------------------------------
	logic               sign_a, sign_b, sign_c, sign_z, sign_w;
	logic         [2:0] cls_a,  cls_b,  cls_c,  cls_z,  cls_w;
	logic signed [16:0] exp_a,  exp_b, fmod_diff_q, fmod_diff_40_q;
	(* ramstyle = "MLAB, no_rw_check" *) logic [16:0] exp_mlab   [0:7];
	(* ramstyle = "M10K, no_rw_check" *) logic  [7:0] reg_p_ram  [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic  [7:0] reg_q_ram  [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [10:0] ret_stack_ram [0:127];
`ifdef VERILATOR
	initial begin
		for (int i = 0; i < 8; i++)   exp_mlab[i]   = 17'd0;
		for (int i = 0; i < 256; i++) begin
			reg_p_ram[i]     = 8'd0;
			reg_q_ram[i]     = 8'd0;
		end
		for (int i = 0; i < 128; i++) begin
			ret_stack_ram[i] = 11'd0;
		end
	end
`endif

	// Cached per-register & A/B/W/C metadata FFs (maintained per-chunk on MLAB writes)
	logic         [7:0] r75_q, reg_nz86_q;
	logic               a74_q, a0_q, a_nz84_q, a_nz83_q, a_nz_lo80_q;
	logic               b0_q;
	logic         [1:0] b_hi2_q, w_hi2_q, w_b2_b1_q;
	logic               w_nz_hi24_q;
	logic               w10_q, int_ovf_q, int_nz_lo_q;
	logic         [3:0] w_top4_q, c_nib16_q;
	logic         [7:0] c_hi8_q;
	logic        [18:0] z_hi19_q;
	logic               sgl_nz_c0_q, sgl_nz_c1_q, ext_g_q;
	logic               w72_q, w63_q, w_hi57_nz_c1_q, w_nz_mid29_q, w_nz_lo11_q;
	logic         [3:0] sgl_lgrs_c2_q;
	logic         [3:1] dbl_lgrs_c1_q;
	logic         [2:0] ext_rs_c0_q;
	logic         [3:0] mul_b_chk_q;
	logic         [2:0] mul_b_bit_q;
	wire                a75_q = r75_q[0];
	wire                c75_q = r75_q[2];
	wire                z75_q = r75_q[3];

	// Scalar datapath & sequencer state FFs + unified 8x32 byte-enabled io_ram M10K
	//   [0]=w1, [1]=w2, [2]=res_hi32, [3]=res_mid32, [4]=res_lo32, [5]=w0
	(* ramstyle = "M10K, no_rw_check" *) reg [3:0][7:0] io_ram [0:7];
	reg          [31:0] io_ram_q;
	wire         [31:0] mem_lo_ram_q = io_ram_q;
	logic        [31:0] cmd_mem_hi32_q;
	logic         [5:0] mem_w2_hi6_q;
	logic               cmd_w1_nz_q, cmd_w2_nz_q, cmd_w1_lo31_nz_q, cmd_w1_b30_q;
	logic               write_t_w, write_t1_w;
	assign apu_res_word = io_ram_q;

	fpu_cmd_kind_e      cmd_kind_q;
	assign              cmd_kind_q       = cmd_kind;
	wire          [6:0] cmd_opmode_q     = cmd_opmode;
	wire          [2:0] cmd_fmt_q        = cmd_fmt;
	wire          [2:0] cmd_src_fp_q     = cmd_src_fp;
	wire          [2:0] cmd_dst_fp_q     = cmd_dst_fp;
	wire          [2:0] cmd_cos_fp_q     = cmd_cos_fp;
	wire                cmd_is_fsincos_q = cmd_is_fsincos;
	wire signed   [6:0] cmd_k_factor_q   = cmd_k_factor;
	wire          [1:0] fpcr_rnd_mode_q  = fpcr_rnd_mode;
	wire          [1:0] fpcr_rnd_prec_q  = fpcr_rnd_prec;

	logic         [1:0] state_q;
	logic               busy_q;
	logic        [10:0] upc_q, ret_tos_q, ret_ram_q;
	logic         [6:0] loop_cnt_q;
	logic         [2:0] sp_q, ret_base_q;
	logic               ret_wait_q;
	logic               t_written_q, res_mem_valid_q, fast_fmovecr_q, snap_armed_q;
	logic               clk40_tog_q, clk80_tog_q;
	logic               fmod_done_q, fmod_rem_q;
	logic         [7:0] fmod_q_q;
	logic               fmod_ld_go_40_q, fmod_diff_ld_40_q, fmod_a76_ld_40_q, fmod_a76_val_40_q, fmod_q_ld_40_q;
	logic         [1:0] fmod_a_c2_q, fmod_b_c2_q;
	logic         [7:0] fmod_ld_a8_40_q;
	logic signed [16:0] fmod_diff_val_40_q;
	logic        [63:0] fmod_a_q, fmod_b_q;

	// 8-bit 11-chunk Execution Engine State
	localparam [1:0] EPH_PREF = 2'd0, EPH_CMP = 2'd1, EPH_MAIN = 2'd2;
	logic         [1:0] exec_phase_q;
	logic         [3:0] chunk_q;
	wire          [3:0] chunk_p1_w = chunk_q + 4'd1;
	wire          [3:0] chunk_m1_w = chunk_q - 4'd1;
	logic               exec_dir_down_q;
	logic         [7:0] pipe_sh8_q, pipe_p8_q;
	logic         [7:2] pipe_p2_q;
	logic         [7:0] pipe_q8_q, pipe_q2_q;
	logic         [2:0] pipe_q3_hi3_q;
	logic               q10_tmp_q;
	logic               alu_carry_q, alu_zero_lo_q, alu_ge_q, alu_zero_76_q, alu_bit86_q;
	logic               alu_b10_q;
	logic               alu_bit32_q;
	logic         [2:0] alu_prev3_q;
	logic        [27:0] scratch28_q;
	logic         [3:0] sh_c2_top4_q;
	logic         [2:0] wb_41_39_q, q_41_39_q;
	logic               sh_sticky_q, sh_out9_nz_q, sh_bcd_lo_nz_q;
	logic         [2:0] sh_grs3_q;
	logic         [3:0] sh_bcd_lo4_q, sh_62_60_q;
	logic               sh_nz_c1_q, sh_nz_c0_q;
	logic         [6:0] lzc_acc_q;
	logic               lzc_found_q;
	logic               wb_rf_we_lat_q, wb_operr_lat_q;
	logic               w_hi57_nz_setup_q, pre_c75_q, neg_exp_inc_setup_q;
	logic         [1:0] w_b2_b1_setup_q;
	logic         [7:0] pre_reg_nz86_q;

	logic         [7:0] q_acc_q;
	logic               fmod_a76_q;
	logic               rem_hi_q, sticky_q, aux_flag_q, in_frem_q, div_ge_q;
	logic               orig_sign_a_q, orig_sign_b_q, trig_sign_q;
	logic         [1:0] quad_q, cordic_mode_q;
	logic               cordic_repeat_q, cordic_sigma_q;
	logic         [6:0] cordic_idx_q, lzc_q;
	wire                lzc_ge_76_w = (lzc_q >= 7'd76);
	logic         [4:0] pow10_idx_q, bcd_ndig_q;
	logic               pow10_neg_q, bcd_sign_q, bcd_inex_q;
	logic        [12:0] pow10_mask_q;
	logic signed [23:0] cw_n_q;
	logic        [12:0] ph_aux_q;
	logic               mul_lo_lsb_q, wb_alu_carry1_q, ph_w75_q;
	logic         [6:0] alu_prev7_q;
	logic               rnd_tiny_q;
	logic         [2:0] rnd_grs_q;
	logic         [7:0] apu_raddr_a_q, apu_raddr_b_q;

	logic               exp_b_zero_q, fmod_a_zero_q;

	// Setup -> Exec pipeline registers
	logic         [2:0] reg_p_sel_q;
	logic               fmod_fast_q;
	wb_m_sel_e          wb_m_sel_q;
	logic         [5:0] imm_c10_q;
	logic               imm_fill_q;
	logic         [6:0] sh_amt_q;
	logic        [23:0] lzc_abs24_q;
	logic               sh_fill_bit_q, sh_norm_p0_q;
	logic               wb_sh_c1_b2_val_q;
	logic               wb_sh_msb_ov_static_q;
	logic               wb_a_we_q, wb_rf_we_base_q;
	logic               wb_mem_raw_we_q;
	logic         [2:0] wb_mem_raw_sel_q;
	logic               cordic_init_zero_q;
	logic               cmp_e_gt_q, cmp_e_eq_q, cmp_e_lt_q;
	logic         [1:0] bcd_e_bin_hi2_q;
	wire         [13:0] bcd_e_bin_w = {bcd_e_bin_hi2_q, scratch28_q[27:16]};
	logic         [4:0] bcd_tz_nib_q;

	logic               alu_sub_q, alu_cin_q, sh_right_q;
	logic         [1:0] rdata_mode_q, ld_m64_mode_q;
	logic         [2:0] wb_mask_mode_q, wb_mask_mode_setup_w;
	logic               wb_m_set_qnan_q, fmovecr_gs1_q;
	wire          [2:0] wb_rf_waddr_q    = urom_ctrl.s0.wb_rf_waddr;
	wire          [1:0] bcd_sp_sel_q     = urom_ctrl.s0.bcd_sp_sel;
	wire          [1:0] alu_wb_mode_q    = urom_ctrl.s0.alu_wb_mode;
	logic         [1:0] ex_lzc_sel_q;
	wire                alu_wb_sel_hi_q  = urom_ctrl.s0.alu_wb_sel_hi;
	wire                wb_sh_keep_hi8_q = urom_ctrl.s0.wb_sh_keep_hi8;
	wire                wb_sh_or_q_q     = urom_ctrl.s0.wb_sh_or_q;
	logic               ex_rnd_fp_bcd_q;
	logic               ex_rnd_inc_sgl_q, ex_rnd_inc_dbl_q, ex_rnd_inc_ext_q;
	wire                ex_bcd_fin_s0_q  = urom_ctrl.is_bcd_fin_s0;
	wire                ex_mul_fin_q     = urom_ctrl.is_mul_fin;
	wire                ex_mul_step_s1_q = urom_ctrl.is_mul_step_s1;
	logic               ex_bcd_operr_q;
	logic               wb_cov3_q, wb_cov14_q;

	// Forward control declarations shared by sh_ctrl, rdata_22_w, and wb_ctrl
	wb_m_sel_e          wb_m_sel;
	logic               wb_mov_use_p;
	logic               wb_mul_fin_lsb0;
	alu_a_sel_e         alu_a_sel_setup_w;
	alu_const_sel_e     alu_const_sel_setup_w;
	logic               alu_sub_setup_w, alu_cin_setup_w, sh_right_setup_w;
	logic         [1:0] rdata_mode_setup_w, ld_m64_mode_setup_w;
	logic               wb_m_set_qnan_setup_w, fmovecr_gs1_setup_w;
	logic               wb_sh_use_q_q;
	wire                wb_sh_msb_ov_en_q      = urom_ctrl.s0.wb_sh_msb_ov_base;
	wire                wb_sh_msb_ov_use_q10_q = (urom_ctrl.s0.sh_msb_ov_sel == 3'd1);
	wire                wb_sh_c1_b3_en_q       = urom_ctrl.s0.wb_sh_c1_b3_base && !div_ge_q;
	wire                wb_sh_c1_b2_en_q       = (urom_ctrl.s0.sh_c1_b2_mode != 2'd0) && !(urom_ctrl.s0.ov_div_ge && div_ge_q) && !ex_rnd_fp_bcd_q;
	alu_a_sel_e         alu_a_sel_q;
	alu_b_sel_e         alu_b_sel_q;
	alu_const_sel_e     alu_const_sel_q;

	// Forward wire declarations
	logic               step2_rnd_int_q, cw_n_op4_q;
	wire apu_active_w      = busy_q && !abort && !snap_freeze;
	wire cmd_launch_w      = !abort && !snap_freeze && !busy_q && cmd_valid;
	logic               mul_zskip_c8_w, mul_zskip_w, mul_zskip_rdy_q, mul_zskip_wait_w;
	wire                short_op_w        = urom_ctrl.is_short_op || mul_zskip_w;
	wire                ret_hold_w        = ret_wait_q && short_op_w && (urom_word.seq_op == FSEQ_RET);
	wire                exp_cin_sticky_ok = urom_ctrl.exp_cin_sticky;
	wire _unused_urom_ctrl_ok = &{1'b0, apu_rdata_a, biu_op_wdata, exp_cin_sticky_ok, urom_ctrl.is_ph_m2_s4, urom_ctrl.is_addsub_man, urom_ctrl.is_cordic_fin, urom_ctrl.cmp_lhs_is_b, urom_ctrl.is_fmod_init, urom_ctrl.is_frem_adj, urom_ctrl.is_log_split, urom_ctrl.s0.sh_rd_en, urom_ctrl.is_align_ab, urom_ctrl.ov_is_div, urom_ctrl.ov_is_getexp, urom_ctrl.ov_is_s10, urom_ctrl.ph_s15_even, urom_ctrl.is_cw_sub_pi2, urom_ctrl.is_load_b_rb, urom_ctrl.s0.spec_clr_rf, urom_ctrl.is_nan_force_q, urom_ctrl.is_cordic_y_s1, urom_ctrl.is_load_imm, urom_ctrl.mirror_ra_to_rb, urom_ctrl.is_load_c_76, urom_ctrl.is_bcd_pack_chk, urom_ctrl.is_pack_sd2, urom_ctrl.cmp_use_const, urom_word.rnd_op, urom_word.apu_op, urom_word.spare9};
	wire fmod_fast_w          = urom_ctrl.is_fmod_fast;
	wire fmod_wb_w            = urom_ctrl.is_fmod_wb;
	wire fast_fmovecr_setup_w = apu_active_w && (state_q == APU_SETUP) && fast_fmovecr_q;
	wire fast_fmovecr_done_w  = apu_active_w && (state_q == APU_EXEC)  && fast_fmovecr_q;
	wire exec_step_w          = apu_active_w && (state_q == APU_EXEC)  && !fast_fmovecr_q;
	wire setup_step_w      = apu_active_w && (state_q == APU_SETUP) && !short_op_w && !fast_fmovecr_q && !mul_zskip_wait_w;
	logic exec_fin_w, cmp_wb_needed_w;
	logic [2:0] rnd_res_cls;
	logic       rnd_need_renorm;
	logic       sgl_dbl_cap_w;
	wire substep_advance_w = apu_active_w && !fast_fmovecr_q && (((state_q == APU_SETUP) && short_op_w && !ret_hold_w) || exec_fin_w);

	// -----------------------------------------------------------------------
	// Shared 18-bit Signed Exponent Add/Sub & Range Predicates
	// -----------------------------------------------------------------------
	logic signed [17:0] exp_alu_a18, exp_alu_b18, exp_alu18_w;
	logic               exp_alu_sub, exp_alu_cin;
	logic        [18:0] exp_alu_raw19_w;
	logic         [5:0] cw_split_hi6_w;
	logic signed [23:0] exp_alu24_w;
	wb_exp_sel_e        wb_exp_sel;
	logic signed [16:0] wb_exp, exp_mlab_rdata;
	logic        [2:0]  exp_mlab_raddr;

	assign exp_mlab_rdata = exp_mlab[exp_mlab_raddr];

	logic signed [16:0] ph_sh_s;
	logic         [7:0] ph_abs8, ph_sub8;
	logic               ph_oob_w, ph_neg_w;
	logic         [6:0] ph_rem_w;
	logic         [1:0] ph_zone_w;
	assign ph_sh_s   = exp_alu18_w[16:0];
	assign ph_neg_w  = ph_sh_s[16];
	wire [12:0] exp_alu_abs13_w = exp_alu18_w[17] ? ((~exp_alu18_w[12:0]) + 13'd1) : exp_alu18_w[12:0];
	assign ph_abs8   = exp_alu_abs13_w[7:0];
	assign ph_oob_w  = ph_neg_w ? (!(&ph_sh_s[15:8]) || (ph_sh_s[7:0] == 8'd0) || (ph_abs8 >= 8'd228))
	                            : ((|ph_sh_s[15:8]) || (ph_abs8 >= 8'd228));
	assign ph_sub8   = (ph_abs8 >= 8'd152) ? 8'd152 : ((ph_abs8 >= 8'd76) ? 8'd76 : 8'd0);
	assign ph_rem_w  = 7'(ph_abs8 - ph_sub8);
	assign ph_zone_w = ph_oob_w ? 2'd3 : ((ph_abs8 >= 8'd152) ? 2'd2 : ((ph_abs8 >= 8'd76) ? 2'd1 : 2'd0));

	wire a_is_nan_w        = (cls_a == CLS_SNAN) || (cls_a == CLS_QNAN);
	wire b_is_nan_w        = (cls_b == CLS_SNAN) || (cls_b == CLS_QNAN);
	wire exp_a_neg_w       = exp_a[16];
	wire exp_a_hi14_1_w    = (&exp_a[15:2]);
	wire exp_a_eq_m1_w     = exp_a[16] && exp_a_hi14_1_w && (&exp_a[1:0]);
	wire exp_a_eq_m2_w     = exp_a[16] && exp_a_hi14_1_w && (exp_a[1:0] == 2'b10);
	wire exp_a_lt_m1_w     = exp_a[16] && !exp_a_eq_m1_w;
	wire exp_a_lt_m2_w     = exp_a[16] && !(exp_a_hi14_1_w && exp_a[1]);
	wire exp_a_hi10_0_w    = !(|exp_a[15:6]);
	wire exp_a_gt_31_w     = !exp_a[16] && (!exp_a_hi10_0_w || exp_a[5]);
	wire exp_a_ge_57_w     = !exp_a[16] && (!exp_a_hi10_0_w || (exp_a[5:0] >= 6'd57));
	wire exp_a_ge_63_w     = !exp_a[16] && (!exp_a_hi10_0_w || (&exp_a[5:0]));
	wire exp_a_in_0_31_w   = !exp_a_neg_w && !exp_a_gt_31_w;
	wire exp_a_in_0_56_w   = !exp_a_neg_w && !exp_a_ge_57_w;
	wire exp_a_in_0_62_w   = !exp_a_neg_w && !exp_a_ge_63_w;
	wire exp_b_neg_w       = exp_b[16];
	wire exp_b_ge_16_w     = !exp_b[16] && (|exp_b[15:4]);
	wire exp_b_gt_89_w     = !exp_b[16] && ((|exp_b[15:7]) || (exp_b[6:0] > 7'd89));

	wire signed [23:0] cw_add_res = exp_alu24_w;

	logic signed [17:0] exp_alu_a_w, exp_alu_b_w;
	logic signed [17:0] exp_b_inv18_w;
	(* keep = 1 *) wire signed [17:0] exp_b_inv18_keep_w = exp_b_inv18_w;
	wire  [6:0] exp_alu_mag7_w    = ph_abs8[6:0];
	wire        exp_alu_oob_w     = exp_alu18_w[17] ? (!(&exp_alu18_w[17:7]) || (exp_alu18_w[6:0] == 7'd0))
	                                                : (|exp_alu18_w[17:7]);
	wire  [6:0] exp_alu18_abs76_w = (exp_alu_oob_w || (exp_alu_mag7_w >= 7'd76)) ? 7'd76 : exp_alu_mag7_w;
	wire  [6:0] exp_alu_abs86_w   = (exp_alu_oob_w || (exp_alu_mag7_w >= 7'd86)) ? 7'd86 : exp_alu_mag7_w;
	wire  [6:0] align_sh_amt_w    =  exp_alu18_w[17] ? exp_alu_abs86_w : 7'd0;
	wire  [6:0] exp_alu_pos86_w   = !exp_alu18_w[17] ? exp_alu_abs86_w : 7'd0;
	logic [16:0] fscale_sc_u17_w;
	assign exp_alu_a_w      = exp_alu_a18;
	assign exp_alu_b_w      = exp_alu_b18;
	assign exp_alu_raw19_w  = {1'b0, exp_alu_a_w} + {1'b0, exp_alu_b_w} + {18'd0, exp_alu_cin};
	assign exp_alu18_w      = exp_alu_raw19_w[17:0];
	assign cw_split_hi6_w   = (urom_ctrl.is_cw_split_s1 || (urom_ctrl.exp_b_pre == 4'd8))
	                        ? (((urom_ctrl.exp_b_pre == 4'd8) && exp_alu_sub ? ~cw_n_q[23:18] : cw_n_q[23:18]) + {5'd0, exp_alu_raw19_w[18]})
	                        : {6{exp_alu18_w[17]}};
	assign exp_alu24_w      = {cw_split_hi6_w, exp_alu18_w};

	// -----------------------------------------------------------------------
	// M10K Register File Read Ports (8-bit 11-chunk P and Q, 1-cycle sync)
	// -----------------------------------------------------------------------
	logic  [2:0] reg_p_sel, reg_q_sel;
	wire   [2:0] reg_p_eff_w = reg_p_sel_q;
	wire   [2:0] reg_q_eff_w = snap_freeze ? 3'd5 : urom_ctrl.s0.reg_q_sel;
	logic  [2:0] reg_p_raddr_next_w, reg_q_raddr_next_w;
	(* keep = 1 *) logic [3:0] reg_p_rchunk_next_w, reg_q_rchunk_next_w;
	logic  [7:0] reg_p8_raw_q, reg_q8_raw_q;
	logic        reg_p_c10_q, reg_q_mask_hi2_q, reg_q_mask_mid4_q, reg_q_mask_lo2_q;
	wire   [7:0] reg_p8_raw   = reg_p_c10_q ? {2'b00, reg_p8_raw_q[5:0]} : reg_p8_raw_q;
	(* keep = 1 *) wire   [7:0] reg_q8_raw   = {reg_q_mask_hi2_q ? 2'b00 : reg_q8_raw_q[7:6], reg_q_mask_mid4_q ? 4'd0 : reg_q8_raw_q[5:2], reg_q_mask_lo2_q ? 2'b00 : reg_q8_raw_q[1:0]};
	(* keep = 1 *) wire   [7:0] reg_p8       = cordic_init_zero_q ? 8'd0 : reg_p8_raw;

	wire   [7:0] reg_nz86_w = reg_nz86_q;
	wire   [7:0] reg_nz86_eff_w = (state_q == APU_EXEC) ? pre_reg_nz86_q : reg_nz86_w;
	wire         c75_eff_w      = (state_q == APU_EXEC) ? pre_c75_q : r75_q[2];
	wire         a_nz_lo75_w    = a_nz_lo80_q | a_nz84_q;
	wire         a_nz_lo74_w    = a_nz_lo80_q | a_nz83_q;
	wire         w_hi57_nz_w    = w_hi57_nz_c1_q;
	wire         w_hi57_nz_eff_w= (state_q == APU_EXEC) ? w_hi57_nz_setup_q : w_hi57_nz_w;
	wire   [1:0] w_b2_b1_eff_w  = (state_q == APU_EXEC) ? w_b2_b1_setup_q : w_b2_b1_q;
	wire         w_nz_hi24_w    = w_nz_hi24_q;
	wire         w_nz_mid29_w   = w_nz_mid29_q;
	wire   [3:0] sgl_lgrs_w     = {sgl_lgrs_c2_q[3:1], (sgl_lgrs_c2_q[0] | sgl_nz_c1_q | sgl_nz_c0_q)};
	wire   [3:0] dbl_lgrs_w     = {dbl_lgrs_c1_q[3:1], sgl_nz_c0_q};
	wire   [3:0] ext_lgrs_w     = {ext_g_q, ext_rs_c0_q};

	wire         manta_zero_w    = fmod_wb_w ? fmod_a_zero_q : !reg_nz86_eff_w[0];
	wire         manta_nz_lo75_w = a_nz_lo75_w;
	wire         manta_nz_lo74_w  = a_nz_lo74_w;
	wire         mul_zskip_cand_w = (state_q == APU_SETUP) && urom_ctrl.is_mul_step_s0 && !b0_q && !reg_nz86_eff_w[2] && !r75_q[2] && !reg_nz86_eff_w[6];
	assign       mul_zskip_wait_w = mul_zskip_cand_w && !mul_zskip_rdy_q;
	wire         mul_zskip_ok_w   = mul_zskip_cand_w && mul_zskip_rdy_q;
	wire         mul_zskip_c1_w   = mul_zskip_ok_w && (mul_b_chk_q == 4'd1) && (mul_b_bit_q == 3'd3) && (reg_q8_raw[7:3] == 5'd0) && (loop_cnt_q >= 7'd5);
	assign       mul_zskip_c8_w   = mul_zskip_ok_w && (mul_b_bit_q == 3'd0) && (reg_q8_raw == 8'd0) && (loop_cnt_q >= 7'd8);
	assign       mul_zskip_w      = mul_zskip_c1_w || mul_zskip_c8_w;

	// -----------------------------------------------------------------------
	// FMOVECR & M10K Constant/Register Address Resolution
	// -----------------------------------------------------------------------
	(* ramstyle = "M10K" *) logic [16:0] fmovecr_rom_q;
	(* ramstyle = "M10K" *) reg [16:0] fmovecr_rom_arr [0:127];
	initial begin
		for (int k = 0; k < 128; k++) fmovecr_rom_arr[k] = {8'd37, 2'b00, 7'd37};
		fmovecr_rom_arr[7'h00] = {8'd154, 2'b11, 7'd32};
		fmovecr_rom_arr[7'h0B] = {8'd155, 2'b11, 7'd33};
		fmovecr_rom_arr[7'h0C] = {8'd156, 2'b11, 7'd34};
		fmovecr_rom_arr[7'h0D] = {8'd157, 2'b11, 7'd35};
		fmovecr_rom_arr[7'h0E] = {8'd36,  2'b01, 7'd36};
		fmovecr_rom_arr[7'h0F] = {8'd37,  2'b00, 7'd37};
		fmovecr_rom_arr[7'h30] = {8'd158, 2'b11, 7'd38};
		fmovecr_rom_arr[7'h31] = {8'd159, 2'b11, 7'd39};
		for (int k = 2; k <= 7; k++) fmovecr_rom_arr[7'h30 + k[6:0]] = {1'b0, 7'(38 + k), 2'b00, 7'(38 + k)};
		fmovecr_rom_arr[7'h38] = {8'd160, 2'b11, 7'd46};
		fmovecr_rom_arr[7'h39] = {8'd47,  2'b01, 7'd47};
		fmovecr_rom_arr[7'h3A] = {8'd186, 2'b11, 7'd48};
		fmovecr_rom_arr[7'h3B] = {8'd187, 2'b11, 7'd49};
		fmovecr_rom_arr[7'h3C] = {8'd188, 2'b11, 7'd50};
		fmovecr_rom_arr[7'h3D] = {8'd51,  2'b01, 7'd51};
		fmovecr_rom_arr[7'h3E] = {8'd189, 2'b11, 7'd52};
		fmovecr_rom_arr[7'h3F] = {8'd190, 2'b11, 7'd53};
	end
	always @(posedge clk) fmovecr_rom_q <= fmovecr_rom_arr[cmd_opmode_q[6:0]];
	wire [6:0] fmovecr_addr = fmovecr_rom_q[6:0];
	wire [1:0] fmovecr_gs = fmovecr_rom_q[8:7];
	wire [7:0] fmovecr_rn_addr = fmovecr_rom_q[16:9];
	wire        fmovecr_is_zero_w = (fmovecr_addr == 7'd37);

	wire cordic_le25_w = (cordic_idx_q <= 7'd25);
	wire a_is_spec_w = (urom_word.a_sel[6:3] == 4'd3) && (urom_word.a_sel[2:0] >= 3'd1) && (urom_word.a_sel[2:0] <= 3'd5);
	logic [7:0] raddr_a_spec_w;
	always_comb begin
		case (urom_word.a_sel[2:0])
			3'd1:    raddr_a_spec_w = {5'd0, cmd_dst_fp_q};
			3'd2:    raddr_a_spec_w = {1'b0, fmovecr_addr};
			3'd3:    raddr_a_spec_w = cordic_le25_w ? {3'b100, cordic_idx_q[4:0]} : 8'd128;
			3'd4:    raddr_a_spec_w = cordic_le25_w ? {3'b101, cordic_idx_q[4:0]} : 8'd161;
			default: raddr_a_spec_w = {3'b110, !pow10_neg_q, pow10_idx_q[3:0]};
		endcase
	end

	logic [7:0] raddr_a_comb, raddr_b_comb;
	logic [4:0] bcd_idx_base_w, bcd_idx_m1_w;
	wire        cmp_uses_const_w = (urom_ctrl.b_rom_ov_sel != 4'd0);

	assign bcd_idx_base_w = (urom_ctrl.is_bcd_pack_s4 && (cmd_k_factor_q <= 7'sd0))
	                      ? pow10_idx_q : bcd_ndig_q;
	assign bcd_idx_m1_w   = bcd_idx_base_w - 5'd1;

	assign raddr_a_comb = urom_ctrl.is_ph_m1 ? apu_raddr_a_q
	                    : (a_is_spec_w ? raddr_a_spec_w : {1'b0, urom_word.a_sel});
	always_comb begin
		if (!busy_q) begin
			raddr_b_comb = (urom_word.b_sel == 7'd24) ? {5'd0, cmd_src_fp_q}
			             : {1'b0, urom_word.b_sel};
		end else begin
			case (urom_ctrl.b_addr_mode)
				4'd1:    raddr_b_comb = {5'd0, cmd_src_fp_q};
				4'd3:    raddr_b_comb = apu_raddr_b_q;
				4'd4:    raddr_b_comb = raddr_a_comb;
				4'd5:    raddr_b_comb = sign_a ? 8'd245 : 8'd246;
				4'd6:    raddr_b_comb = {4'hF, urom_ctrl.b_rom_ov_sel};
				4'd7,
				4'd10:   raddr_b_comb = {3'b111, bcd_idx_m1_w};
				4'd8:    raddr_b_comb = {3'b111, bcd_ndig_q};
				4'd9:    raddr_b_comb = {3'b111, ((cmd_k_factor_q <= 7'sd0) ? 5'd17 : bcd_ndig_q)};
				default: raddr_b_comb = {1'b0, urom_word.b_sel};
			endcase
		end
	end

	assign apu_raddr_a = (substep_advance_w && !fmod_fast_q) ? raddr_a_comb : apu_raddr_a_q;
	assign apu_raddr_b = (substep_advance_w && !fmod_fast_q) ? raddr_b_comb : apu_raddr_b_q;
	assign apu_busy    = busy_q;

	// -----------------------------------------------------------------------
	// Rounding Controls & Effective Precision / Min-Max Exponents
	// -----------------------------------------------------------------------
	logic               rnd_do_fp, rnd_do_mem_fp, rnd_do_mem_int;
	logic         [1:0] rnd_eff_prec;
	logic               rnd_sgl_exp_ext;
	logic signed [16:0] rnd_min_exp;
	logic               rnd_inc_sgl_w, rnd_inc_dbl_w, rnd_inc_ext_w;

	assign rnd_do_fp      = urom_ctrl.is_rnd_fp;
	assign rnd_do_mem_fp  = urom_ctrl.is_rnd_mem_fp;
	assign rnd_do_mem_int = urom_ctrl.is_rnd_mem_int;

	wire rnd_fmt_sd_w    = (cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE);
	wire rnd_fmt_int_w   = (cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG);
	wire rnd_fp_active   = rnd_do_fp || (rnd_do_mem_fp && rnd_fmt_sd_w);
	wire rnd_bcd_active  = urom_ctrl.is_bcd_unp_rnd;
	wire rnd_int_active  = rnd_do_mem_int && rnd_fmt_int_w;
	assign step2_rnd_int_q = urom_ctrl.is_rnd_int_s2 && rnd_fmt_int_w;
	wire rnd_idle_w      = !rnd_fp_active && !rnd_bcd_active && !rnd_do_mem_fp && !rnd_int_active;

	always_comb begin
		rnd_sgl_exp_ext = 1'b0;
		case (urom_ctrl.rnd_prec_mode)
			2'd1: begin
				rnd_eff_prec    = PREC_SGL;
				rnd_sgl_exp_ext = 1'b1;
			end
			2'd2:    rnd_eff_prec = PREC_EXT;
			2'd3: begin
				case (cmd_fmt_q)
					FMT_SINGLE: rnd_eff_prec = PREC_SGL;
					FMT_DOUBLE: rnd_eff_prec = PREC_DBL;
					default:    rnd_eff_prec = PREC_EXT;
				endcase
			end
			default: rnd_eff_prec = fpcr_rnd_prec_q;
		endcase
		case (rnd_eff_prec)
			PREC_SGL: begin
				rnd_inc_sgl_w = 1'b1; rnd_inc_dbl_w = 1'b0; rnd_inc_ext_w = 1'b0;
			end
			PREC_DBL: begin
				rnd_inc_sgl_w = 1'b0; rnd_inc_dbl_w = 1'b1; rnd_inc_ext_w = 1'b0;
			end
			default: begin
				rnd_inc_sgl_w = 1'b0; rnd_inc_dbl_w = 1'b0; rnd_inc_ext_w = 1'b1;
			end
		endcase
		rnd_min_exp = (rnd_bcd_active || rnd_sgl_exp_ext || (rnd_eff_prec == PREC_EXT)) ? -17'sd16383
		            : ((rnd_eff_prec == PREC_DBL) ? -17'sd1022 : -17'sd126);
	end

	wire int_sign_w = cmd_mem_hi32_q[31];
	wire int_zero_w = (cmd_mem_hi32_q[31:24] == 8'd0) &&
	                  ((cmd_fmt_q == FMT_BYTE) ||
	                   ((cmd_mem_hi32_q[23:16] == 8'd0) &&
	                    ((cmd_fmt_q == FMT_WORD) || (cmd_mem_hi32_q[15:0] == 16'd0))));

	// P / Q MLAB Read Port Selection
	always_comb begin
		reg_p_sel = (urom_ctrl.s0.ov_div_ge && div_ge_q) ? 3'd0 : urom_ctrl.s0.reg_p_sel;
		reg_q_sel = urom_ctrl.s0.reg_q_sel;

		if (snap_freeze) begin
			reg_q_sel = 3'd5;
			reg_p_sel = (snap_idx <= 6'd23) ? snap_idx[4:2] : 3'd0;
		end else begin
			if (((urom_ctrl.wb_ov_mode == 3'd3) && rnd_fp_active) || (urom_ctrl.wb_ov_mode == 3'd4))
				reg_p_sel = 3'd4;
			else if (rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT))
				reg_p_sel = 3'd2;
			else if (urom_ctrl.is_bcd_pak_i_s0 && (cls_a == CLS_QNAN || cls_a == CLS_SNAN))
				reg_p_sel = 3'd0;
			else if (urom_ctrl.is_pack_sd1)
				reg_p_sel = div_ge_q ? 3'd0 : 3'd4;
		end
	end

	always_comb begin
		if (snap_freeze) begin
			case (snap_idx[1:0])
				2'd2:    exp_mlab_raddr = 3'd2;
				2'd3:    exp_mlab_raddr = 3'd3;
				2'd0:    exp_mlab_raddr = 3'd4;
				default: exp_mlab_raddr = 3'd6;
			endcase
		end else if (rnd_do_mem_fp) begin
			exp_mlab_raddr = 3'd2;
		end else if ((urom_ctrl.s0.exp_a_flat == 4'd11) && !urom_ctrl.s0.exp_abs_use_mlab) begin
			exp_mlab_raddr = (urom_ctrl.s0.exp_mlab_act[1:0] == 2'd3) ? urom_word.imm12[2:0] : 3'd3;
		end else begin
			exp_mlab_raddr = 3'd6;
		end
	end

	// -----------------------------------------------------------------------
	// 8-bit Memory Operand Unpack, Constant Load & BCD Unpack Precompute
	// -----------------------------------------------------------------------
	logic        mem_unpack_s;
	logic  [2:0] mem_unpack_cls;
	(* keep = 1 *) logic [14:0] mem_unpack_eraw;
	logic        mem_unp_b_nz_w, mem_unp_b_ext_w, mem_unp_b_dbl_w, mem_unp_b_lsb_w;

	logic  [7:0] mem_unp_byte8_w;
	always_comb begin
		logic  [7:0] e8;
		logic [10:0] e11;
		logic [14:0] e15;
		logic [22:0] f23;
		logic        f52_zero_w, m64_zero_w, m63_zero_w;

		e8                  = cmd_mem_hi32_q[30:23];
		f23                 = cmd_mem_hi32_q[22:0];
		e11                 = cmd_mem_hi32_q[30:20];
		e15                 = cmd_mem_hi32_q[30:16];
		f52_zero_w          = (cmd_mem_hi32_q[19:0] == 20'd0) && !cmd_w1_nz_q;
		m64_zero_w          = !cmd_w1_nz_q && !cmd_w2_nz_q;
		m63_zero_w          = !cmd_w1_lo31_nz_q && !cmd_w2_nz_q;
		mem_unpack_s        = 1'b0;
		mem_unpack_cls      = CLS_NORM;
		mem_unpack_eraw     = 15'd0;
		mem_unp_b_nz_w      = 1'b0;
		mem_unp_b_ext_w     = 1'b0;
		mem_unp_b_dbl_w     = 1'b0;
		mem_unp_b_lsb_w     = 1'b0;

		case (cmd_fmt_q)
			FMT_BYTE, FMT_WORD, FMT_LONG, FMT_SINGLE: begin
				if (cmd_fmt_q == FMT_SINGLE) begin
					mem_unpack_s = cmd_mem_hi32_q[31];
					if (e8 == 8'hFF) begin
						mem_unpack_cls = (f23 == 23'd0) ? CLS_INF : (f23[22] ? CLS_QNAN : CLS_SNAN);
					end else if (e8 == 8'h00) begin
						if (f23 == 23'd0) mem_unpack_cls = CLS_ZERO;
						else              mem_unp_b_nz_w = 1'b1; // 126
					end else begin
						mem_unpack_eraw = {7'd0, e8};
						mem_unp_b_nz_w  = 1'b1;
						mem_unp_b_lsb_w = 1'b1; // 127
					end
				end else begin
					mem_unpack_s   = int_sign_w;
					mem_unpack_cls = int_zero_w ? CLS_ZERO : CLS_NORM;
					if (!int_zero_w) mem_unpack_eraw = 15'd31;
				end
			end
			FMT_DOUBLE: begin
				mem_unpack_s = cmd_mem_hi32_q[31];
				if (e11 == 11'h7FF) begin
					mem_unpack_cls = f52_zero_w ? CLS_INF : (cmd_mem_hi32_q[19] ? CLS_QNAN : CLS_SNAN);
				end else if (e11 == 11'h000) begin
					if (f52_zero_w) mem_unpack_cls = CLS_ZERO;
					else begin mem_unp_b_nz_w = 1'b1; mem_unp_b_dbl_w = 1'b1; end // 1022 - 11
				end else begin
					mem_unpack_eraw = {4'd0, e11};
					mem_unp_b_nz_w  = 1'b1;
					mem_unp_b_dbl_w = 1'b1;
					mem_unp_b_lsb_w = 1'b1; // 1023 - 11
				end
			end
			default: begin
				mem_unpack_s = cmd_mem_hi32_q[31];
				if (e15 == 15'h7FFF) begin
					mem_unpack_cls = m63_zero_w ? CLS_INF : (cmd_w1_b30_q ? CLS_QNAN : CLS_SNAN);
				end else if (m64_zero_w) begin
					mem_unpack_cls = CLS_ZERO;
				end else begin
					mem_unpack_eraw = e15;
					mem_unp_b_nz_w  = 1'b1;
					mem_unp_b_ext_w = 1'b1;
					mem_unp_b_dbl_w = 1'b1;
					mem_unp_b_lsb_w = 1'b1; // 16383
				end
			end
		endcase
	end

	always_comb begin
		/* verilator lint_off UNUSEDSIGNAL */
		logic [31:0] w32_unp_w;
		/* verilator lint_on UNUSEDSIGNAL */
		logic  [7:0] e8, off2_b_w, off6_b_w;
		logic  [5:0] prev6_w;
		logic [13:2] win12_w;
		logic [10:0] e11;
		logic        sgl_imp, dbl_imp, is_bcd_unp_w, is_int_sgl_w, unp_nz_w;

		e8           = cmd_mem_hi32_q[30:23];
		e11          = cmd_mem_hi32_q[30:20];
		sgl_imp      = (e8 != 8'h00);
		dbl_imp      = (e11 != 11'h000);
		is_int_sgl_w = (ld_m64_mode_q == 2'd3) &&
		               ((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG) || (cmd_fmt_q == FMT_SINGLE));
		is_bcd_unp_w = (ld_m64_mode_q == 2'd1);
		begin
			logic [1:0] u_chk2_w, fmt_off2_w;
			logic       unp_se_hi6_w, unp_se_all8_w;
			case (cmd_fmt_q)
				FMT_BYTE, FMT_SINGLE: fmt_off2_w = 2'd3;
				FMT_WORD:             fmt_off2_w = 2'd2;
				default:              fmt_off2_w = 2'd0;
			endcase
			u_chk2_w = chunk_q[1:0] + ((ld_m64_mode_q == 2'd3) ? fmt_off2_w : 2'd0);
			w32_unp_w = mem_lo_ram_q;
			prev6_w   = (!is_int_sgl_w && (chunk_q == 4'd6)) ? mem_w2_hi6_q : 6'd0;
			case (u_chk2_w)
				2'd0:    win12_w = w32_unp_w[21:10];
				2'd1:    win12_w = w32_unp_w[29:18];
				2'd2:    win12_w = {w32_unp_w[5:0], prev6_w};
				default: win12_w = w32_unp_w[13:2];
			endcase
			unp_se_hi6_w  = (ld_m64_mode_q == 2'd3) && (((cmd_fmt_q == FMT_BYTE) && (chunk_q == 4'd7)) || ((cmd_fmt_q == FMT_WORD) && (chunk_q == 4'd8)));
			unp_se_all8_w = (ld_m64_mode_q == 2'd3) && (((cmd_fmt_q == FMT_BYTE) && (chunk_q == 4'd8)) || (((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD)) && (chunk_q == 4'd9)));
			if (chunk_q == 4'd10) begin
				if (ld_m64_mode_q == 2'd2)
					off2_b_w = {2'b00, 1'b1, mem_lo_ram_q[30:26]};
				else if ((ld_m64_mode_q == 2'd0) || (cmd_fmt_q == FMT_EXT))
					off2_b_w = {2'b00, mem_lo_ram_q[31:26]};
				else if (cmd_fmt_q == FMT_SINGLE)
					off2_b_w = {2'b00, sgl_imp, cmd_mem_hi32_q[22:18]};
				else if (cmd_fmt_q == FMT_DOUBLE)
					off2_b_w = 8'd0;
				else if (cmd_fmt_q == FMT_LONG)
					off2_b_w = {2'b00, cmd_mem_hi32_q[31:26]};
				else
					off2_b_w = {2'b00, {6{int_sign_w}}};
			end else if ((ld_m64_mode_q == 2'd3) && (cmd_fmt_q == FMT_DOUBLE) && (chunk_q >= 4'd9)) begin
				off2_b_w = (chunk_q == 4'd9) ? {5'd0, dbl_imp, cmd_mem_hi32_q[19:18]} : 8'd0;
			end else if (unp_se_all8_w) begin
				off2_b_w = {8{int_sign_w}};
			end else if (unp_se_hi6_w) begin
				off2_b_w = {{2{int_sign_w}}, cmd_mem_hi32_q[31:26]};
			end else begin
				off2_b_w = win12_w[9:2];
			end
			off6_b_w = (chunk_q == 4'd10) ? {2'b00, cmd_mem_hi32_q[3:0], mem_lo_ram_q[31:30]} : win12_w[13:6];
			unp_nz_w = (ld_m64_mode_q != 2'd3) ? (chunk_q >= 4'd2)
			         : ((cmd_fmt_q == FMT_SINGLE) ? (chunk_q >= 4'd7)
			         : (is_int_sgl_w ? (chunk_q >= 4'd6) : (chunk_q >= 4'd2)));
		end
		mem_unp_byte8_w = !unp_nz_w ? 8'd0 : (is_bcd_unp_w ? off6_b_w : off2_b_w);
	end

	// -----------------------------------------------------------------------
	// Single Shared 8-bit Leading Zero Counter (accumulated across 11 chunks)
	// -----------------------------------------------------------------------
	logic  [7:0] lzc_in8, lzc_mulfin_q8_w, lzc_val8_shared_w, rd_win_hi8_w;
	logic        lzc_hit8_w;
	logic  [6:0] lzc_next_w, lzc_cnt;
	always_comb begin
		logic  [7:0] lzc_v8_w;
		logic  [7:1] lzc_pad7_w;
		logic  [2:0] lz8;
		logic  [6:0] base_c;
		logic [23:0] lzc_abs24_w;

		lzc_abs24_w = lzc_abs24_q;

		case (chunk_q)
			4'd7:    lzc_val8_shared_w = {lzc_abs24_w[1:0], 6'd0};
			4'd8:    lzc_val8_shared_w = lzc_abs24_w[9:2];
			4'd9:    lzc_val8_shared_w = lzc_abs24_w[17:10];
			4'd10:   lzc_val8_shared_w = {2'b00, lzc_abs24_w[23:18]};
			default: lzc_val8_shared_w = 8'd0;
		endcase

		lzc_mulfin_q8_w = c75_q ? reg_q8_raw : {pipe_q8_q[6:0], ((chunk_q == 4'd0) ? 1'b0 : reg_q8_raw[7])};

		case (ex_lzc_sel_q)
			2'd1:    lzc_in8 = rd_win_hi8_w;
			2'd2:    lzc_in8 = ex_mul_fin_q ? lzc_mulfin_q8_w : lzc_val8_shared_w;
			default: lzc_in8 = reg_p8;
		endcase

		lzc_v8_w   = (chunk_q == 4'd10) ? {2'b00, lzc_in8[5:0]} : lzc_in8;
		lzc_hit8_w = (lzc_v8_w != 8'd0);
		lzc_pad7_w = lzc_v8_w[7:1];
		if      (lzc_pad7_w[7]) lz8 = 3'd0;
		else if (lzc_pad7_w[6]) lz8 = 3'd1;
		else if (lzc_pad7_w[5]) lz8 = 3'd2;
		else if (lzc_pad7_w[4]) lz8 = 3'd3;
		else if (lzc_pad7_w[3]) lz8 = 3'd4;
		else if (lzc_pad7_w[2]) lz8 = 3'd5;
		else if (lzc_pad7_w[1]) lz8 = 3'd6;
		else                    lz8 = 3'd7;

		base_c = {(4'd9 - chunk_q), 3'b110};
		lzc_next_w = ((exec_dir_down_q ? !lzc_found_q : 1'b1) && lzc_hit8_w)
		           ? (base_c + {4'd0, lz8}) : lzc_acc_q;
		lzc_cnt = lzc_next_w;
	end

	// -----------------------------------------------------------------------
	// Single Shared 22-bit (44->22 Funnel) Bidirectional Shifter + Sticky
	// -----------------------------------------------------------------------
	logic  [6:0] sh_amt;
	(* keep = 1 *) logic [6:0] sh_amt_eff_w;
	logic        sh_right, sh_arith, sh_fill_bit_w, sh_use_q_w, sh_bcd_fin_s0_w;
	logic        is_mov_reg_w, mov_use_p_eff_w, step2_sh_rnd_setup_w;
	wire         rnd_ext_prec_w = rnd_bcd_active || rnd_sgl_exp_ext || (rnd_eff_prec == PREC_EXT);
	wire         rnd_ovfl_chk_w = rnd_ext_prec_w ? (!exp_a[16] && (|exp_a[15:14]))
	                            : ((rnd_eff_prec == PREC_DBL)
	                                ? (!exp_a[16] && (|exp_a[15:10]))
	                                : (!exp_a[16] && (|exp_a[15:7])));
	wire   [6:0] rnd_sub_lim_w      = rnd_ext_prec_w ? 7'd66 : ((rnd_eff_prec == PREC_DBL) ? 7'd55 : 7'd26);
	wire         exp_a_lt_rnd_sub_w = !cw_n_q[23] && ((|cw_n_q[17:7]) || (cw_n_q[6:0] >= rnd_sub_lim_w));

	always_comb begin
		is_mov_reg_w    = urom_ctrl.s0.is_mov_reg_base ||
		                  (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN)) ||
		                  (urom_ctrl.s0.ov_div_ge && div_ge_q);
		mov_use_p_eff_w = wb_mov_use_p || urom_ctrl.s0.wb_mul_fin_use_p;

		sh_right = urom_ctrl.s0.sh_right;
		sh_arith = urom_ctrl.is_sh_arith;

		if (is_mov_reg_w) begin
			sh_right = 1'b0;
			sh_arith = 1'b0;
			case (urom_ctrl.s0.wb_mov_mode)
				2'd1:    sh_amt = 7'd1;
				2'd2:    sh_amt = 7'd1;
				2'd3:    sh_amt = 7'd47;
				default: sh_amt = 7'd0;
			endcase
		end else if (step2_sh_rnd_setup_w) begin
			sh_right = 1'b0;
			sh_arith = 1'b0;
			sh_amt   = 7'd12;
		end else if (urom_ctrl.is_pack_sd1) begin
			sh_right = div_ge_q;
			sh_arith = 1'b0;
			sh_amt   = div_ge_q ? ((cmd_fmt_q == FMT_SINGLE) ? 7'd8 : 7'd11)
			                    : ((cmd_fmt_q == FMT_SINGLE) ? 7'd4 : 7'd1);
		end else begin
			case (urom_ctrl.sh_amt_mode)
				3'd0: sh_amt = (urom_ctrl.ov_is_s21 && exp_a[0]) ? 7'd0 : {4'd0, urom_ctrl.sh_amt_k3};
				3'd1: sh_amt = lzc_q;
				3'd2: sh_amt = align_sh_amt_w;
				3'd3: sh_amt = exp_alu_pos86_w;
				3'd4: sh_amt = cordic_idx_q;
				3'd5: sh_amt = ph_aux_q[6:0];
				3'd6: sh_amt = exp_a_lt_rnd_sub_w ? 7'd86 : cw_n_q[6:0];
				default: sh_amt = {5'd17 - bcd_ndig_q, 2'b00};
			endcase
		end

		sh_amt_eff_w    = sh_amt;
		sh_bcd_fin_s0_w = urom_ctrl.is_bcd_fin_s0;
		sh_use_q_w      = sh_bcd_fin_s0_w || step2_sh_rnd_setup_w || (is_mov_reg_w && !mov_use_p_eff_w);
		sh_fill_bit_w   = (sh_right && sh_arith && r75_q[sh_use_q_w ? reg_q_sel : reg_p_sel]);
	end

	wire [3:0] sh_word_setup_w = sh_amt_eff_w[6:3];
	wire [3:0] sh_word_q       = sh_amt_q[6:3];
	wire [2:0] sh_bit_q        = sh_amt_q[2:0];

	function automatic logic [7:0] mask_bcd_fin_chunk(input logic [7:0] v, input logic [3:0] c);
		case (c)
			4'd0:    mask_bcd_fin_chunk = 8'd0;
			4'd1:    mask_bcd_fin_chunk = {v[7:2], 2'b00};
			4'd9:    mask_bcd_fin_chunk = {2'd0, v[5:0]};
			4'd10:   mask_bcd_fin_chunk = 8'd0;
			default: mask_bcd_fin_chunk = v;
		endcase
	endfunction

	logic  [7:0] sh_out8, sh_lo8_raw_w, sh_hi8_raw_w, sh_rd_val8_w;
	logic        sh_sticky_c0_w, sh_sticky;
	logic  [3:0] sh_bcd_lo_w;
	always_comb begin
		logic  [7:0] fill8, lo8, hi8, st_mask8, sh_cur8_w;
		/* verilator lint_off UNUSEDSIGNAL */
		logic [15:0] win16;
		/* verilator lint_on UNUSEDSIGNAL */
		logic  [3:0] r_amt4;
		logic  [2:0] sh_reg_idx_w;
		logic  [4:0] idx_lo_w, idx_hi_w;
		logic        st_in_w;

		fill8        = {8{sh_fill_bit_q}};
		sh_reg_idx_w = wb_sh_use_q_q ? reg_q_eff_w : reg_p_eff_w;
		sh_rd_val8_w = wb_sh_use_q_q ? reg_q8_raw : reg_p8;

		idx_lo_w      = {1'b0, chunk_q} + {1'b0, sh_word_q};
		idx_hi_w      = idx_lo_w + 5'd1;

		sh_cur8_w = (sh_amt_q == 7'd0) ? sh_rd_val8_w : pipe_sh8_q;
		if (sh_right_q) begin
			sh_lo8_raw_w = sh_cur8_w;
			sh_hi8_raw_w = (idx_hi_w <= 5'd10) ? sh_rd_val8_w : fill8;
			lo8 = (idx_lo_w >= 5'd11) ? fill8 : ((idx_lo_w == 5'd10) ? {{2{sh_fill_bit_q}}, sh_lo8_raw_w[5:0]} : sh_lo8_raw_w);
			hi8 = (idx_hi_w == 5'd10) ? {{2{sh_fill_bit_q}}, sh_hi8_raw_w[5:0]} : sh_hi8_raw_w;
		end else begin
			sh_hi8_raw_w = sh_cur8_w;
			sh_lo8_raw_w = (chunk_q > sh_word_q) ? sh_rd_val8_w : 8'd0;
			hi8 = (chunk_q < sh_word_q) ? 8'd0 : sh_hi8_raw_w;
			lo8 = sh_lo8_raw_w;
		end

		r_amt4  = sh_right_q ? {1'b0, sh_bit_q} : (4'd8 - {1'b0, sh_bit_q});
		win16   = {hi8, lo8} >> r_amt4;
		sh_out8 = (sh_amt_q >= 7'd86) ? (sh_right_q ? fill8 : 8'd0)
		        : ((chunk_q == 4'd10) ? {2'b00, win16[5:0]} : win16[7:0]);

		// Right-shift sticky evaluated at chunk 0 using EPH_PREF scan (sh_sticky_q) + lo8[B-1:0]
		case (sh_bit_q)
			3'd0:    st_mask8 = 8'h00;
			3'd1:    st_mask8 = 8'h01;
			3'd2:    st_mask8 = 8'h03;
			3'd3:    st_mask8 = 8'h07;
			3'd4:    st_mask8 = 8'h0F;
			3'd5:    st_mask8 = 8'h1F;
			3'd6:    st_mask8 = 8'h3F;
			default: st_mask8 = 8'h7F;
		endcase
		st_in_w         = ((sh_lo8_raw_w & ((sh_word_q == 4'd10) ? {2'b00, st_mask8[5:0]} : st_mask8)) != 8'd0);
		sh_sticky_c0_w  = sh_right_q && ((sh_amt_q >= 7'd86) ? reg_nz86_w[sh_reg_idx_w] : (sh_sticky_q || st_in_w));
		sh_sticky       = (chunk_q == 4'd0) ? sh_sticky_c0_w : sh_sticky_q;
		sh_bcd_lo_w     = sh_bcd_lo4_q;
	end

	// -----------------------------------------------------------------------
	// Single Shared 23-bit Adder / Subtractor + Dedicated 76-bit FMOD Stepper
	// -----------------------------------------------------------------------


	logic        rnd_g_bit, rnd_r_bit, rnd_s_bit, rnd_lsb_bit, rnd_lost_bits, rnd_inc_bit;
	logic        rnd_int_g, rnd_int_r, rnd_int_s, rnd_int_lost, rnd_int_inc, round_int_inc_eff;

	always_comb begin
		logic l_b, g_b, r_b, s_b;
		case (rnd_bcd_active ? PREC_EXT : rnd_eff_prec)
			PREC_SGL: {l_b, g_b, r_b, s_b} = sgl_lgrs_w;
			PREC_DBL: {l_b, g_b, r_b, s_b} = dbl_lgrs_w;
			default:  {l_b, g_b, r_b, s_b} = ext_lgrs_w;
		endcase
		rnd_lsb_bit   = l_b;
		rnd_g_bit     = g_b;
		rnd_r_bit     = r_b;
		rnd_s_bit     = s_b || sticky_q || (rnd_bcd_active && bcd_inex_q);
		rnd_lost_bits = rnd_g_bit || rnd_r_bit || rnd_s_bit;
		case (fpcr_rnd_mode_q)
			RND_NEAR: rnd_inc_bit = rnd_g_bit && (rnd_r_bit || rnd_s_bit || rnd_lsb_bit);
			RND_ZERO: rnd_inc_bit = 1'b0;
			RND_MINF: rnd_inc_bit = sign_a && rnd_lost_bits;
			RND_PINF: rnd_inc_bit = (!sign_a) && rnd_lost_bits;
		endcase

		rnd_int_g    = rnd_grs_q[2];
		rnd_int_r    = rnd_grs_q[1];
		rnd_int_s    = rnd_grs_q[0];
		rnd_int_lost = rnd_int_g || rnd_int_r || rnd_int_s;
		begin
			logic rnd_int_grs_nz_w, rnd_int_dir_w;
			rnd_int_grs_nz_w = rnd_int_r || rnd_int_s;
			rnd_int_dir_w    = (fpcr_rnd_mode_q == RND_MINF) ? (sign_a && rnd_int_lost)
			                 : ((fpcr_rnd_mode_q == RND_PINF) ? ((!sign_a) && rnd_int_lost) : 1'b0);
			rnd_int_inc       = (fpcr_rnd_mode_q == RND_NEAR) ? (rnd_int_g && (rnd_int_grs_nz_w || w10_q)) : rnd_int_dir_w;
			round_int_inc_eff = urom_word.imm12[0] ? 1'b0 : ((fpcr_rnd_mode_q == RND_NEAR) ? (rnd_int_g && (rnd_int_grs_nz_w || a0_q)) : rnd_int_dir_w);
		end
	end

	wire apu_b_rnan_w = (apu_raddr_b_q < 8'd8) && !fp_valid_mask[apu_raddr_b_q[2:0]];

	// 8-bit ROM Constant Decoder (`rdata_8_w`, shared with `lzc_sel == 2'd1` 64-bit window)
	logic [79:0] rdata_src80_w;
	(* keep = 1 *) logic  [7:0] rdata_8_w;
	always_comb begin
		logic  [7:0] cz8_w;
		logic  [6:0] cz_bit_w;
		logic  [3:0] rd_chk_w;
		logic [11:0] rd_win12_w;
		rdata_src80_w = apu_b_rnan_w ? 80'h7FFF_FFFF_FFFF_FFFF_FFFF : apu_rdata_b;
		cz_bit_w      = 7'd83 - cordic_idx_q;
		cz8_w         = 8'd0;
		if ((cz_bit_w >= 7'd8) && (cz_bit_w <= 7'd57) && (chunk_q == cz_bit_w[6:3])) begin
			cz8_w[cz_bit_w[2:0]] = 1'b1;
		end

		rd_chk_w = ((rdata_mode_q == 2'd2) || (ex_lzc_sel_q == 2'd1)) ? (chunk_q - 4'd2) : chunk_q;
		case (rd_chk_w)
			4'd0:  rd_win12_w = {rdata_src80_w[1:0], 10'd0};
			4'd1:  rd_win12_w = {rdata_src80_w[9:0], 2'b00};
			4'd2:  rd_win12_w = rdata_src80_w[17:6];
			4'd3:  rd_win12_w = rdata_src80_w[25:14];
			4'd4:  rd_win12_w = rdata_src80_w[33:22];
			4'd5:  rd_win12_w = rdata_src80_w[41:30];
			4'd6:  rd_win12_w = rdata_src80_w[49:38];
			4'd7:  rd_win12_w = rdata_src80_w[57:46];
			4'd8:  rd_win12_w = rdata_src80_w[65:54];
			4'd9:  rd_win12_w = rdata_src80_w[73:62];
			4'd10: rd_win12_w = {2'b00, rdata_src80_w[79:70]};
			default: rd_win12_w = 12'd0;
		endcase
		rd_win_hi8_w = (chunk_q == 4'd10) ? {2'b00, rd_win12_w[9:4]}
		             : ((chunk_q <= 4'd1) ? 8'd0 : rd_win12_w[11:4]);

		case (rdata_mode_q)
			2'd0:    rdata_8_w = cz8_w;
			2'd1:    rdata_8_w = rd_win12_w[11:4];
			2'd2:    rdata_8_w = (chunk_q == 4'd2) ? {rdata_src80_w[1:0], fmovecr_gs1_q, 5'd0} : rd_win_hi8_w;
			default: rdata_8_w = (chunk_q == 4'd0) ? 8'd0 : ((chunk_q == 4'd10) ? {2'b00, rd_win12_w[5:0]} : rd_win12_w[7:0]);
		endcase
	end

	// ALU Operand Selection & Shared 8-bit Execution
	alu_b_sel_e     alu_b_sel;
	logic           alu_sub_comb, alu_cin_comb;

	always_comb begin
		logic sigma_p;
		sigma_p       = cordic_mode_q[0] ? c75_q : !z75_q;
		alu_b_sel     = urom_ctrl.s0.alu_b_sel;
		alu_sub_comb  = urom_ctrl.s0.alu_sub;
		alu_cin_comb  = 1'b0;

		case (urom_ctrl.alu_dyn_mode)
			3'd1: begin alu_sub_comb = aux_flag_q; alu_cin_comb = aux_flag_q && sticky_q; end
			3'd2: alu_sub_comb = r75_q[reg_p_sel];
			3'd4: alu_b_sel = b0_q ? ALUB_REG_Q : ALUB_CONST;
			3'd5: alu_sub_comb = cordic_mode_q[1] ? !sigma_p : sigma_p;
			3'd6: alu_sub_comb = !cordic_sigma_q;
			3'd7: alu_sub_comb = cordic_sigma_q;
			default: begin
				if (urom_ctrl.is_ph_m3_s1) begin
					alu_sub_comb = rem_hi_q;
					alu_cin_comb = rem_hi_q && sticky_q;
				end
			end
		endcase
	end

	logic  [7:0] alu_a8_w, alu_b8_w, alu_sum8;
	logic  [8:0] alu_sum9;
	wire         alu_zero_76_now_w = alu_zero_lo_q && ((chunk_q == 4'd10) && (alu_sum8[5:0] == 6'd0));
	wire         alu_ge_now_w      = alu_sum9[8];
	wire         alu_bit86_now_w   = alu_sum9[6];
	wire         alu_ge            = (exec_phase_q == EPH_CMP) ? alu_ge_now_w
	                               : ((wb_cov3_q || wb_cov14_q) ? alu_ge_q : alu_ge_now_w);
	wire         alu_zero_76       = (exec_phase_q == EPH_CMP) ? alu_zero_76_now_w
	                               : ((wb_cov3_q || wb_cov14_q) ? alu_zero_76_q : alu_zero_76_now_w);
	wire         alu_bit86         = ((wb_cov3_q || wb_cov14_q) && (exec_phase_q != EPH_CMP)) ? alu_bit86_q : alu_bit86_now_w;

	assign           alu_a_sel_setup_w = step2_rnd_int_q ? ALUA_ZERO : urom_ctrl.s0.alu_a_sel;
	assign           write_t_w         = urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1;
	assign           write_t1_w        = urom_ctrl.is_write_t1;

	always_comb begin
		logic  [7:0] b_eff8_w;
		logic  [8:0] alu_a_op9_w, alu_b_op9_w;
		/* verilator lint_off UNUSEDSIGNAL */
		logic  [9:0] alu_sum10_w;
		/* verilator lint_on UNUSEDSIGNAL */
		logic        alu_const_bit50_w, alu_const_bit19_w;
		logic [12:0] alu_const_lo13_w;
		logic  [7:0] alu_p_norm_w, alu_q_mullo_w;
		logic signed [17:0] e18_s;

		alu_const_bit50_w = (alu_const_sel_q == ALUC_RND_INC) && !rnd_bcd_active && ex_rnd_inc_sgl_q;
		alu_const_bit19_w = (alu_const_sel_q == ALUC_BIT19);
		case (alu_const_sel_q)
			ALUC_ONE:      alu_const_lo13_w = 13'd1;
			ALUC_80:       alu_const_lo13_w = 13'h0080;
			ALUC_BCD_DIG:  alu_const_lo13_w = {9'd0, w_top4_q};
			ALUC_RND_INC:  alu_const_lo13_w = rnd_bcd_active ? 13'd1 : {1'b0, ex_rnd_inc_dbl_q, 10'd0, ex_rnd_inc_ext_q};
			default:       alu_const_lo13_w = {12'd0, (rnd_int_active && !urom_ctrl.is_step0 && !urom_ctrl.is_step2 && rnd_int_inc)};
		endcase

		alu_p_norm_w = sh_norm_p0_q ? pipe_sh8_q : reg_p8;
		begin
			logic [7:0] a_sh_base_w, a_mask_w;
			case (alu_a_sel_q)
				ALUA_REG_P_SHL,
				ALUA_SQRT_SHL:   a_sh_base_w = {reg_p8[5:0], pipe_p8_q[7:6]};
				ALUA_REG_P_SHL1: a_sh_base_w = {reg_p8[6:0], pipe_p8_q[7]};
				ALUA_RND_M:      a_sh_base_w = {reg_p8[3:0], pipe_p8_q[7:4]};
				ALUA_LO32,
				ALUA_MULLO32:    a_sh_base_w = reg_p8;
				default:         a_sh_base_w = alu_p_norm_w;
			endcase
			a_mask_w = 8'hFF;
			case (alu_a_sel_q)
				ALUA_ZERO: a_mask_w = 8'h00;
				ALUA_REG_P_SHL,
				ALUA_SQRT_SHL: begin
					if      (chunk_q == 4'd0)  a_mask_w = 8'h00;
					else if (chunk_q == 4'd1)  a_mask_w = 8'hF0;
					else if (chunk_q == 4'd10) a_mask_w = 8'h3F;
				end
				ALUA_REG_P_SHL1: begin
					if      (chunk_q == 4'd0)  a_mask_w = 8'h00;
					else if (chunk_q == 4'd1)  a_mask_w = 8'hF8;
					else if (chunk_q == 4'd10) a_mask_w = 8'h3F;
				end
				ALUA_HI57,
				ALUA_HI57_B2: begin
					if      (chunk_q <= 4'd2) a_mask_w = 8'h00;
					else if (chunk_q == 4'd3) a_mask_w = 8'hE0;
				end
				ALUA_LO32,
				ALUA_MULLO32: begin
					if      (chunk_q == 4'd1)                      a_mask_w = 8'hFC;
					else if (chunk_q == 4'd5)                      a_mask_w = 8'h03;
					else if ((chunk_q == 4'd0) || (chunk_q > 4'd5)) a_mask_w = 8'h00;
				end
				ALUA_RND_M: begin
					if      (chunk_q == 4'd1)                      a_mask_w = 8'hFC;
					else if (chunk_q == 4'd9)                      a_mask_w = 8'h03;
					else if ((chunk_q == 4'd0) || (chunk_q > 4'd9)) a_mask_w = 8'h00;
				end
				default: ;
			endcase
			alu_a8_w = a_sh_base_w & a_mask_w;
			if ((alu_a_sel_q == ALUA_SQRT_SHL) && (chunk_q == 4'd1)) alu_a8_w[3:2] = b_hi2_q[1:0];
			if ((alu_a_sel_q == ALUA_HI57_B2)  && (chunk_q == 4'd1)) alu_a8_w[4:3] = w_b2_b1_q;
			if ((alu_a_sel_q == ALUA_RND_M)    && (chunk_q == 4'd9)) alu_a8_w[3]   = rnd_lost_bits;
		end

		// Chunk-first factored 8-bit ALU operand B (BCD_EST / CONST mux)
		e18_s = {exp_a[16], exp_a};

		if (alu_b_sel_q == ALUB_MULLO32) begin
			if      (chunk_q == 4'd1)                        alu_q_mullo_w = {reg_q8_raw[7:2], 2'b00};
			else if ((chunk_q >= 4'd2) && (chunk_q <= 4'd4)) alu_q_mullo_w = reg_q8_raw;
			else if (chunk_q == 4'd5)                        alu_q_mullo_w = {6'd0, reg_q8_raw[1:0]};
			else                                             alu_q_mullo_w = 8'd0;
		end else begin
			alu_q_mullo_w = reg_q8_raw;
		end

		case (alu_b_sel_q)
			ALUB_REG_Q,
			ALUB_MULLO32: alu_b8_w = alu_q_mullo_w;
			ALUB_RDATA_B: alu_b8_w = rdata_8_w;
			ALUB_SQRT_C: begin
				if      (chunk_q == 4'd0)  alu_b8_w = 8'd0;
				else if (chunk_q == 4'd1)  alu_b8_w = {reg_q8_raw[5:2], 2'b01, 2'b00};
				else if (chunk_q == 4'd10) alu_b8_w = {2'b00, reg_q8_raw[3:0], pipe_q8_q[7:6]};
				else                       alu_b8_w = {reg_q8_raw[5:0], pipe_q8_q[7:6]};
			end
			ALUB_PH_PI2_S0: begin
				if (!a75_q) alu_b8_w = 8'd0;
				else begin
					case (chunk_q)
						4'd1:    alu_b8_w = {z_hi19_q[5:0], 2'b00};
						4'd2:    alu_b8_w = z_hi19_q[13:6];
						4'd3:    alu_b8_w = {pipe_q2_q[4:2], z_hi19_q[18:14]};
						4'd4:    alu_b8_w = {pipe_q2_q[4:0], pipe_q3_hi3_q};
						4'd5:    alu_b8_w = {6'd0, pipe_q3_hi3_q[1:0]};
						default: alu_b8_w = 8'd0;
					endcase
				end
			end
			ALUB_PH_PI2_S1: begin
				if (!a75_q) alu_b8_w = 8'd0;
				else begin
					if      (chunk_q == 4'd0)                        alu_b8_w = 8'd0;
					else if (chunk_q == 4'd1)                        alu_b8_w = {reg_q8_raw[4:0], pipe_q8_q[7], 2'b00};
					else if ((chunk_q >= 4'd2) && (chunk_q <= 4'd8)) alu_b8_w = {reg_q8_raw[4:0], pipe_q8_q[7:5]};
					else if (chunk_q == 4'd9)                        alu_b8_w = {ph_aux_q[6:0], pipe_q8_q[5]};
					else                                             alu_b8_w = {3'b000, ph_aux_q[11:7]};
				end
			end
			ALUB_BCD_EST,
			ALUB_CONST: begin
				if ((alu_b_sel_q == ALUB_CONST) && step2_rnd_int_q) begin
					alu_b8_w = ((chunk_q >= 4'd2) && (chunk_q <= 4'd5)) ? {reg_q8_raw[1:0], pipe_q8_q[7:2]} : 8'd0;
				end else begin
					if (alu_b_sel_q == ALUB_BCD_EST) begin
						case (chunk_q)
							4'd1:    alu_b8_w = {e18_s[1:0], 6'd0};
							4'd2:    alu_b8_w = e18_s[9:2];
							4'd3:    alu_b8_w = e18_s[17:10];
							4'd4:    alu_b8_w = {8{e18_s[17]}};
							4'd5:    alu_b8_w = {6'd0, {2{e18_s[17]}}};
							default: alu_b8_w = 8'd0;
						endcase
					end else begin
						case (chunk_q)
							4'd1:    alu_b8_w = {alu_const_lo13_w[5:0], 2'b00};
							4'd2:    alu_b8_w = {1'b0, alu_const_lo13_w[12:6]};
							4'd3:    alu_b8_w = {2'b00, alu_const_bit19_w, 5'd0};
							4'd6:    alu_b8_w = {5'd0, alu_const_bit50_w, 2'b00};
							default: alu_b8_w = 8'd0;
						endcase
					end
				end
			end
			default:    alu_b8_w = 8'd0;
		endcase

		b_eff8_w    = alu_sub_q ? ~alu_b8_w : alu_b8_w;
		if ((alu_b_sel_q == ALUB_PH_PI2_S1) && sticky_q && (chunk_q == 4'd1)) begin
			alu_a_op9_w = {1'b0, alu_a8_w[7:2], 2'b11};
			alu_b_op9_w = {1'b0, b_eff8_w[7:2], 2'b01};
		end else begin
			alu_a_op9_w = (chunk_q == 4'd10) ? {3'b000, alu_a8_w[5:0]} : {1'b0, alu_a8_w};
			alu_b_op9_w = {1'b0, b_eff8_w};
		end
		alu_sum10_w = {1'b0, alu_a_op9_w} + {1'b0, alu_b_op9_w} + {9'd0, alu_carry_q};
		alu_sum9    = alu_sum10_w[8:0];
		alu_sum8    = (chunk_q == 4'd10) ? {2'b00, alu_sum9[5:0]} : alu_sum9[7:0];
	end

	// Fast 1-bit/80MHz-edge FMOD/FREM Stepper (1 subtractor, 2 bits per 40 MHz cycle)
	wire        clk40_ph1_w      = (clk40_tog_q != clk80_tog_q);
	wire        fmod_run_80_w    = busy_q && !abort && !snap_freeze && (state_q == APU_EXEC) && fmod_fast_q && !fmod_done_q;
	wire        fmod_a64_nz_w    = (fmod_a_q != 64'd0);
	wire        fmod_a_nz_w      = fmod_a76_q || fmod_a64_nz_w;
	/* verilator lint_off UNUSEDSIGNAL */
	wire [64:0] fmod_d1_w        = {fmod_a76_q, fmod_a_q} - {1'b0, fmod_b_q};
	wire        fmod_ge1_w       = !fmod_d1_w[64];
	wire [63:0] fmod_r1_sub_w    = fmod_ge1_w ? fmod_d1_w[63:0] : fmod_a_q;
	/* verilator lint_on UNUSEDSIGNAL */

	// -----------------------------------------------------------------------
	// Shared IEEE-754 Rounder & Integer/BCD Pack Outputs (from cached A/W FFs)
	// -----------------------------------------------------------------------
	logic        rnd_res_sign;
	logic [14:0] rnd_res_exp15;
	logic        rnd_m_zero_w;
	logic  [3:0] rnd_res_cc;
	logic  [7:0] rnd_res_exc;
	logic  [7:0] rnd_mem_int_exc;
	wire        eb_add_ext_w = !rnd_do_mem_fp || ((cmd_fmt_q != FMT_SINGLE) && (cmd_fmt_q != FMT_DOUBLE));
	wire        eb_add_dbl_w = !rnd_do_mem_fp || (cmd_fmt_q != FMT_SINGLE);

	logic        rnd_mask_sgl_w, rnd_mask_dbl_w, rnd_e_ovfl_w, rnd_qnan_msb_or_w;
	logic        rnd_use_ext64_w, rnd_m_res_zero_w;
	logic        rnd_m_hi_msb_w;
	logic [10:0] rnd_fp_exp11_w;
	always_comb begin
		logic        round_to_inf_ovfl, e_ovfl_w;
		logic        mask_sgl_w, mask_dbl_w;

		rnd_res_sign      = sign_a;
		rnd_res_cls       = cls_a;
		rnd_res_exc       = res_exc;
		rnd_need_renorm   = 1'b0;
		round_to_inf_ovfl = 1'b0;
		mask_sgl_w        = !rnd_bcd_active && (rnd_eff_prec == PREC_SGL);
		mask_dbl_w        = !rnd_bcd_active && (rnd_eff_prec == PREC_DBL);
		rnd_mask_sgl_w    = mask_sgl_w;
		rnd_mask_dbl_w    = mask_dbl_w;

		e_ovfl_w          = rnd_ovfl_chk_w;
		rnd_e_ovfl_w      = e_ovfl_w;

		rnd_qnan_msb_or_w = (cls_a == CLS_QNAN) || ((cls_a == CLS_SNAN) && !(rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT)));
		rnd_m_zero_w      = !(w_nz_hi24_w || (!mask_sgl_w && (w_nz_mid29_w || (!mask_dbl_w && w_nz_lo11_q))));

		if (a_is_nan_w) begin
			rnd_res_cls   = CLS_QNAN;
			if (cls_a == CLS_SNAN) rnd_res_exc[EXC_SNAN] = 1'b1;
		end else if (cls_a == CLS_INF || cls_a == CLS_ZERO) begin
			rnd_res_cls   = cls_a;
		end else if (urom_ctrl.is_step5 || (!rnd_fp_active && !rnd_bcd_active)) begin
			rnd_res_cls   = CLS_NORM;
		end else begin
			if (w_hi2_q[1])
				rnd_res_exc[rnd_bcd_active ? EXC_INEX1 : EXC_INEX2] = 1'b1;

			if (e_ovfl_w) begin
				rnd_res_exc[EXC_OVFL]                               = 1'b1;
				rnd_res_exc[rnd_bcd_active ? EXC_INEX1 : EXC_INEX2] = 1'b1;
				case (fpcr_rnd_mode_q)
					RND_NEAR: round_to_inf_ovfl = 1'b1;
					RND_ZERO: round_to_inf_ovfl = 1'b0;
					RND_MINF: round_to_inf_ovfl = sign_a;
					RND_PINF: round_to_inf_ovfl = !sign_a;
				endcase
				rnd_res_cls = round_to_inf_ovfl ? CLS_INF : CLS_NORM;
			end else if (rnd_m_zero_w) begin
				rnd_res_cls = CLS_ZERO;
				if (rnd_tiny_q) begin
					rnd_res_exc[EXC_UNFL] = 1'b1;
					if (rnd_bcd_active) rnd_res_exc[EXC_INEX1] = 1'b1;
				end
			end else if (rnd_tiny_q) begin
				rnd_res_exc[EXC_UNFL] = 1'b1;
				if ((rnd_bcd_active || (rnd_do_fp && (rnd_eff_prec != PREC_EXT) && !rnd_sgl_exp_ext)) && !w63_q)
					rnd_need_renorm = 1'b1;
			end
		end

		rnd_use_ext64_w  = a_is_nan_w ||
		                   ((cls_a == CLS_NORM) && (urom_ctrl.is_step5 || (!rnd_fp_active && !rnd_bcd_active))) ||
		                   ((cls_a == CLS_INF || cls_a == CLS_ZERO) && rnd_do_mem_fp && (cmd_fmt_q == FMT_EXT));
		rnd_m_res_zero_w = !rnd_use_ext64_w && (rnd_res_cls != CLS_NORM);

		if (rnd_use_ext64_w)
			rnd_m_hi_msb_w = r75_q[0];
		else if (rnd_res_cls != CLS_NORM)
			rnd_m_hi_msb_w = 1'b0;
		else if (e_ovfl_w)
			rnd_m_hi_msb_w = 1'b1;
		else
			rnd_m_hi_msb_w = pipe_q8_q[1];

		case (rnd_res_cls)
			CLS_ZERO: rnd_res_cc = {rnd_res_sign, 1'b1, 1'b0, 1'b0};
			CLS_INF:  rnd_res_cc = {rnd_res_sign, 1'b0, 1'b1, 1'b0};
			CLS_QNAN,
			CLS_SNAN: rnd_res_cc = {rnd_res_sign, 1'b0, 1'b0, 1'b1};
			default:  rnd_res_cc = {rnd_res_sign, 1'b0, 1'b0, 1'b0};
		endcase
	end

	always_comb begin
		logic [14:0] e_biased_w, e_ovfl_biased_w;
		rnd_fp_exp11_w  = 11'd0;
		e_ovfl_biased_w = rnd_ext_prec_w ? 15'h7FFE
		                : (rnd_do_mem_fp
		                   ? ((rnd_eff_prec == PREC_DBL) ? 15'd2046 : 15'd254)
		                   : ((rnd_eff_prec == PREC_DBL) ? 15'h43FE : 15'h407E));
		e_biased_w      = (rnd_e_ovfl_w && urom_ctrl.is_step2) ? e_ovfl_biased_w : exp_alu18_w[14:0];
		rnd_res_exp15 = (rnd_res_cls == CLS_ZERO) ? 15'd0
		              : ((rnd_res_cls == CLS_NORM) ? e_biased_w : 15'h7FFF);
		rnd_fp_exp11_w = ((rnd_res_cls == CLS_NORM) && !rnd_m_hi_msb_w) ? 11'd0 : rnd_res_exp15[10:0];
	end
	assign sgl_dbl_cap_w = substep_advance_w && !fmod_fast_q && rnd_do_mem_fp &&
	                       ((cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE)) &&
	                       ((urom_ctrl.is_step0 && (cls_a != CLS_NORM)) || urom_ctrl.is_step2);

	// Shared exp_a < 0 single-cycle rounder
	wire neg_exp_g_w      = exp_a_eq_m1_w ? a75_q : 1'b0;
	wire neg_exp_r_w      = exp_a_eq_m1_w ? a74_q : (exp_a_eq_m2_w ? a75_q : 1'b0);
	wire neg_exp_s_base_w = exp_a_lt_m2_w || (exp_a_eq_m1_w && manta_nz_lo74_w) || (exp_a_eq_m2_w && manta_nz_lo75_w);
	wire neg_exp_s_eff_w  = neg_exp_s_base_w || (urom_ctrl.is_rnd_int_fp && sticky_q);
	wire neg_exp_sgn_w    = urom_ctrl.is_bcd_pack_rnd ? bcd_sign_q : sign_a;
	wire [1:0] neg_exp_rmode_w = urom_ctrl.is_ov27_rnd0 ? RND_ZERO : fpcr_rnd_mode_q;
	logic neg_exp_inc_w;
	always_comb begin
		case (neg_exp_rmode_w)
			RND_NEAR: neg_exp_inc_w = neg_exp_g_w && (neg_exp_r_w || neg_exp_s_eff_w);
			RND_ZERO: neg_exp_inc_w = 1'b0;
			RND_MINF: neg_exp_inc_w = neg_exp_sgn_w;
			RND_PINF: neg_exp_inc_w = !neg_exp_sgn_w;
		endcase
	end

	// Integer Conversion (.B/.W/.L) for FMOVE.<B/W/L> FPn, <ea>
	logic rnd_int_operr_w, rnd_int_lost_w;
	always_comb begin
		rnd_int_operr_w = urom_ctrl.is_step2
		                ? int_ovf_q
		                : (cls_a == CLS_SNAN || cls_a == CLS_QNAN || cls_a == CLS_INF || exp_a_gt_31_w);
		rnd_int_lost_w  = urom_ctrl.is_step2
		                ? (!int_ovf_q && rnd_int_lost)
		                : (!rnd_int_operr_w && (cls_a != CLS_ZERO) && exp_a_neg_w);
	end

	always_comb begin
		rnd_mem_int_exc = res_exc;
		if (cls_a == CLS_SNAN) rnd_mem_int_exc[EXC_SNAN] = 1'b1;
		if (rnd_int_operr_w) begin
			if (cls_a != CLS_SNAN) rnd_mem_int_exc[EXC_OPERR] = 1'b1;
		end else if (rnd_int_lost_w) begin
			rnd_mem_int_exc[EXC_INEX2] = 1'b1;
		end
	end

	// -----------------------------------------------------------------------
	// BCD & Pow10 Packing Helpers (22-bit Chunked Double-Dabble & Fin Step)
	// -----------------------------------------------------------------------
	function automatic logic [3:0] dd_nib(input logic [3:0] n);
		case (n)
			4'd5:    dd_nib = 4'd8;
			4'd6:    dd_nib = 4'd9;
			4'd7:    dd_nib = 4'd10;
			4'd8:    dd_nib = 4'd11;
			4'd9:    dd_nib = 4'd12;
			default: dd_nib = n;
		endcase
	endfunction

	logic signed [16:0] bcd_nd_s_w;
	(* ramstyle = "M10K" *) reg [11:0] pow10_lo_arr [0:31];
	logic [11:0] pow10_lo_w;
	initial begin
		for (int k = 0; k < 32; k++) pow10_lo_arr[k] = 12'h000;
		pow10_lo_arr[5'h05] = 12'hF02;
		pow10_lo_arr[5'h06] = 12'h3CC;
		pow10_lo_arr[5'h07] = 12'hC67;
		pow10_lo_arr[5'h08] = 12'hDDC;
		pow10_lo_arr[5'h09] = 12'hCC6;
		pow10_lo_arr[5'h0A] = 12'h651;
		pow10_lo_arr[5'h0B] = 12'hA75;
		pow10_lo_arr[5'h0C] = 12'hC95;
		pow10_lo_arr[5'h10] = 12'hCCD;
		pow10_lo_arr[5'h11] = 12'h3D7;
		pow10_lo_arr[5'h12] = 12'hD3C;
		pow10_lo_arr[5'h13] = 12'hFDC;
		pow10_lo_arr[5'h14] = 12'h4C3;
		pow10_lo_arr[5'h15] = 12'h67E;
		pow10_lo_arr[5'h16] = 12'h3F2;
		pow10_lo_arr[5'h17] = 12'hAC8;
		pow10_lo_arr[5'h18] = 12'hFA9;
		pow10_lo_arr[5'h19] = 12'h713;
		pow10_lo_arr[5'h1A] = 12'h87A;
		pow10_lo_arr[5'h1B] = 12'h492;
		pow10_lo_arr[5'h1C] = 12'h2DE;
	end
	always @(posedge clk) pow10_lo_w <= pow10_lo_arr[{pow10_neg_q, pow10_idx_q[3:0]}];
	logic         [3:0] bcd_d16_w;
	logic               bcd_ival_in_range_w, bcd_pack_operr_w, bcd_lost_d_w, bcd_inc_d_w;
	logic         [7:0] bcd_dd_step8_w;

	wire                bcd_nd_lt1_w  = bcd_nd_s_w[16] || (bcd_nd_s_w[15:0] == 16'd0);
	wire                bcd_nd_le17_w = bcd_nd_s_w[16] || ((bcd_nd_s_w[15:5] == 11'd0) && (!bcd_nd_s_w[4] || (bcd_nd_s_w[3:1] == 3'd0)));
	wire                bcd_nd_gt17_w = !bcd_nd_le17_w;
	assign bcd_d16_w    = cmd_mem_hi32_q[3:0];
	assign bcd_nd_s_w   = exp_alu18_w[16:0];

	wire bcd_unp_nan_w   = (cmd_mem_hi32_q[29:28] == 2'b11) && (cmd_mem_hi32_q[27:16] == 12'hFFF);
	wire bcd_unp_zero_w  = (bcd_d16_w == 4'd0) && !cmd_w1_nz_q && !cmd_w2_nz_q;
	wire bcd_unp_spec_w  = bcd_unp_nan_w || bcd_unp_zero_w;
	wire bcd_pack_spec_w = (a_is_nan_w || (cmd_k_factor_q > 7'sd17) || cls_a == CLS_INF || cls_a == CLS_ZERO);

	always_comb begin
		logic [3:0] dd_nmid;
		logic [3:1] dd_nlo31;
		logic       dd_nhi0;
		logic [3:0] slo, smid, shi;

		if (exp_b_neg_w) begin
			fscale_sc_u17_w = 17'd0;
		end else if (exp_b_ge_16_w) begin
			fscale_sc_u17_w = sign_b ? 17'd65536 : 17'd65535;
		end else begin
			fscale_sc_u17_w = {1'b0, exp_mlab_rdata[15:0]};
		end

		bcd_pack_operr_w    = (cmd_k_factor_q <= 7'sd0) && exp_a_ge_57_w;
		bcd_ival_in_range_w = exp_a_in_0_56_w;
		if (exp_a_neg_w) begin
			bcd_lost_d_w = 1'b1;
			bcd_inc_d_w  = neg_exp_inc_w;
		end else if (exp_a_ge_57_w) begin
			bcd_lost_d_w = 1'b0;
			bcd_inc_d_w  = 1'b0;
		end else begin
			bcd_lost_d_w = sh_bcd_lo_w[2] || sh_bcd_lo_w[1] || sh_sticky || sh_bcd_lo_w[0];
			case (fpcr_rnd_mode_q)
				RND_NEAR: bcd_inc_d_w = sh_bcd_lo_w[2] && (sh_bcd_lo_w[1] || sh_sticky || sh_bcd_lo_w[0] || sh_bcd_lo_w[3]);
				RND_ZERO: bcd_inc_d_w = 1'b0;
				RND_MINF: bcd_inc_d_w = bcd_sign_q && bcd_lost_d_w;
				RND_PINF: bcd_inc_d_w = (!bcd_sign_q) && bcd_lost_d_w;
			endcase
		end

		// 3 shared 4-bit double-dabble nibbles producing C[chunk] (runs 10->0)
		// pipe_p8_q=P[k+1], pipe_sh8_q=P[k], reg_p8=P[k-1]
		slo  = {pipe_sh8_q[1:0], reg_p8[7:6]};
		smid = pipe_sh8_q[5:2];
		shi  = {pipe_p8_q[1:0], pipe_sh8_q[7:6]};
		dd_nlo31 = (slo >= 4'd5) ? (slo[3:1] + 3'd1 + {2'b00, slo[0]}) : slo[3:1];
		dd_nmid  = dd_nib(smid);
		dd_nhi0  = (shi >= 4'd5) ? !shi[0] : shi[0];
		if (chunk_q == 4'd0 || chunk_q == 4'd10) begin
			bcd_dd_step8_w = 8'd0;
		end else if (chunk_q == 4'd1) begin
			bcd_dd_step8_w = {dd_nhi0, dd_nmid, r75_q[reg_q_eff_w], 2'b00};
		end else if (chunk_q == 4'd9) begin
			bcd_dd_step8_w = {1'b0, dd_nmid, dd_nlo31};
		end else begin
			bcd_dd_step8_w = {dd_nhi0, dd_nmid, dd_nlo31};
		end
	end

	// -----------------------------------------------------------------------
	// Comparators & Multi-Cycle Substep Next-State Evaluator
	// -----------------------------------------------------------------------
	logic               cmp_e_gt_w, cmp_e_eq_w, cmp_e_lt_w;
	wire                cmp_m_ge_w     = alu_ge;
	wire                cmp_m_eq_w     = alu_zero_76;
	wire                cmp_m_gt_w     = alu_ge && !alu_zero_76;
	wire                align_a_gt_b_w = cmp_e_gt_q || (cmp_e_eq_q && cmp_m_ge_w);
	wire                cmp_gt_w       = cmp_e_gt_q || (cmp_e_eq_q && cmp_m_gt_w);
	wire                cmp_eq_w       = cmp_e_eq_q && cmp_m_eq_w;

	always_comb begin
		if (urom_ctrl.s0.sh_diff_sel == 3'd1) begin
			cmp_e_gt_w = !exp_alu18_w[17];
			cmp_e_eq_w = (exp_alu18_w == -18'sd1);
			cmp_e_lt_w = !cmp_e_gt_w && !cmp_e_eq_w;
		end else begin
			cmp_e_gt_w = !exp_alu18_w[17] && (exp_alu18_w != 18'sd0);
			cmp_e_eq_w = (exp_alu18_w == 18'sd0);
			cmp_e_lt_w = exp_alu18_w[17];
		end
	end

	logic        ld_s_w, ld_m64_nz_w, ld_m63_nz_w, ld_m62_w;
	logic [14:0] ld_e15_w;
	wire rdata_m63_nz_w = (rdata_src80_w[62:0] != 63'd0);
	assign ld_s_w      = rdata_src80_w[79];
	assign ld_e15_w    = rdata_src80_w[78:64];
	assign ld_m64_nz_w = rdata_m63_nz_w || rdata_src80_w[63];
	assign ld_m63_nz_w = rdata_m63_nz_w;
	assign ld_m62_w    = rdata_src80_w[62];

	// -----------------------------------------------------------------------
	// Sequencer Next-uPC & Unified Condition Evaluation
	// -----------------------------------------------------------------------
	wire bcd_pr_kpos_w = (cmd_k_factor_q > 7'sd0);
	wire bcd_pr_p17_w  = (pow10_idx_q == 5'd17);
	wire bcd_pr_le1_w  = (pow10_idx_q <= 5'd1);
	wire bcd_pr_ov_w   = w_b2_b1_eff_w[1] || alu_ge;
	wire bcd_pr_done_w = bcd_pr_kpos_w ? !alu_ge
	                   : (bcd_pr_p17_w ? (bcd_pr_ov_w || !w_hi57_nz_eff_w) : (alu_ge || bcd_pr_le1_w));

	logic cond_base_w, cond_met;
	always_comb begin
		logic gt_half, eq_half;
		gt_half = cmp_gt_w;
		eq_half = cmp_eq_w;
		case ({urom_ctrl.ext_rsv2[1], urom_word.cond_sel})
			7'd0:  cond_base_w = 1'b1;
			7'd1:  cond_base_w = (cls_a == CLS_NORM);
			7'd3:  cond_base_w = (ld_e15_w != 15'h7FFF) && ld_m64_nz_w;
			7'd4:  cond_base_w = cmp_uses_const_w;
			7'd5:  cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY);
			7'd6:  cond_base_w = !(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY) &&
			                     (mem_unpack_cls == CLS_NORM) &&
			                     !(cmd_fmt_q == FMT_SINGLE && cmd_mem_hi32_q[30:23] != 8'd0);
			7'd7:  cond_base_w = (!aux_flag_q && alu_bit86) || (aux_flag_q && sticky_q);
			7'd8:  cond_base_w = pow10_mask_q[0];
			7'd9:  cond_base_w = (cls_a == CLS_NORM) && (cls_b == CLS_NORM);
			7'd10: cond_base_w = c75_q;
			7'd11: cond_base_w = (cls_a == CLS_NORM) && !sign_a;
			7'd12: cond_base_w = (cw_n_q != 24'sd0);
			7'd13: cond_base_w = (cls_b == CLS_NORM) && (!exp_b_zero_q);
			7'd14: cond_base_w = (cls_a == CLS_NORM) && !manta_zero_w;
			7'd15: cond_base_w = in_frem_q && (cls_b == CLS_NORM);
			7'd16: cond_base_w = gt_half || (eq_half && q_acc_q[0]);
			7'd17: cond_base_w = manta_zero_w;
			7'd20: cond_base_w = (cls_a == CLS_NORM) && exp_a_in_0_62_w;
			7'd21: cond_base_w = (urom_word.imm12[1:0] == 2'd0) && (cls_a != CLS_ZERO) && !exp_a_neg_w;
			7'd24: cond_base_w = bcd_pack_spec_w;
			7'd25: cond_base_w = (cmd_k_factor_q > 7'sd0) && exp_a_in_0_56_w;
			7'd26: cond_base_w = (cmd_k_factor_q > 7'sd0) && alu_ge;
			7'd28: cond_base_w = (quad_q == 2'd1) || (quad_q == 2'd3);
			7'd29: cond_base_w = lzc_ge_76_w;
			7'd30: cond_base_w = (lzc_q >= 7'd86);
			7'd32: cond_base_w = pow10_neg_q || (pow10_idx_q >= 5'd5);
			7'd33: cond_base_w = (cls_a == CLS_SNAN);
			7'd34: cond_base_w = (cls_b == CLS_SNAN);
			7'd35: cond_base_w = (cls_a == CLS_QNAN);
			7'd37: cond_base_w = (cls_a == CLS_INF);
			7'd38: cond_base_w = (cls_b == CLS_INF);
			7'd39: cond_base_w = (sign_a != sign_b);
			7'd40: cond_base_w = exp_b_zero_q;
			7'd41: cond_base_w = (fpcr_rnd_mode_q == RND_MINF);
			7'd43: cond_base_w = a_is_nan_w || b_is_nan_w;
			7'd45: cond_base_w = (ld_e15_w == 15'h7FFF);
			7'd46: cond_base_w = (mem_unpack_cls != CLS_NORM);
			7'd47: cond_base_w = rem_hi_q;
			7'd48: cond_base_w = ph_aux_q[7];
			7'd49: cond_base_w = (ph_aux_q[9:8] == 2'd1);
			7'd50: cond_base_w = (ph_aux_q[9:8] == 2'd3);
			7'd51: cond_base_w = (ph_aux_q[9:8] == 2'd2);
			7'd52: cond_base_w = w72_q;
			7'd53: cond_base_w = bcd_unp_nan_w;
			7'd54: cond_base_w = bcd_unp_zero_w;
			7'd55: cond_base_w = (cls_a == CLS_ZERO) || exp_a_lt_m1_w;
			7'd56: cond_base_w = div_ge_q;
			7'd57: cond_base_w = (ph_aux_q[9:8] != 2'd0);
			7'd58: cond_base_w = (ph_aux_q[6:0] == 7'd0);
			7'd59: cond_base_w = aux_flag_q;
			7'd60: cond_base_w = (cls_b == CLS_NORM);
			7'd61: cond_base_w = sign_a;
			7'd62: cond_base_w = sign_b;
			7'd63: cond_base_w = (cls_a == CLS_ZERO);
			7'd64: cond_base_w = (cls_b == CLS_ZERO);
			7'd65: cond_base_w = (cmd_kind_q == FPU_CMD_MEM_OP) || (cmd_kind_q == FPU_CMD_FTST_MEM);
			7'd66: cond_base_w = (cmd_kind_q == FPU_CMD_REG_TO_MEM);
			7'd70: cond_base_w = (cls_a == CLS_NORM) && (!urom_ctrl.is_rnd_mem_fp || rnd_fp_active);
			7'd71: cond_base_w = align_a_gt_b_w;
			7'd72: cond_base_w = (cls_a != CLS_ZERO) && sign_a;
			7'd73: cond_base_w = !rnd_int_active || !((cls_a == CLS_NORM) && exp_a_in_0_31_w);
			7'd74: cond_base_w = exp_a_eq_m1_w;
			7'd75: cond_base_w = manta_nz_lo75_w;
			7'd79: cond_base_w = w_hi2_q[0];
			7'd80: cond_base_w = (cls_a == CLS_NORM) && rnd_need_renorm;
			7'd81: cond_base_w = sign_b && ((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG));
			7'd82: cond_base_w = (cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE);
			7'd83: cond_base_w = (cmd_fmt_q == FMT_DOUBLE) && ((mem_unpack_cls == CLS_QNAN) || (mem_unpack_cls == CLS_SNAN));
			default: cond_base_w = 1'b0;
		endcase
		cond_met = urom_ctrl.ext_rsv2[0] ? !cond_base_w : cond_base_w;
	end

	logic [10:0] upc_next;
	wire  [10:0] upc_p1_w = upc_q + 11'd1;
	always_comb begin
		logic        upc_off_w;
		logic [10:0] upc_plus_off_w;
		logic [1:0]  upc_src_w; // 0=upc_plus_off_w, 1=next_upc, 2=ret_tos, 3=special(0/1/dispatch)
		upc_off_w = 1'b0;
		upc_src_w = 2'd0;
		if (!busy_q) begin
			upc_src_w = 2'd3;
		end else if (snap_freeze) begin
			upc_src_w = 2'd0;
			upc_off_w = 1'b0;
		end else begin
			case (urom_word.seq_op)
				FSEQ_NEXT: begin upc_src_w = 2'd0; upc_off_w = !mul_zskip_w; end
				FSEQ_JMP,
				FSEQ_CALL: begin upc_src_w = 2'd1; end
				FSEQ_RET:  begin upc_src_w = (sp_q > 3'd0) ? 2'd2 : 2'd3; end
				FSEQ_BR_COND: begin
					case (urom_word.cond_sel)
						6'd22: begin
							if (bcd_pr_done_w) upc_src_w = 2'd1;
							else begin upc_src_w = 2'd0; upc_off_w = bcd_pr_kpos_w; end
						end
						default: if (cond_met) upc_src_w = 2'd1; else begin upc_src_w = 2'd0; upc_off_w = 1'b1; end
					endcase
				end
				FSEQ_LOOP:     if (loop_cnt_q != 7'd0) upc_src_w = 2'd1; else begin upc_src_w = 2'd0; upc_off_w = 1'b1; end
				FSEQ_DONE,
				FSEQ_DISPATCH: upc_src_w = 2'd3;
			endcase
		end
		upc_plus_off_w = upc_off_w ? upc_p1_w : upc_q;
		case (upc_src_w)
			2'd0:    upc_next = upc_plus_off_w;
			2'd1:    upc_next = urom_word.next_upc;
			2'd2:    upc_next = ret_tos_q;
			default: upc_next = !busy_q ? ((cmd_valid && !abort && !snap_freeze) ? 11'd1 : 11'd0)
			                  : ((urom_word.seq_op == FSEQ_DISPATCH) ? {5'b00001, cmd_opmode_q[5:0]} : 11'd0);
		endcase
	end

	// Purely FF-driven MicroROM address (0 comb logic levels before M10Ks!)
	assign urom_addr = upc_q;

	// M10K Write Port Drive (T0 / T1)
	logic [31:0] snap_rdata_q;
	always_comb begin
		apu_we3      = 3'b000;
		apu_waddr    = 8'd8;
		apu_wdata32  = io_ram_q;
		apu_w_copy_a = 1'b0;
		if (!abort && !snap_freeze) begin
			if (fast_fmovecr_done_w) begin
				apu_we3      = 3'b111;
				apu_waddr    = 8'd8;
				apu_w_copy_a = 1'b1;
			end else if (exec_step_w && !fmod_fast_q && write_t_w) begin
				apu_waddr = write_t1_w ? 8'd9 : 8'd8;
				case (chunk_q)
					4'd0: apu_we3 = 3'b001;
					4'd1: apu_we3 = 3'b010;
					4'd2: apu_we3 = 3'b100;
					default: ;
				endcase
			end
		end
	end
	assign apu_can_snap = !busy_q || (snap_armed_q && (state_q == APU_FETCH) && !t_written_q && !fast_fmovecr_q) ||
	                      (fmod_fast_q && exec_step_w && (fmod_diff_40_q >= 17'sd4) && (fmod_a76_q || !fmod_a_zero_q));

	(* keep = 1 *) logic [7:0] fmod_wb8_w;
	// -----------------------------------------------------------------------
	// $1FD4 Snapshot Read Mux (39 words, factored 8b-chunk + exp/mem tiers -> snap_rdata_q)
	// -----------------------------------------------------------------------
	wire  [3:0] snap_base4_w       = {1'b0, snap_idx[1:0], 1'b0} + {2'b00, snap_idx[1:0]};
	wire  [3:0] snap_byte_cidx_w   = snap_base4_w + {2'b00, snap_sub};
	wire        fmod_wb_snap_hit_w = (snap_idx[4:2] == 3'd0) && urom_ctrl.is_fmod_fast;
	wire  [7:0] snap_cur_byte_w    = fmod_wb_snap_hit_w ? fmod_wb8_w : reg_p8_raw;

	wire        snap_ring_rd_rot_w = !abort && snap_freeze && snap_rd_en && (snap_idx >= 6'd34) && (snap_sub == 2'd3);
	wire        snap_ring_wr_sh_w  = !abort && snap_freeze && snap_we    && (snap_idx >= 6'd34);
	wire        snap_ring_shift_w  = snap_ring_rd_rot_w || snap_ring_wr_sh_w;
	wire [31:0] snap_ring0_w       = {w_b2_b1_q, bcd_sign_q, bcd_ndig_q, cw_n_q};
	wire [31:0] snap_ring1_w       = {cordic_mode_q, exp_b, ph_aux_q};
	wire [31:0] snap_ring2_w       = {cordic_repeat_q, pow10_mask_q, apu_dst_mask, sp_q, loop_cnt_q};
	wire [31:0] snap_ring3_w       = {cordic_idx_q, pow10_idx_q, pow10_neg_q, lzc_q, cordic_sigma_q, upc_q};
	wire [31:0] snap_ring4_w       = {rnd_grs_q, orig_sign_a_q, orig_sign_b_q, rnd_tiny_q, rem_hi_q, q_acc_q, exp_a};
	wire [31:0] snap_ring4_next_w  = snap_ring3_w;
	wire [31:0] snap_ring3_next_w  = snap_ring2_w;
	wire [31:0] snap_ring2_next_w  = snap_ring1_w;
	wire [31:0] snap_ring1_next_w  = snap_ring0_w;
	wire [31:0] snap_ring0_next_w  = snap_ring_wr_sh_w ? snap_wdata : snap_ring4_w;

	logic  [7:0] snap_b01_next_w, snap_b2_next_w, snap_b3_next_w, snap_hi_b8_w;
	always_comb begin
		logic  [7:0] snap_hi8_w, snap_24_b8_w, snap_30_b8_w, snap_34_b8_w;
		logic  [6:0] snap_hi7_w;
		logic [10:0] snap_ret11_w;
		logic [14:0] snap_30_33_hi_w;
		/* verilator lint_off UNUSEDSIGNAL */
		logic [31:0] snap_ring_top_w;
		/* verilator lint_on UNUSEDSIGNAL */

		snap_hi8_w = 8'd0;
		if (!snap_idx[4] && !snap_idx[1]) begin
			case ({snap_idx[3:2], snap_idx[0]})
				3'd0: snap_hi8_w = res_exc;
				3'd1: snap_hi8_w = {4'd0, res_cc};
				3'd2: snap_hi8_w = {3'd0, res_aexc};
				3'd3: snap_hi8_w = {7'd0, mul_lo_lsb_q};
				3'd4: snap_hi8_w = res_quot;
				default: ;
			endcase
		end
		snap_ret11_w = (snap_idx[4:2] == 3'd0) ? ret_tos_q : ret_ram_q;
		case (snap_idx)
			6'd3:    snap_hi7_w = {5'd0, res_cc_we, res_quot_we};
			6'd11:   snap_hi7_w = {6'd0, res_mem_valid_q};
			default: snap_hi7_w = 7'd0;
		endcase

		snap_b01_next_w = (snap_sub[1] && (snap_idx[1:0] == 2'd3)) ? {snap_ret11_w[1:0], snap_cur_byte_w[5:0]} : snap_cur_byte_w;
		snap_b2_next_w  = (snap_idx[1:0] == 2'd3) ? snap_ret11_w[9:2] : snap_cur_byte_w;
		snap_b3_next_w  = (snap_idx[1:0] == 2'd3) ? {snap_hi7_w, snap_ret11_w[10]} : snap_hi8_w;

		case (snap_idx[1:0])
			2'd2:    snap_30_33_hi_w = fmod_diff_40_q[14:0];
			2'd3:    snap_30_33_hi_w = {busy_q, fmod_fast_q, cls_a, cls_b, sign_a, sign_b, sticky_q, aux_flag_q, fmod_a76_q, fmod_diff_40_q[16:15]};
			2'd0:    snap_30_33_hi_w = {cls_c, cls_z, cls_w, sign_c, sign_z, sign_w, trig_sign_q, div_ge_q, in_frem_q};
			default: snap_30_33_hi_w = {11'd0, snap_armed_q, bcd_inex_q, quad_q};
		endcase
		snap_ring_top_w = ((snap_idx == 6'd38) && fmod_fast_q)
		                ? {snap_ring4_w[31:26], fmod_rem_q, fmod_q_q, exp_alu18_w[16:0]}
		                : snap_ring4_w;
		case (snap_sub)
			2'd0:    begin snap_24_b8_w = io_ram_q[7:0];   snap_30_b8_w = exp_mlab_rdata[7:0];  snap_34_b8_w = snap_ring_top_w[7:0]; end
			2'd1:    begin snap_24_b8_w = io_ram_q[15:8];  snap_30_b8_w = exp_mlab_rdata[15:8]; snap_34_b8_w = snap_ring_top_w[15:8]; end
			2'd2:    begin snap_24_b8_w = ((snap_idx == 6'd27) && !res_mem_valid_q) ? apu_raddr_b_q : io_ram_q[23:16]; snap_30_b8_w = {snap_30_33_hi_w[6:0], exp_mlab_rdata[16]}; snap_34_b8_w = snap_ring_top_w[23:16]; end
			default: begin snap_24_b8_w = ((snap_idx == 6'd27) && !res_mem_valid_q) ? apu_raddr_a_q : io_ram_q[31:24]; snap_30_b8_w = snap_30_33_hi_w[14:7]; snap_34_b8_w = snap_ring_top_w[31:24]; end
		endcase
		snap_hi_b8_w = (snap_idx >= 6'd34) ? snap_34_b8_w : ((snap_idx >= 6'd30) ? snap_30_b8_w : snap_24_b8_w);
	end
	assign snap_rdata = snap_rdata_q;
`ifdef VERILATOR
	initial snap_rdata_q = 32'd0;
`endif
	always @(posedge clk) begin
		if (snap_freeze && snap_rd_en) begin
			if ((snap_idx < 6'd24) && (snap_sub == 2'd3)) begin
				snap_rdata_q <= {snap_b3_next_w, snap_b2_next_w, snap_rdata_q[31:16]};
			end else if ((snap_idx >= 6'd24) || (snap_sub != 2'd0)) begin
				snap_rdata_q <= {(snap_idx >= 6'd24) ? snap_hi_b8_w : snap_b01_next_w, snap_rdata_q[31:8]};
			end
		end
	end

	// -----------------------------------------------------------------------
	// Immediates & Register-Move Metadata
	// -----------------------------------------------------------------------
	logic        imm_s_w;
	logic  [2:0] imm_c_w;
	logic  [1:0] imm_ov_code;

	logic        mov_s_w;
	logic  [2:0] mov_c_w;

	always_comb begin
		case (imm_ov_code)
			2'd1: begin imm_s_w = 1'b0; imm_c_w = CLS_ZERO; end
			2'd2: begin imm_s_w = 1'b0; imm_c_w = CLS_NORM; end
			2'd3: begin imm_s_w = 1'b0; imm_c_w = CLS_QNAN; end
			default: begin
				imm_s_w      = urom_ctrl.imm_s_base;
				imm_c_w      = urom_ctrl.imm_c_base;
			end
		endcase
	end

	// -----------------------------------------------------------------------
	// Unified Writeback Control & 86-bit Write Bus
	// -----------------------------------------------------------------------
	typedef enum logic [2:0] {
		WBMRAW_RND_FP   = 3'd0,
		WBMRAW_RND_INT  = 3'd1,
		WBMRAW_BCD_FIN  = 3'd2,
		WBMRAW_RES80    = 3'd3,
		WBMRAW_OPERR    = 3'd4,
		WBMRAW_BCD_NAN  = 3'd5,
		WBMRAW_BCD_INF  = 3'd6,
		WBMRAW_BCD_ZERO = 3'd7
	} wb_mem_raw_sel_e;

	logic             wb_a_we, wb_rf_we, wb_exp_a_we, wb_exp_b_we, wb_exp_b_use_a, wb_mem_raw_we;
	wb_mem_raw_sel_e  wb_mem_raw_sel;

	logic             ov_cls_a_we;
	logic       [2:0] ov_cls_a_val;
	logic             ov_exc_snan_rnd, ov_exc_inex2;
	logic             ov_sticky_clr_w;
	logic             ov_rnd_grs_we;
	logic       [2:0] ov_rnd_grs_val;
	logic       [7:0] wb_m8_w;
	logic             wb_rf_we_exec_w, wb_mem_raw_we_exec_w;
	wb_mem_raw_sel_e  wb_mem_raw_sel_exec_w;

	wire         neg_exp_inc_eff_w   = (state_q == APU_EXEC) ? neg_exp_inc_setup_q : neg_exp_inc_w;
	wire        rnd_int_fp_active_w = apu_active_w && (state_q == APU_SETUP || state_q == APU_EXEC) &&
	                                  rnd_idle_w && !fmod_fast_w && !fmod_wb_w &&
	                                  urom_ctrl.ov_is_s26_27;

	always_comb begin
		ov_cls_a_we     = 1'b0; ov_cls_a_val  = CLS_ZERO;
		ov_exc_snan_rnd = 1'b0; ov_exc_inex2  = 1'b0;
		ov_sticky_clr_w = 1'b0;
		ov_rnd_grs_we   = 1'b0; ov_rnd_grs_val = 3'd0;

		if (rnd_int_fp_active_w) begin
			if (cls_a == CLS_SNAN) begin
				ov_exc_snan_rnd = 1'b1; ov_cls_a_we = 1'b1; ov_cls_a_val = CLS_QNAN;
			end else if (cls_a != CLS_NORM || exp_a_ge_63_w) begin
				;
			end else if (exp_a_neg_w) begin
				ov_exc_inex2 = 1'b1; ov_sticky_clr_w = 1'b1;
				ov_cls_a_we = 1'b1; ov_cls_a_val = neg_exp_inc_eff_w ? CLS_NORM : CLS_ZERO;
			end else begin
				ov_rnd_grs_we   = 1'b1;
				ov_rnd_grs_val  = {sh_grs3_q[2:1], (sticky_q || sh_sticky || sh_grs3_q[0])};
				ov_exc_inex2    = (sh_grs3_q[2] || sh_grs3_q[1] || sticky_q || sh_sticky || sh_grs3_q[0]);
				ov_sticky_clr_w = 1'b1;
			end
		end
	end

	always_comb begin
		logic        [3:0]  exp_b_mux4_w;
		logic        [7:0]  lzc8_b_w;
		logic               b_ext_w, b_dbl_w, b_nz_w, b_lsb_w, b_unp_dbl11_w;
		logic        [14:0] b_bias15_w;
		if (snap_freeze)
			exp_b_mux4_w = 4'd14;
		else if (urom_ctrl.exp_b_kneg_ov)
			exp_b_mux4_w = (cmd_k_factor_q <= 7'sd0) ? 4'd11 : 4'd15;
		else if (urom_ctrl.exp_b_pre == 4'd12)
			exp_b_mux4_w = (cmd_k_factor_q <= 7'sd0) ? 4'd11 : 4'd3;
		else
			exp_b_mux4_w = urom_ctrl.exp_b_pre;

		lzc8_b_w      = (exp_b_mux4_w == 4'd4) ? (8'd76 + {1'b0, lzc_q}) : {1'b0, lzc_q};
		b_ext_w       = (exp_b_mux4_w == 4'd5) ? eb_add_ext_w : mem_unp_b_ext_w;
		b_dbl_w       = (exp_b_mux4_w == 4'd5) ? eb_add_dbl_w : mem_unp_b_dbl_w;
		b_nz_w        = (exp_b_mux4_w == 4'd5) ? 1'b1         : mem_unp_b_nz_w;
		b_lsb_w       = (exp_b_mux4_w == 4'd5) ? 1'b1         : mem_unp_b_lsb_w;
		b_unp_dbl11_w = (exp_b_mux4_w == 4'd0) && mem_unp_b_dbl_w && !mem_unp_b_ext_w;
		b_bias15_w    = {1'b0, {4{b_ext_w}}, {3{b_dbl_w}}, {3{b_nz_w}},
		                 (b_unp_dbl11_w ? {1'b0, b_lsb_w, ~b_lsb_w, ~b_lsb_w} : {{3{b_nz_w}}, b_lsb_w})};
		case (exp_b_mux4_w)
			4'd0,
			4'd5:    exp_b_inv18_w = {3'd0, b_bias15_w};
			4'd1:    exp_b_inv18_w = {exp_a[16], exp_a};
			4'd2,
			4'd4:    exp_b_inv18_w = {10'd0, lzc8_b_w};
			4'd3:    exp_b_inv18_w = {exp_b[16], exp_b};
			4'd6:    exp_b_inv18_w = urom_ctrl.s0.exp_imm18;
			4'd7:    exp_b_inv18_w = {11'd0, ph_aux_q[6:0]};
			4'd8:    exp_b_inv18_w = cw_n_q[17:0];
			4'd9:    exp_b_inv18_w = {4'd0, bcd_e_bin_w};
			4'd10:   exp_b_inv18_w = {1'b0, fscale_sc_u17_w};
			4'd11:   exp_b_inv18_w = {{11{cmd_k_factor_q[6]}}, cmd_k_factor_q};
			4'd14:   exp_b_inv18_w = {fmod_diff_40_q[16], fmod_diff_40_q};
			default: exp_b_inv18_w = 18'sd0;
		endcase
	end

	always_comb begin
		wb_a_we          = urom_ctrl.s0.wb_a_we;
		wb_rf_we         = urom_ctrl.s0.wb_rf_we;
		wb_exp_a_we      = urom_ctrl.s0.wb_exp_a_we;
		wb_exp_b_we      = urom_ctrl.s0.wb_exp_b_we;
		wb_exp_b_use_a   = urom_ctrl.s0.wb_exp_b_use_a;
		wb_m_sel         = urom_ctrl.s0.wb_m_sel;
		imm_ov_code      = 2'd0;
		wb_mov_use_p     = urom_ctrl.s0.wb_mov_use_p;
		wb_mul_fin_lsb0  = urom_ctrl.s0.wb_mul_fin_lsb0;
		wb_exp_sel       = urom_ctrl.s0.wb_exp_sel;

		// Pre-decoded wb_mem_raw_we & wb_mem_raw_sel
		wb_mem_raw_we  = 1'b0;
		wb_mem_raw_sel = WBMRAW_RND_FP;
		case (urom_ctrl.wb_mraw_mode)
			3'd1: begin wb_mem_raw_sel = WBMRAW_RES80; wb_mem_raw_we = (cls_a != CLS_NORM); end
			3'd2: begin wb_mem_raw_sel = WBMRAW_RES80; wb_mem_raw_we = !(rnd_need_renorm && (cls_a == CLS_NORM)); end
			3'd3: begin wb_mem_raw_sel = WBMRAW_RES80; wb_mem_raw_we = 1'b1; end
			3'd4: begin wb_mem_raw_sel = WBMRAW_RND_FP; wb_mem_raw_we = (cmd_fmt_q == FMT_EXT); end
			3'd5: begin wb_mem_raw_sel = WBMRAW_RND_FP; wb_mem_raw_we = 1'b1; end
			3'd6: begin wb_mem_raw_sel = WBMRAW_RND_INT; wb_mem_raw_we = rnd_fmt_int_w && !((cls_a == CLS_NORM) && exp_a_in_0_31_w); end
			3'd7: begin
				if (urom_ctrl.is_bcd_fin_s2p) begin
					wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_FIN;
				end else begin
					if (cls_a == CLS_QNAN || cls_a == CLS_SNAN) begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_NAN; end
					else if (cmd_k_factor_q > 7'sd17)            begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_OPERR;   end
					else if (cls_a == CLS_INF)                   begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_INF; end
					else if (cls_a == CLS_ZERO)                  begin wb_mem_raw_we = 1'b1; wb_mem_raw_sel = WBMRAW_BCD_ZERO;end
				end
			end
			default: ;
		endcase

		if (fmod_fast_w) begin
			wb_a_we = 1'b0; wb_rf_we = 1'b0; wb_exp_a_we = 1'b0; wb_exp_b_we = 1'b0;
		end else if (fmod_wb_w) begin
			wb_a_we = 1'b0; wb_rf_we = 1'b0;
		end else case (urom_ctrl.wb_ov_mode)
			3'd1: begin
				if (rnd_fp_active) begin
					if (cls_a == CLS_NORM) begin
						wb_a_we     = 1'b1;
						wb_exp_a_we = 1'b1;
						if (exp_a_lt_rnd_sub_w) begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
						else                    begin wb_m_sel = WBM_SH_HI; end
					end else begin
						wb_rf_we = 1'b0;
					end
				end
			end
			3'd2: begin
				if (cls_a == CLS_NORM) begin
					wb_a_we     = 1'b1;
					wb_exp_a_we = 1'b1;
					if (exp_a_lt_rnd_sub_w) begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
					else                    begin wb_m_sel = WBM_SH_HI; end
				end
			end
			3'd3: begin
				if (rnd_fp_active && rnd_need_renorm && (cls_a == CLS_NORM)) begin
					wb_a_we = 1'b1; wb_m_sel = WBM_SH_HI;
				end
			end
			3'd4: begin
				if (cls_a == CLS_NORM) begin
					if (rnd_need_renorm) begin
						wb_a_we = 1'b1; wb_m_sel = WBM_SH_HI;
					end else begin
						wb_exp_a_we = (rnd_res_cls == CLS_INF) || (rnd_res_cls == CLS_ZERO) || rnd_e_ovfl_w;
						wb_a_we     = 1'b1;
						wb_exp_sel  = WBE_M1;
						case (rnd_res_cls)
							CLS_INF:  begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd2; end
							CLS_ZERO: begin wb_m_sel = WBM_IMM; imm_ov_code = 2'd1; end
							default:  begin wb_m_sel = WBM_SH_HI; end
						endcase
					end
				end
			end
			3'd5: begin
				if (rnd_fmt_int_w && !((cls_a == CLS_NORM) && exp_a_in_0_31_w)) begin
					wb_rf_we = 1'b0; wb_m_sel = WBM_IMM;
				end
			end
			3'd6: begin
				wb_a_we = 1'b1;
				if (cls_a == CLS_SNAN) begin
					wb_exp_a_we = 1'b0; wb_m_sel = WBM_MOV_REG;
				end else if (cls_a != CLS_NORM || exp_a_ge_63_w) begin
					wb_a_we = 1'b0; wb_exp_a_we = 1'b0;
				end else if (exp_a_neg_w) begin
					wb_m_sel = WBM_IMM; imm_ov_code = neg_exp_inc_eff_w ? 2'd2 : 2'd1; wb_exp_a_we = 1'b1;
				end
			end
			3'd7: begin
				if (div_ge_q) begin
					wb_m_sel = WBM_MOV_REG; wb_mov_use_p = 1'b1;
				end
			end
			default: ;
		endcase
	end

	wire        alu_shr1_w      = urom_ctrl.s0.alu_shr1;

	// APU_EXEC Unified 8-bit Write Bus + 18-bit Exp ALU
	(* ramstyle = "M10K" *) reg [7:0] wb_mask_rom_arr [0:1023];
	logic [7:0] wb_mask_rom_q;
	initial begin
		for (int k = 0; k < 1024; k++) begin
			logic        k_shr1, k_rnd, k_mov;
			logic  [2:0] k_mode;
			logic  [3:0] k_ch, k_cidx;
			logic  [7:0] k_m;
			{k_shr1, k_rnd, k_mov, k_mode, k_ch} = k[9:0];
			k_cidx = k_shr1 ? 4'(k_ch - 4'd1) : k_ch;
			k_m    = (k_cidx == 4'd10) ? 8'h3F : 8'hFF;
			case (k_mode)
				3'd0: if (k_cidx == 4'd0) k_m = 8'd0; else if (k_cidx == 4'd1) k_m = 8'hFC;
				3'd1: if (k_cidx <= 4'd1) k_m = 8'd0; else if (k_cidx == 4'd2) k_m = 8'hFC;
				3'd2: if (k_cidx <= 4'd2) k_m = 8'd0; else if (k_cidx == 4'd3) k_m = 8'hE0;
				3'd3: if (k_cidx <= 4'd6) k_m = 8'd0; else if (k_cidx == 4'd7) k_m = 8'hC0;
				default: ;
			endcase
			if (k_rnd) begin
				if (k_mode == 3'd2) begin
					if (k_ch <= 4'd3)      k_m = 8'd0;
					else if (k_ch == 4'd4) k_m = 8'hFE;
				end else begin
					if (k_ch == 4'd0 || k_ch == 4'd1) k_m = 8'd0;
					else if (k_ch == 4'd2)            k_m[5:0] = 6'd0;
				end
			end else if (k_mov) begin
				if (k_ch == 4'd1)                          k_m[7:2] = 6'd0;
				else if ((k_ch >= 4'd2) && (k_ch <= 4'd6)) k_m = 8'd0;
				else if (k_ch == 4'd7)                     k_m[0] = 1'b0;
			end
			wb_mask_rom_arr[k] = k_m;
		end
	end
	logic       wb_mask_next_rnd_w;
	logic [2:0] wb_mask_next_mode_w;
	logic [3:0] wb_mask_next_chunk_w;
	always @(posedge clk) wb_mask_rom_q <= wb_mask_rom_arr[{alu_shr1_w, wb_mask_next_rnd_w, urom_ctrl.wb_sh_mov_ph2, wb_mask_next_mode_w, wb_mask_next_chunk_w}];
	logic  [7:0] wb_alt8_w, sh_wb8_w, alu_wb8_w;
	logic        cmp_pass_we_w, cmp_pass_operr_w;
	always_comb begin
		logic  [7:0] lzc_hi8, bcd_sp8_s, imm8;
		logic  [7:0] wb_raw_exec8;

		case (urom_word.imm12[2:0])
			3'd0:    begin mov_s_w = sign_a; mov_c_w = cls_a; end
			3'd1:    begin mov_s_w = sign_b; mov_c_w = cls_b; end
			3'd2:    begin mov_s_w = sign_c; mov_c_w = cls_c; end
			3'd3:    begin mov_s_w = sign_z; mov_c_w = cls_z; end
			3'd4:    begin mov_s_w = sign_w; mov_c_w = cls_w; end
			default: begin mov_s_w = 1'b0;   mov_c_w = CLS_ZERO; end
		endcase

		imm8 = (chunk_q == 4'd10) ? {2'b00, imm_c10_q} : {8{imm_fill_q}};

		lzc_hi8 = lzc_val8_shared_w;

		case (bcd_sp_sel_q)
			2'd0:    bcd_sp8_s = bcd_dd_step8_w;
			default: begin
				case (chunk_q)
					4'd1:    bcd_sp8_s = {scratch28_q[5:0], 2'b00};
					4'd2:    bcd_sp8_s = scratch28_q[13:6];
					4'd3:    bcd_sp8_s = scratch28_q[21:14];
					4'd4:    bcd_sp8_s = {2'b00, scratch28_q[27:22]};
					default: bcd_sp8_s = 8'd0;
				endcase
			end
		endcase

		case (wb_m_sel_q)
			WBM_IMM:       wb_alt8_w = imm8;
			WBM_LD_M64:    wb_alt8_w = mem_unp_byte8_w;
			WBM_RDATA_A76: wb_alt8_w = rdata_8_w;
			WBM_LZC_HI:    wb_alt8_w = lzc_hi8;
			default:       wb_alt8_w = bcd_sp8_s;
		endcase

		case (alu_wb_mode_q)
			2'd1: begin
				if      (chunk_q == 4'd0)  alu_wb8_w = 8'd0;
				else if (chunk_q == 4'd1)  alu_wb8_w = {alu_sum8[6:2], 3'b000};
				else if (chunk_q == 4'd10) alu_wb8_w = {2'b00, alu_sum8[4:0], alu_prev3_q[2]};
				else                       alu_wb8_w = {alu_sum8[6:0], alu_prev3_q[2]};
			end
			2'd2: alu_wb8_w = alu_sum8;
			2'd3: begin
				if (chunk_q == 4'd11) alu_wb8_w = {2'b00, wb_alu_carry1_q, alu_prev7_q[4:0]};
				else                  alu_wb8_w = {alu_sum8[0], alu_prev7_q};
			end
			default: begin
				if (alu_wb_sel_hi_q) begin
					if      (chunk_q == 4'd0)  alu_wb8_w = 8'd0;
					else if (chunk_q == 4'd1)  alu_wb8_w = {alu_sum8[4:2], ph_aux_q[9:7], 2'b00};
					else if (chunk_q == 4'd10) alu_wb8_w = {2'b00, alu_sum8[2:0], alu_prev3_q};
					else                       alu_wb8_w = {alu_sum8[4:0], alu_prev3_q};
				end else begin
					alu_wb8_w = alu_sum8;
				end
			end
		endcase

		sh_wb8_w = sh_out8;
		begin
			if (urom_ctrl.is_pack_sd1) begin
				logic [7:0] sd_base8_w;
				sd_base8_w = orig_sign_a_q ? 8'd0 : (aux_flag_q ? 8'hFF : sh_out8);
				if (chunk_q == 4'd10)
					sh_wb8_w = {2'b00, sign_a, (cmd_fmt_q == FMT_SINGLE) ? exp_a[7:3] : exp_a[10:6]};
				else if (chunk_q == 4'd9)
					sh_wb8_w = (cmd_fmt_q == FMT_SINGLE)
					         ? {exp_a[2:0], (orig_sign_b_q ? 1'b1 : sd_base8_w[4]), sd_base8_w[3:0]}
					         : {exp_a[5:0], (orig_sign_b_q ? 1'b1 : sd_base8_w[1]), sd_base8_w[0]};
				else
					sh_wb8_w = sd_base8_w;
			end else if (chunk_q == 4'd1) begin
				if (wb_sh_c1_b3_en_q)         sh_wb8_w[3]   = b_hi2_q[1];
				if (wb_sh_c1_b2_en_q)         sh_wb8_w[2]   = wb_sh_c1_b2_val_q;
				if (urom_ctrl.wb_sh_pow10_lo) sh_wb8_w[7:2] = pow10_lo_w[5:0];
			end else if (chunk_q == 4'd2) begin
				if (urom_ctrl.wb_sh_pow10_lo) sh_wb8_w[5:0] = pow10_lo_w[11:6];
			end else if ((chunk_q >= 4'd3) && (chunk_q <= 4'd6)) begin
			end else if (chunk_q == 4'd7) begin
			end else if (chunk_q == 4'd9) begin
				if (urom_ctrl.is_rnd_carry_fix) sh_wb8_w[3:1] = {w_hi2_q[1], 1'b0, 1'b1};
				if (wb_sh_keep_hi8_q)     sh_wb8_w[7:6] = c_hi8_q[1:0];
			end else if (chunk_q == 4'd10) begin
				if (wb_sh_keep_hi8_q)
					sh_wb8_w[5:0] = c_hi8_q[7:2];
				else if (wb_sh_msb_ov_en_q)
					sh_wb8_w[5] = wb_sh_msb_ov_use_q10_q ? q10_tmp_q : wb_sh_msb_ov_static_q;
			end
			if (!wb_sh_keep_hi8_q && wb_sh_or_q_q)
				sh_wb8_w = sh_wb8_w | reg_q8_raw;
		end

		case (wb_m_sel_q)
			WBM_ALU_WB: wb_raw_exec8 = alu_wb8_w;
			WBM_SH_HI:  wb_raw_exec8 = sh_wb8_w;
			default:    wb_raw_exec8 = wb_alt8_w;
		endcase

		begin
			logic wb_is_c10_w;
			wb_is_c10_w = alu_shr1_w ? (chunk_q == 4'd11) : (chunk_q == 4'd10);
			wb_m8_w = (wb_raw_exec8 & wb_mask_rom_q) | (wb_is_c10_w ? {3'b000, wb_m_set_qnan_q, 4'd0} : 8'd0);
		end

		// Dynamic APU_EXEC write enable gates (evaluated at EPH_CMP chunk 3, latched for EPH_MAIN)
		if (wb_cov3_q) begin
			cmp_pass_we_w = !align_a_gt_b_w;
		end else if (wb_cov14_q) begin
			if (!bcd_pr_kpos_w)
				cmp_pass_we_w = bcd_pr_p17_w
				              ? (w_b2_b1_q[1] || alu_ge || !w_hi57_nz_w)
				              : (alu_ge || bcd_pr_le1_w);
			else
				cmp_pass_we_w = !alu_ge;
		end else begin
			cmp_pass_we_w = wb_rf_we_base_q;
		end
		cmp_pass_operr_w = (wb_cov14_q && !bcd_pr_kpos_w && bcd_pr_p17_w && (w_b2_b1_q[1] || alu_ge)) ||
		                   ex_bcd_operr_q;

		cmp_wb_needed_w = cmp_pass_we_w || wb_a_we_q || cmp_pass_operr_w;
		wb_rf_we_exec_w = (wb_cov3_q || wb_cov14_q) ? wb_rf_we_lat_q : wb_rf_we_base_q;

		if (((wb_cov14_q && (exec_phase_q == EPH_MAIN)) ? wb_operr_lat_q : cmp_pass_operr_w)) begin
			wb_mem_raw_we_exec_w  = 1'b1;
			wb_mem_raw_sel_exec_w = WBMRAW_OPERR;
		end else begin
			wb_mem_raw_we_exec_w  = wb_mem_raw_we_q;
			wb_mem_raw_sel_exec_w = wb_mem_raw_sel_e'(wb_mem_raw_sel_q);
		end

		// Unified 18-bit Signed Exponent & CW Adder/Subtractor (pre-decoded flat selects, direct ctrl_rom imm18)
		begin
			logic        [3:0]  exp_a_flat_w;
			logic        [2:0]  exp_sub_eff_w;
			logic        [14:0] exp_a_e15_w;
			exp_a_flat_w  = snap_freeze ? 4'd1 : (((urom_ctrl.s0.exp_a_flat == 4'd9) && (cmd_k_factor_q > 7'sd0)) ? 4'd4 : urom_ctrl.s0.exp_a_flat);
			exp_sub_eff_w = {urom_ctrl.exp_sub_msb, urom_ctrl.s0.exp_sub_mode};

			exp_a_e15_w = (exp_a_flat_w == 4'd2) ? mem_unpack_eraw : rdata_src80_w[78:64];
			case (exp_a_flat_w)
				4'd0:    exp_alu_a18 = {exp_a[16], exp_a};
				4'd1:    exp_alu_a18 = {exp_b[16], exp_b};
				4'd2,
				4'd3:    exp_alu_a18 = {3'd0, exp_a_e15_w};
				4'd4:    exp_alu_a18 = cw_n_q[17:0];
				4'd5:    exp_alu_a18 = urom_ctrl.s0.exp_imm18;
				4'd6:    exp_alu_a18 = {rnd_min_exp[16], rnd_min_exp};
				4'd7:    exp_alu_a18 = {{14{!bcd_tz_nib_q[4]}}, bcd_tz_nib_q[3:0]};
				4'd9:    exp_alu_a18 = {13'd0, pow10_idx_q};
				4'd8,
				4'd10:   exp_alu_a18 = {{2{(exp_a_flat_w == 4'd8) && scratch28_q[15]}}, scratch28_q[15:0]};
				4'd11:   exp_alu_a18 = {exp_mlab_rdata[16], exp_mlab_rdata};
				default: exp_alu_a18 = 18'sd0;
			endcase

			if (snap_freeze)
				exp_alu_sub = 1'b0;
			else case (exp_sub_eff_w)
				3'd1:    exp_alu_sub = 1'b1;
				3'd2:    exp_alu_sub = cmd_mem_hi32_q[30];
				3'd3:    exp_alu_sub = exp_a_neg_w;
				3'd4:    exp_alu_sub = exp_b[16];
				3'd5:    exp_alu_sub = cw_n_q[23];
				3'd6:    exp_alu_sub = sign_a;
				3'd7:    exp_alu_sub = sign_b;
				default: exp_alu_sub = 1'b0;
			endcase

			exp_alu_b18 = exp_alu_sub ? ~exp_b_inv18_keep_w : exp_b_inv18_keep_w;
		end
		exp_alu_cin = !snap_freeze && (exp_alu_sub || (urom_ctrl.exp_b_kneg_ov ? (cmd_k_factor_q > 7'sd0) : ((urom_ctrl.exp_cin_sticky && sticky_q) || ((state_q == APU_EXEC) && cw_n_op4_q && cmp_m_gt_w))));

		wb_exp = exp_alu18_w[16:0];

	end

	wire lzc_we_w = exec_step_w && !fmod_fast_q && urom_ctrl.s0.lzc_we;

	// -----------------------------------------------------------------------
	// Dedicated Next-State Helpers for cw_n_q, quad_q, bcd_exp_q, exp_mlab
	// -----------------------------------------------------------------------
	logic               cw_n_we, quad_we, bcd_exp_we;
	logic signed [23:0] cw_n_next_w;
	logic         [1:0] quad_next_w;
	logic signed [16:0] bcd_exp_next_w;

	always_comb begin
		logic        [2:0]  cw_n_sel;
		cw_n_we = 1'b0; cw_n_sel = 3'd0;
		quad_we = 1'b0; quad_next_w = quad_q;
		bcd_exp_we = 1'b0; bcd_exp_next_w = 17'sd0;

		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				cw_n_we = 1'b1; cw_n_sel = 3'd1;
			end else if (snap_we && (snap_idx == 6'd33)) begin
				quad_we = 1'b1; quad_next_w = snap_wdata[18:17];
			end
		end else if (substep_advance_w && (rnd_idle_w || urom_ctrl.is_fast_exp_step) && !fmod_fast_q) begin
			if (urom_ctrl.is_bcd_fin_step) begin
				case (urom_word.imm12[2:0])
					3'd0: cw_n_we = 1'b1;
					3'd1: if (!exp_alu24_w[23]) begin cw_n_we = 1'b1; cw_n_sel = 3'd5; end
					default: if (!exp_alu24_w[23]) cw_n_we = 1'b1;
				endcase
			end
			case (urom_ctrl.s0.cw_n_op)
				3'd1: begin
					cw_n_we = 1'b1;
					if (urom_word.imm12[1:0] != 2'd0 || cls_a == CLS_ZERO || exp_a_lt_m1_w) cw_n_sel = 3'd2;
					else if (exp_a_eq_m1_w) cw_n_sel = manta_nz_lo75_w ? 3'd3 : 3'd2;
					else                    cw_n_sel = 3'd4;
				end
				3'd2: cw_n_we = 1'b1;
				3'd3: if (sign_a) cw_n_we = 1'b1;
				3'd4: cw_n_we = 1'b1;
				3'd5: begin
					if (urom_ctrl.is_bcd_pack_init) begin
						if (!bcd_pack_spec_w) cw_n_we = 1'b1;
					end else begin
						cw_n_we = 1'b1;
					end
				end
				3'd6: if (cmd_k_factor_q > 7'sd0) begin
					if ((urom_ctrl.is_step0 && (exp_a_neg_w || exp_a_ge_57_w)) ||
					    (!urom_ctrl.is_step0 && !urom_ctrl.is_step2 && !alu_ge) || (urom_ctrl.is_step2 && alu_ge))
						cw_n_we = 1'b1;
				end
				3'd7: begin
					if (!bcd_pr_kpos_w) begin
						if (bcd_pr_p17_w && !bcd_pr_ov_w && !w_hi57_nz_eff_w) begin
							cw_n_we = 1'b1; cw_n_sel = 3'd2;
						end else if (!bcd_pr_p17_w) begin
							if (alu_ge)            cw_n_we = 1'b1;
							else if (bcd_pr_le1_w) begin cw_n_we = 1'b1; cw_n_sel = 3'd6; end
						end
					end else if (alu_ge) cw_n_we = 1'b1;
				end
				default: ;
			endcase

			case (urom_ctrl.s0.quad_op)
				2'd1: begin
					if (urom_word.imm12[1:0] != 2'd0 || cls_a == CLS_ZERO || exp_a_lt_m1_w) begin
						quad_we = 1'b1; quad_next_w = 2'b00;
					end else if (exp_a_eq_m1_w) begin
						quad_we = 1'b1; quad_next_w = manta_nz_lo75_w ? (sign_a ? 2'b11 : 2'b01) : 2'b00;
					end
				end
				2'd2: begin quad_we = 1'b1; quad_next_w = sign_a ? exp_alu18_w[1:0] : cw_n_q[1:0]; end
				2'd3: begin quad_we = 1'b1; quad_next_w = reg_p8[2] ? (reg_p8[4:3] + 2'd1) : reg_p8[4:3]; end
				default: ;
			endcase

			case (urom_ctrl.s0.bcd_exp_op)
				3'd1: if (!bcd_unp_spec_w) begin bcd_exp_we = 1'b1; bcd_exp_next_w = exp_alu24_w[16:0]; end
				3'd2: if (!res_mem_valid_q) begin
					bcd_exp_we = 1'b1; bcd_exp_next_w = exp_alu24_w[16:0];
				end
				3'd3: if (cmd_k_factor_q > 7'sd0) begin
					if (exp_a_neg_w)        begin bcd_exp_we = 1'b1; bcd_exp_next_w = 17'sd1; end
					else if (exp_a_ge_57_w) begin bcd_exp_we = 1'b1; bcd_exp_next_w = -17'sd1; end
				end
				3'd4: if ((cmd_k_factor_q > 7'sd0) && !alu_ge) begin bcd_exp_we = 1'b1; bcd_exp_next_w = 17'sd1; end
				3'd5: if ((cmd_k_factor_q > 7'sd0) &&  alu_ge) begin bcd_exp_we = 1'b1; bcd_exp_next_w = -17'sd1; end
				3'd6: if ((cls_a == CLS_NORM) && (cls_b == CLS_NORM)) begin
					bcd_exp_we = 1'b1; bcd_exp_next_w = {1'b0, scratch28_q[15:0]};
				end
				default: ;
			endcase
		end

		case (cw_n_sel)
			3'd1:    cw_n_next_w = snap_ring0_next_w[23:0];
			3'd2:    cw_n_next_w = 24'sd0;
			3'd3:    cw_n_next_w = {{23{sign_a}}, 1'b1};
			3'd4:    cw_n_next_w = {sh_out8[5:0], scratch28_q[13:0], sh_c2_top4_q};
			3'd5:    cw_n_next_w = 24'd4999;
			3'd6:    cw_n_next_w = {{17{cmd_k_factor_q[6]}}, cmd_k_factor_q};
			default: cw_n_next_w = cw_add_res;
		endcase
	end

	logic [12:0] ph_aux_next_w;
	logic        ph_aux_we, mul_lo_lsb_we, mul_lo_lsb_next_w;
	always_comb begin
		ph_aux_we         = 1'b0;
		ph_aux_next_w     = ph_aux_q;
		mul_lo_lsb_we     = 1'b0;
		mul_lo_lsb_next_w = mul_lo_lsb_q;

		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				ph_aux_we = 1'b1; ph_aux_next_w = snap_ring1_next_w[12:0];
			end else if (snap_we && (snap_sub == 2'd0) && (snap_idx == 6'd5)) begin
				mul_lo_lsb_we = 1'b1; mul_lo_lsb_next_w = snap_wdata[24];
			end
		end else begin
			if (substep_advance_w && rnd_idle_w && !fmod_fast_q) begin
				case (urom_ctrl.s0.mul_lo_op)
					3'd1: begin ph_aux_we = 1'b1; ph_aux_next_w = 13'd0; end
					3'd2: begin mul_lo_lsb_we = 1'b1; mul_lo_lsb_next_w = mul_zskip_w ? 1'b0 : alu_b10_q; end
					3'd4: begin
						ph_aux_we          = 1'b1;
						ph_aux_next_w[9:8] = ph_zone_w;
						ph_aux_next_w[7:0] = ph_oob_w ? 8'd0 : {ph_neg_w, ph_rem_w};
					end
					3'd6: begin ph_aux_we = 1'b1; ph_aux_next_w = {scratch28_q[0], scratch28_q[11:0]}; end
					3'd7: begin
						if (urom_ctrl.is_step0) begin
							ph_aux_we = 1'b1; ph_aux_next_w[9:7] = w72_q ? wb_41_39_q : q_41_39_q;
						end else if (!urom_ctrl.is_step2 && (lzc_q < 7'd76)) begin
							ph_aux_we = 1'b1; ph_aux_next_w[6:0] = lzc_q;
						end
					end
					default: ;
				endcase
			end
		end
	end

`ifdef VERILATOR
	initial begin
		cw_n_q       = 24'sd0;
		quad_q       = 2'd0;
		ph_aux_q     = 13'd0;
		mul_lo_lsb_q = 1'b0;
	end
`endif
	always @(posedge clk) begin
		if (cw_n_we)       cw_n_q       <= cw_n_next_w;
		if (quad_we)       quad_q       <= quad_next_w;
		if (ph_aux_we)     ph_aux_q     <= ph_aux_next_w;
		if (mul_lo_lsb_we) mul_lo_lsb_q <= mul_lo_lsb_next_w;
	end

	// -----------------------------------------------------------------------
	// MLAB / M10K Synchronous Writes (reg_p_mlab, reg_q_mlab, exp_mlab, mem_ram)
	// -----------------------------------------------------------------------
	logic        exp_mlab_we;
	logic  [2:0] exp_mlab_waddr;
	logic [16:0] exp_mlab_wdata;
	always_comb begin
		logic [3:0] exp_mlab_sel;
		exp_mlab_we    = 1'b0;
		exp_mlab_waddr = 3'd2;
		exp_mlab_sel   = 4'd0;
		if (!reset && !abort) begin
			if (snap_freeze) begin
				if (snap_we && (snap_idx >= 6'd30) && (snap_idx <= 6'd33)) begin
					exp_mlab_we  = 1'b1;
					exp_mlab_sel = 4'd2;
					case (snap_idx[1:0])
						2'd2:    exp_mlab_waddr = 3'd2;
						2'd3:    exp_mlab_waddr = 3'd3;
						2'd0:    exp_mlab_waddr = 3'd4;
						default: exp_mlab_waddr = 3'd6;
					endcase
				end
			end else if (!fmod_fast_q && substep_advance_w) begin
				if (bcd_exp_we) begin
					exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd6; exp_mlab_sel = 4'd3;
				end else begin
					case (urom_ctrl.s0.exp_mlab_act)
						4'd1: begin exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd2; exp_mlab_sel = 4'd4; end
						4'd2: begin exp_mlab_we = 1'b1; exp_mlab_waddr = {1'b0, urom_word.imm12[1:0]}; end
						4'd3: begin exp_mlab_we = 1'b1; exp_mlab_waddr = urom_word.imm12[6:4]; exp_mlab_sel = 4'd5; end
						4'd4: begin
							exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd3;
							if (lzc_q < 7'd76) exp_mlab_sel = 4'd5;
						end
						4'd5: if ((quad_q == 2'd1) || (quad_q == 2'd3)) begin
							exp_mlab_we = 1'b1; exp_mlab_waddr = 3'd3; exp_mlab_sel = 4'd6;
						end
						default: ;
					endcase
				end
			end
		end
		case (exp_mlab_sel)
			4'd2:    exp_mlab_wdata = snap_wdata[16:0];
			4'd3:    exp_mlab_wdata = bcd_exp_next_w;
			4'd4:    exp_mlab_wdata = {2'd0, ld_e15_w};
			4'd5:    exp_mlab_wdata = wb_exp;
			4'd6:    exp_mlab_wdata = exp_a;
			default: exp_mlab_wdata = 17'd0;
		endcase
	end

	always @(posedge clk) begin
		if (exp_mlab_we) exp_mlab[exp_mlab_waddr] <= exp_mlab_wdata;
	end

`ifdef VERILATOR
	initial begin
		clk40_tog_q = 1'b0; clk80_tog_q = 1'b0;
		fmod_diff_q = 17'sd0; fmod_diff_40_q = 17'sd0; fmod_done_q = 1'b0; fmod_rem_q = 1'b0; fmod_q_q = 8'd0;
		fmod_ld_go_40_q = 1'b0; fmod_diff_ld_40_q = 1'b0; fmod_a76_ld_40_q = 1'b0;
		fmod_a76_val_40_q = 1'b0; fmod_q_ld_40_q = 1'b0;
		fmod_ld_a8_40_q = 8'd0; fmod_diff_val_40_q = 17'sd0;
	end
`endif
	always @(posedge clk) begin
		clk40_tog_q <= ~clk40_tog_q;
		fmod_diff_40_q <= reset ? 17'sd0 : (fmod_diff_ld_40_q ? fmod_diff_val_40_q : fmod_diff_q);
		if (!reset && !abort && snap_freeze && snap_we && ((snap_idx == 6'd30) || (snap_idx == 6'd31))) begin
			fmod_diff_ld_40_q  <= 1'b1;
			fmod_diff_val_40_q <= (snap_idx == 6'd30) ? {2'b00, snap_wdata[31:17]} : {snap_wdata[18:17], fmod_diff_val_40_q[14:0]};
		end else if (!reset && !abort && !snap_freeze && !fmod_fast_q && substep_advance_w && !bcd_exp_we &&
		             (urom_ctrl.s0.exp_mlab_act == 4'd6) &&
		             (cls_a == CLS_NORM) && (cls_b == CLS_NORM)) begin
			fmod_diff_ld_40_q  <= 1'b1;
			fmod_diff_val_40_q <= exp_alu18_w[16:0];
		end else begin
			fmod_diff_ld_40_q  <= 1'b0;
		end
		fmod_a76_ld_40_q  <= (exec_step_w && urom_ctrl.is_fmod_s0 && (chunk_q == 4'd0)) || (!abort && snap_freeze && snap_we && (snap_idx == 6'd31));
		fmod_a76_val_40_q <= (!abort && snap_freeze && snap_we && (snap_idx == 6'd31)) ? snap_wdata[19] : 1'b0;
		fmod_q_ld_40_q    <= (!abort && snap_freeze && snap_we && (snap_idx == 6'd38)) ||
		                     (!reset && !abort && !snap_freeze && !fmod_fast_q && substep_advance_w && !bcd_exp_we &&
		                      (urom_ctrl.s0.exp_mlab_act == 4'd6) && (cls_a == CLS_NORM) && (cls_b == CLS_NORM));
	end

	always @(posedge clk_80) begin
		clk80_tog_q <= clk40_tog_q;
		if (reset || abort) begin
			fmod_done_q <= 1'b0;
			fmod_a76_q  <= 1'b0;
		end else if (fmod_run_80_w) begin
			fmod_a76_q  <= fmod_r1_sub_w[63];
			fmod_a_q    <= {fmod_r1_sub_w[62:0], 1'b0};
			fmod_q_q    <= {fmod_q_q[6:0], fmod_ge1_w};
			fmod_rem_q  <= (fmod_diff_q == 17'sd0) ? 1'b0 : fmod_r1_sub_w[63];
			if (fmod_diff_q == 17'sd0)
				fmod_done_q <= 1'b1;
			else
				fmod_diff_q <= fmod_diff_q - 17'sd1;
		end else if (clk40_ph1_w) begin
			if (fmod_ld_go_40_q) begin
				fmod_a_q <= {fmod_ld_a8_40_q, fmod_a_q[63:8]};
			end
			if (fmod_a76_ld_40_q)
				fmod_a76_q <= fmod_a76_val_40_q;
			if (fmod_diff_ld_40_q) begin
				fmod_diff_q <= fmod_diff_val_40_q;
				fmod_done_q <= 1'b0;
			end
			if (fmod_q_ld_40_q) begin
				fmod_q_q   <= q_acc_q;
				fmod_rem_q <= rem_hi_q;
			end
		end
	end

	// Unified 8-bit MLAB write mux (Normal WB, FMOD WB, or FRESTORE per-byte)
	wire [3:0]  snap_rd_cidx_w = snap_base4_w + {2'b00, (snap_sub - 2'd1)};
	wire [3:0]  fmod_wb_cidx_w = snap_freeze ? snap_rd_cidx_w : chunk_q;
	wire [63:0] fmod_rd_a64_w  = !snap_freeze ? {fmod_a76_q, fmod_a_q[63:1]} : fmod_a_q;
	always_comb begin
		case (fmod_wb_cidx_w)
			4'd2:    fmod_wb8_w = {fmod_rd_a64_w[1:0], 6'd0};
			4'd3:    fmod_wb8_w = fmod_rd_a64_w[9:2];
			4'd4:    fmod_wb8_w = fmod_rd_a64_w[17:10];
			4'd5:    fmod_wb8_w = fmod_rd_a64_w[25:18];
			4'd6:    fmod_wb8_w = fmod_rd_a64_w[33:26];
			4'd7:    fmod_wb8_w = fmod_rd_a64_w[41:34];
			4'd8:    fmod_wb8_w = fmod_rd_a64_w[49:42];
			4'd9:    fmod_wb8_w = fmod_rd_a64_w[57:50];
			4'd10:   fmod_wb8_w = {2'b00, fmod_rd_a64_w[63:58]};
			default: fmod_wb8_w = 8'd0;
		endcase
	end

	wire        rf_we_norm_w    = exec_step_w && !fmod_fast_q && (exec_phase_q == EPH_MAIN) &&
	                              !write_t_w && !((chunk_q >= 4'd11) && !alu_shr1_w) && !(alu_shr1_w && (chunk_q == 4'd1)) &&
	                              (fmod_wb_w || wb_rf_we_exec_w || wb_a_we_q);
	wire  [2:0] rf_waddr_eff_w  = (fmod_wb_w || wb_a_we_q) ? 3'd0 : wb_rf_waddr_q;
	wire        snap_mlab_we_w  = snap_freeze && snap_we && (snap_idx <= 6'd23) && !((snap_idx[1:0] == 2'd3) && (snap_sub == 2'd2));

	wire        mlab_we_norm_w  = !abort && !snap_freeze && rf_we_norm_w;
	wire        mlab_we_w       = mlab_we_norm_w || (!abort && snap_mlab_we_w);
	wire  [2:0] mlab_waddr_w    = snap_freeze ? snap_idx[4:2] : rf_waddr_eff_w;
	wire  [3:0] mlab_wchunk_w   = snap_freeze ? snap_byte_cidx_w : (alu_shr1_w ? chunk_m1_w : chunk_q);
	logic [7:0] snap_wd8_w;
	always_comb begin
		case (snap_sub)
			2'd0:    snap_wd8_w = snap_wdata[7:0];
			2'd1:    snap_wd8_w = (snap_idx[1:0] == 2'd3) ? {2'b00, snap_wdata[13:8]} : snap_wdata[15:8];
			default: snap_wd8_w = snap_wdata[23:16];
		endcase
	end
	(* keep = 1 *) wire  [7:0] mlab_norm_wd_w  = fmod_wb_w ? fmod_wb8_w : wb_m8_w;
	wire  [7:0] mlab_wdata_w    = snap_freeze ? snap_wd8_w : mlab_norm_wd_w;

`ifdef VERILATOR
	initial begin
		cmd_mem_hi32_q = 32'd0; io_ram_q = 32'd0; mem_w2_hi6_q = 6'd0;
		cmd_w1_nz_q = 1'b0; cmd_w2_nz_q = 1'b0; cmd_w1_lo31_nz_q = 1'b0; cmd_w1_b30_q = 1'b0;
		for (int i = 0; i < 8; i++) io_ram[i] = 32'd0;
		r75_q = 8'd0;
		reg_nz86_q = 8'd0;
		a74_q = 1'b0; a0_q = 1'b0; a_nz84_q = 1'b0; a_nz83_q = 1'b0; a_nz_lo80_q = 1'b0;
		b0_q = 1'b0; mul_b_chk_q = 4'd1; mul_b_bit_q = 3'd3; b_hi2_q = 2'd0;
		w_hi2_q = 2'd0; w72_q = 1'b0; w63_q = 1'b0; w_b2_b1_q = 2'd0;
		w_hi57_nz_c1_q = 1'b0; w_nz_mid29_q = 1'b0; w_nz_lo11_q = 1'b0;
		w_nz_hi24_q = 1'b0; w10_q = 1'b0; w_top4_q = 4'd0;
		c_nib16_q = 4'd0; c_hi8_q = 8'd0; z_hi19_q = 19'd0;
		sgl_nz_c0_q = 1'b0; sgl_nz_c1_q = 1'b0; sgl_lgrs_c2_q = 4'd0; dbl_lgrs_c1_q = 3'd0;
		ext_g_q = 1'b0; ext_rs_c0_q = 3'd0;
	end
`endif

	// Pre-factored res_mem_raw_q[63:0]: 8 byte writes across chunk_q = 3..10
	wire        res_wr_exec_w    = exec_step_w && !fmod_fast_q && wb_mem_raw_we_exec_w;
	wire        res_clr_exec_w   =
		(wb_mem_raw_sel_exec_w == WBMRAW_RND_INT) || (wb_mem_raw_sel_exec_w == WBMRAW_BCD_INF) ||
		(wb_mem_raw_sel_exec_w == WBMRAW_BCD_ZERO) || ((wb_mem_raw_sel_exec_w != WBMRAW_OPERR) &&
		(wb_mem_raw_sel_exec_w != WBMRAW_BCD_FIN) && (wb_mem_raw_sel_exec_w != WBMRAW_RND_FP) && rnd_m_res_zero_w);
	wire        res_operr_exec_w = (wb_mem_raw_sel_exec_w == WBMRAW_OPERR);
	wire        res_ovfl_exec_w  = !res_operr_exec_w && !res_clr_exec_w &&
		(wb_mem_raw_sel_exec_w != WBMRAW_BCD_FIN) && (wb_mem_raw_sel_exec_w != WBMRAW_RND_FP) && rnd_e_ovfl_w && !rnd_use_ext64_w;
	wire        res_ov_active_w  = res_operr_exec_w || res_ovfl_exec_w;
	wire        res_main_wr_w    = res_wr_exec_w && (exec_phase_q == EPH_MAIN);
	wire        res_snap_wr_w    = !abort && snap_freeze && snap_we;

	logic [7:0] res_w8_w;
	always_comb begin
		logic       is_bcd_fin_w, is_ext64_w, use_sgl_m_w, use_dbl_m_w;
		logic [7:0] fmt_mask8_w, norm_d8_w;
		is_bcd_fin_w = (wb_mem_raw_sel_exec_w == WBMRAW_BCD_FIN);
		is_ext64_w   = !is_bcd_fin_w && (rnd_use_ext64_w || (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP));
		use_sgl_m_w  = !is_ext64_w && !is_bcd_fin_w && !res_operr_exec_w && !(rnd_sgl_exp_ext && res_ovfl_exec_w) && !rnd_bcd_active && (rnd_eff_prec == PREC_SGL);
		use_dbl_m_w  = !is_ext64_w && !is_bcd_fin_w && !res_operr_exec_w && !rnd_sgl_exp_ext && !rnd_bcd_active && (rnd_eff_prec == PREC_DBL);
		if (res_clr_exec_w)
			fmt_mask8_w = 8'd0;
		else if (use_sgl_m_w && (chunk_q <= 4'd7))
			fmt_mask8_w = 8'd0;
		else if (use_dbl_m_w && (chunk_q == 4'd3))
			fmt_mask8_w = 8'd0;
		else if (use_dbl_m_w && (chunk_q == 4'd4))
			fmt_mask8_w = 8'hF8;
		else
			fmt_mask8_w = 8'hFF;

		if (res_ov_active_w) begin
			norm_d8_w = 8'hFF;
		end else if (is_ext64_w) begin
			if (chunk_q == 4'd10) begin
				norm_d8_w = {
					(wb_mem_raw_sel_exec_w == WBMRAW_BCD_NAN ? 1'b0 : reg_p8_raw[5]),
					((wb_mem_raw_sel_exec_w == WBMRAW_BCD_NAN || rnd_qnan_msb_or_w) ? 1'b1 : reg_p8_raw[4]),
					reg_p8_raw[3:0], pipe_p8_q[7:6]
				};
			end else begin
				norm_d8_w = {reg_p8_raw[5:0], pipe_p8_q[7:6]};
			end
		end else if (is_bcd_fin_w) begin
			norm_d8_w = {pipe_q8_q[1:0], pipe_q2_q[7:2]};
		end else begin
			norm_d8_w = {pipe_p8_q[1:0], pipe_p2_q[7:2]};
		end
		res_w8_w = norm_d8_w & fmt_mask8_w;
	end

	wire [2:0] mem_lo_raddr_w = ((ld_m64_mode_q == 2'd3) && ((cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG) || (cmd_fmt_q == FMT_SINGLE) || ((cmd_fmt_q == FMT_DOUBLE) && ((state_q != APU_SETUP) && (chunk_q >= 4'd5)))))
	                          ? 3'd5
	                          : {2'd0, ((state_q == APU_SETUP) ? (cmd_fmt_q != FMT_DOUBLE) : ((cmd_fmt_q != FMT_DOUBLE) && (chunk_q <= 4'd4)))};

	logic  [2:0] io_raddr_w, io_waddr_w;
	logic  [3:0] io_be4_w;
	logic        io_we_w;
	logic [31:0] io_wdata_w;
	always_comb begin
		logic [7:0]  io_byte_w, res_hi_byte_w, ovf_byte_w, int_hi_byte_w, hdr_byte_w;
		logic        io_use_byte_w;
		logic        raw_s, hdr_s_w;
		logic [14:0] raw_e15, hdr_e15_w;
		logic [31:0] ext_wdata_w;
		logic        int_is_nan_w, int_neg_hit_w, int_fmt_en_w, int_neg_last_w;
		logic [1:0]  ovf_c_w;
		logic        is_res80_w, hdr_hi_w, hdr_lo_w;

		raw_s    = (wb_mem_raw_sel_exec_w == WBMRAW_OPERR) ? 1'b0
		         : ((wb_mem_raw_sel_exec_w == WBMRAW_RES80) ? rnd_res_sign : sign_a);
		raw_e15  = (wb_mem_raw_sel_exec_w == WBMRAW_BCD_ZERO) ? 15'd0
		         : ((wb_mem_raw_sel_exec_w == WBMRAW_RES80) ? rnd_res_exp15 : 15'h7FFF);

		ovf_c_w = step2_rnd_int_q ? (chunk_q[1:0] + 2'd1) : chunk_q[1:0];
		int_fmt_en_w = (ovf_c_w == 2'd3) || ((ovf_c_w == 2'd0) && (cmd_fmt_q != FMT_BYTE)) || (cmd_fmt_q == FMT_LONG);
		ovf_byte_w   = int_fmt_en_w ? {((ovf_c_w == 2'd3) ? sign_a : !sign_a), {7{!sign_a}}} : 8'd0;

		int_is_nan_w   = a_is_nan_w;
		int_neg_hit_w  = exp_a_neg_w && (cls_a != CLS_ZERO) && neg_exp_inc_setup_q;
		int_neg_last_w = (chunk_q[1:0] == ((cmd_fmt_q == FMT_BYTE) ? 2'd3 : ((cmd_fmt_q == FMT_WORD) ? 2'd0 : 2'd2)));
		if (int_is_nan_w) begin
			int_hi_byte_w = int_fmt_en_w
			              ? {((chunk_q[1:0] == 2'd3) ? {r75_q[0], 1'b1, pipe_p8_q[3:0]} : pipe_p8_q[5:0]), reg_p8_raw[7:6]}
			              : 8'd0;
		end else if (rnd_int_operr_w) begin
			int_hi_byte_w = ovf_byte_w;
		end else if (int_neg_hit_w && int_fmt_en_w) begin
			int_hi_byte_w = {{7{sign_a}}, int_neg_last_w ? 1'b1 : sign_a};
		end else begin
			int_hi_byte_w = 8'd0;
		end

		is_res80_w = (wb_mem_raw_sel_exec_w == WBMRAW_RES80);
		hdr_s_w    = (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP) ? sign_c : raw_s;
		hdr_e15_w  = (wb_mem_raw_sel_exec_w == WBMRAW_RND_FP) ? exp_mlab_rdata[14:0] : raw_e15;
		hdr_hi_w   = is_res80_w ? (chunk_q[1:0] == 2'd1) : (chunk_q[1:0] == 2'd3);
		hdr_lo_w   = is_res80_w ? (chunk_q[1:0] == 2'd2) : (chunk_q[1:0] == 2'd0);
		hdr_byte_w = hdr_hi_w ? {hdr_s_w, hdr_e15_w[14:8]} : (hdr_lo_w ? hdr_e15_w[7:0] : 8'd0);

		res_hi_byte_w = 8'd0;
		case (wb_mem_raw_sel_exec_w)
			WBMRAW_RND_FP:  res_hi_byte_w = hdr_byte_w;
			WBMRAW_RND_INT: res_hi_byte_w = int_hi_byte_w;
			WBMRAW_BCD_FIN: begin
				case (chunk_q[1:0])
					2'd3:    res_hi_byte_w = {bcd_sign_q, scratch28_q[16], 2'b00, scratch28_q[11:8]};
					2'd0:    res_hi_byte_w = {scratch28_q[7:4], cw_n_q[3:0]};
					2'd1:    res_hi_byte_w = {1'b0, scratch28_q[14:12], 4'd0};
					default: res_hi_byte_w = {4'd0, c_nib16_q};
				endcase
			end
			default: res_hi_byte_w = hdr_byte_w;
		endcase

		io_byte_w     = step2_rnd_int_q
		              ? ((chunk_q == 4'd1) ? 8'd0 : ((chunk_q >= 4'd6) ? ovf_byte_w : alu_sum8))
		              : ((chunk_q >= 4'd11) ? res_hi_byte_w : res_w8_w);
		ext_wdata_w   = snap_wdata;
		io_use_byte_w = 1'b0;
		if (snap_freeze) begin
			case (snap_idx[3:0])
				4'd8:    io_raddr_w = 3'd5;
				4'd9:    io_raddr_w = 3'd0;
				4'd10:   io_raddr_w = 3'd1;
				4'd11:   io_raddr_w = 3'd2;
				4'd12:   io_raddr_w = 3'd3;
				default: io_raddr_w = 3'd4;
			endcase
		end else if (!busy_q) begin
			io_raddr_w = (((cmd_fmt_q == FMT_SINGLE) || (cmd_fmt_q == FMT_DOUBLE)) ? 3'd3 : 3'd2) + {1'b0, biu_res_widx};
		end else if ((state_q == APU_SETUP) && (urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1)) begin
			io_raddr_w = 3'd4;
		end else if ((state_q == APU_EXEC) && write_t_w) begin
			io_raddr_w = (chunk_q == 4'd0) ? 3'd3 : 3'd2;
		end else begin
			io_raddr_w = mem_lo_raddr_w;
		end

		begin
			logic [1:0] be_idx2_w;
			logic       be_use_idx_w;
			io_we_w      = 1'b0;
			io_waddr_w   = 3'd0;
			be_idx2_w    = 2'd0;
			be_use_idx_w = 1'b0;
			if (biu_op_we && (biu_op_widx != 2'd3)) begin
				io_we_w     = 1'b1;
				io_waddr_w  = (biu_op_widx == 2'd0) ? 3'd5 : ((biu_op_widx == 2'd1) ? 3'd0 : 3'd1);
			end else if (res_snap_wr_w && (snap_sub == 2'd0) && (snap_idx >= 6'd24) && (snap_idx <= 6'd29)) begin
				io_we_w     = 1'b1;
				io_waddr_w  = (snap_idx == 6'd24) ? 3'd5 : 3'(snap_idx - 6'd25);
			end else if (res_main_wr_w && !step2_rnd_int_q && (chunk_q >= 4'd3) && (chunk_q <= 4'd14)) begin
				io_we_w       = 1'b1;
				io_use_byte_w = 1'b1;
				be_use_idx_w  = 1'b1;
				if (chunk_q >= 4'd11) begin
					io_waddr_w = 3'd2;
					be_idx2_w  = 2'd2 - chunk_q[1:0];
				end else begin
					io_waddr_w = (chunk_q <= 4'd6) ? 3'd4 : 3'd3;
					be_idx2_w  = chunk_q[1:0] + 2'd1;
				end
			end else if (exec_step_w && !fmod_fast_q && (exec_phase_q == EPH_MAIN) && step2_rnd_int_q) begin
				io_waddr_w    = 3'd2;
				io_use_byte_w = 1'b1;
				if (chunk_q == 4'd1) begin
					io_we_w = 1'b1;
				end else if ((chunk_q >= 4'd6) && (chunk_q <= 4'd9) && int_ovf_q) begin
					io_we_w      = 1'b1;
					be_use_idx_w = 1'b1;
					be_idx2_w    = 2'd1 - chunk_q[1:0];
				end else if ((chunk_q >= 4'd2) && (chunk_q <= 4'd5)) begin
					be_use_idx_w = 1'b1;
					if (cmd_fmt_q == FMT_BYTE) begin
						io_we_w   = (chunk_q == 4'd2);
						be_idx2_w = 2'd3;
					end else if (cmd_fmt_q == FMT_WORD) begin
						io_we_w   = (chunk_q == 4'd2) || (chunk_q == 4'd3);
						be_idx2_w = (chunk_q == 4'd2) ? 2'd2 : 2'd3;
					end else begin
						io_we_w   = 1'b1;
						be_idx2_w = chunk_q[1:0] ^ 2'd2;
					end
				end
			end
			io_be4_w   = be_use_idx_w ? (4'b0001 << be_idx2_w) : 4'b1111;
		end
		io_wdata_w = io_use_byte_w ? {4{io_byte_w}} : ext_wdata_w;
	end

`ifdef VERILATOR
	initial begin
		reg_p8_raw_q = 8'd0; reg_q8_raw_q = 8'd0;
		reg_p_c10_q  = 1'b0; reg_q_mask_hi2_q = 1'b0; reg_q_mask_mid4_q = 1'b0; reg_q_mask_lo2_q = 1'b0;
	end
`endif
	always @(posedge clk) begin
		if (mlab_we_w) begin
			reg_p_ram[{1'b0, mlab_waddr_w, mlab_wchunk_w}] <= mlab_wdata_w;
			reg_q_ram[{1'b0, mlab_waddr_w, mlab_wchunk_w}] <= mlab_wdata_w;
		end
		reg_p8_raw_q <= reg_p_ram[{1'b0, reg_p_raddr_next_w, reg_p_rchunk_next_w}];
		reg_q8_raw_q <= reg_q_ram[{1'b0, reg_q_raddr_next_w, reg_q_rchunk_next_w}];
		reg_p_c10_q       <= (reg_p_rchunk_next_w == 4'd10);
		reg_q_mask_hi2_q  <= (reg_q_rchunk_next_w == 4'd10) || (ex_bcd_fin_s0_q && ((reg_q_rchunk_next_w == 4'd9) || (reg_q_rchunk_next_w == 4'd0)));
		reg_q_mask_mid4_q <= ex_bcd_fin_s0_q && (reg_q_rchunk_next_w == 4'd0);
		reg_q_mask_lo2_q  <= ex_bcd_fin_s0_q && ((reg_q_rchunk_next_w == 4'd0) || (reg_q_rchunk_next_w == 4'd1));

		io_ram_q <= io_ram[io_raddr_w];
		if (io_we_w) begin
			if (io_be4_w[0]) io_ram[io_waddr_w][0] <= io_wdata_w[7:0];
			if (io_be4_w[1]) io_ram[io_waddr_w][1] <= io_wdata_w[15:8];
			if (io_be4_w[2]) io_ram[io_waddr_w][2] <= io_wdata_w[23:16];
			if (io_be4_w[3]) io_ram[io_waddr_w][3] <= io_wdata_w[31:24];
		end
		if (exec_step_w && !fmod_fast_q && (exec_phase_q == EPH_MAIN) && (chunk_q == 4'd5))
			mem_w2_hi6_q <= io_ram_q[31:26];

		if ((biu_op_we && (biu_op_widx == 2'd0)) || (res_snap_wr_w && (snap_idx == 6'd24)))
			cmd_mem_hi32_q <= snap_wdata;
		begin
			logic [31:0] w12_d_w;
			logic        w12_nz_w;
			w12_d_w  = snap_wdata;
			w12_nz_w = (w12_d_w != 32'd0);
			if ((biu_op_we && (biu_op_widx == 2'd1)) || (res_snap_wr_w && (snap_idx == 6'd25))) begin
				cmd_w1_nz_q      <= w12_nz_w;
				cmd_w1_lo31_nz_q <= (w12_d_w[30:0] != 31'd0);
				cmd_w1_b30_q     <= w12_d_w[30];
			end
			if ((biu_op_we && (biu_op_widx == 2'd2)) || (res_snap_wr_w && (snap_idx == 6'd26))) begin
				cmd_w2_nz_q      <= w12_nz_w;
			end
		end

		if (snap_ring_shift_w)
			w_b2_b1_q <= snap_ring0_next_w[31:30];
		if (substep_advance_w && !fmod_fast_q) begin
			if (urom_ctrl.s0.loop_act == 3'd6) begin
				mul_b_chk_q <= 4'd1;
				mul_b_bit_q <= 3'd3;
			end else if (mul_zskip_w) begin
				mul_b_chk_q <= mul_b_chk_q + 4'd1;
				mul_b_bit_q <= 3'd0;
			end else if (urom_ctrl.is_mul_step_s1) begin
				// B[11..85] via mul_b_chk_q(1..10), mul_b_bit_q(0..7); reg_q reads chunk mul_b_chk_q
				b0_q <= (mul_b_chk_q >= 4'd11) ? 1'b0 : reg_q8_raw[mul_b_bit_q];
				if (mul_b_bit_q == 3'd7) begin
					mul_b_bit_q <= 3'd0;
					mul_b_chk_q <= mul_b_chk_q + 4'd1;
				end else begin
					mul_b_bit_q <= mul_b_bit_q + 3'd1;
				end
			end
		end

		// FMOD 64-bit working registers capture (fmod_a_q on clk_80 via 40->80 reg) & fmod_b_q on clk_40
		begin
			logic       fmod_snap_ld_w, fmod_step_ld_w, fmod_a_ld_w, fmod_b_ld_w;
			logic [3:0] fmod_ld_chk_w;
			logic [7:0] fmod_ld_a8_w, fmod_ld_b8_w;
			fmod_snap_ld_w = !abort && snap_mlab_we_w;
			fmod_step_ld_w = exec_step_w && !fmod_fast_q && (exec_phase_q == EPH_MAIN) &&
			                 urom_ctrl.is_fmod_s0;
			fmod_ld_chk_w  = fmod_snap_ld_w ? snap_byte_cidx_w : chunk_q;
			fmod_a_ld_w    = ((fmod_snap_ld_w && (snap_idx[4:2] == 3'd0)) || fmod_step_ld_w) && (fmod_ld_chk_w >= 4'd2);
			fmod_b_ld_w    = ((fmod_snap_ld_w && (snap_idx[4:2] == 3'd1)) || fmod_step_ld_w) && (fmod_ld_chk_w >= 4'd2);
			fmod_ld_a8_w   = fmod_snap_ld_w ? snap_wd8_w : reg_p8_raw;
			fmod_ld_b8_w   = fmod_snap_ld_w ? snap_wd8_w : reg_q8_raw;

			fmod_ld_go_40_q  <= fmod_a_ld_w && (fmod_ld_chk_w >= 4'd3);
			if (fmod_a_ld_w) begin
				fmod_a_c2_q     <= fmod_ld_a8_w[7:6];
				fmod_ld_a8_40_q <= {fmod_ld_a8_w[5:0], fmod_a_c2_q};
			end
			if (fmod_b_ld_w) begin
				fmod_b_c2_q <= fmod_ld_b8_w[7:6];
				if (fmod_ld_chk_w >= 4'd3)
					fmod_b_q <= {fmod_ld_b8_w[5:0], fmod_b_c2_q, fmod_b_q[63:8]};
			end
		end

		if (mlab_we_w) begin
			logic nz_byte_w, dir_dn_w, is_start_w, wd_nz_w, wd_hi6_nz_w, wd_lo4_nz_w;
			logic [3:0] start_all_w;
			wd_nz_w     = (mlab_wdata_w != 8'd0);
			wd_hi6_nz_w = (mlab_wdata_w[7:2] != 6'd0);
			wd_lo4_nz_w = (mlab_wdata_w[3:0] != 4'd0);
			nz_byte_w   = wd_nz_w;
			dir_dn_w    = !snap_freeze && exec_dir_down_q;
			start_all_w = snap_freeze ? 4'd0 : (dir_dn_w ? 4'd10 : ((alu_shr1_w || urom_ctrl.alu_wb_ch1) ? 4'd1 : 4'd0));
			is_start_w  = (mlab_wchunk_w == start_all_w);
			if (is_start_w)
				reg_nz86_q[mlab_waddr_w] <= nz_byte_w;
			else if (nz_byte_w)
				reg_nz86_q[mlab_waddr_w] <= 1'b1;

			if (mlab_waddr_w == 3'd0) begin
				if (mlab_wchunk_w == 4'd10) begin
					a_nz84_q <= (mlab_wdata_w[4:0] != 5'd0);
					a_nz83_q <= wd_lo4_nz_w;
				end
				if (is_start_w)
					a_nz_lo80_q <= (mlab_wchunk_w != 4'd10) && wd_nz_w;
				else if ((mlab_wchunk_w != 4'd10) && wd_nz_w)
					a_nz_lo80_q <= 1'b1;

				if (is_start_w)
					sgl_nz_c1_q <= 1'b0;
				else if ((mlab_wchunk_w >= 4'd4) && (mlab_wchunk_w <= 4'd6) && nz_byte_w)
					sgl_nz_c1_q <= 1'b1;

				if (is_start_w) begin
					sgl_nz_c0_q    <= (mlab_wchunk_w == 4'd1) && wd_hi6_nz_w;
					ext_rs_c0_q[0] <= (mlab_wchunk_w == 4'd1) && wd_hi6_nz_w;
				end else if (((mlab_wchunk_w == 4'd1) && wd_hi6_nz_w) ||
				             ((mlab_wchunk_w == 4'd2) && wd_nz_w) ||
				             ((mlab_wchunk_w == 4'd3) && (mlab_wdata_w[6:0] != 7'd0))) begin
					sgl_nz_c0_q <= 1'b1;
					if ((mlab_wchunk_w == 4'd1) || ((mlab_wchunk_w == 4'd2) && wd_lo4_nz_w))
						ext_rs_c0_q[0] <= 1'b1;
				end
			end else if (mlab_waddr_w == 3'd4) begin
				logic w_hi57_bit_w, w_hi24_bit_w, w_mid29_bit_w;
				w_hi57_bit_w  = (mlab_wchunk_w == 4'd3) ? (mlab_wdata_w[7:5] != 3'd0) : nz_byte_w;
				w_hi24_bit_w  = (mlab_wchunk_w == 4'd6) ? wd_hi6_nz_w
				              : ((mlab_wchunk_w == 4'd9) ? (mlab_wdata_w[1:0] != 2'd0) : wd_nz_w);
				w_mid29_bit_w = (mlab_wchunk_w == 4'd2) ? (mlab_wdata_w[7:5] != 3'd0)
				              : ((mlab_wchunk_w == 4'd6) ? (mlab_wdata_w[1:0] != 2'd0) : wd_nz_w);
				if (is_start_w)
					w_hi57_nz_c1_q <= (mlab_wchunk_w == 4'd10) && nz_byte_w;
				else if ((mlab_wchunk_w >= 4'd3) && w_hi57_bit_w)
					w_hi57_nz_c1_q <= 1'b1;

				if (is_start_w)
					w_nz_hi24_q <= 1'b0;
				else if ((mlab_wchunk_w >= 4'd6) && (mlab_wchunk_w <= 4'd9) && w_hi24_bit_w)
					w_nz_hi24_q <= 1'b1;

				if (is_start_w)
					w_nz_mid29_q <= 1'b0;
				else if ((mlab_wchunk_w >= 4'd2) && (mlab_wchunk_w <= 4'd6) && w_mid29_bit_w)
					w_nz_mid29_q <= 1'b1;

				if (is_start_w)
					w_nz_lo11_q <= (mlab_wchunk_w == 4'd1) && wd_hi6_nz_w;
				else if (((mlab_wchunk_w == 4'd1) && wd_hi6_nz_w) || ((mlab_wchunk_w == 4'd2) && (mlab_wdata_w[4:0] != 5'd0)))
					w_nz_lo11_q <= 1'b1;
			end

			case (mlab_wchunk_w)
				4'd1: begin
					if (mlab_waddr_w == 3'd0) begin
						a0_q <= mlab_wdata_w[2];
					end else if ((mlab_waddr_w == 3'd1) && !snap_freeze) begin
						b0_q <= mlab_wdata_w[2];
					end else if (mlab_waddr_w == 3'd4) begin
						w10_q <= mlab_wdata_w[2];
						if (mlab_we_norm_w && !urom_ctrl.is_bcd_pack_fin && !urom_ctrl.is_bcd_pack_s2)
							w_b2_b1_q <= mlab_wdata_w[4:3];
					end
				end
				4'd2: begin
					if (mlab_waddr_w == 3'd0) begin
						ext_g_q           <= mlab_wdata_w[6];
						ext_rs_c0_q[2:1]  <= mlab_wdata_w[5:4];
					end
				end
				4'd3: begin
					if (mlab_waddr_w == 3'd0) begin
						dbl_lgrs_c1_q[1] <= mlab_wdata_w[7];
					end
				end
				4'd4: begin
					if (mlab_waddr_w == 3'd0) begin
						dbl_lgrs_c1_q[3:2] <= mlab_wdata_w[1:0];
					end
				end
				4'd5: ;
				4'd6: ;
				4'd7: begin
					if (mlab_waddr_w == 3'd0) begin
						sgl_lgrs_c2_q <= {mlab_wdata_w[6:4], wd_lo4_nz_w};
					end
				end
				4'd8: begin
					if (mlab_waddr_w == 3'd3)      z_hi19_q[4:0]   <= mlab_wdata_w[7:3];
				end
				4'd9: begin
					if (mlab_waddr_w == 3'd2) begin
						c_nib16_q    <= mlab_wdata_w[5:2];
						c_hi8_q[1:0] <= mlab_wdata_w[7:6];
					end else if (mlab_waddr_w == 3'd3) begin
						z_hi19_q[12:5] <= mlab_wdata_w;
					end else if (mlab_waddr_w == 3'd4) begin
						w63_q           <= mlab_wdata_w[1];
						w_hi2_q         <= mlab_wdata_w[3:2];
					end
				end
				4'd10: begin
					r75_q[mlab_waddr_w]    <= mlab_wdata_w[5];
					if (mlab_waddr_w == 3'd0) begin
						a74_q    <= mlab_wdata_w[4];
					end else if (mlab_waddr_w == 3'd1) begin
						b_hi2_q <= mlab_wdata_w[5:4];
					end else if (mlab_waddr_w == 3'd2) begin
						c_hi8_q[7:2] <= mlab_wdata_w[5:0];
					end else if (mlab_waddr_w == 3'd3) begin
						z_hi19_q[18:13] <= mlab_wdata_w[5:0];
					end else if (mlab_waddr_w == 3'd4) begin
						w_top4_q <= mlab_wdata_w[5:2];
						w72_q    <= mlab_wdata_w[2];
					end
				end
				default: ;
			endcase
		end
		if (exec_fin_w && urom_ctrl.is_bcd_pack_s2 && (wb_a_we_q == 1'b0))
			w_b2_b1_q <= {bcd_pack_operr_w, bcd_lost_d_w};
	end

	wire snap_wr_w      = !abort && snap_freeze && snap_we;
	wire snap_wr_sub0_w = snap_wr_w && (snap_sub == 2'd0);

	// -----------------------------------------------------------------------
	// 1. Sequencer Control & Call Stack (ret_stack_ram M10K)
	// -----------------------------------------------------------------------
	wire [6:0] ret_raddr_w = snap_freeze ? {4'd0, ret_base_q + snap_idx[4:2]} : {4'd0, ret_base_q + 3'd1};
	always_ff @(posedge clk) begin
		ret_ram_q <= ret_stack_ram[ret_raddr_w];
		if (snap_wr_sub0_w && (snap_idx <= 6'd23) && (snap_idx[1:0] == 2'd3) && (snap_idx[4:2] != 3'd0))
			ret_stack_ram[{4'd0, snap_idx[4:2]}] <= snap_wdata[24:14];
		else if (substep_advance_w && !fmod_fast_q && (urom_word.seq_op == FSEQ_CALL) && (sp_q < 3'd6))
			ret_stack_ram[{4'd0, ret_base_q}] <= ret_tos_q;
	end

	wire fast_fmovecr_launch_w = (cmd_kind == FPU_CMD_FMOVECR) && (fpcr_rnd_prec == PREC_EXT) && (fpcr_rnd_mode == RND_NEAR);
	wire snap_ret_tos_wr_w     = snap_wr_sub0_w && (snap_idx <= 6'd23) && (snap_idx[1:0] == 2'd3) && (snap_idx[4:2] == 3'd0);
	wire snap_wr_27_raddr_w    = snap_wr_sub0_w && (snap_idx == 6'd27) && !res_mem_valid_q;
	wire apu_seq_done_w        = substep_advance_w && (urom_word.seq_op == FSEQ_DONE);
	wire apu_seq_step_w        = substep_advance_w && (urom_word.seq_op != FSEQ_DONE);

	always_ff @(posedge clk) begin
		if (reset || abort) begin
			state_q        <= APU_IDLE;
			busy_q         <= 1'b0;
			apu_done       <= 1'b0;
			apu_dst_mask   <= 8'h00;
			t_written_q    <= 1'b0;
			fast_fmovecr_q <= 1'b0;
			snap_armed_q   <= 1'b0;
			mul_zskip_rdy_q<= 1'b0;
		end else if (snap_freeze) begin
			apu_done <= 1'b0;
			mul_zskip_rdy_q <= 1'b0;
			state_q  <= busy_q ? APU_FETCH : APU_IDLE;
			if (!abort && snap_we && (snap_idx == 6'd31)) begin
				busy_q  <= snap_wdata[31];
				state_q <= snap_wdata[31] ? APU_FETCH : APU_IDLE;
			end
			if (!abort && snap_we && (snap_idx == 6'd33)) begin
				snap_armed_q <= snap_wdata[20];
			end
			if (snap_ring_shift_w) apu_dst_mask <= snap_ring2_next_w[17:10];
		end else if (state_q == APU_IDLE) begin
			apu_done <= 1'b0;
			mul_zskip_rdy_q <= 1'b0;
			if (cmd_valid) begin
				busy_q         <= 1'b1;
				state_q        <= APU_FETCH;
				t_written_q    <= 1'b0;
				snap_armed_q   <= (cmd_kind == FPU_CMD_FMOVECR);
				fast_fmovecr_q <= fast_fmovecr_launch_w;
				case (cmd_kind)
					FPU_CMD_REG_OP:     apu_dst_mask <= (8'h01 << cmd_src_fp) | (8'h01 << cmd_dst_fp) | (cmd_is_fsincos ? (8'h01 << cmd_cos_fp) : 8'h00);
					FPU_CMD_MEM_OP:     apu_dst_mask <= (cmd_opmode == 7'h3A) ? 8'h00 : ((8'h01 << cmd_dst_fp) | (cmd_is_fsincos ? (8'h01 << cmd_cos_fp) : 8'h00));
					FPU_CMD_FMOVECR:    apu_dst_mask <= (8'h01 << cmd_dst_fp);
					FPU_CMD_REG_TO_MEM: apu_dst_mask <= (8'h01 << cmd_dst_fp);
					default:            apu_dst_mask <= 8'h00;
				endcase
			end
		end else if (state_q == APU_FETCH) begin
			apu_done        <= 1'b0;
			mul_zskip_rdy_q <= 1'b0;
			state_q         <= APU_SETUP;
		end else if (state_q == APU_SETUP) begin
			apu_done        <= 1'b0;
			mul_zskip_rdy_q <= mul_zskip_wait_w;
			if (fast_fmovecr_q || (!short_op_w && !mul_zskip_wait_w))
				state_q <= APU_EXEC;
		end else if (fast_fmovecr_q) begin
			fast_fmovecr_q <= 1'b0;
			busy_q         <= 1'b0;
			apu_done       <= 1'b1;
			apu_dst_mask   <= 8'h00;
			state_q        <= APU_IDLE;
		end else begin
			apu_done <= 1'b0;
			if (!exec_fin_w) state_q <= APU_EXEC;
		end
		if (!reset && !abort && !snap_freeze && substep_advance_w) begin
			if (apu_seq_done_w) begin
				busy_q       <= 1'b0;
				apu_done     <= 1'b1;
				apu_dst_mask <= 8'h00;
				state_q      <= APU_IDLE;
			end else begin
				state_q <= APU_FETCH;
			end
			if (!fmod_fast_q && (urom_ctrl.is_write_t0 || urom_ctrl.is_write_t1))
				t_written_q <= 1'b1;
			if ((urom_word.seq_op == FSEQ_DISPATCH) || ((cmd_kind_q == FPU_CMD_REG_TO_MEM) && (urom_ctrl.apu_grp == GRP_LOAD_RA)))
				snap_armed_q <= 1'b1;
		end
	end

	always_ff @(posedge clk) begin
		if (reset || abort) begin
			upc_q      <= 11'd0;
			sp_q       <= 3'd0;
			ret_base_q <= 3'd0;
			ret_tos_q  <= 11'd0;
			ret_wait_q <= 1'b0;
		end else if (snap_freeze) begin
			ret_wait_q <= 1'b0;
			if (snap_ret_tos_wr_w) begin
				ret_tos_q  <= snap_wdata[24:14];
				ret_base_q <= 3'd0;
			end
			if (snap_ring_shift_w) begin
				sp_q  <= snap_ring2_next_w[9:7];
				upc_q <= snap_ring3_next_w[10:0];
			end
		end else if (cmd_launch_w) begin
			upc_q      <= 11'd1;
			sp_q       <= 3'd0;
			ret_base_q <= 3'd0;
			ret_tos_q  <= 11'd0;
			ret_wait_q <= 1'b0;
		end else begin
			ret_wait_q <= 1'b0;
			if (substep_advance_w) begin
				upc_q <= upc_next;
				if (apu_seq_step_w) begin
					if ((urom_word.seq_op == FSEQ_CALL) && (sp_q < 3'd6)) begin
						ret_tos_q  <= upc_p1_w;
						ret_base_q <= ret_base_q - 3'd1;
						sp_q       <= sp_q + 3'd1;
						ret_wait_q <= 1'b1;
					end else if (urom_word.seq_op == FSEQ_RET) begin
						ret_tos_q  <= ret_ram_q;
						ret_base_q <= ret_base_q + 3'd1;
						ret_wait_q <= 1'b1;
						if (sp_q > 3'd0) sp_q <= sp_q - 3'd1;
					end
				end
			end
		end
	end

	logic       loop_cnt_we_w;
	logic [6:0] loop_cnt_next_w;
	always_comb begin
		loop_cnt_we_w   = 1'b0;
		loop_cnt_next_w = loop_cnt_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = snap_ring2_next_w[6:0]; end
		end else if (substep_advance_w && !fmod_fast_q) begin
			case (urom_ctrl.s0.loop_act)
				3'd1: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = (urom_word.imm12[1] == 1'b0) ? 7'd73 : 7'd75; end
				3'd2: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd63; end
				3'd3: if (!bcd_unp_spec_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd16 - {2'd0, bcd_tz_nib_q}; end
				3'd4: if (bcd_pr_done_w) begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd56; end
				3'd5: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd56; end
				3'd6: begin loop_cnt_we_w = 1'b1; loop_cnt_next_w = 7'd75; end
				default: if (mul_zskip_w || (urom_word.seq_op == FSEQ_LOOP && (loop_cnt_q != 7'd0))) begin
					loop_cnt_we_w   = 1'b1;
					loop_cnt_next_w = loop_cnt_q - (mul_zskip_w ? (mul_zskip_c8_w ? 7'd8 : 7'd5) : 7'd1);
				end
			endcase
		end
	end

	always_ff @(posedge clk) begin
		if (reset) begin
			apu_raddr_a_q <= 8'd0;
			apu_raddr_b_q <= 8'd0;
			loop_cnt_q    <= 7'd0;
		end else begin
			if (loop_cnt_we_w) loop_cnt_q <= loop_cnt_next_w;
			if (snap_freeze) begin
				if (snap_wr_27_raddr_w) {apu_raddr_a_q, apu_raddr_b_q} <= snap_wdata[31:16];
			end else if ((state_q == APU_FETCH) && fast_fmovecr_q) begin
				apu_raddr_b_q <= fmovecr_rn_addr;
			end else if (substep_advance_w && !fmod_fast_q) begin
				apu_raddr_a_q <= raddr_a_comb;
				apu_raddr_b_q <= raddr_b_comb;
			end
		end
	end

	// -----------------------------------------------------------------------
	// 2. Scratch Register Class & Sign FFs (C, Z, W)
	// -----------------------------------------------------------------------
`ifdef VERILATOR
	initial begin
		sign_c = 1'b0; cls_c = CLS_ZERO;
		sign_z = 1'b0; cls_z = CLS_ZERO;
		sign_w = 1'b0; cls_w = CLS_ZERO;
		sign_a = 1'b0; cls_a = CLS_ZERO; exp_a = 17'sd0;
		sign_b = 1'b0; cls_b = CLS_ZERO; exp_b = 17'sd0;
	end
`endif
	wire mov_s_eff_w = (mov_c_w != CLS_QNAN && mov_c_w != CLS_SNAN)
	                 ? (urom_word.imm12[9] ? 1'b0 : (urom_word.imm12[8] ? !mov_s_w : mov_s_w))
	                 : mov_s_w;

	always @(posedge clk) begin
		if (snap_wr_w && (snap_idx == 6'd32)) begin
			{cls_c, cls_z, cls_w, sign_c, sign_z, sign_w} <= snap_wdata[31:20];
		end else if (!snap_freeze && substep_advance_w && !fmod_fast_q) begin
			case (urom_ctrl.s0.sc_czw_act)
				3'd1: sign_c <= ld_s_w;
				3'd2: begin
					if (urom_word.imm12[1:0] == 2'd2)      begin sign_c <= 1'b0; cls_c <= CLS_NORM; end
					else if (urom_word.imm12[1:0] == 2'd3) begin sign_z <= 1'b0; cls_z <= CLS_NORM; end
				end
				3'd3: begin
					case (urom_word.imm12[7:4])
						4'd2: begin sign_c <= mov_s_eff_w; cls_c <= mov_c_w; end
						4'd3: begin sign_z <= mov_s_eff_w; cls_z <= mov_c_w; end
						4'd4: begin sign_w <= mov_s_eff_w; cls_w <= mov_c_w; end
						default: ;
					endcase
				end
				3'd4: if (urom_word.imm12[0]) sign_z <= sign_a;
				3'd5: cls_z <= (lzc_q >= 7'd76) ? CLS_ZERO : CLS_NORM;
				3'd6: begin
					case (quad_q)
						2'd1: begin sign_z <= !sign_a; cls_z <= cls_a; end
						2'd2: sign_z <= !sign_z;
						2'd3: begin sign_z <= sign_a; cls_z <= cls_a; end
						default: ;
					endcase
				end
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 3. Working Operands A & B Sign / Class / Exponent FFs
	// -----------------------------------------------------------------------
	always @(posedge clk) begin
		if (exec_step_w && fmod_fast_w && fmod_done_q) begin
			exp_a <= (!fmod_a_nz_w) ? 17'sd0 : exp_b;
		end else if (snap_ring_shift_w) begin
			exp_a <= $signed(snap_ring4_next_w[16:0]);
		end else if (sgl_dbl_cap_w) begin
			exp_a <= {6'd0, rnd_fp_exp11_w};
		end else if (urom_ctrl.s0.log_exp_we && substep_advance_w) begin
			exp_a <= {17{cmp_m_gt_w}};
		end else if (wb_exp_a_we && !(urom_ctrl.is_ov3 && align_a_gt_b_w) && substep_advance_w) begin
			if (wb_exp_sel == WBE_SQRT)
				exp_a <= exp_a >>> 1;
			else if (wb_exp_sel == WBE_EXPB)
				exp_a <= exp_b;
			else if (wb_exp_sel == WBE_M1)
				exp_a <= (rnd_res_cls == CLS_INF) ? 17'sd16384 : ((rnd_res_cls == CLS_ZERO) ? 17'sd0 : 17'sd16383);
			else if (wb_exp_sel == WBE_FSCALE)
				exp_a <= ((exp_alu18_w[17:15] != 3'b000 && exp_alu18_w[17:15] != 3'b111) ? {{2{exp_alu18_w[17]}}, {15{!exp_alu18_w[17]}}} : exp_alu18_w[16:0]);
			else if (urom_ctrl.ov_is_s26_27 && exp_a_neg_w)
				exp_a <= 17'sd0;
			else
				exp_a <= exp_alu18_w[16:0];
		end
		if (snap_ring_shift_w)
			exp_b <= $signed(snap_ring1_next_w[29:13]);
		else if (wb_exp_b_we && substep_advance_w && !fmod_fast_w && !(urom_ctrl.is_ov3 && align_a_gt_b_w) && !(urom_ctrl.is_load_b_mem && urom_ctrl.is_step2 && b_is_nan_w))
			exp_b <= wb_exp_b_use_a ? exp_a : wb_exp;

		if (snap_wr_w && (snap_idx == 6'd31)) begin
			{cls_a, cls_b, sign_a, sign_b} <= snap_wdata[29:22];
		end else if (!snap_freeze && substep_advance_w && !fmod_fast_q) begin
				if (ov_cls_a_we)  cls_a  <= ov_cls_a_val;
				begin
					logic [2:0] ld_cls_w;
					ld_cls_w       = (ld_e15_w == 15'h7FFF)
					               ? (!ld_m63_nz_w ? CLS_INF : (ld_m62_w ? CLS_QNAN : CLS_SNAN))
					               : (!ld_m64_nz_w ? CLS_ZERO : CLS_NORM);

					case (urom_ctrl.s0.sign_a_op)
						4'd1:  sign_a <= ld_s_w;
						4'd2:  sign_a <= imm_s_w;
						4'd3:  sign_a <= mov_s_eff_w;
						4'd4:  sign_a <= sign_b;
						4'd5:  if (!align_a_gt_b_w) sign_a <= sign_b;
						4'd6:  if (lzc_ge_76_w) sign_a <= aux_flag_q ? (fpcr_rnd_mode_q == RND_MINF) : sign_a;
						4'd7:  sign_a <= !sign_a;
						4'd8:  sign_a <= r75_q[reg_p_eff_w];
						4'd9:  sign_a <= cw_n_q[23];
						4'd10: sign_a <= w72_q;
						4'd11: if (!a_is_nan_w) sign_a <= sign_a ^ trig_sign_q;
						4'd12: if ((quad_q != 2'd0) || (cls_a != CLS_ZERO)) begin
							logic quad_base_s_w;
							quad_base_s_w = quad_q[0] ? ((quad_q[1] || (cls_z != CLS_ZERO)) ? sign_z : 1'b0) : sign_a;
							sign_a <= (quad_base_s_w ^ quad_q[1]) ^ trig_sign_q;
						end
						4'd13: sign_a <= bcd_sign_q;
						4'd14: sign_a <= sign_a ^ sign_b;
						4'd15: begin
							if (urom_ctrl.is_getexp)
								sign_a <= exp_b[16];
							else if (!urom_ctrl.is_cw_split_n || (cls_a == CLS_ZERO || exp_a_lt_m1_w || (exp_a_eq_m1_w && !manta_nz_lo75_w)))
								sign_a <= 1'b0;
						end
						default: ;
					endcase

					case (urom_ctrl.s0.cls_a_op)
						4'd1:  cls_a <= ld_cls_w;
						4'd2:  cls_a <= imm_c_w;
						4'd3:  cls_a <= urom_ctrl.s0.wb_m_set_qnan_b ? CLS_QNAN : mov_c_w;
						4'd4:  cls_a <= cls_b;
						4'd5:  if (lzc_ge_76_w) cls_a <= CLS_ZERO;
						4'd6:  if (manta_zero_w) cls_a <= CLS_ZERO;
						4'd7:  cls_a <= CLS_NORM;
						4'd8: begin
							if (cls_a == CLS_ZERO || exp_a_lt_m1_w) cls_a <= CLS_ZERO;
							else if (exp_a_eq_m1_w) cls_a <= manta_nz_lo75_w ? CLS_NORM : CLS_ZERO;
						end
						4'd9:  cls_a <= (lzc_q >= 7'd76) ? CLS_ZERO : CLS_NORM;
						4'd10: if (quad_q[0]) cls_a <= cls_z;
						4'd11: if (!rnd_need_renorm) cls_a <= rnd_res_cls;
						4'd12: cls_a <= fmovecr_is_zero_w ? CLS_ZERO : CLS_NORM;
						4'd13: cls_a <= (lzc_q >= 7'd86) ? CLS_ZERO : CLS_NORM;
						4'd14: cls_a <= (cw_n_q == 24'sd0) ? CLS_ZERO : CLS_NORM;
						4'd15: if (lzc_q < 7'd76) cls_a <= CLS_NORM;
						default: ;
					endcase

					case (urom_ctrl.s0.sign_b_op)
						3'd1: sign_b <= ld_s_w;
						3'd2: if (!(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY)) sign_b <= mem_unpack_s;
						3'd3: sign_b <= imm_s_w;
						3'd4: sign_b <= mov_s_eff_w;
						3'd5: sign_b <= sign_a;
						3'd6: sign_b <= 1'b0;
						3'd7: if (bcd_unp_nan_w || bcd_unp_zero_w) sign_b <= cmd_mem_hi32_q[31];
						default: ;
					endcase

					case (urom_ctrl.s0.cls_b_op)
						3'd1: cls_b <= ld_cls_w;
						3'd2: if (!(cmd_fmt_q == FMT_PACKED || cmd_fmt_q == FMT_PACKDY)) cls_b <= mem_unpack_cls;
						3'd3: cls_b <= imm_c_w;
						3'd4: cls_b <= mov_c_w;
						3'd5: cls_b <= cls_a;
						3'd6: if (!(urom_ctrl.is_load_b_mem && urom_ctrl.is_step2 && b_is_nan_w)) cls_b <= lzc_ge_76_w ? CLS_ZERO : CLS_NORM;
						3'd7: begin
							if (urom_ctrl.is_bcd_unp_init) begin
								if (bcd_unp_nan_w)
									cls_b <= bcd_unp_zero_w ? CLS_INF : (cmd_w1_b30_q ? CLS_QNAN : CLS_SNAN);
								else if (bcd_unp_zero_w)
									cls_b <= CLS_ZERO;
							end else begin
								cls_b <= CLS_NORM;
							end
						end
						default: ;
					endcase

					// log_exp_we merged into wb_exp
				end
				case (urom_word.exp_op)
					EXP_A_ABS: if (cls_a != CLS_QNAN && cls_a != CLS_SNAN) sign_a <= 1'b0;
					EXP_A_NEG: if (cls_a != CLS_QNAN && cls_a != CLS_SNAN) sign_a <= !sign_a;
					EXP_B_ABS: if (cls_b != CLS_QNAN && cls_b != CLS_SNAN) sign_b <= 1'b0;
					EXP_B_NEG: if (cls_b != CLS_QNAN && cls_b != CLS_SNAN) sign_b <= !sign_b;
					default: ;
				endcase
			end
	end

	// -----------------------------------------------------------------------
	// 4. Architectural Result Flags & Valid FFs
	// -----------------------------------------------------------------------
	always_ff @(posedge clk) begin
		if (reset) begin
			res_cc <= 4'd0; res_cc_we <= 1'b0; res_quot <= 8'd0; res_quot_we <= 1'b0;
			res_exc <= 8'd0; res_aexc <= 5'd0; res_mem_valid_q <= 1'b0;
		end else if (abort) begin
			res_mem_valid_q <= 1'b0;
		end else if (snap_wr_w) begin
			if (snap_sub == 2'd0) begin
				case (snap_idx)
					6'd0:  res_exc  <= snap_wdata[31:24];
					6'd1:  res_cc   <= snap_wdata[27:24];
					6'd3:  {res_cc_we, res_quot_we} <= snap_wdata[26:25];
					6'd4:  res_aexc <= snap_wdata[28:24];
					6'd8:  res_quot <= snap_wdata[31:24];
					6'd11: res_mem_valid_q <= snap_wdata[25];
					default: ;
				endcase
			end
		end else if (cmd_launch_w) begin
			res_mem_valid_q <= 1'b0; res_exc <= 8'd0; res_aexc <= 5'd0;
			res_cc <= 4'd0; res_cc_we <= 1'b0; res_quot <= 8'd0; res_quot_we <= 1'b0;
		end else if (fast_fmovecr_setup_w) begin
			res_cc    <= {1'b0, fmovecr_is_zero_w, 2'b00};
			res_cc_we <= 1'b1;
			res_exc   <= {6'd0, |fmovecr_gs, 1'b0};
			res_aexc  <= {4'd0, |fmovecr_gs};
		end else if (substep_advance_w && !fmod_fast_q) begin
			if (ov_exc_snan_rnd) res_exc[EXC_SNAN]  <= 1'b1;
			if (ov_exc_inex2)    res_exc[EXC_INEX2] <= 1'b1;

			case (urom_ctrl.s0.res_act)
				4'd1: begin
					logic cmp_nan_w, cmp_z_w, cmp_n_w;
					cmp_nan_w = a_is_nan_w || b_is_nan_w;
					cmp_z_w   = !cmp_nan_w && (
					    (cls_a == CLS_ZERO && cls_b == CLS_ZERO) ||
					    (cls_a == CLS_INF  && cls_b == CLS_INF  && sign_a == sign_b) ||
					    (cls_a == CLS_NORM && cls_b == CLS_NORM && sign_a == sign_b && cmp_eq_w));
					cmp_n_w   = cmp_nan_w ? (a_is_nan_w ? sign_a : sign_b)
					          : ((cls_a == CLS_INF || cls_b == CLS_INF || cls_a == CLS_ZERO || cls_b == CLS_ZERO || (sign_a != sign_b))
					             ? ((cls_b == CLS_INF && cls_a != CLS_INF) || (cls_a == CLS_ZERO && cls_b != CLS_ZERO) ? !sign_b : sign_a)
					             : (cmp_eq_w ? 1'b0 : (sign_a ? align_a_gt_b_w : !align_a_gt_b_w)));
					if (cls_a == CLS_SNAN || cls_b == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
					res_cc <= {cmp_n_w, cmp_z_w, 1'b0, cmp_nan_w};
				end
				4'd2: begin
					if (cls_b == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
					res_cc <= {sign_b, (cls_b == CLS_ZERO), (cls_b == CLS_INF), b_is_nan_w};
				end
				4'd3: if (lzc_q >= 7'd76) res_exc[EXC_INEX2] <= 1'b1;
				4'd4: begin
					res_exc <= rnd_res_exc;
					if (rnd_res_exc[EXC_INEX1]) res_aexc[AEXC_INEX] <= 1'b1;
					if (rnd_res_exc[EXC_OVFL]) begin res_aexc[AEXC_OVFL] <= 1'b1; res_aexc[AEXC_INEX] <= 1'b1; end
					if ((rnd_res_cls == CLS_ZERO) && rnd_res_exc[EXC_UNFL]) begin res_aexc[AEXC_UNFL] <= 1'b1; res_aexc[AEXC_INEX] <= 1'b1; end
				end
				4'd5: begin
					if (a_is_nan_w) begin
						if (cls_a == CLS_SNAN) res_exc[EXC_SNAN] <= 1'b1;
						res_mem_valid_q <= 1'b1;
					end else if ((cmd_k_factor_q > 7'sd17) || (cls_a == CLS_INF) || (cls_a == CLS_ZERO)) begin
						if (cmd_k_factor_q > 7'sd17) res_exc[EXC_OPERR] <= 1'b1;
						res_mem_valid_q <= 1'b1;
					end
				end
				4'd6: if (!bcd_pr_kpos_w && bcd_nd_gt17_w) begin
					res_exc[EXC_OPERR] <= 1'b1; res_mem_valid_q <= 1'b1;
				end
				4'd7: begin
					if (!bcd_pr_kpos_w) begin
						if (bcd_pr_p17_w) begin
							if (bcd_pr_ov_w) begin
								res_exc[EXC_OPERR] <= 1'b1; res_exc[EXC_INEX2] <= 1'b0; res_mem_valid_q <= 1'b1;
							end else if (w_b2_b1_eff_w[0]) begin
								res_exc[EXC_INEX2] <= 1'b1;
							end
						end
					end else if (w_b2_b1_eff_w[0]) begin
						res_exc[EXC_INEX2] <= 1'b1;
					end
				end
				4'd8: res_mem_valid_q <= 1'b1;
				4'd9: res_exc <= res_exc | urom_word.imm12[7:0];
				default: ;
			endcase

			if (rnd_fp_active) begin
				if ((urom_ctrl.is_step0 && (cls_a == CLS_NORM)) ||
				    (!urom_ctrl.is_step0 && !urom_ctrl.is_step2 && !urom_ctrl.is_step5)) begin
				end else if (urom_ctrl.is_step2 && rnd_need_renorm) begin
					res_exc <= rnd_res_exc;
				end else begin
					if (rnd_do_fp) begin res_cc <= rnd_res_cc; res_exc <= rnd_res_exc; end
					else           begin res_mem_valid_q <= 1'b1; res_exc <= rnd_res_exc; end
				end
			end else if (rnd_do_mem_fp && urom_ctrl.is_step0) begin
				if (cmd_fmt_q == FMT_EXT) res_mem_valid_q <= 1'b1;
			end else if (rnd_int_active) begin
				if (!(urom_ctrl.is_step0 && (cls_a == CLS_NORM) && exp_a_in_0_31_w) && (urom_ctrl.is_step0 || urom_ctrl.is_step2)) begin
					res_mem_valid_q <= 1'b1; res_exc <= rnd_mem_int_exc;
				end
			end

			case (urom_word.flag_op)
				FLG_CC_WE: res_cc_we <= 1'b1;
				FLG_QUOT_WE: if (cls_a == CLS_NORM || cls_a == CLS_ZERO) begin
					res_quot <= {orig_sign_a_q ^ orig_sign_b_q, q_acc_q[6:0]}; res_quot_we <= 1'b1;
				end
				FLG_CLR_EXC: begin res_exc <= 8'd0; res_aexc <= 5'd0; end
				FLG_FIN_AEXC, FLG_CC_AND_FIN: begin
					logic [7:0] exc_now;
					logic       mem_int_exc_en;
					mem_int_exc_en = (cmd_fmt_q == FMT_BYTE) || (cmd_fmt_q == FMT_WORD) || (cmd_fmt_q == FMT_LONG);
					exc_now = (rnd_do_mem_int && mem_int_exc_en) ? rnd_mem_int_exc : res_exc;
					if (((urom_ctrl.s0.res_act == 4'd1) && (cls_a == CLS_SNAN || cls_b == CLS_SNAN)) ||
					    ((urom_ctrl.s0.res_act == 4'd2) && (cls_b == CLS_SNAN)))
						exc_now[EXC_SNAN] = 1'b1;
					res_aexc[AEXC_IOP]  <= exc_now[EXC_BSUN] || exc_now[EXC_SNAN] || exc_now[EXC_OPERR];
					res_aexc[AEXC_OVFL] <= exc_now[EXC_OVFL];
					res_aexc[AEXC_UNFL] <= exc_now[EXC_UNFL] && (exc_now[EXC_INEX1] || exc_now[EXC_INEX2]);
					res_aexc[AEXC_DZ]   <= exc_now[EXC_DZ];
					res_aexc[AEXC_INEX] <= exc_now[EXC_INEX1] || exc_now[EXC_INEX2] || exc_now[EXC_OVFL];
					if (urom_ctrl.is_cc_and_fin) res_cc_we <= 1'b1;
				end
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 5. Quotient / Sticky / Aux / Round Flag FFs
	// -----------------------------------------------------------------------
	logic       q_acc_we;
	logic [7:0] q_acc_next_w;
	always_comb begin
		logic [2:0] q_acc_sel;
		q_acc_we = 1'b0; q_acc_sel = 3'd0;
		if (!abort) begin
			if (snap_freeze) begin
				if (snap_ring_shift_w) begin q_acc_we = 1'b1; q_acc_sel = 3'd1; end
			end else if (!cmd_launch_w && !fmod_fast_q && substep_advance_w) begin
				case (urom_ctrl.s0.q_acc_op)
					3'd1: begin q_acc_we = 1'b1; q_acc_sel = 3'd0; end
					3'd4: begin q_acc_we = 1'b1; q_acc_sel = 3'd4; end
					default: ;
				endcase
			end
		end
		case (q_acc_sel)
			3'd1:    q_acc_next_w = snap_ring4_next_w[24:17];
			3'd4:    q_acc_next_w = q_acc_q + 8'd1;
			default: q_acc_next_w = 8'd0;
		endcase
	end

	always_ff @(posedge clk) begin
		if (reset) begin
			q_acc_q <= 8'd0; rem_hi_q <= 1'b0; sticky_q <= 1'b0;
			aux_flag_q <= 1'b0; in_frem_q <= 1'b0; div_ge_q <= 1'b0;
			orig_sign_a_q <= 1'b0; orig_sign_b_q <= 1'b0; trig_sign_q <= 1'b0;
			rnd_tiny_q <= 1'b0; rnd_grs_q <= 3'd0;
		end else if (abort) begin
			rnd_tiny_q <= 1'b0;
		end else begin
			if (q_acc_we) q_acc_q <= q_acc_next_w;
			if (snap_ring_shift_w) begin
				rnd_grs_q                                        <= snap_ring4_next_w[31:29];
				{orig_sign_a_q, orig_sign_b_q, rnd_tiny_q, rem_hi_q} <= snap_ring4_next_w[28:25];
			end
			if (snap_wr_w) begin
				if (snap_idx == 6'd31)      {sticky_q, aux_flag_q}             <= snap_wdata[21:20];
				else if (snap_idx == 6'd32) {trig_sign_q, div_ge_q, in_frem_q} <= snap_wdata[19:17];
			end else if (!snap_freeze) begin
			if (exec_step_w && fmod_fast_q && fmod_done_q) begin
				q_acc_q    <= fmod_q_q;
				rem_hi_q   <= fmod_rem_q;
				aux_flag_q <= 1'b1;
			end else if (cmd_launch_w) begin
				aux_flag_q <= (cmd_kind == FPU_CMD_FMOVECR);
				sticky_q   <= 1'b0;
				in_frem_q  <= 1'b0;
				rnd_tiny_q <= 1'b0;
			end else if (substep_advance_w && !fmod_fast_q) begin
				if (ov_sticky_clr_w) sticky_q  <= 1'b0;
				if (ov_rnd_grs_we)   rnd_grs_q <= ov_rnd_grs_val;

				case (urom_ctrl.s0.aux_op)
					4'd1: aux_flag_q <= (cmd_fmt_q == FMT_PACKED) || (cmd_fmt_q == FMT_PACKDY);
					4'd2: aux_flag_q <= pow10_neg_q || (pow10_idx_q >= 5'd5);
					4'd3: aux_flag_q <= (sign_a != sign_b);
					4'd4: aux_flag_q <= 1'b0;
					4'd5: aux_flag_q <= cmp_e_lt_q;
					4'd6: begin
						case (urom_ctrl.cmp_pred)
							4'd0:  aux_flag_q <= (cls_a != CLS_ZERO) && ((cls_b == CLS_ZERO) || cmp_gt_w);
							4'd1:  aux_flag_q <= (cls_a == CLS_NORM) && cmp_gt_w;
							4'd2:  aux_flag_q <= (cls_a == CLS_ZERO) || cmp_e_lt_q;
							4'd3:  aux_flag_q <= (cls_a == CLS_NORM) && !cmp_e_lt_q;
							4'd4:  aux_flag_q <= (cls_a == CLS_ZERO) || !cmp_gt_w;
							4'd5:  aux_flag_q <= (cls_a == CLS_ZERO) || !align_a_gt_b_w;
							4'd6:  aux_flag_q <= (cls_b == CLS_ZERO);
							4'd7:  aux_flag_q <= cmp_gt_w;
							4'd8:  aux_flag_q <= cmp_eq_w;
							4'd9:  aux_flag_q <= (cls_b == CLS_INF);
							4'd10: aux_flag_q <= b_is_nan_w;
							4'd11: aux_flag_q <= sign_b && cmp_gt_w;
							4'd12: aux_flag_q <= sign_b && cmp_eq_w;
							4'd13: aux_flag_q <= (cls_b == CLS_ZERO) || cmp_e_lt_q || cmp_eq_w;
							4'd14: aux_flag_q <= exp_b_neg_w || exp_b_gt_89_w || (cmp_e_lt_q && sh_sticky);
							default: aux_flag_q <= 1'b0;
						endcase
					end
					4'd7:  aux_flag_q <= trig_sign_q;
					4'd8:  aux_flag_q <= urom_ctrl.aux_mask_z ? (pow10_mask_q[12:1] == 12'd0) : (exp_mlab_rdata == 17'sd0);
					4'd9:  aux_flag_q <= bcd_unp_spec_w;
					4'd10: if (bcd_pack_spec_w) aux_flag_q <= 1'b1;
					4'd11: aux_flag_q <= !((cmd_k_factor_q > 7'sd0) || bcd_nd_le17_w);
					4'd12: if (cmd_k_factor_q <= 7'sd0) aux_flag_q <= 1'b0; else if (exp_a_neg_w || exp_a_ge_57_w) aux_flag_q <= 1'b1;
					4'd13: if (!alu_ge) aux_flag_q <= 1'b1;
					4'd14: aux_flag_q <= alu_ge;
					4'd15: begin
						if (cmd_k_factor_q <= 7'sd0) begin
							if (pow10_idx_q == 5'd17) aux_flag_q <= (w_b2_b1_eff_w[1] || alu_ge);
						end else aux_flag_q <= 1'b0;
					end
					default: ;
				endcase

				case (urom_ctrl.s0.sticky_op)
					4'd1: sticky_q <= fmovecr_is_zero_w ? 1'b0 : fmovecr_gs[0];
					4'd2: sticky_q <= 1'b1;
					4'd3: sticky_q <= sh_sticky || sh_out9_nz_q;
					4'd4: begin
						if (!aux_flag_q && alu_bit86)                  sticky_q <= sticky_q || alu_b10_q;
						else if (aux_flag_q && sticky_q && alu_zero_76) sticky_q <= 1'b0;
					end
					4'd5: if (!rem_hi_q && manta_zero_w) sticky_q <= 1'b0;
					4'd6: if (lzc_ge_76_w) sticky_q <= 1'b0;
					4'd7: sticky_q <= urom_ctrl.sticky_clr_bit ? 1'b0 : (sticky_q || reg_nz86_eff_w[reg_q_eff_w]);
					4'd8: sticky_q <= c75_eff_w ? reg_nz86_eff_w[reg_p_eff_w]
					                               : (alu_ge ? !alu_zero_76 : reg_nz86_eff_w[reg_p_eff_w]);
					4'd9:  sticky_q <= reg_nz86_eff_w[reg_p_eff_w];
					4'd10: if (lzc_q < 7'd86) sticky_q <= 1'b1;
					4'd11: if (!(cls_a == CLS_ZERO || exp_a_lt_m1_w || exp_a_eq_m1_w))
						sticky_q <= sh_62_60_q[2] && (sh_62_60_q[3] || sh_62_60_q[1] || sh_62_60_q[0] || sh_nz_c1_q || (exec_dir_down_q ? (sh_out8 != 8'd0) : sh_nz_c0_q) || sh_sticky);
					4'd12: sticky_q <= alu_bit32_q; // wb_ph1_q[20] = alu_sum86[32]
					4'd13: sticky_q <= reg_nz86_w[6];
					4'd14: begin
						if (cls_a != CLS_NORM) sticky_q <= 1'b0;
						else begin
							rnd_tiny_q <= 1'b1;
							sticky_q   <= sticky_q || bcd_inex_q || exp_a_lt_rnd_sub_w || sh_sticky || sh_out9_nz_q;
						end
					end
					4'd15: if (!urom_ctrl.is_bcd_unp_init || !bcd_unp_spec_w) sticky_q <= 1'b0;
					default: ;
				endcase

				case (urom_ctrl.s0.rem_hi_op)
					3'd1: rem_hi_q <= 1'b0;
					3'd2: rem_hi_q <= !aux_flag_q && alu_bit86;
					3'd4: rem_hi_q <= w72_q;
					3'd5: rem_hi_q <= alu_bit86;
					default: ;
				endcase

				if (urom_ctrl.s0.div_ge_we) div_ge_q <= alu_ge;
				if (urom_ctrl.s0.trig_sign_op == 2'd1) trig_sign_q <= sign_b;
				if (urom_ctrl.s0.frem_init_en) begin
					in_frem_q     <= urom_word.imm12[0];
					orig_sign_a_q <= sign_a;
					orig_sign_b_q <= sign_b;
				end
				if (urom_ctrl.s0.inex_set_op && (!urom_word.imm12[9] || (cls_a == CLS_NORM)))
					sticky_q <= 1'b1;
				if (urom_ctrl.is_fast_exp_step) begin
					aux_flag_q <= !exp_alu18_w[17] && (exp_alu18_w != 18'd0);
					rnd_tiny_q <= 1'b0;
				end
				if (urom_ctrl.is_bcd_fin_step)
					aux_flag_q <= !exp_alu24_w[23];
				if (urom_ctrl.s0.rnd_tiny_clr && ((urom_ctrl.step_id == 4'd5) || !rnd_need_renorm)) begin
					rnd_tiny_q <= 1'b0;
					sticky_q   <= 1'b0;
				end

				if ((urom_ctrl.apu_grp == GRP_BCD_PACK_RND) && (urom_ctrl.step_id == 4'd2))
					rem_hi_q <= bcd_inc_d_w;
				if (sgl_dbl_cap_w) begin
					aux_flag_q    <= !rnd_use_ext64_w && rnd_e_ovfl_w && (rnd_res_cls == CLS_NORM);
					div_ge_q      <= rnd_use_ext64_w;
					orig_sign_a_q <= !rnd_use_ext64_w && (rnd_res_cls != CLS_NORM);
					orig_sign_b_q <= a_is_nan_w && rnd_qnan_msb_or_w;
				end

				if (rnd_fp_active) begin
					if ((urom_ctrl.step_id == 4'd0) && (cls_a == CLS_NORM)) begin
						rnd_tiny_q <= 1'b1;
						sticky_q   <= sticky_q || exp_a_lt_rnd_sub_w || sh_sticky || sh_out9_nz_q;
					end else if (!((urom_ctrl.step_id == 4'd1) || (urom_ctrl.step_id == 4'd7) || (urom_ctrl.step_id == 4'd3) || (urom_ctrl.step_id == 4'd4) ||
					               ((urom_ctrl.step_id == 4'd2) && rnd_need_renorm))) begin
						rnd_tiny_q <= 1'b0;
					end
				end else if (rnd_int_active && (urom_ctrl.step_id == 4'd0) && (cls_a == CLS_NORM) && exp_a_in_0_31_w) begin
					rnd_grs_q <= {sh_grs3_q[2:1], (sh_sticky || sh_grs3_q[0])};
				end
			end
			end
		end
	end

	// -----------------------------------------------------------------------
	// 6. CORDIC, Pow10 & BCD Loop Iteration State FFs
	// -----------------------------------------------------------------------
`ifdef VERILATOR
	initial begin
		cordic_idx_q = 7'd0; cordic_mode_q = 2'd0; cordic_repeat_q = 1'b0; cordic_sigma_q = 1'b0;
		pow10_idx_q = 5'd0; pow10_neg_q = 1'b0; pow10_mask_q = 13'd0;
		bcd_ndig_q = 5'd0; bcd_sign_q = 1'b0; bcd_inex_q = 1'b0;
	end
`endif
	logic       bcd_ndig_we_w, pow10_idx_we_w;
	logic [4:0] bcd_ndig_next_w, pow10_idx_next_w;
	wire  [4:0] pow10_idx_inc5_w = pow10_idx_q + ((urom_ctrl.s0.iter_act == 4'd6 || (urom_ctrl.s0.iter_act == 4'd9 && !bcd_pr_done_w)) ? 5'h1F : 5'd1);
	always_comb begin
		bcd_ndig_we_w    = 1'b0; bcd_ndig_next_w  = bcd_ndig_q;
		pow10_idx_we_w   = 1'b0; pow10_idx_next_w = pow10_idx_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				bcd_ndig_we_w  = 1'b1; bcd_ndig_next_w  = snap_ring0_next_w[28:24];
				pow10_idx_we_w = 1'b1; pow10_idx_next_w = snap_ring3_next_w[24:20];
			end
		end else if (!cmd_launch_w && substep_advance_w && !fmod_fast_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd4: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = 5'd0; end
				4'd5: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = pow10_idx_inc5_w; end
				4'd7: begin
					if (bcd_pr_kpos_w) begin
						bcd_ndig_we_w = 1'b1; bcd_ndig_next_w = cmd_k_factor_q[4:0];
					end else if (bcd_nd_le17_w) begin
						bcd_ndig_we_w = 1'b1; bcd_ndig_next_w = bcd_nd_lt1_w ? 5'd1 : bcd_nd_s_w[4:0];
					end
				end
				4'd8: begin pow10_idx_we_w = 1'b1; pow10_idx_next_w = !bcd_pr_kpos_w ? 5'd17 : bcd_ndig_q; end
				4'd9: if (!bcd_pr_kpos_w) begin
					if (bcd_pr_done_w) begin
						if (!(bcd_pr_p17_w && bcd_pr_ov_w)) begin
							bcd_ndig_we_w   = 1'b1;
							bcd_ndig_next_w = (!bcd_pr_p17_w && alu_ge) ? pow10_idx_inc5_w : 5'd1;
						end
					end else begin
						pow10_idx_we_w   = 1'b1;
						pow10_idx_next_w = pow10_idx_inc5_w;
					end
				end
				default: ;
			endcase
		end
	end

	logic        cordic_idx_we_w, pow10_mask_we_w;
	logic  [6:0] cordic_idx_next_w;
	logic [12:0] pow10_mask_next_w;
	always_comb begin
		cordic_idx_we_w   = 1'b0; cordic_idx_next_w   = cordic_idx_q;
		pow10_mask_we_w   = 1'b0; pow10_mask_next_w = pow10_mask_q;
		if (snap_freeze) begin
			if (snap_ring_shift_w) begin
				cordic_idx_we_w = 1'b1; cordic_idx_next_w = snap_ring3_next_w[31:25];
				pow10_mask_we_w = 1'b1; pow10_mask_next_w = snap_ring2_next_w[30:18];
			end
		end else if (!cmd_launch_w && substep_advance_w && !fmod_fast_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd1: begin cordic_idx_we_w = 1'b1; cordic_idx_next_w = (urom_word.imm12[1] == 1'b0) ? 7'd0 : 7'd1; end
				4'd3: if (!(cordic_mode_q[1] && !cordic_repeat_q &&
				           ((cordic_idx_q == 7'd4) || (cordic_idx_q == 7'd13) || (cordic_idx_q == 7'd40)))) begin
					cordic_idx_we_w   = 1'b1;
					cordic_idx_next_w = cordic_idx_q + 7'd1;
				end
				4'd4: begin
					pow10_mask_we_w   = 1'b1;
					pow10_mask_next_w = exp_alu_abs13_w;
				end
				4'd5: begin
					pow10_mask_we_w   = 1'b1;
					pow10_mask_next_w = {1'b0, pow10_mask_q[12:1]};
				end
				default: ;
			endcase
		end
	end

	always @(posedge clk) begin
		if (bcd_ndig_we_w)   bcd_ndig_q   <= bcd_ndig_next_w;
		if (pow10_idx_we_w)  pow10_idx_q  <= pow10_idx_next_w;
		if (cordic_idx_we_w) cordic_idx_q <= cordic_idx_next_w;
		if (pow10_mask_we_w) pow10_mask_q <= pow10_mask_next_w;
		if (snap_ring_shift_w) begin
			bcd_sign_q      <= snap_ring0_next_w[29];
			cordic_mode_q   <= snap_ring1_next_w[31:30];
			cordic_repeat_q <= snap_ring2_next_w[31];
			pow10_neg_q     <= snap_ring3_next_w[19];
			cordic_sigma_q  <= snap_ring3_next_w[11];
		end else if (snap_wr_w && (snap_idx == 6'd33)) begin
			bcd_inex_q <= snap_wdata[19];
		end else if (!snap_freeze && cmd_launch_w) begin
			bcd_inex_q <= 1'b0;
		end else if (substep_advance_w && !fmod_fast_q) begin
			case (urom_ctrl.s0.iter_act)
				4'd1: begin
					cordic_mode_q   <= urom_word.imm12[1:0];
					cordic_repeat_q <= 1'b0;
				end
				4'd2: cordic_sigma_q <= cordic_mode_q[0] ? c75_q : !z75_q;
				4'd3: begin
					cordic_repeat_q <= cordic_mode_q[1] && !cordic_repeat_q &&
					                   ((cordic_idx_q == 7'd4) || (cordic_idx_q == 7'd13) || (cordic_idx_q == 7'd40));
				end
				4'd4: pow10_neg_q <= exp_mlab_rdata[16];
				4'd5: begin
					if (urom_word.imm12[1:0] != 2'd0)
						bcd_inex_q <= bcd_inex_q || sticky_q || (pow10_idx_q >= 5'd6);
				end
				4'd6: if (!bcd_unp_spec_w) begin bcd_sign_q <= cmd_mem_hi32_q[31]; bcd_inex_q <= 1'b0; end
				4'd7: bcd_sign_q <= sign_a;
				default: ;
			endcase
		end
	end

	// -----------------------------------------------------------------------
	// 7. Command Snapshot, Setup->Exec Pipeline & 8-bit Chunk Engine FFs
	// -----------------------------------------------------------------------
	wire  exec_main_last_w = (exec_phase_q == EPH_MAIN) &&
	                         (chunk_q == (write_t_w ? 4'd2 : step2_rnd_int_q ? 4'd9 : wb_mem_raw_we_exec_w ? 4'd14 : alu_shr1_w ? 4'd11 : exec_dir_down_q ? 4'd0 : 4'd10));
	wire  exec_cmp_skip_w  = (exec_phase_q == EPH_CMP)  && (chunk_q == 4'd10) && !cmp_wb_needed_w;
	assign exec_fin_w      = exec_step_w && (fmod_fast_q ? fmod_done_q : (exec_main_last_w || exec_cmp_skip_w));

	logic       bcd_sp1_setup_w, is_bcd_fff_setup_w, is_mov_reg_setup_w;
	logic       p_plus2_q, q_plus2_q;
	logic [3:0] p_off_q, q_off_q;
	wb_m_sel_e  wb_m_sel_setup_w;
	logic       wb_cov3_setup_w, wb_cov14_setup_w, exec_dir_down_setup_w, sh_active_setup_w, exec_need_pref_setup_w;
	always_comb begin
		step2_sh_rnd_setup_w  = ((urom_ctrl.wb_ov_mode == 3'd3 && rnd_fp_active) || (urom_ctrl.wb_ov_mode == 3'd4)) && (cls_a == CLS_NORM) &&
		                        (rnd_need_renorm || ((urom_ctrl.wb_ov_mode == 3'd4) && (rnd_res_cls == CLS_NORM)));
		is_mov_reg_setup_w    = urom_ctrl.s0.is_mov_reg_base ||
		                        (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN)) ||
		                        (urom_ctrl.s0.ov_div_ge && div_ge_q);
		bcd_sp1_setup_w       = urom_ctrl.is_bcd_sp1_b;
		is_bcd_fff_setup_w    = (cmd_mem_hi32_q[29:28] == 2'b11) && (cmd_mem_hi32_q[27:16] == 12'hFFF);
		wb_m_sel_setup_w      = is_mov_reg_setup_w ? WBM_SH_HI
		                      : (bcd_sp1_setup_w ? (bcd_ival_in_range_w ? WBM_SH_HI : WBM_IMM)
		                      : wb_m_sel);
		wb_cov3_setup_w       = rnd_idle_w && !fmod_fast_w && !fmod_wb_w && urom_ctrl.is_ov3;
		wb_cov14_setup_w      = rnd_idle_w && !fmod_fast_w && !fmod_wb_w && urom_ctrl.is_ov14;
		exec_dir_down_setup_w = ((wb_m_sel_setup_w == WBM_SH_HI) && !sh_right && (sh_amt_eff_w != 7'd0)) ||
		                        urom_ctrl.is_bcd_sp0_b;
		sh_active_setup_w     = ((wb_m_sel_setup_w == WBM_SH_HI) && urom_ctrl.s0.sh_not_bcd_chk) ||
		                        (sh_right && (sh_amt_eff_w != 7'd0) &&
		                         (urom_ctrl.s0.sh_need_chk_stk ||
		                          (rnd_fp_active && (cls_a == CLS_NORM)) || (rnd_int_active && (cls_a == CLS_NORM))));
		exec_need_pref_setup_w = !fmod_fast_w && !(wb_cov3_setup_w || wb_cov14_setup_w) &&
		                         (exec_dir_down_setup_w || (sh_active_setup_w && sh_right && (sh_amt_eff_w != 7'd0)));
		alu_sub_setup_w       = step2_rnd_int_q ? sign_a : alu_sub_comb;
		alu_cin_setup_w       = step2_rnd_int_q ? sign_a : alu_cin_comb;
		sh_right_setup_w      = (is_mov_reg_setup_w || step2_sh_rnd_setup_w) ? 1'b0 : sh_right;
		wb_mask_mode_setup_w  = step2_sh_rnd_setup_w
		                      ? (rnd_mask_sgl_w ? 3'd3 : (rnd_mask_dbl_w ? 3'd2 : 3'd4))
		                      : urom_ctrl.s0.wb_mask_mode_b;
		wb_m_set_qnan_setup_w = urom_ctrl.s0.wb_m_set_qnan_b || (urom_ctrl.ov_is_s26_27 && (cls_a == CLS_SNAN));
		ld_m64_mode_setup_w   = urom_ctrl.is_bcd_unp_init ? ((!is_bcd_fff_setup_w && urom_ctrl.is_step0) ? 2'd1 : 2'd2) : 2'd3;
		begin
			logic rdata_use_76_ex_w;
			rdata_use_76_ex_w   = urom_ctrl.rdata_use_a_ex_b ? (apu_raddr_a_q == 8'd88 || apu_raddr_a_q == 8'd89) : urom_ctrl.is_cordic_z;
			fmovecr_gs1_setup_w = (urom_ctrl.rdata_use_a_ex_b && urom_ctrl.is_fmovecr) ? fmovecr_gs[1] : 1'b0;
			rdata_mode_setup_w  = (!urom_ctrl.rdata_use_a_ex_b && urom_ctrl.is_cordic_z && (cordic_idx_q > 7'd25)) ? 2'd0
			                    : (rdata_use_76_ex_w ? 2'd1 : (urom_ctrl.is_rdata_short ? 2'd2 : 2'd3));
		end
		if (rnd_fp_active || rnd_bcd_active)
			alu_const_sel_setup_w = rnd_inc_bit ? ALUC_RND_INC : ALUC_ZERO;
		else if (rnd_int_active && (urom_ctrl.wb_ov_mode != 3'd5) && !urom_ctrl.is_rnd_int_s2)
			alu_const_sel_setup_w = ALUC_ZERO;
		else if (urom_ctrl.alu_dyn_mode == 3'd3)
			alu_const_sel_setup_w = round_int_inc_eff ? ALUC_ONE : ALUC_ZERO;
		else if (urom_ctrl.is_bcd_pack_s3)
			alu_const_sel_setup_w = rem_hi_q ? ALUC_BIT19 : ALUC_ZERO;
		else
			alu_const_sel_setup_w = urom_ctrl.s0.alu_c_sel;
	end
	assign ld_m64_mode_q      = ld_m64_mode_setup_w;
	assign wb_m_set_qnan_q    = wb_m_set_qnan_setup_w;
	assign wb_cov3_q          = wb_cov3_setup_w;
	assign wb_cov14_q         = wb_cov14_setup_w;
	assign ex_rnd_inc_sgl_q   = rnd_inc_sgl_w;
	assign ex_rnd_inc_dbl_q   = rnd_inc_dbl_w;
	assign ex_rnd_inc_ext_q   = rnd_inc_ext_w;

	wire       pref_scan_cont_w = !exec_dir_down_q && sh_right_q && (sh_amt_q < 7'd86) && (chunk_q < sh_word_q);
	wire [3:0] chunk_step_w     = exec_dir_down_q ? chunk_m1_w : chunk_p1_w;

	always_comb begin
		logic [3:0] ch0_w, exec_ch_base_w;
		logic       sh_pref_scan_setup_w, use_exec_fn_w;
		ch0_w                = 4'd0;
		exec_ch_base_w       = 4'd0;
		use_exec_fn_w        = 1'b0;
		sh_pref_scan_setup_w = sh_active_setup_w && sh_right && (sh_amt_eff_w < 7'd86) && (sh_word_setup_w != 4'd0);
		reg_p_raddr_next_w   = reg_p_eff_w;
		reg_q_raddr_next_w   = reg_q_eff_w;
		reg_p_rchunk_next_w  = chunk_q;
		reg_q_rchunk_next_w  = chunk_q;
		wb_mask_next_rnd_w   = setup_step_w ? step2_sh_rnd_setup_w : ex_rnd_fp_bcd_q;
		wb_mask_next_mode_w  = setup_step_w ? wb_mask_mode_setup_w : wb_mask_mode_q;
		wb_mask_next_chunk_w = chunk_q;
		if (setup_step_w) begin
			wb_mask_next_chunk_w = urom_ctrl.alu_wb_ch1 ? 4'd1
			                     : (exec_dir_down_setup_w ? 4'd10 : 4'd0);
		end else if (exec_step_w && !fmod_fast_q) begin
			case (exec_phase_q)
				EPH_PREF: wb_mask_next_chunk_w = exec_dir_down_q ? 4'd10 : 4'd0;
				EPH_CMP:  wb_mask_next_chunk_w = 4'd0;
				default:  wb_mask_next_chunk_w = chunk_step_w;
			endcase
		end
		if (snap_freeze) begin
			if (snap_rd_en) begin
				reg_p_raddr_next_w  = snap_idx[4:2];
				reg_p_rchunk_next_w = (snap_byte_cidx_w > 4'd10) ? 4'd10 : snap_byte_cidx_w;
			end else begin
				reg_p_raddr_next_w  = 3'd5;
				reg_p_rchunk_next_w = 4'd0;
			end
			reg_q_rchunk_next_w = 4'd0;
		end else if (mul_zskip_wait_w) begin
			reg_q_raddr_next_w  = 3'd1;
			reg_q_rchunk_next_w = mul_b_chk_q;
		end else if (setup_step_w) begin
			reg_p_raddr_next_w = reg_p_sel;
			reg_q_raddr_next_w = urom_ctrl.is_mul_step_s1 ? 3'd1 : reg_q_sel;
			if (exec_need_pref_setup_w) begin
				if (sh_pref_scan_setup_w) begin
					reg_p_rchunk_next_w = 4'd0;
					reg_q_rchunk_next_w = 4'd0;
				end else begin
					reg_p_rchunk_next_w = exec_dir_down_setup_w ? ((wb_m_sel_setup_w == WBM_BCD_SP) ? 4'd10 : 4'(4'd10 - sh_word_setup_w)) : sh_word_setup_w;
					reg_q_rchunk_next_w = (exec_dir_down_setup_w && urom_ctrl.is_mul_fin_lzc2 && !r75_q[2]) ? 4'd10
					                    : (exec_dir_down_setup_w ? 4'(4'd10 - sh_word_setup_w) : sh_word_setup_w);
				end
			end else if (wb_cov3_setup_w || wb_cov14_setup_w) begin
				reg_p_rchunk_next_w = 4'd0;
				reg_q_rchunk_next_w = 4'd0;
			end else begin
				ch0_w = urom_ctrl.alu_wb_ch1 ? 4'd1
				      : (exec_dir_down_setup_w ? 4'd10 : 4'd0);
				if (urom_ctrl.bcd_sp0_m)
					reg_p_rchunk_next_w = 4'd9;
				else if (urom_ctrl.is_alu_a_rnd_m)
					reg_p_rchunk_next_w = 4'd2;
				else
					reg_p_rchunk_next_w = ch0_w;

				if (urom_ctrl.is_mul_step_s1)
					reg_q_rchunk_next_w = mul_b_chk_q;
				else if (urom_ctrl.is_alu_b_pi2_s1)
					reg_q_rchunk_next_w = 4'd2;
				else if (exec_dir_down_setup_w && urom_ctrl.is_mul_fin_lzc2 && !r75_q[2])
					reg_q_rchunk_next_w = 4'd9;
				else
					reg_q_rchunk_next_w = ch0_w;
			end
		end else if (exec_step_w && !fmod_fast_q) begin
			if (exec_phase_q == EPH_PREF) begin
				if (pref_scan_cont_w) begin
					reg_p_rchunk_next_w = chunk_p1_w;
					reg_q_rchunk_next_w = chunk_p1_w;
				end else begin
					exec_ch_base_w = exec_dir_down_q ? 4'd10 : 4'd0;
					use_exec_fn_w  = 1'b1;
				end
			end else if (exec_phase_q == EPH_CMP) begin
				if (chunk_q != 4'd10) begin
					reg_p_rchunk_next_w = chunk_p1_w;
					reg_q_rchunk_next_w = chunk_p1_w;
				end else if (cmp_wb_needed_w) begin
					exec_ch_base_w = 4'd0;
					use_exec_fn_w  = 1'b1;
				end
			end else if ((exec_phase_q == EPH_MAIN) && !exec_main_last_w) begin
				if (wb_mem_raw_we_exec_w && (chunk_q >= 4'd10)) begin
					reg_p_rchunk_next_w = (a_is_nan_w && (wb_mem_raw_sel_exec_w == WBMRAW_RND_INT))
					                    ? (~chunk_q + 4'd4) : 4'd10;
					reg_q_rchunk_next_w = 4'd10;
				end else begin
					exec_ch_base_w = chunk_step_w;
					use_exec_fn_w  = 1'b1;
				end
			end
			if (use_exec_fn_w) begin
				reg_q_raddr_next_w  = ex_mul_step_s1_q ? 3'd1 : reg_q_eff_w;
				reg_p_rchunk_next_w = (p_plus2_q && (exec_ch_base_w >= 4'd9)) ? 4'd10 : 4'(exec_ch_base_w + p_off_q);
				reg_q_rchunk_next_w = ex_mul_step_s1_q ? mul_b_chk_q
				                    : ((q_plus2_q && (exec_ch_base_w >= 4'd9)) ? 4'd10 : 4'(exec_ch_base_w + q_off_q));
			end
		end
	end

`ifdef VERILATOR
	initial begin
		fmod_a_q  = 64'd0;
		fmod_b_q  = 64'd0;
		wb_alu_carry1_q = 1'b0; ph_w75_q = 1'b0; reg_p_sel_q = 3'd0;
		alu_a_sel_q = ALUA_REG_P; alu_b_sel_q = ALUB_REG_Q; alu_const_sel_q = ALUC_ZERO;
		alu_sub_q = 1'b0; alu_cin_q = 1'b0; sh_right_q = 1'b0;
		wb_mask_mode_q = 3'd0;
		wb_sh_c1_b2_val_q = 1'b0;
		wb_sh_msb_ov_static_q = 1'b0;
		ex_rnd_fp_bcd_q = 1'b0;
		ex_bcd_operr_q = 1'b0;
		int_ovf_q = 1'b0; int_nz_lo_q = 1'b0;
		wb_m_sel_q = WBM_IMM; imm_c10_q = 6'd0; imm_fill_q = 1'b0;
		wb_mem_raw_sel_q = 3'd0;
		sh_amt_q = 7'd0;
		lzc_abs24_q = 24'd0;
		sh_fill_bit_q = 1'b0;
		sh_norm_p0_q = 1'b0;
		exp_b_zero_q = 1'b1; fmod_a_zero_q = 1'b1;
		cmp_e_gt_q = 1'b0; cmp_e_eq_q = 1'b0; cmp_e_lt_q = 1'b0;
		bcd_e_bin_hi2_q = 2'd0; bcd_tz_nib_q = 5'd0;
		exec_dir_down_q = 1'b0;
		pipe_sh8_q = 8'd0; pipe_p8_q = 8'd0; pipe_p2_q = 6'd0;
		pipe_q8_q = 8'd0; pipe_q2_q = 8'd0; pipe_q3_hi3_q = 3'd0;
		q10_tmp_q = 1'b0;
		alu_carry_q = 1'b0; alu_zero_lo_q = 1'b0; alu_ge_q = 1'b0; alu_zero_76_q = 1'b0; alu_bit86_q = 1'b0;
		alu_b10_q = 1'b0; alu_bit32_q = 1'b0; alu_prev3_q = 3'd0; alu_prev7_q = 7'd0;
		scratch28_q = 28'd0; sh_c2_top4_q = 4'd0; wb_41_39_q = 3'd0; q_41_39_q = 3'd0;
		sh_sticky_q = 1'b0; sh_out9_nz_q = 1'b0; sh_bcd_lo_nz_q = 1'b0;
		sh_grs3_q = 3'd0; sh_bcd_lo4_q = 4'd0; sh_62_60_q = 4'd0;
		sh_nz_c1_q = 1'b0; sh_nz_c0_q = 1'b0; neg_exp_inc_setup_q = 1'b0;
		lzc_acc_q = 7'd86; lzc_found_q = 1'b0;
		wb_rf_we_lat_q = 1'b0; wb_operr_lat_q = 1'b0;
		w_hi57_nz_setup_q = 1'b0; w_b2_b1_setup_q = 2'd0;
		pre_c75_q = 1'b0; pre_reg_nz86_q = 8'd0;
	end
`endif

	always_ff @(posedge clk) begin
		if (reset) begin
			lzc_q <= 7'd0; fmod_fast_q <= 1'b0; cordic_init_zero_q <= 1'b0;
			wb_a_we_q <= 1'b0; wb_rf_we_base_q <= 1'b0; wb_mem_raw_we_q <= 1'b0;
			exec_phase_q <= EPH_MAIN; chunk_q <= 4'd0;
		end else begin
			if (lzc_we_w && (wb_mem_raw_we_exec_w ? ((exec_phase_q == EPH_MAIN) && (chunk_q == 4'd10)) : exec_fin_w)) lzc_q <= lzc_cnt;

			if (abort) begin
				lzc_q              <= 7'd0;
				fmod_fast_q        <= 1'b0;
				cordic_init_zero_q <= 1'b0;
			end else if (snap_freeze) begin
				cordic_init_zero_q <= 1'b0;
				if (snap_ring_shift_w) lzc_q <= snap_ring3_next_w[18:12];
				if (snap_we && (snap_idx == 6'd31)) begin
					fmod_fast_q <= snap_wdata[30];
					if (snap_wdata[30]) exec_phase_q <= EPH_MAIN;
				end
			end else if (cmd_launch_w) begin
				fmod_fast_q        <= 1'b0;
				cordic_init_zero_q <= 1'b0;
			end else if (setup_step_w) begin
				fmod_fast_q        <= fmod_fast_w;
				cordic_init_zero_q <= urom_ctrl.is_cordic_init && (cls_a == CLS_ZERO);
				wb_a_we_q          <= wb_a_we;
			cw_n_op4_q         <= (urom_ctrl.s0.cw_n_op == 3'd4);
				wb_rf_we_base_q    <= wb_rf_we;
				wb_mem_raw_we_q    <= wb_mem_raw_we;
				if (wb_cov3_setup_w || wb_cov14_setup_w) begin
					exec_phase_q <= EPH_CMP; chunk_q <= 4'd0;
				end else if (exec_need_pref_setup_w) begin
					exec_phase_q <= EPH_PREF; chunk_q <= 4'd0;
				end else begin
					exec_phase_q <= EPH_MAIN;
					chunk_q      <= urom_ctrl.alu_wb_ch1 ? 4'd1
					              : (exec_dir_down_setup_w ? 4'd10 : 4'd0);
				end
			end else if (exec_step_w) begin
				if (fmod_fast_q) begin
					if (fmod_done_q) fmod_fast_q <= 1'b0;
				end else begin
					if (exec_phase_q == EPH_PREF) begin
						if (pref_scan_cont_w) begin
							chunk_q <= chunk_p1_w;
						end else begin
							exec_phase_q <= EPH_MAIN;
							chunk_q      <= exec_dir_down_q ? 4'd10 : 4'd0;
						end
					end else if (exec_phase_q == EPH_CMP) begin
						if (chunk_q != 4'd10) begin
							chunk_q <= chunk_p1_w;
						end else if (cmp_wb_needed_w) begin
							exec_phase_q <= EPH_MAIN;
							chunk_q      <= 4'd0;
						end
					end else if (!exec_fin_w) begin
						chunk_q <= chunk_step_w;
					end
					if (exec_fin_w && (urom_ctrl.s0.misc_act == 2'd1) && (urom_word.imm12[1:0] == 2'd0))
						lzc_q <= exp_alu18_abs76_w;
				end
			end
		end
	end

	always @(posedge clk) begin
		exp_b_zero_q  <= (exp_b == 17'sd0);
		if (setup_step_w) lzc_abs24_q <= (urom_ctrl.s0.lzc_hi_mode_base == 2'd2) ? {exp_alu18_w[16:0], 7'd0} : exp_alu24_w;
		fmod_a_zero_q <= !fmod_a64_nz_w;
		if (setup_step_w) begin
				logic mul_fin_lsb_w;

				mul_fin_lsb_w        = wb_mul_fin_lsb0 ? 1'b0 : (urom_ctrl.is_div_fin_grp ? div_ge_q : r75_q[reg_q_sel]);

				reg_p_sel_q          <= reg_p_sel;
				rdata_mode_q         <= rdata_mode_setup_w;
				fmovecr_gs1_q        <= fmovecr_gs1_setup_w;
				wb_sh_use_q_q        <= sh_use_q_w;
				alu_a_sel_q          <= alu_a_sel_setup_w;
				alu_b_sel_q          <= alu_b_sel;
				ex_lzc_sel_q         <= urom_ctrl.lzc_sel;
				wb_m_sel_q           <= wb_m_sel_setup_w;
				case (bcd_sp1_setup_w ? 2'd1 : imm_ov_code)
					2'd1:    begin imm_c10_q <= 6'h00; imm_fill_q <= 1'b0; end
					2'd2:    begin imm_c10_q <= 6'h20; imm_fill_q <= 1'b0; end
					2'd3:    begin imm_c10_q <= 6'h3F; imm_fill_q <= 1'b1; end
					default: begin imm_c10_q <= {urom_ctrl.imm_m_base[3:0], {2{urom_ctrl.imm_m_base[4]}}}; imm_fill_q <= urom_ctrl.imm_m_base[4]; end
				endcase
				wb_sh_c1_b2_val_q    <= (urom_ctrl.s0.sh_c1_b2_mode == 2'd1) ? b_hi2_q[0]
				                      : ((urom_ctrl.s0.sh_c1_b2_mode == 2'd2) ? mul_fin_lsb_w : 1'b0);
				case (urom_ctrl.s0.sh_msb_ov_sel)
					3'd2:    wb_sh_msb_ov_static_q <= ph_aux_q[12];
					3'd3:    wb_sh_msb_ov_static_q <= mul_lo_lsb_q;
					3'd4:    wb_sh_msb_ov_static_q <= ph_w75_q;
					default: wb_sh_msb_ov_static_q <= 1'b1;
				endcase
				wb_mem_raw_sel_q     <= wb_mem_raw_sel;

				alu_const_sel_q      <= alu_const_sel_setup_w;
				alu_sub_q            <= alu_sub_setup_w;
				alu_cin_q            <= alu_cin_setup_w;
				sh_right_q           <= sh_right_setup_w;
				wb_mask_mode_q       <= wb_mask_mode_setup_w;
				ex_rnd_fp_bcd_q      <= step2_sh_rnd_setup_w;
				ex_bcd_operr_q       <= rnd_idle_w && urom_ctrl.is_bcd_pack_init && (urom_ctrl.step_id == 4'd7) && (cmd_k_factor_q <= 7'sd0) && bcd_nd_gt17_w;
				sh_amt_q             <= sh_amt_eff_w;
				sh_fill_bit_q        <= sh_fill_bit_w;
				if (urom_ctrl.is_step0 || (urom_ctrl.s0.sh_diff_sel == 3'd1)) begin
					cmp_e_gt_q           <= cmp_e_gt_w;
					cmp_e_eq_q           <= cmp_e_eq_w;
					cmp_e_lt_q           <= cmp_e_lt_w;
				end
				if (urom_ctrl.is_bcd_unp_init && (urom_ctrl.step_id == 4'd1))
					bcd_tz_nib_q <= 5'd16;

				exec_dir_down_q      <= exec_dir_down_setup_w;
				alu_carry_q          <= step2_rnd_int_q ? sign_a : (alu_sub_comb ? !alu_cin_comb : alu_cin_comb);
				alu_zero_lo_q        <= 1'b1;
				lzc_acc_q            <= 7'd86;
				lzc_found_q          <= 1'b0;
				sh_sticky_q          <= 1'b0;
				sh_out9_nz_q         <= 1'b0;
				sh_bcd_lo_nz_q       <= 1'b0;
				sh_grs3_q            <= 3'd0;
				sh_bcd_lo4_q         <= 4'd0;
				sh_62_60_q           <= 4'd0;
				sh_nz_c1_q           <= 1'b0;
				sh_nz_c0_q           <= 1'b0;
				wb_rf_we_lat_q       <= 1'b0;
				wb_operr_lat_q       <= 1'b0;
				w_hi57_nz_setup_q    <= w_hi57_nz_w;
				w_b2_b1_setup_q      <= w_b2_b1_q;
				pre_c75_q            <= r75_q[2];
				neg_exp_inc_setup_q  <= neg_exp_inc_w;
				begin
					logic [3:0] sh_off_s_w;
					logic       use_sh_p_s_w, use_sh_q_s_w, p_plus2_s_w, q_plus2_s_w;
					sh_off_s_w   = sh_right_setup_w ? (sh_word_setup_w + 4'd1) : (~sh_word_setup_w);
					use_sh_p_s_w = sh_active_setup_w && !sh_use_q_w && (sh_amt_eff_w != 7'd0);
					use_sh_q_s_w = sh_active_setup_w &&  sh_use_q_w && (sh_amt_eff_w != 7'd0);
					p_plus2_s_w  = !use_sh_p_s_w && !urom_ctrl.bcd_sp0_m && urom_ctrl.is_alu_a_rnd_m;
					q_plus2_s_w  = !use_sh_q_s_w && urom_ctrl.is_alu_b_pi2_s1;
					p_plus2_q    <= p_plus2_s_w;
					q_plus2_q    <= q_plus2_s_w;
					p_off_q      <= use_sh_p_s_w ? sh_off_s_w : (urom_ctrl.bcd_sp0_m ? 4'hF : (p_plus2_s_w ? 4'd2 : 4'd0));
					q_off_q      <= use_sh_q_s_w ? sh_off_s_w : (q_plus2_s_w ? 4'd2 : ((exec_dir_down_setup_w && urom_ctrl.is_mul_fin_lzc2 && !r75_q[2]) ? 4'hF : 4'd0));
					sh_norm_p0_q <= use_sh_p_s_w && sh_right_setup_w && (sh_word_setup_w == 4'd0);
				end
				pre_reg_nz86_q       <= reg_nz86_w;
			end else if (exec_step_w && !fmod_fast_q) begin
				if (exec_phase_q == EPH_PREF) begin
					if (pref_scan_cont_w) begin
						sh_sticky_q <= sh_sticky_q || (sh_rd_val8_w != 8'd0);
					end else begin
						pipe_sh8_q <= sh_rd_val8_w;
						pipe_q8_q  <= reg_q8_raw;
					end
				end else if (exec_phase_q == EPH_CMP) begin
					if (chunk_q != 4'd10) begin
						alu_carry_q <= alu_sum9[8];
						if (chunk_q == 4'd1)      alu_zero_lo_q <= (alu_sum8[7:2] == 6'd0);
						else if (chunk_q >= 4'd2) alu_zero_lo_q <= alu_zero_lo_q && (alu_sum8 == 8'd0);
					end else begin
						alu_ge_q       <= alu_ge_now_w;
						alu_zero_76_q  <= alu_zero_76_now_w;
						alu_bit86_q    <= alu_bit86_now_w;
						wb_rf_we_lat_q <= cmp_pass_we_w;
						wb_operr_lat_q <= cmp_pass_operr_w;
						if (cmp_wb_needed_w) begin
							alu_carry_q   <= alu_sub_q ? !alu_cin_q : alu_cin_q;
							alu_zero_lo_q <= 1'b1;
						end
					end
				end else begin
					if (!(wb_mem_raw_we_exec_w && (chunk_q >= 4'd10))) begin
						pipe_sh8_q <= ((wb_m_sel_q == WBM_BCD_SP) && (bcd_sp_sel_q == 2'd0))
						            ? reg_p8 : (sh_right_q ? sh_hi8_raw_w : sh_lo8_raw_w);
						pipe_p8_q  <= ((wb_m_sel_q == WBM_BCD_SP) && (bcd_sp_sel_q == 2'd0)) ? pipe_sh8_q : reg_p8_raw;
						pipe_p2_q  <= pipe_p8_q[7:2];
						pipe_q8_q  <= reg_q8_raw;
						pipe_q2_q  <= pipe_q8_q;
						pipe_q3_hi3_q <= pipe_q2_q[7:5];
					end else if (a_is_nan_w && (wb_mem_raw_sel_exec_w == WBMRAW_RND_INT)) begin
						pipe_p8_q <= reg_p8_raw;
					end

					if (urom_ctrl.is_bcd_unp_init && (urom_ctrl.step_id == 4'd1) && bcd_tz_nib_q[4] &&
					    ((chunk_q <= 4'd3) || ((chunk_q >= 4'd6) && (chunk_q <= 4'd9)))) begin
						logic       bcd_scan_hi_w;
						logic [1:0] bcd_byte_sel_w;
						logic [7:0] bcd_byte8_w;
						bcd_scan_hi_w  = (chunk_q >= 4'd6);
						bcd_byte_sel_w = bcd_scan_hi_w ? (chunk_q[1:0] ^ 2'd2) : chunk_q[1:0];
						bcd_byte8_w    = io_ram_q[bcd_byte_sel_w*8 +: 8];
						if (bcd_byte8_w[3:0] != 4'd0)
							bcd_tz_nib_q <= {1'b0, bcd_scan_hi_w, bcd_byte_sel_w, 1'b0};
						else if (bcd_byte8_w[7:4] != 4'd0)
							bcd_tz_nib_q <= {1'b0, bcd_scan_hi_w, bcd_byte_sel_w, 1'b1};
					end
					if (urom_ctrl.is_load_b_mem && (chunk_q <= 4'd3)) begin
						logic  [3:0] bcd_d_w;
						logic [13:0] bcd_e_next_w;
						case (chunk_q[1:0])
							2'd1:    bcd_d_w = cmd_mem_hi32_q[27:24];
							2'd2:    bcd_d_w = cmd_mem_hi32_q[23:20];
							default: bcd_d_w = cmd_mem_hi32_q[19:16];
						endcase
						bcd_e_next_w = (chunk_q == 4'd0)
						             ? {10'd0, cmd_mem_hi32_q[15:12]}
						             : (({bcd_e_bin_w[10:0], 3'b000} + {bcd_e_bin_w[12:0], 1'b0}) + {10'd0, bcd_d_w});
						bcd_e_bin_hi2_q    <= bcd_e_next_w[13:12];
						scratch28_q[27:16] <= bcd_e_next_w[11:0];
					end
					if ((urom_ctrl.s0.mul_lo_op == 3'd6) || (urom_ctrl.scratch_cap_mode != 2'd0)) begin
						logic [7:0] sc_byte8_w;
						sc_byte8_w = (urom_ctrl.s0.mul_lo_op == 3'd6) ? (sh_norm_p0_q ? pipe_sh8_q : reg_p8_raw)
						           : ((urom_ctrl.scratch_cap_mode == 2'd1) ? alu_sum8 : sh_out8);
						if ((urom_ctrl.s0.mul_lo_op == 3'd6) && (chunk_q == 4'd2))
							scratch28_q[11:6] <= sc_byte8_w[5:0];
						else if (((urom_ctrl.s0.mul_lo_op == 3'd6) && (chunk_q == 4'd1)) ||
						         ((urom_ctrl.scratch_cap_mode == 2'd1) && (chunk_q == 4'd3)) ||
						         ((urom_ctrl.scratch_cap_mode == 2'd3) && (chunk_q == 4'd8)))
							scratch28_q[5:0] <= sc_byte8_w[7:2];
						else if (((urom_ctrl.scratch_cap_mode == 2'd1) && (chunk_q == 4'd4)) ||
						         ((urom_ctrl.scratch_cap_mode == 2'd3) && (chunk_q == 4'd9)))
							scratch28_q[13:6] <= sc_byte8_w;
						else if ((urom_ctrl.scratch_cap_mode == 2'd1) && (chunk_q == 4'd5))
							scratch28_q[15:14] <= sc_byte8_w[1:0];
						else if (urom_ctrl.scratch_cap_mode == 2'd2) begin
							if (chunk_q == 4'd0)      scratch28_q[7:0]  <= sc_byte8_w;
							else if (chunk_q == 4'd1) scratch28_q[15:8] <= sc_byte8_w;
						end
					end
					if (step2_rnd_int_q) begin
						logic [7:0] w_int8_w;
						logic [3:0] top_chk_w;
						logic       w_nz_w, w_msb_ov_w;
						w_int8_w   = {reg_q8_raw[1:0], pipe_q8_q[7:2]};
						top_chk_w  = (cmd_fmt_q == FMT_BYTE) ? 4'd2 : ((cmd_fmt_q == FMT_WORD) ? 4'd3 : 4'd5);
						w_nz_w     = (w_int8_w != 8'd0);
						w_msb_ov_w = w_int8_w[7] && (!sign_a || int_nz_lo_q || (w_int8_w[6:0] != 7'd0));
						if (chunk_q == 4'd1) begin
							int_ovf_q <= 1'b0; int_nz_lo_q <= 1'b0;
						end else if ((chunk_q >= 4'd2) && (chunk_q <= 4'd5)) begin
							if (chunk_q < top_chk_w)
								int_nz_lo_q <= int_nz_lo_q || w_nz_w;
							else
								int_ovf_q   <= ((chunk_q == top_chk_w) ? w_msb_ov_w : (int_ovf_q || w_nz_w)) ||
								               ((chunk_q == 4'd5) && reg_q8_raw[2]);
						end
					end
					if (chunk_q == 4'd4)      begin wb_41_39_q[0] <= wb_m8_w[7]; q_41_39_q[0] <= reg_q8_raw[7]; end
					else if (chunk_q == 4'd5) begin wb_41_39_q[2:1] <= wb_m8_w[1:0]; q_41_39_q[2:1] <= reg_q8_raw[1:0]; end
					if (chunk_q == 4'd1) q10_tmp_q <= reg_q8_raw[2];

					alu_carry_q <= alu_sum9[8];
					alu_prev3_q <= alu_sum8[7:5];
					alu_prev7_q <= alu_sum8[7:1];
					if (chunk_q == 4'd10) wb_alu_carry1_q <= alu_sum9[6];
					case (chunk_q)
						4'd1: begin
							alu_zero_lo_q <= (alu_sum8[7:2] == 6'd0);
							alu_b10_q     <= alu_sum8[2];
						end
						4'd2: begin
							alu_zero_lo_q <= (alu_sum8 == 8'd0);
						end
						4'd3: begin
							alu_zero_lo_q <= alu_zero_lo_q && (alu_sum8 == 8'd0);
						end
						4'd4: begin
							alu_zero_lo_q <= alu_zero_lo_q && (alu_sum8 == 8'd0);
						end
						4'd5: begin
							alu_zero_lo_q <= alu_zero_lo_q && (alu_sum8 == 8'd0);
							alu_bit32_q   <= alu_sum8[2];
						end
						default: if (chunk_q >= 4'd6) begin
							alu_zero_lo_q <= alu_zero_lo_q && (alu_sum8 == 8'd0);
						end
					endcase

					case (chunk_q)
						4'd0: begin
							sh_sticky_q    <= sh_sticky_c0_w;
							sh_out9_nz_q   <= (sh_out8 != 8'd0);
							sh_grs3_q[0]   <= (sh_out8 != 8'd0);
							sh_bcd_lo_nz_q <= (sh_out8 != 8'd0);
							sh_nz_c0_q     <= (sh_out8 != 8'd0);
						end
						4'd1: begin
							sh_out9_nz_q   <= sh_out9_nz_q || (sh_out8[1:0] != 2'd0);
							sh_grs3_q      <= {sh_out8[1], sh_out8[0], sh_grs3_q[0]};
							sh_bcd_lo_nz_q <= sh_bcd_lo_nz_q || (sh_out8 != 8'd0);
							sh_nz_c1_q     <= (sh_out8 != 8'd0);
						end
						4'd2: begin
							sh_bcd_lo_nz_q <= sh_bcd_lo_nz_q || (sh_out8 != 8'd0);
							sh_nz_c1_q     <= sh_nz_c1_q || (sh_out8 != 8'd0);
						end
						4'd3: begin
							sh_bcd_lo4_q   <= {sh_out8[5:3], ((sh_out8[2:0] != 3'd0) || sh_bcd_lo_nz_q)};
							sh_nz_c1_q     <= sh_nz_c1_q || (sh_out8 != 8'd0);
						end
						4'd4: begin
							sh_nz_c1_q     <= sh_nz_c1_q || (sh_out8 != 8'd0);
						end
						4'd5: begin
							sh_nz_c1_q     <= sh_nz_c1_q || (sh_out8 != 8'd0);
						end
						4'd6: begin
							sh_nz_c1_q     <= sh_nz_c1_q || (sh_out8 != 8'd0);
						end
						4'd7: begin
							sh_62_60_q     <= {sh_out8[6], sh_out8[5], sh_out8[4], (sh_out8[3:0] != 4'd0)};
							sh_c2_top4_q[1:0] <= sh_out8[7:6];
						end
						4'd8: begin
							sh_c2_top4_q[3:2] <= sh_out8[1:0];
						end
						4'd9: ;
						4'd10: ;
						default: ;
					endcase

					if (chunk_q <= 4'd10) begin
						lzc_acc_q <= lzc_next_w;
						if (lzc_hit8_w) lzc_found_q <= 1'b1;
					end
				end

				if (exec_fin_w) begin
					if (urom_ctrl.s0.misc_act == 2'd2)
						ph_w75_q <= r75_q[4];
				end
			end else if (substep_advance_w && !fmod_fast_q && urom_ctrl.is_bcd_fin_step) begin
				begin
					logic [3:0] bcd_fin_nib_w, bcd_fin_inc_w;
					bcd_fin_nib_w = (urom_word.imm12[2:0] == 3'd2) ? {1'b0, scratch28_q[14:12]}
					              : ((urom_word.imm12[2:0] == 3'd3) ? scratch28_q[11:8] : scratch28_q[7:4]);
					bcd_fin_inc_w = bcd_fin_nib_w + 4'd1;
					if (urom_word.imm12[2:0] == 3'd0)
						{scratch28_q[16], scratch28_q[14:4]} <= {cw_n_q[23], 11'd0};
					else if (!exp_alu24_w[23]) begin
						if (urom_word.imm12[2:0] == 3'd2)      scratch28_q[14:12] <= bcd_fin_inc_w[2:0];
						else if (urom_word.imm12[2:0] == 3'd3) scratch28_q[11:8]  <= bcd_fin_inc_w;
						else if (urom_word.imm12[2:0] == 3'd4) scratch28_q[7:4]   <= bcd_fin_inc_w;
					end
				end
			end
			if (mlab_we_w && (mlab_waddr_w == 3'd4) && snap_freeze) begin
				case (mlab_wchunk_w)
					4'd1: scratch28_q[5:0]   <= mlab_wdata_w[7:2];
					4'd2: scratch28_q[13:6]  <= mlab_wdata_w;
					4'd3: scratch28_q[21:14] <= mlab_wdata_w;
					4'd4: scratch28_q[27:22] <= mlab_wdata_w[5:0];
					default: ;
				endcase
			end
	end

	wire _unused_ok = &{1'b0, cmd_is_fsincos_q, alu_sum9[7], cw_n_q[23:17], cmd_cos_fp_q, cw_add_res,
		urom_ctrl.is_fmod_init, urom_ctrl.is_frem_adj, urom_ctrl.is_log_split, urom_ctrl.s0.sh_rd_en,
		urom_ctrl.cmp_lhs_is_b, urom_word.spare9, urom_word.apu_op,
		sign_w, cls_c, cls_w, exp_alu24_w[23:18], w_top4_q, reg_q8_raw[7:0], exp_alu18_w[17],
		alu_bit86_q, sh_62_60_q, urom_ctrl.is_bcd_pack_fin, urom_ctrl.is_step_ge2};

endmodule
