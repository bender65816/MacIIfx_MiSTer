// Clean-sheet Motorola MC68882 Floating-Point Coprocessor top-level wrapper.
// Drop-in pin-compatible replacement for rtl/iifx_machine.sv (FC=7, CpID=001).

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE BALANCED" *)
module mc68882_top
	import mc68882_pkg::*;
#(
	parameter bit FPU_MODEL = 1'b1 // 0 = MC68881, 1 = MC68882
) (
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        reset,

	// MC68030 CPU-Space Coprocessor Bus (/SELFPU)
	input  wire        fpu_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire  [4:0] cpu_addr,
	input  wire [31:0] cpu_wdata,
	output wire [31:0] fpu_rdata,
	output wire        fpu_dsack0_n,
	output wire        fpu_dsack1_n
);

	logic         [6:0] biu_raddr;
	logic        [79:0] biu_rdata;
	logic               biu_we;
	logic         [6:0] biu_waddr;
	logic        [79:0] biu_wdata;
	logic         [7:0] fp_valid_mask;
	logic               fp_reset_null;

	logic         [6:0] apu_raddr_a;
	logic         [6:0] apu_raddr_b;
	logic        [79:0] apu_rdata_a;
	logic        [79:0] apu_rdata_b;
	logic               apu_we;
	logic         [6:0] apu_waddr;
	logic        [79:0] apu_wdata;
	logic         [9:0] urom_addr;
	fpu_uword_t         urom_word;

	logic               apu_abort;
	logic               cmd_valid;
	fpu_cmd_kind_e      cmd_kind;
	logic         [6:0] cmd_opmode;
	logic         [2:0] cmd_fmt;
	logic         [2:0] cmd_src_fp;
	logic         [2:0] cmd_dst_fp;
	logic         [2:0] cmd_cos_fp;
	logic               cmd_is_fsincos;
	logic signed  [6:0] cmd_k_factor;
	logic        [95:0] cmd_mem_raw;
	logic         [1:0] fpcr_rnd_mode;
	logic         [1:0] fpcr_rnd_prec;

	logic               apu_busy;
	logic               apu_done;
	logic         [7:0] apu_dst_mask;
	logic        [95:0] res_mem_raw;
	logic         [3:0] res_cc;
	logic               res_cc_we;
	logic         [7:0] res_quot;
	logic               res_quot_we;
	logic         [7:0] res_exc;
	logic         [4:0] res_aexc;

	logic               snap_freeze;
	logic         [4:0] snap_idx;
	logic        [31:0] snap_rdata;
	logic               snap_we;
	logic        [31:0] snap_wdata;
	logic               snap_resume;

	mc68882_reg_rom u_reg_rom (
		.clk           (clk_40),
		.reset         (reset),
		.biu_raddr     (biu_raddr),
		.biu_rdata     (biu_rdata),
		.biu_we        (biu_we),
		.biu_waddr     (biu_waddr),
		.biu_wdata     (biu_wdata),
		.apu_raddr_a   (apu_raddr_a),
		.apu_raddr_b   (apu_raddr_b),
		.apu_rdata_a   (apu_rdata_a),
		.apu_rdata_b   (apu_rdata_b),
		.apu_we        (apu_we),
		.apu_waddr     (apu_waddr),
		.apu_wdata     (apu_wdata),
		.fp_valid_mask (fp_valid_mask),
		.fp_reset_null (fp_reset_null),
		.urom_addr     (urom_addr),
		.urom_word     (urom_word)
	);

	mc68882_apu u_apu (
		.clk            (clk_40),
		.reset          (reset),
		.abort          (apu_abort),
		.cmd_valid      (cmd_valid),
		.cmd_kind       (cmd_kind),
		.cmd_opmode     (cmd_opmode),
		.cmd_fmt        (cmd_fmt),
		.cmd_src_fp     (cmd_src_fp),
		.cmd_dst_fp     (cmd_dst_fp),
		.cmd_cos_fp     (cmd_cos_fp),
		.cmd_is_fsincos (cmd_is_fsincos),
		.cmd_k_factor   (cmd_k_factor),
		.cmd_mem_raw    (cmd_mem_raw),
		.fpcr_rnd_mode  (fpcr_rnd_mode),
		.fpcr_rnd_prec  (fpcr_rnd_prec),
		.apu_busy       (apu_busy),
		.apu_done       (apu_done),
		.apu_dst_mask   (apu_dst_mask),
		.res_mem_raw    (res_mem_raw),
		.res_cc         (res_cc),
		.res_cc_we      (res_cc_we),
		.res_quot       (res_quot),
		.res_quot_we    (res_quot_we),
		.res_exc        (res_exc),
		.res_aexc       (res_aexc),
		.apu_raddr_a    (apu_raddr_a),
		.apu_raddr_b    (apu_raddr_b),
		.apu_rdata_a    (apu_rdata_a),
		.apu_rdata_b    (apu_rdata_b),
		.apu_we         (apu_we),
		.apu_waddr      (apu_waddr),
		.apu_wdata      (apu_wdata),
		.urom_addr      (urom_addr),
		.urom_word      (urom_word),
		.snap_freeze    (snap_freeze),
		.snap_idx       (snap_idx),
		.snap_rdata     (snap_rdata),
		.snap_we        (snap_we),
		.snap_wdata     (snap_wdata),
		.snap_resume    (snap_resume)
	);

	mc68882_cir_biu #(
		.FPU_MODEL (FPU_MODEL)
	) u_cir_biu (
		.clk            (clk_40),
		.reset          (reset),
		.fpu_cs         (fpu_cs),
		.cpu_as_n       (cpu_as_n),
		.cpu_ds_n       (cpu_ds_n),
		.cpu_rw         (cpu_rw),
		.cpu_siz        (cpu_siz),
		.cpu_addr       (cpu_addr),
		.cpu_wdata      (cpu_wdata),
		.fpu_rdata      (fpu_rdata),
		.fpu_dsack0_n   (fpu_dsack0_n),
		.fpu_dsack1_n   (fpu_dsack1_n),
		.biu_raddr      (biu_raddr),
		.biu_rdata      (biu_rdata),
		.biu_we         (biu_we),
		.biu_waddr      (biu_waddr),
		.biu_wdata      (biu_wdata),
		.fp_valid_mask  (fp_valid_mask),
		.fp_reset_null  (fp_reset_null),
		.apu_abort      (apu_abort),
		.cmd_valid      (cmd_valid),
		.cmd_kind       (cmd_kind),
		.cmd_opmode     (cmd_opmode),
		.cmd_fmt        (cmd_fmt),
		.cmd_src_fp     (cmd_src_fp),
		.cmd_dst_fp     (cmd_dst_fp),
		.cmd_cos_fp     (cmd_cos_fp),
		.cmd_is_fsincos (cmd_is_fsincos),
		.cmd_k_factor   (cmd_k_factor),
		.cmd_mem_raw    (cmd_mem_raw),
		.fpcr_rnd_mode  (fpcr_rnd_mode),
		.fpcr_rnd_prec  (fpcr_rnd_prec),
		.apu_busy       (apu_busy),
		.apu_done       (apu_done),
		.apu_dst_mask   (apu_dst_mask),
		.res_mem_raw    (res_mem_raw),
		.res_cc         (res_cc),
		.res_cc_we      (res_cc_we),
		.res_quot       (res_quot),
		.res_quot_we    (res_quot_we),
		.res_exc        (res_exc),
		.res_aexc       (res_aexc),
		.snap_freeze    (snap_freeze),
		.snap_idx       (snap_idx),
		.snap_rdata     (snap_rdata),
		.snap_we        (snap_we),
		.snap_wdata     (snap_wdata),
		.snap_resume    (snap_resume)
	);

	wire _unused_clk80 = clk_80;

endmodule
