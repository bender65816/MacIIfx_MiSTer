// Motorola MC68030 Top-Level Microprocessor (CPU + On-Die PMMU + 256B I$ + 256B D$ + BIU).
// Parameterizable across MC68020 (CPU_MODEL=0), MC68EC030 (CPU_MODEL=1), and MC68030 (CPU_MODEL=2).
// Reference: Motorola MC68030 Enhanced 32-Bit Microprocessor User's Manual (MC68030UM/AD).

module mc68030_top
	import mc68030_pkg::*;
#(
	parameter int CPU_MODEL           = MODEL_MC68030,
	parameter bit ENABLE_PMMU         = (CPU_MODEL == MODEL_MC68030),
	parameter bit ENABLE_DCACHE       = (CPU_MODEL != MODEL_MC68020),
	parameter bit PCREL_PROGRAM_SPACE = 1'b1
) (
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               ce,
	input  wire               reset_n_i,
	output wire               reset_n_oe,

	// MC68030 synchronous/asynchronous bus pins
	output wire        [31:0] a,
	output wire         [2:0] fc,
	output wire         [1:0] siz,
	output wire               rw,
	output wire               rmc_n,
	output wire               as_n,
	output wire               ds_n,
	output wire               dben_n,
	output wire               ecs_n,
	output wire               ocs_n,
	output wire               ciout_n,
	output wire               cbreq_n,
	output wire               bus_oe,
	output wire        [31:0] d_o,
	output wire               d_oe,
	input  wire        [31:0] d_i,
	input  wire               dsack0_n,
	input  wire               dsack1_n,
	input  wire               sterm_n,
	input  wire               berr_n,
	input  wire               halt_n,
	input  wire               avec_n,
	input  wire               ciin_n,
	input  wire               cback_n,
	input  wire               br_n,
	output wire               bg_n,
	input  wire               bgack_n,
	input  wire         [2:0] ipl_n,
	output wire               ipend_n,
	input  wire               cdis_n,
	input  wire               mmudis_n,
	output wire               refill_n,
	output wire               status_n,

	// External DMA physical-address D-cache snoop invalidation
	input  wire               snoop_we,
	input  wire        [31:0] snoop_addr,

	// Debug & differential lockstep retirement port
	output wire        [31:0] dbg_pc,
	output wire        [15:0] dbg_sr,
	output wire               dbg_halted,
	output wire               retire_valid,
	output wire        [31:0] retire_pc,
	output wire        [15:0] retire_ir,
	output wire        [15:0] retire_sr,
	output wire [18*32-1:0]   retire_regs
);

	wire reset = ~reset_n_i;

	// Architectural control registers (SR, VBR, CACR, CAAR, SFC, DFC)
	logic [15:0] sr_q;
	logic [31:0] vbr_q, cacr_q, caar_q;
	logic  [2:0] sfc_q, dfc_q;
	logic        halted_q;

	initial begin
		sr_q     = 16'h2700;
		vbr_q    = 32'h0000_0000;
		cacr_q   = 32'h0000_0000;
		caar_q   = 32'h0000_0000;
		sfc_q    = 3'd0;
		dfc_q    = 3'd0;
		halted_q = 1'b0;
	end

	// Submodule interconnect wires
	dec_entry_t        dec_entry;
	uword_t            uword;
	wire        [10:0] upc_cur;
	wire        [47:0] upc_save_state;

	wire               ifetch_req, ifetch_ready, ifetch_berr;
	wire        [31:0] ifetch_la;
	wire         [2:0] ifetch_fc;
	wire        [31:0] ifetch_rdata;

	wire               pipe_ir_valid, pipe_ir_fault, pipe_ext16_valid, pipe_ext32_valid, pipe_ext_fault;
	wire        [15:0] pipe_ir, pipe_ext16, pipe_stage_b, pipe_stage_c;
	wire        [31:0] pipe_ir_pc, pipe_ext32, pipe_stage_b_addr;
	wire        [31:0] au_out, mar_out;

	wire        [31:0] rf_a_rdata, rf_b_rdata;
	wire [18*32-1:0]   dbg_arch_regs;

	wire        [31:0] eu_res_lo, eu_res_hi;
	wire         [4:0] eu_ccr_out;
	wire         [3:0] movem_reg_idx;
	wire               movem_mask_nz, eu_busy, eu_div_zero, eu_div_ovf, eu_chk_trap, ir_cc_true;

	wire               lu_hit, lu_ci, lu_fault_berr, lu_fault_wp, lu_need_walk;
	wire        [31:0] lu_pa, pmmu_dout_lo, pmmu_dout_hi;
	wire               pmmu_cfg_err, pmmu_walk_done, pmmu_walk_fault, pmmu_walk_long_desc;
	wire               pmmu_walk_need_um, pmmu_tc_enable;

	wire               dmem_ready, dmem_berr, dmem_avec, wpb_empty, late_fault_valid;
	wire        [31:0] dmem_rdata, fault_addr_out, fault_wdata_out;
	wire        [15:0] fault_ssw_out;
	wire        [71:0] wpb_save_state;
	wire         [2:0] ipl_level;
	wire               nmi_pend;

	wire dmem_active = (uword.mem_op != MEM_NOP);
	wire [2:0] dmem_fc_sel = (uword.mem_op == MEM_RD_PROG)      ? (PCREL_PROGRAM_SPACE ? {1'b0, sr_q[13], 2'b10}[2:0] : {1'b0, sr_q[13], 1'b1}) :
	                         (uword.mem_op == MEM_RD_SUPV_DATA ||
	                          uword.mem_op == MEM_WR_SUPV_DATA) ? 3'b101 :
	                         (uword.mem_op == MEM_RD_SFC)       ? sfc_q  :
	                         (uword.mem_op == MEM_WR_DFC)       ? dfc_q  :
	                         (uword.mem_op == MEM_CIR_RD ||
	                          uword.mem_op == MEM_CIR_WR ||
	                          uword.mem_op == MEM_IACK)         ? 3'b111 :
	                                                              {1'b0, sr_q[13], 1'b1};
	wire dmem_is_rw = (uword.mem_op != MEM_WR_DATA &&
	                   uword.mem_op != MEM_WR_SUPV_DATA &&
	                   uword.mem_op != MEM_WR_DFC &&
	                   uword.mem_op != MEM_RMW_WR &&
	                   uword.mem_op != MEM_CIR_WR &&
	                   uword.mem_op != MEM_PMMU_RMW_WR);
	wire dmem_is_rmw = (uword.mem_op == MEM_RMW_RD || uword.mem_op == MEM_PMMU_RMW_WR);

	op_size_t eff_size;
	assign eff_size = (uword.op_size == SZ_DEC) ? dec_entry.op_size : uword.op_size;

	mc68030_ucode_rom #(
		.CPU_MODEL (CPU_MODEL)
	) u_ucode_rom (
		.clk              (clk_40),
		.ce               (ce),
		.reset            (reset),
		.ir_in            (pipe_ir),
		.ir_valid         (pipe_ir_valid),
		.decode_latch_en  (uword.seq_op == SEQ_END_INST),
		.stall            (eu_busy),
		.cond_true        (ir_cc_true),
		.dispatch_next_ir (uword.seq_op == SEQ_END_INST),
		.pmmu_walk_req    (dmem_active && lu_need_walk),
		.fault_inject_req (1'b0),
		.fault_target_upc (UPC_BUS_ERR_LONG),
		.rte_upc_load_en  (1'b0),
		.rte_upc_state    (48'd0),
		.dec_entry        (dec_entry),
		.uword            (uword),
		.upc_cur          (upc_cur),
		.upc_save_state   (upc_save_state)
	);

	mc68030_pipe_au u_pipe_au (
		.clk                 (clk_40),
		.ce                  (ce),
		.reset               (reset),
		.sr_s                (sr_q[13]),
		.ifetch_req          (ifetch_req),
		.ifetch_la           (ifetch_la),
		.ifetch_fc           (ifetch_fc),
		.ifetch_ready        (ifetch_ready),
		.ifetch_rdata        (ifetch_rdata),
		.ifetch_berr         (ifetch_berr),
		.ifetch_mmu_fault    (!dmem_active && (lu_fault_berr || lu_need_walk)),
		.pipe_ir_valid       (pipe_ir_valid),
		.pipe_ir             (pipe_ir),
		.pipe_ir_pc          (pipe_ir_pc),
		.pipe_ir_fault       (pipe_ir_fault),
		.pipe_ext16_valid    (pipe_ext16_valid),
		.pipe_ext16          (pipe_ext16),
		.pipe_ext32_valid    (pipe_ext32_valid),
		.pipe_ext32          (pipe_ext32),
		.pipe_ext_fault      (pipe_ext_fault),
		.pipe_stage_b        (pipe_stage_b),
		.pipe_stage_c        (pipe_stage_c),
		.pipe_stage_b_addr   (pipe_stage_b_addr),
		.au_op               (uword.au_op),
		.op_size             (eff_size),
		.an_is_a7            (1'b0),
		.au_base             (rf_a_rdata),
		.au_index            (rf_b_rdata),
		.au_scale            (pipe_ext16[10:9]),
		.au_disp             ({{16{pipe_ext16[15]}}, pipe_ext16}),
		.pc_load_en          (uword.au_op == AU_LOAD_PC_A),
		.pc_load_val         (eu_res_lo),
		.pipe_restore_en     (1'b0),
		.pipe_restore_b      (16'd0),
		.pipe_restore_c      (16'd0),
		.pipe_restore_b_addr (32'd0),
		.au_out              (au_out),
		.mar_out             (mar_out)
	);

	mc68030_regfile u_regfile (
		.clk           (clk_40),
		.ce            (ce),
		.reset         (reset),
		.sr_s          (sr_q[13]),
		.sr_m          (sr_q[12]),
		.a_addr        (uword.a_sel[4:0]),
		.a_raw_sp      (uword.a_sel == SEL_USP_RAW || uword.a_sel == SEL_ISP_RAW || uword.a_sel == SEL_MSP_RAW),
		.a_rdata       (rf_a_rdata),
		.b_addr        (uword.b_sel[4:0]),
		.b_raw_sp      (uword.b_sel == SEL_USP_RAW || uword.b_sel == SEL_ISP_RAW || uword.b_sel == SEL_MSP_RAW),
		.b_rdata       (rf_b_rdata),
		.d_we          (!uword.d_dst[5]),
		.d_addr        (uword.d_dst[4:0]),
		.d_raw_sp      (1'b0),
		.d_size        (eff_size),
		.d_is_areg     (uword.d_dst[4:3] == 2'b01),
		.d_wdata       (eu_res_lo),
		.dbg_arch_regs (dbg_arch_regs)
	);

	mc68030_eu u_eu (
		.clk              (clk_40),
		.ce               (ce),
		.reset            (reset),
		.eu_op            (uword.eu_op),
		.op_size          (eff_size),
		.cc_mode          (uword.cc_mode),
		.op_a             (rf_a_rdata),
		.op_b             (rf_b_rdata),
		.op_hi            (32'd0),
		.bf_offset        (pipe_ext16[10:6]),
		.bf_width         (pipe_ext16[4:0]),
		.muldiv_signed    (pipe_ext16[11]),
		.muldiv_64        (pipe_ext16[10]),
		.movem_predec_dir (1'b0),
		.ccr_in           (sr_q[4:0]),
		.ir_cc_cond       (pipe_ir[11:8]),
		.res_lo           (eu_res_lo),
		.res_hi           (eu_res_hi),
		.ccr_out          (eu_ccr_out),
		.movem_reg_idx    (movem_reg_idx),
		.movem_mask_nz    (movem_mask_nz),
		.eu_busy          (eu_busy),
		.eu_div_zero      (eu_div_zero),
		.eu_div_ovf       (eu_div_ovf),
		.eu_chk_trap      (eu_chk_trap),
		.ir_cc_true       (ir_cc_true)
	);

	mc68030_pmmu #(
		.ENABLE_PMMU (ENABLE_PMMU)
	) u_pmmu (
		.clk                 (clk_40),
		.ce                  (ce),
		.reset               (reset),
		.mmudis_n            (mmudis_n),
		.lu_req              (dmem_active || ifetch_req),
		.lu_la               (dmem_active ? mar_out : ifetch_la),
		.lu_fc               (dmem_active ? dmem_fc_sel : ifetch_fc),
		.lu_rw               (dmem_active ? dmem_is_rw : 1'b1),
		.lu_rmw              (dmem_active && dmem_is_rmw),
		.lu_hit              (lu_hit),
		.lu_pa               (lu_pa),
		.lu_ci               (lu_ci),
		.lu_fault_berr       (lu_fault_berr),
		.lu_fault_wp         (lu_fault_wp),
		.lu_need_walk        (lu_need_walk),
		.pmmu_op             (uword.pmmu_op),
		.pmmu_reg_sel        (uword.imm16[2:0]),
		.pmmu_din_lo         (eu_res_lo),
		.pmmu_din_hi         (eu_res_hi),
		.pmmu_fc_arg         (dfc_q),
		.pmmu_mask_arg       (pipe_ext16[7:5]),
		.pmmu_ptest_level    (pipe_ext16[12:10]),
		.pmmu_ptest_rw       (pipe_ext16[9]),
		.pmmu_walk_berr      (dmem_berr),
		.pmmu_dout_lo        (pmmu_dout_lo),
		.pmmu_dout_hi        (pmmu_dout_hi),
		.pmmu_cfg_err        (pmmu_cfg_err),
		.pmmu_walk_done      (pmmu_walk_done),
		.pmmu_walk_fault     (pmmu_walk_fault),
		.pmmu_walk_long_desc (pmmu_walk_long_desc),
		.pmmu_walk_need_um   (pmmu_walk_need_um),
		.pmmu_tc_enable      (pmmu_tc_enable)
	);

	mc68030_cache_biu #(
		.ENABLE_DCACHE (ENABLE_DCACHE)
	) u_cache_biu (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.ce                (ce),
		.reset             (reset),
		.cacr              (cacr_q),
		.caar              (caar_q),
		.cacr_clear_apply  (1'b0),
		.cdis_n            (cdis_n),
		.snoop_we          (snoop_we),
		.snoop_addr        (snoop_addr),
		.ifetch_req        (ifetch_req && !dmem_active),
		.ifetch_la         (ifetch_la),
		.ifetch_pa         (lu_pa),
		.ifetch_fc         (ifetch_fc),
		.ifetch_ci         (lu_ci),
		.ifetch_mmu_ok     (!dmem_active && lu_hit && !lu_fault_berr),
		.ifetch_ready      (ifetch_ready),
		.ifetch_rdata      (ifetch_rdata),
		.ifetch_berr       (ifetch_berr),
		.dmem_req          (dmem_active),
		.dmem_op           (uword.mem_op),
		.dmem_la           (mar_out),
		.dmem_pa           ((uword.mem_op == MEM_PMMU_RD || uword.mem_op == MEM_PMMU_RMW_WR) ? mar_out : lu_pa),
		.dmem_fc           (dmem_fc_sel),
		.dmem_size         (eff_size),
		.dmem_ci           (lu_ci),
		.dmem_mmu_ok       ((uword.mem_op == MEM_PMMU_RD || uword.mem_op == MEM_PMMU_RMW_WR) ? 1'b1 : (lu_hit && !lu_fault_berr && !lu_fault_wp)),
		.dmem_wdata        (rf_b_rdata),
		.rmc_hold          (dmem_is_rmw),
		.cpu_halted        (halted_q),
		.reset_pin_drive   (uword.seq_op == SEQ_SPECIAL && uword.imm16[0]),
		.ipend_assert      (nmi_pend || (ipl_level > sr_q[10:8])),
		.dmem_ready        (dmem_ready),
		.dmem_rdata        (dmem_rdata),
		.dmem_berr         (dmem_berr),
		.dmem_avec         (dmem_avec),
		.wpb_empty         (wpb_empty),
		.late_fault_valid  (late_fault_valid),
		.late_fault_ack    (1'b0),
		.fault_addr_out    (fault_addr_out),
		.fault_wdata_out   (fault_wdata_out),
		.fault_ssw_out     (fault_ssw_out),
		.wpb_save_state    (wpb_save_state),
		.wpb_restore_en    (1'b0),
		.wpb_restore_state (72'd0),
		.ipl_level         (ipl_level),
		.nmi_pend          (nmi_pend),
		.nmi_ack           (uword.mem_op == MEM_IACK),
		.a                 (a),
		.fc                (fc),
		.siz               (siz),
		.rw                (rw),
		.rmc_n             (rmc_n),
		.as_n              (as_n),
		.ds_n              (ds_n),
		.dben_n            (dben_n),
		.ecs_n             (ecs_n),
		.ocs_n             (ocs_n),
		.ciout_n           (ciout_n),
		.cbreq_n           (cbreq_n),
		.bus_oe            (bus_oe),
		.d_o               (d_o),
		.d_oe              (d_oe),
		.d_i               (d_i),
		.dsack0_n          (dsack0_n),
		.dsack1_n          (dsack1_n),
		.sterm_n           (sterm_n),
		.berr_n            (berr_n),
		.halt_n            (halt_n),
		.avec_n            (avec_n),
		.ciin_n            (ciin_n),
		.cback_n           (cback_n),
		.br_n              (br_n),
		.bg_n              (bg_n),
		.bgack_n           (bgack_n),
		.ipl_n             (ipl_n),
		.ipend_n           (ipend_n),
		.reset_n_oe        (reset_n_oe),
		.refill_n          (refill_n),
		.status_n          (status_n)
	);

	assign dbg_pc       = pipe_ir_pc;
	assign dbg_sr       = sr_q;
	assign dbg_halted   = halted_q;
	assign retire_valid = (uword.seq_op == SEQ_END_INST) && ce && !reset;
	assign retire_pc    = pipe_ir_pc;
	assign retire_ir    = pipe_ir;
	assign retire_sr    = sr_q;
	assign retire_regs  = dbg_arch_regs;

	wire _unused_ok = &{1'b0, vbr_q, dec_entry, uword, upc_cur, upc_save_state, pipe_ir_fault,
		pipe_ext16_valid, pipe_ext32_valid, pipe_ext32, pipe_ext_fault,
		pipe_stage_b, pipe_stage_c, pipe_stage_b_addr, au_out, eu_ccr_out,
		movem_reg_idx, movem_mask_nz, eu_div_zero, eu_div_ovf, eu_chk_trap,
		pmmu_dout_lo, pmmu_dout_hi, pmmu_cfg_err, pmmu_walk_done, pmmu_walk_fault,
		pmmu_walk_long_desc, pmmu_walk_need_um, pmmu_tc_enable,
		dmem_ready, dmem_rdata, dmem_avec, wpb_empty, late_fault_valid,
		fault_addr_out, fault_wdata_out, fault_ssw_out, wpb_save_state,
		uword.wait_mem_eu, uword.latch_mdr, uword.priv_req};

endmodule
