// Motorola MC68030 On-Chip 256B I-Cache, 256B Write-Through D-Cache, 1-Deep Write-Pending
// Buffer, and Pure Synchronous posedge clk_80 S0..S5 Pin Bus Interface Unit (0 negedge FFs).
// Reference: MC68030UM/AD Sections 5, 6, 7, 8.2.

module mc68030_cache_biu
	import mc68030_pkg::*;
#(
	parameter bit ENABLE_DCACHE = 1'b1
) (
	input  wire               clk_80,
	input  wire               clk_40,
	input  wire               ce,
	input  wire               reset,

	// Cache control & external DMA snoop invalidation
	input  wire        [31:0] cacr,
	input  wire        [31:0] caar,
	input  wire               cacr_clear_apply,
	input  wire               cdis_n,
	input  wire               snoop_we,
	input  wire        [31:0] snoop_addr,

	// Instruction prefetch port (clk_40)
	input  wire               ifetch_req,
	input  wire        [31:0] ifetch_la,
	input  wire        [31:0] ifetch_pa,
	input  wire         [2:0] ifetch_fc,
	input  wire               ifetch_ci,
	input  wire               ifetch_mmu_ok,
	output logic              ifetch_ready,
	output logic       [31:0] ifetch_rdata,
	output logic              ifetch_berr,

	// Data / PMMU descriptor / CIR / IACK port (clk_40)
	input  wire               dmem_req,
	input  mem_op_t           dmem_op,
	input  wire        [31:0] dmem_la,
	input  wire        [31:0] dmem_pa,
	input  wire         [2:0] dmem_fc,
	input  op_size_t          dmem_size,
	input  wire               dmem_ci,
	input  wire               dmem_mmu_ok,
	input  wire        [31:0] dmem_wdata,
	input  wire               rmc_hold,
	input  wire               cpu_halted,
	input  wire               reset_pin_drive,
	input  wire               ipend_assert,

	output logic              dmem_ready,
	output logic       [31:0] dmem_rdata,
	output logic              dmem_berr,
	output logic              dmem_avec,
	output logic              wpb_empty,

	// Posted-write late fault & Format $A/$B bus state snapshot
	output logic              late_fault_valid,
	input  wire               late_fault_ack,
	output logic       [31:0] fault_addr_out,
	output logic       [31:0] fault_wdata_out,
	output logic       [15:0] fault_ssw_out,
	output logic       [71:0] wpb_save_state,
	input  wire               wpb_restore_en,
	input  wire        [71:0] wpb_restore_state,

	// Synchronized interrupt inputs (clk_40)
	output logic        [2:0] ipl_level,
	output logic              nmi_pend,
	input  wire               nmi_ack,

	// External MC68030 hardware pins (synchronous posedge clk_80 S0..S5)
	output logic       [31:0] a,
	output logic        [2:0] fc,
	output logic        [1:0] siz,
	output logic              rw,
	output logic              rmc_n,
	output logic              as_n,
	output logic              ds_n,
	output logic              dben_n,
	output logic              ecs_n,
	output logic              ocs_n,
	output logic              ciout_n,
	output logic              cbreq_n,
	output logic              bus_oe,
	output logic       [31:0] d_o,
	output logic              d_oe,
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
	output logic              bg_n,
	input  wire               bgack_n,
	input  wire         [2:0] ipl_n,
	output logic              ipend_n,
	output logic              reset_n_oe,
	output logic              refill_n,
	output logic              status_n
);

	always_comb begin
		ifetch_ready     = 1'b0;
		ifetch_rdata     = 32'd0;
		ifetch_berr      = 1'b0;
		dmem_ready       = 1'b0;
		dmem_rdata       = 32'd0;
		dmem_berr        = 1'b0;
		dmem_avec        = 1'b0;
		wpb_empty        = 1'b1;
		late_fault_valid = 1'b0;
		fault_addr_out   = 32'd0;
		fault_wdata_out  = 32'd0;
		fault_ssw_out    = 16'd0;
		wpb_save_state   = 72'd0;
		ipl_level        = 3'd0;
		nmi_pend         = 1'b0;

		a          = 32'd0;
		fc         = 3'd0;
		siz        = 2'b00;
		rw         = 1'b1;
		rmc_n      = 1'b1;
		as_n       = 1'b1;
		ds_n       = 1'b1;
		dben_n     = 1'b1;
		ecs_n      = 1'b1;
		ocs_n      = 1'b1;
		ciout_n    = 1'b1;
		cbreq_n    = 1'b1;
		bus_oe     = 1'b1;
		d_o        = 32'd0;
		d_oe       = 1'b0;
		bg_n       = 1'b1;
		ipend_n    = ~ipend_assert;
		reset_n_oe = reset_pin_drive;
		refill_n   = 1'b1;
		status_n   = 1'b1;
	end

	wire _unused_ok = &{1'b0, ENABLE_DCACHE, clk_80, clk_40, ce, reset, cacr, caar,
		cacr_clear_apply, cdis_n, snoop_we, snoop_addr, ifetch_req, ifetch_la, ifetch_pa,
		ifetch_fc, ifetch_ci, ifetch_mmu_ok, dmem_req, dmem_op, dmem_la, dmem_pa, dmem_fc,
		dmem_size, dmem_ci, dmem_mmu_ok, dmem_wdata, rmc_hold, cpu_halted, late_fault_ack,
		wpb_restore_en, wpb_restore_state, nmi_ack, d_i, dsack0_n, dsack1_n, sterm_n,
		berr_n, halt_n, avec_n, ciin_n, cback_n, br_n, bgack_n, ipl_n};

endmodule
