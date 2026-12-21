// Integration wrapper connecting mc68030_cache_biu directly to iifx_fmc
// for cycle-accurate 2-BCLK STERM, MISS_RETRY, and 5-BCLK burst verification.

module tb_cpu_biu_fmc_wrap
	import mc68030_pkg::*;
(
	input  wire        clk_80,
	input  wire        clk_40,
	input  wire        ce,
	input  wire        reset,

	// Cache control & DMA snoop
	input  wire [31:0] cacr,
	input  wire [31:0] caar,
	input  wire        cacr_clear_apply,
	input  wire        cdis_n,
	input  wire        snoop_we,
	input  wire [31:0] snoop_addr,

	// Instruction prefetch port
	input  wire        ifetch_req,
	input  wire [31:0] ifetch_la,
	input  wire [31:0] ifetch_pa,
	input  wire  [2:0] ifetch_fc,
	input  wire        ifetch_ci,
	input  wire        ifetch_mmu_ok,
	output wire        ifetch_ready,
	output wire [31:0] ifetch_rdata,
	output wire        ifetch_berr,

	// Data port
	input  wire        dmem_req,
	input  wire  [3:0] dmem_op_raw,
	input  wire [31:0] dmem_la,
	input  wire [31:0] dmem_pa,
	input  wire  [2:0] dmem_fc,
	input  wire  [1:0] dmem_size_raw,
	input  wire        dmem_ci,
	input  wire        dmem_mmu_ok,
	input  wire [31:0] dmem_wdata,
	output wire        dmem_ready,
	output wire [31:0] dmem_rdata,
	output wire        dmem_berr,
	output wire        wpb_empty,
	output wire        late_fault_valid,
	input  wire        late_fault_ack,

	// FMC configuration & backend SDRAM/ROM ports
	input  wire  [2:0] cfg_ram_size_sel,
	input  wire        rom_overlay_map0,
	output wire        sdram_rd_req,
	output wire        sdram_wr_req,
	output wire [26:2] sdram_addr,
	output wire  [3:0] sdram_be,
	output wire [31:0] sdram_wdata,
	input  wire        sdram_ack,
	input  wire        sdram_rvalid,
	input  wire  [1:0] sdram_rword_idx,
	input  wire [31:0] sdram_rdata,
	output wire        rom_rd_req,
	output wire [18:4] rom_line_addr,
	input  wire        rom_rd_valid,
	input  wire        rom_rd_beat,
	input  wire [63:0] rom_rd_data,

	// Observed bus pins
	output wire [31:0] obs_a,
	output wire        obs_as_n,
	output wire        obs_sterm_n,
	output wire        obs_cbreq_n,
	output wire        obs_cback_n,
	output wire        obs_berr_n,
	output wire        obs_halt_n
);

	wire [31:0] cpu_a;
	wire  [2:0] cpu_fc;
	wire  [1:0] cpu_siz;
	wire        cpu_rw;
	wire        cpu_rmc_n;
	wire        cpu_as_n;
	wire        cpu_ds_n;
	wire        cpu_dben_n;
	wire        cpu_ecs_n;
	wire        cpu_ocs_n;
	wire        cpu_ciout_n;
	wire        cpu_cbreq_n;
	wire        cpu_bus_oe;
	wire [31:0] cpu_do;
	wire        cpu_doe;
	wire        cpu_bg_n;
	wire        cpu_ipend_n;
	wire        cpu_reset_oe;
	wire        cpu_refill_n;
	wire        cpu_status_n;
	wire        u_dmem_avec;
	wire [31:0] u_fault_addr;
	wire [31:0] u_fault_wdata;
	wire [15:0] u_fault_ssw;
	wire [71:0] u_wpb_save;
	wire  [2:0] u_ipl_level;
	wire        u_nmi_pend;

	wire [31:0] fmc_rdata;
	wire        fmc_sterm_n;
	wire        fmc_cback_n;
	wire        fmc_berr_n;
	wire        fmc_halt_n;
	wire        u_fmc_dout_d24;
	wire        u_fmc_parity_en;
	wire [31:0] u_dma_rdata;
	wire        u_dma_ack;
	wire        u_dma_berr;
	wire        u_rpu_rd;
	wire        u_rpu_wr;
	wire [26:2] u_rpu_addr;
	wire  [3:0] u_rpu_be;

	wire is_fmc_space = (cpu_fc != 3'b111) &&
	                    ((cpu_a[31:30] == 2'b00) || (cpu_a[31:28] == 4'h4) || (cpu_a[31:28] == 4'h8));

	mc68030_cache_biu #(
		.ENABLE_DCACHE (1'b1)
	) u_biu (
		.clk_80            (clk_80),
		.clk_40            (clk_40),
		.ce                (ce),
		.reset             (reset),
		.cacr              (cacr),
		.caar              (caar),
		.cacr_clear_apply  (cacr_clear_apply),
		.cdis_n            (cdis_n),
		.snoop_we          (snoop_we),
		.snoop_addr        (snoop_addr),
		.ifetch_req        (ifetch_req),
		.ifetch_la         (ifetch_la),
		.ifetch_pa         (ifetch_pa),
		.ifetch_fc         (ifetch_fc),
		.ifetch_ci         (ifetch_ci),
		.ifetch_mmu_ok     (ifetch_mmu_ok),
		.ifetch_ready      (ifetch_ready),
		.ifetch_rdata      (ifetch_rdata),
		.ifetch_berr       (ifetch_berr),
		.dmem_req          (dmem_req),
		.dmem_op           (mem_op_t'(dmem_op_raw)),
		.dmem_la           (dmem_la),
		.dmem_pa           (dmem_pa),
		.dmem_fc           (dmem_fc),
		.dmem_size         (op_size_t'(dmem_size_raw)),
		.dmem_ci           (dmem_ci),
		.dmem_mmu_ok       (dmem_mmu_ok),
		.dmem_wdata        (dmem_wdata),
		.rmc_hold          (1'b0),
		.cpu_halted        (1'b0),
		.reset_pin_drive   (1'b0),
		.ipend_assert      (1'b0),
		.dmem_seq_next     (1'b0),
		.dmem_ready        (dmem_ready),
		.dmem_rdata        (dmem_rdata),
		.dmem_berr         (dmem_berr),
		.dmem_avec         (u_dmem_avec),
		.wpb_empty         (wpb_empty),
		.late_fault_valid  (late_fault_valid),
		.late_fault_ack    (late_fault_ack),
		.fault_addr_out    (u_fault_addr),
		.fault_wdata_out   (u_fault_wdata),
		.fault_ssw_out     (u_fault_ssw),
		.wpb_save_state    (u_wpb_save),
		.wpb_restore_en    (1'b0),
		.wpb_restore_state (72'd0),
		.ipl_level         (u_ipl_level),
		.nmi_pend          (u_nmi_pend),
		.nmi_ack           (1'b0),
		.a                 (cpu_a),
		.fc                (cpu_fc),
		.siz               (cpu_siz),
		.rw                (cpu_rw),
		.rmc_n             (cpu_rmc_n),
		.as_n              (cpu_as_n),
		.ds_n              (cpu_ds_n),
		.dben_n            (cpu_dben_n),
		.ecs_n             (cpu_ecs_n),
		.ocs_n             (cpu_ocs_n),
		.ciout_n           (cpu_ciout_n),
		.cbreq_n           (cpu_cbreq_n),
		.bus_oe            (cpu_bus_oe),
		.d_o               (cpu_do),
		.d_oe              (cpu_doe),
		.d_i               (fmc_rdata),
		.dsack0_n          (1'b1),
		.dsack1_n          (1'b1),
		.sterm_n           (fmc_sterm_n),
		.berr_n            (fmc_berr_n),
		.halt_n            (fmc_halt_n),
		.avec_n            (1'b1),
		.ciin_n            (1'b1),
		.cback_n           (fmc_cback_n),
		.br_n              (1'b1),
		.bg_n              (cpu_bg_n),
		.bgack_n           (1'b1),
		.ipl_n             (3'b111),
		.ipend_n           (cpu_ipend_n),
		.reset_n_oe        (cpu_reset_oe),
		.refill_n          (cpu_refill_n),
		.status_n          (cpu_status_n)
	);

	iifx_fmc u_fmc (
		.clk_80           (clk_80),
		.clk_40           (clk_40),
		.reset            (reset),
		.cfg_ram_size_sel (cfg_ram_size_sel),
		.rom_overlay_map0 (rom_overlay_map0),
		.rom_wait_cfg     (3'd0),
		.fmc_io_cs        (1'b0),
		.fmc_io_we        (1'b0),
		.fmc_io_addr      (5'd0),
		.fmc_io_din_d24   (1'b0),
		.fmc_io_dout_d24  (u_fmc_dout_d24),
		.fmc_parity_en    (u_fmc_parity_en),
		.cpu_mem_sel      (is_fmc_space),
		.cpu_addr         (cpu_a),
		.cpu_siz          (cpu_siz),
		.cpu_rw           (cpu_rw),
		.cpu_as_n         (cpu_as_n),
		.cpu_ds_n         (cpu_ds_n),
		.cpu_cbreq_n      (cpu_cbreq_n),
		.cpu_ciout_n      (cpu_ciout_n),
		.cpu_wdata        (cpu_do),
		.cpu_rdata        (fmc_rdata),
		.cpu_sterm_n      (fmc_sterm_n),
		.cpu_cback_n      (fmc_cback_n),
		.cpu_berr_n       (fmc_berr_n),
		.cpu_halt_n       (fmc_halt_n),
		.dma_req          (1'b0),
		.dma_we           (1'b0),
		.dma_addr         (32'd0),
		.dma_be           (4'd0),
		.dma_wdata        (32'd0),
		.dma_rdata        (u_dma_rdata),
		.dma_ack          (u_dma_ack),
		.dma_berr         (u_dma_berr),
		.rpu_rd_stb       (u_rpu_rd),
		.rpu_wr_stb       (u_rpu_wr),
		.rpu_word_addr    (u_rpu_addr),
		.rpu_be           (u_rpu_be),
		.sdram_rd_req     (sdram_rd_req),
		.sdram_wr_req     (sdram_wr_req),
		.sdram_addr       (sdram_addr),
		.sdram_be         (sdram_be),
		.sdram_wdata      (sdram_wdata),
		.sdram_ack        (sdram_ack),
		.sdram_rvalid     (sdram_rvalid),
		.sdram_rword_idx  (sdram_rword_idx),
		.sdram_rdata      (sdram_rdata),
		.rom_rd_req       (rom_rd_req),
		.rom_line_addr    (rom_line_addr),
		.rom_rd_valid     (rom_rd_valid),
		.rom_rd_beat      (rom_rd_beat),
		.rom_rd_data      (rom_rd_data)
	);

	assign obs_a       = cpu_a;
	assign obs_as_n    = cpu_as_n;
	assign obs_sterm_n = fmc_sterm_n;
	assign obs_cbreq_n = cpu_cbreq_n;
	assign obs_cback_n = fmc_cback_n;
	assign obs_berr_n  = fmc_berr_n;
	assign obs_halt_n  = fmc_halt_n;

	wire _unused_ok = &{1'b0, cpu_rmc_n, cpu_dben_n, cpu_ecs_n, cpu_ocs_n,
		cpu_bus_oe, cpu_doe, cpu_bg_n, cpu_ipend_n, cpu_reset_oe, cpu_refill_n,
		cpu_status_n, u_dmem_avec, u_fault_addr, u_fault_wdata, u_fault_ssw,
		u_wpb_save, u_ipl_level, u_nmi_pend, u_fmc_dout_d24, u_fmc_parity_en,
		u_dma_rdata, u_dma_ack, u_dma_berr, u_rpu_rd, u_rpu_wr, u_rpu_addr, u_rpu_be};

endmodule
