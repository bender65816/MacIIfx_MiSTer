// Apple SCSI DMA ASIC (344S0064-C "GDU" @ $50F0_8000..$50F0_FFFF) with embedded NCR 53C80.
module scsi_dma_344s0064 (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_20m,
	input  wire        ce_10m,           // 10 MHz clock for 32-bit sDTIME watchdog

	// 68030 Slave Port ($50F0_8000..$50F0_FFFF)
	input  wire        scsi_cs,
	input  wire        cpu_as_n,
	input  wire        cpu_ds_n,
	input  wire        cpu_rw,
	input  wire  [1:0] cpu_siz,
	input  wire [14:0] cpu_addr,         // [14:13]=subwindow, [8:0]=reg offset
	input  wire [31:0] cpu_wdata,
	output wire [31:0] scsi_rdata,
	output wire        scsi_dsack0_n,
	output wire        scsi_dsack1_n,
	output wire        scsi_berr_n,
	output wire        scsi_irq,         // active-high to OSS bit 9

	// 32-bit Bus-Master DMA Port to FMC
	output wire        dma_req,
	output wire        dma_we,
	output wire [31:0] dma_addr,
	output wire  [3:0] dma_be,
	output wire [31:0] dma_wdata,
	input  wire [31:0] dma_rdata,
	input  wire        dma_ack,
	input  wire        dma_berr,

	// Internal SCSI Bus to Virtual Targets
	output wire        bus_rst,
	output wire        bus_sel,
	output wire        bus_bsy_i,
	output wire        bus_atn,
	output wire        bus_ack,
	output wire  [7:0] bus_data_i,
	output wire        bus_data_oe,
	input  wire        bus_bsy_t,
	input  wire        bus_req_t,
	input  wire        bus_msg_t,
	input  wire        bus_cd_t,
	input  wire        bus_io_t,
	input  wire  [7:0] bus_data_t
);
	assign scsi_rdata    = 32'h0;
	assign scsi_dsack0_n = 1'b1;
	assign scsi_dsack1_n = 1'b1;
	assign scsi_berr_n   = 1'b1;
	assign scsi_irq      = 1'b0;
	assign dma_req       = 1'b0;
	assign dma_we        = 1'b0;
	assign dma_addr      = 32'h0;
	assign dma_be        = 4'h0;
	assign dma_wdata     = 32'h0;
	assign bus_rst       = 1'b0;
	assign bus_sel       = 1'b0;
	assign bus_bsy_i     = 1'b0;
	assign bus_atn       = 1'b0;
	assign bus_ack       = 1'b0;
	assign bus_data_i    = 8'h00;
	assign bus_data_oe   = 1'b0;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_20m, ce_10m, scsi_cs, cpu_as_n, cpu_ds_n,
		cpu_rw, cpu_siz, cpu_addr, cpu_wdata, dma_rdata, dma_ack, dma_berr,
		bus_bsy_t, bus_req_t, bus_msg_t, bus_cd_t, bus_io_t, bus_data_t};
endmodule
