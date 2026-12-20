// Zilog Z8530 SCC wrapper behind IOP 0 ($F040=B Ctl, $F041=A Ctl, $F042=B Data, $F043=A Data).
module iifx_scc_wrap (
	input  wire       clk_40,
	input  wire       reset,
	input  wire       ce_7m8336,
	input  wire       ce_3m9168,
	input  wire       ce_3m6864,
	input  wire [7:0] scc_ctl_in,        // IOP 0 $F030 SCCControlReg

	// IOP 0 Peripheral Bus
	input  wire       periph_cs,
	input  wire       periph_rd,
	input  wire       periph_wr,
	input  wire [3:0] periph_addr,
	input  wire [7:0] periph_wdata,
	output wire [7:0] periph_rdata,
	output wire       scc_irq,           // active-high PINT to IOP 0
	output wire       scc_wreq_a,        // active-high DMA req Ch A -> IOP 0 REQA
	output wire       scc_wreq_b,        // active-high DMA req Ch B -> IOP 0 REQB

	// External MiSTer UART (Channel B / A)
	input  wire       uart_rxd,
	output wire       uart_txd,
	input  wire       uart_cts,
	output wire       uart_rts
);
	assign periph_rdata = 8'h00;
	assign scc_irq      = 1'b0;
	assign scc_wreq_a   = 1'b0;
	assign scc_wreq_b   = 1'b0;
	assign uart_txd     = 1'b1;
	assign uart_rts     = 1'b0;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_7m8336, ce_3m9168, ce_3m6864, scc_ctl_in,
		periph_cs, periph_rd, periph_wr, periph_addr, periph_wdata, uart_rxd, uart_cts};
endmodule
