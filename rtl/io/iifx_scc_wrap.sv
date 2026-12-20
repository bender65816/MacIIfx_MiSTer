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

	// External MiSTer UART (Channel A)
	input  wire       uart_rxd,
	output wire       uart_txd,
	input  wire       uart_cts,
	output wire       uart_rts
);

	// PCLK and RTxC clock-enable muxing per IOP 0 SCCControlReg ($F030)
	wire pclk_en = scc_ctl_in[2] ? ce_7m8336 : ce_3m9168;

	reg [3:0] pclk_div;
	always @(posedge clk_40) begin
		if (reset)
			pclk_div <= 4'd0;
		else if (pclk_en)
			pclk_div <= pclk_div + 4'd1;
	end

	wire pclk_div16_en = pclk_en && (pclk_div == 4'd15);
	wire rtxca_en      = (scc_ctl_in[4:3] == 2'b00) ? ce_3m6864 : pclk_div16_en;
	wire rtxcb_en      = (scc_ctl_in[6:5] == 2'b00) ? ce_3m6864 : pclk_div16_en;

	// Hold a_b and d_c across read_en falling edge so RR8 pop and reg_ptr reset
	// see the address of the terminating read cycle even if periph_addr changes.
	wire scc_access = periph_cs && (periph_rd || periph_wr);
	reg  a_b_lat;
	reg  d_c_lat;

	always @(posedge clk_40) begin
		if (reset) begin
			a_b_lat <= 1'b0;
			d_c_lat <= 1'b0;
		end else if (scc_access) begin
			a_b_lat <= periph_addr[0];
			d_c_lat <= periph_addr[1];
		end
	end

	wire scc_a_b = scc_access ? periph_addr[0] : a_b_lat;
	wire scc_d_c = scc_access ? periph_addr[1] : d_c_lat;

	reg        scc_rst_n;
	always @(posedge clk_40) scc_rst_n <= !reset;

	wire       scc_int_n;
	wire       scc_wreq_a_n;
	wire       scc_wreq_b_n;
	wire       scc_data_oe_nc;
	wire       scc_dtra_n_nc;
	wire       scc_txdb_nc;
	wire       scc_rtsb_n_nc;
	wire       scc_dtrb_n_nc;

	z8530_scc #(
		.SOFT_RESET_EN       (1),
		.RR8_CTRL_POP        (1),
		.UNIPLUS_BAUD_PATCH_B(0),
		.AUTO_ENABLES_EN     (1),
		.RTXC_XTAL_FULLRATE_A(1),
		.RTXC_XTAL_FULLRATE_B(1),
		.BRG_SRC_RUNTIME     (1),
		.SHARED_WR2_WR9_B    (1),
		.IP_DATASHEET        (1),
		.TX_DATASHEET        (1),
		.SINGLE_CLOCK        (1)
	) u_scc (
		.clk      (clk_40),
		.pclk     (clk_40),
		.sclk     (clk_40),
		.pclk_en  (pclk_en),
		.sclk_en  (ce_3m6864),
		.rtxca_en (rtxca_en),
		.rtxcb_en (rtxcb_en),
		.reset_n  (scc_rst_n),
		.cs_n     (!periph_cs),
		.rd_n     (!periph_rd),
		.wr_n     (!periph_wr),
		.a_b      (scc_a_b),
		.d_c      (scc_d_c),
		.data_in  (periph_wdata),
		.data_out (periph_rdata),
		.data_oe  (scc_data_oe_nc),
		.int_n    (scc_int_n),
		.intack_n (1'b1),
		.wreq_a_n (scc_wreq_a_n),
		.wreq_b_n (scc_wreq_b_n),
		.rxca     (1'b0),
		.txca     (1'b0),
		.rxda     (uart_rxd),
		.txda     (uart_txd),
		.ctsa_n   (uart_cts),
		.dcda_n   (1'b0),
		.synca_n  (1'b1),
		.rtsa_n   (uart_rts),
		.dtra_n   (scc_dtra_n_nc),
		.rxcb     (1'b0),
		.txcb     (1'b0),
		.rxdb     (1'b1),
		.txdb     (scc_txdb_nc),
		.ctsb_n   (1'b0),
		.dcdb_n   (1'b0),
		.syncb_n  (1'b1),
		.rtsb_n   (scc_rtsb_n_nc),
		.dtrb_n   (scc_dtrb_n_nc)
	);

	assign scc_irq    = !scc_int_n;
	assign scc_wreq_a = !scc_wreq_a_n;
	assign scc_wreq_b = !scc_wreq_b_n;

	wire _unused_ok = &{1'b0, scc_ctl_in[7], scc_ctl_in[1:0], periph_addr[3:2],
		scc_data_oe_nc, scc_dtra_n_nc, scc_txdb_nc, scc_rtsb_n_nc, scc_dtrb_n_nc};

endmodule
