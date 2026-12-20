// Virtual Apple Extended Keyboard II ($02) + Apple Desktop Bus Mouse ($03) on IOP 1 open-collector ADB line.
module iifx_adb_devices (
	input  wire        clk_40,
	input  wire        reset,
	input  wire        ce_1m9584,
	input  wire [10:0] ps2_key,
	input  wire [24:0] ps2_mouse,
	input  wire        adb_host_drive_low, // IOP 1 $F032 bit 1 (GPOUT0 = 1 pulls ADB low)
	output wire        adb_bus_high        // IOP 1 $F032 bit 2 (GPIN0  = 1 when neither host nor device pulls low)
);
	assign adb_bus_high = ~adb_host_drive_low;
	wire _unused_ok = &{1'b0, clk_40, reset, ce_1m9584, ps2_key, ps2_mouse};
endmodule
