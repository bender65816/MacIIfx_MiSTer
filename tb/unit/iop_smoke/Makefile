VERILATOR ?= verilator
TOP       := iop_smoke_top
RTL       := ../../../rtl/iop/cpu65c02_cmos.sv \
             ../../../rtl/iop/iifx_iop_344s1021.sv \
             ../../../rtl/iop/iifx_adb_devices.sv \
             iop_smoke_top.sv
VLT       := ../../common/verilator_vendor.vlt

.PHONY: all run lint clean

all: run

lint:
	$(VERILATOR) --lint-only -Wall $(VLT) --top-module $(TOP) $(RTL)

obj_dir/V$(TOP): $(RTL) tb_iop_smoke.cpp $(VLT)
	$(VERILATOR) --cc --exe --build -j 0 -Wall --top-module $(TOP) $(VLT) \
		$(RTL) tb_iop_smoke.cpp

run: obj_dir/V$(TOP)
	./obj_dir/V$(TOP)

clean:
	rm -rf obj_dir
