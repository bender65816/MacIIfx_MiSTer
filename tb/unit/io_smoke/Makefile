VERILATOR ?= verilator
ROOT := ../../..

RTL_SRCS := \
	$(ROOT)/rtl/io/via6522.sv \
	$(ROOT)/rtl/io/iifx_via1_rtc.sv \
	$(ROOT)/rtl/io/z8530_scc.sv \
	$(ROOT)/rtl/io/iifx_scc_wrap.sv \
	$(ROOT)/rtl/io/asc_344s0063.sv \
	io_smoke_top.sv

VLT_CFG := $(ROOT)/tb/common/verilator_vendor.vlt

.PHONY: all run lint clean

all: run

obj_dir/Vio_smoke_top: $(RTL_SRCS) tb_io_smoke.cpp $(VLT_CFG)
	$(VERILATOR) --cc --exe --build -j 0 -Wall --top-module io_smoke_top \
		$(VLT_CFG) $(RTL_SRCS) tb_io_smoke.cpp

run: obj_dir/Vio_smoke_top
	./obj_dir/Vio_smoke_top

lint:
	$(VERILATOR) --lint-only -Wall --top-module io_smoke_top $(VLT_CFG) $(RTL_SRCS)

clean:
	rm -rf obj_dir
