ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	$(ROOT)/rtl/pkg/iifx_pkg.sv \
	$(ROOT)/tb/oracle/ap68030/ap030_bus.v \
	$(ROOT)/rtl/mem/iifx_ddram_arb.sv \
	$(ROOT)/rtl/mem/iifx_sdram.sv \
	$(ROOT)/rtl/mem/iifx_rpu.sv \
	$(ROOT)/rtl/mem/iifx_fmc.sv \
	sdram_rank_model.sv \
	tb_mem_smoke.sv

VFLAGS := -Wall --cc --exe --build -j 0 \
	-CFLAGS "-std=c++17 -O2 -Wall -Wextra" \
	-I$(ROOT)/tb/oracle/ap68030 \
	--top-module tb_mem_smoke \
	-o sim_mem_smoke

.PHONY: all run lint clean

all: obj_dir/sim_mem_smoke

obj_dir/sim_mem_smoke: $(RTL_SRCS) tb_mem_smoke.cpp Makefile
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_mem_smoke.cpp

run: obj_dir/sim_mem_smoke
	./obj_dir/sim_mem_smoke

lint:
	$(VERILATOR) --lint-only -Wall $(ROOT)/tb/common/verilator_vendor.vlt \
		$(ROOT)/rtl/pkg/iifx_pkg.sv \
		$(ROOT)/rtl/mem/iifx_ddram_arb.sv \
		$(ROOT)/rtl/mem/iifx_sdram.sv \
		$(ROOT)/rtl/mem/iifx_rpu.sv \
		$(ROOT)/rtl/mem/iifx_fmc.sv \
		--top-module iifx_fmc

clean:
	rm -rf obj_dir sim_mem_smoke
