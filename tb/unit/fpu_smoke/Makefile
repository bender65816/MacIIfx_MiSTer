ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/tb/oracle/ap68030/ap030_alu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_bus.v \
	$(ROOT)/tb/oracle/ap68030/ap030_cache.v \
	$(ROOT)/tb/oracle/ap68030/ap030_core.v \
	$(ROOT)/tb/oracle/ap68030/ap030_memsys.v \
	$(ROOT)/tb/oracle/ap68030/ap030_mmu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_muldiv.v \
	$(ROOT)/tb/oracle/ap68030/ap030_regfile.v \
	$(ROOT)/tb/oracle/ap68030/ap030_top.v \
	$(ROOT)/rtl/fpu/mc68882_top.sv \
	tb_fpu_smoke.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	-I$(ROOT)/tb/oracle/ap68030 \
	-I$(ROOT)/tb/oracle/ap68030/core \
	-I$(ROOT)/rtl/fpu \
	--top-module tb_fpu_smoke \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

all: obj_dir/Vtb_fpu_smoke

obj_dir/Vtb_fpu_smoke: $(RTL_SRCS) tb_fpu_smoke.cpp $(ROOT)/rtl/fpu/mc68882_ext.svh
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_fpu_smoke.cpp

run: obj_dir/Vtb_fpu_smoke
	./obj_dir/Vtb_fpu_smoke

clean:
	rm -rf obj_dir

.PHONY: all run clean
