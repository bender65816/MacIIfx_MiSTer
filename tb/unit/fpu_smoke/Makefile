ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/rtl/cpu/ap68030/ap030_alu.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_bus.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_cache.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_core.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_memsys.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_mmu.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_muldiv.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_regfile.v \
	$(ROOT)/rtl/cpu/ap68030/ap030_top.v \
	$(ROOT)/rtl/fpu/ap040_fpu.v \
	$(ROOT)/rtl/fpu/mc68882_top.sv \
	tb_fpu_smoke.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	-I$(ROOT)/rtl/cpu/ap68030 \
	-I$(ROOT)/rtl/cpu/ap68030/core \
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
