ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_ucode_rom.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pipe_au.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_regfile.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_eu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pmmu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_cache_biu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_top.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_pkg.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_reg_rom.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_apu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_cir_biu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_top.sv \
	tb_fpu_smoke.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	-I$(ROOT)/rtl/cpu/mc68030 \
	-I$(ROOT)/rtl/fpu/mc68882 \
	--top-module tb_fpu_smoke \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

all: obj_dir/Vtb_fpu_smoke

obj_dir/Vtb_fpu_smoke: $(RTL_SRCS) $(wildcard $(ROOT)/rtl/cpu/mc68030/rom/*.memh) $(wildcard $(ROOT)/rtl/fpu/mc68882/rom/*.memh) tb_fpu_smoke.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_fpu_smoke.cpp

run: obj_dir/Vtb_fpu_smoke
	./obj_dir/Vtb_fpu_smoke

clean:
	rm -rf obj_dir

.PHONY: all run clean
