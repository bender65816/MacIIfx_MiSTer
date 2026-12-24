ROOT := ../../..
VERILATOR ?= verilator
USE_ORACLE_CPU ?= 0

ifeq ($(USE_ORACLE_CPU),1)
RTL_SRCS := \
	$(ROOT)/tb/oracle/ap68030/ap030_alu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_bus.v \
	$(ROOT)/tb/oracle/ap68030/ap030_cache.v \
	$(ROOT)/tb/oracle/ap68030/ap030_core.v \
	$(ROOT)/tb/oracle/ap68030/ap030_memsys.v \
	$(ROOT)/tb/oracle/ap68030/ap030_mmu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_muldiv.v \
	$(ROOT)/tb/oracle/ap68030/ap030_regfile.v \
	$(ROOT)/tb/oracle/ap68030/ap030_top.v
else
RTL_SRCS := \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_ucode_rom.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pipe_au.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_regfile.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_eu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pmmu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_cache_biu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_top.sv
endif

RTL_SRCS += \
	$(ROOT)/rtl/fpu/mc68882/mc68882_pkg.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_reg_rom.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_apu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_cir_biu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_top.sv \
	tb_fpu_smoke.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	-I$(ROOT)/tb/oracle/ap68030 \
	-I$(ROOT)/tb/oracle/ap68030/core \
	-I$(ROOT)/rtl/cpu/mc68030 \
	-I$(ROOT)/rtl/fpu/mc68882 \
	--top-module tb_fpu_smoke \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

ifeq ($(USE_ORACLE_CPU),1)
VFLAGS += -DUSE_ORACLE_CPU -CFLAGS "-DUSE_ORACLE_CPU"
endif

all: obj_dir/Vtb_fpu_smoke

obj_dir/Vtb_fpu_smoke: $(RTL_SRCS) $(wildcard $(ROOT)/rtl/cpu/mc68030/rom/*.memh) $(wildcard $(ROOT)/rtl/fpu/mc68882/rom/*.memh) tb_fpu_smoke.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_fpu_smoke.cpp

run: obj_dir/Vtb_fpu_smoke
	./obj_dir/Vtb_fpu_smoke

clean:
	rm -rf obj_dir

.PHONY: all run clean
