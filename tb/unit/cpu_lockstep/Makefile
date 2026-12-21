ROOT := ../../..
VERILATOR ?= verilator
ORACLE_SELF_TEST ?= 0

RTL_SRCS := \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	$(ROOT)/tb/oracle/ap68030/ap030_alu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_bus.v \
	$(ROOT)/tb/oracle/ap68030/ap030_cache.v \
	$(ROOT)/tb/oracle/ap68030/ap030_core.v \
	$(ROOT)/tb/oracle/ap68030/ap030_memsys.v \
	$(ROOT)/tb/oracle/ap68030/ap030_mmu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_muldiv.v \
	$(ROOT)/tb/oracle/ap68030/ap030_regfile.v \
	$(ROOT)/tb/oracle/ap68030/ap030_top.v

ifeq ($(ORACLE_SELF_TEST),0)
RTL_SRCS += \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_ucode_rom.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pipe_au.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_regfile.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_eu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pmmu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_cache_biu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_top.sv
endif

RTL_SRCS += cpu_lockstep_bus.sv tb_cpu_lockstep.sv

VFLAGS := -Wall --cc --exe --build -j 0 -O2 \
	-I$(ROOT)/tb/oracle/ap68030 \
	-I$(ROOT)/tb/oracle/ap68030/core \
	-I$(ROOT)/rtl/cpu/mc68030 \
	--top-module tb_cpu_lockstep \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

ifeq ($(ORACLE_SELF_TEST),1)
VFLAGS += -DORACLE_SELF_TEST -CFLAGS "-DORACLE_SELF_TEST"
endif

.PHONY: all build run clean

all: build

build: obj_dir/Vtb_cpu_lockstep

obj_dir/Vtb_cpu_lockstep: $(RTL_SRCS) $(wildcard $(ROOT)/rtl/cpu/mc68030/rom/*.memh) tb_cpu_lockstep.cpp Makefile
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_cpu_lockstep.cpp

run: obj_dir/Vtb_cpu_lockstep
	./obj_dir/Vtb_cpu_lockstep $(ARGS)

clean:
	rm -rf obj_dir
