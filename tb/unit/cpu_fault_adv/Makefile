ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_ucode_rom.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pipe_au.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_regfile.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_eu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pmmu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_cache_biu.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_top.sv \
	tb_cpu_fault_adv.sv

VFLAGS := -Wall --cc --exe --build -j 0 -O2 \
	-I$(ROOT)/rtl/cpu/mc68030 \
	--top-module tb_cpu_fault_adv \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

.PHONY: all build run clean

all: build

build: obj_dir/Vtb_cpu_fault_adv

obj_dir/Vtb_cpu_fault_adv: $(RTL_SRCS) $(wildcard $(ROOT)/rtl/cpu/mc68030/rom/*.memh) tb_cpu_fault_adv.cpp Makefile
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_cpu_fault_adv.cpp

run: obj_dir/Vtb_cpu_fault_adv
	./obj_dir/Vtb_cpu_fault_adv

clean:
	rm -rf obj_dir
