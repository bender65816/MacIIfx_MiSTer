ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_regfile.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_eu.sv \
	$(ROOT)/tb/oracle/ap68030/ap030_alu.v \
	$(ROOT)/tb/oracle/ap68030/ap030_muldiv.v \
	tb_cpu_eu.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	$(ROOT)/tb/common/verilator_vendor.vlt \
	-I$(ROOT)/tb/oracle/ap68030 \
	--top-module tb_cpu_eu \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

all: obj_dir/Vtb_cpu_eu

obj_dir/Vtb_cpu_eu: $(RTL_SRCS) tb_cpu_eu.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_cpu_eu.cpp

run: obj_dir/Vtb_cpu_eu
	./obj_dir/Vtb_cpu_eu

clean:
	rm -rf obj_dir

.PHONY: all run clean
