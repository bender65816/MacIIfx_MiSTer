ROOT := ../../..
VERILATOR ?= verilator

RTL_SRCS := \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pkg.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_ucode_rom.sv \
	$(ROOT)/rtl/cpu/mc68030/mc68030_pipe_au.sv \
	tb_cpu_seq.sv

VFLAGS := -Wall --cc --exe --build -j 4 \
	-I$(ROOT)/rtl/cpu/mc68030 \
	--top-module tb_cpu_seq \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

all: obj_dir/Vtb_cpu_seq

obj_dir/Vtb_cpu_seq: $(RTL_SRCS) tb_cpu_seq.cpp \
	$(ROOT)/rtl/cpu/mc68030/rom/mc68030_decode.memh \
	$(ROOT)/rtl/cpu/mc68030/rom/mc68030_ucode.memh
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_cpu_seq.cpp

run: obj_dir/Vtb_cpu_seq
	./obj_dir/Vtb_cpu_seq

clean:
	rm -rf obj_dir

.PHONY: all run clean
