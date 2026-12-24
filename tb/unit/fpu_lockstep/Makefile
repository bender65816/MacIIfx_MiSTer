ROOT := ../../..
VERILATOR ?= verilator
COUNT ?= 1000000

RTL_SRCS := \
	$(ROOT)/rtl/fpu/mc68882/mc68882_pkg.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_reg_rom.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_apu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_cir_biu.sv \
	$(ROOT)/rtl/fpu/mc68882/mc68882_top.sv \
	$(ROOT)/tb/oracle/mc68882_ref/mc68882_ref_top.sv \
	tb_fpu_lockstep.sv

MEMH_DEPS := $(wildcard $(ROOT)/rtl/fpu/mc68882/rom/*.memh)

VFLAGS := -Wall --cc --exe --build -j 0 -O2 \
	-I$(ROOT)/rtl/fpu/mc68882 \
	-I$(ROOT)/tb/oracle/mc68882_ref \
	--top-module tb_fpu_lockstep \
	-CFLAGS "-O2 -std=c++17 -Wall -Wextra"

.PHONY: all build run smoke clean

all: build

build: obj_dir/Vtb_fpu_lockstep

obj_dir/Vtb_fpu_lockstep: $(RTL_SRCS) $(MEMH_DEPS) $(ROOT)/tb/oracle/mc68882_ref/mc68882_ref_ext.svh tb_fpu_lockstep.cpp Makefile
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) tb_fpu_lockstep.cpp

run: obj_dir/Vtb_fpu_lockstep
	./obj_dir/Vtb_fpu_lockstep --count $(COUNT) $(ARGS)

smoke: obj_dir/Vtb_fpu_lockstep
	./obj_dir/Vtb_fpu_lockstep --smoke $(ARGS)

clean:
	rm -rf obj_dir
