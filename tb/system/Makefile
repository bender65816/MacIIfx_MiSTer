VERILATOR      ?= verilator
TOP_DIR        := ../..
RTL_DIR        := $(TOP_DIR)/rtl
USE_ORACLE_CPU ?= 0

ifeq ($(USE_ORACLE_CPU),1)
CPU_SRCS := \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_alu.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_bus.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_cache.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_core.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_memsys.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_mmu.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_muldiv.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_regfile.v \
	$(TOP_DIR)/tb/oracle/ap68030/ap030_top.v
CPU_VFLAGS := -DIIFX_USE_ORACLE_CPU -I$(TOP_DIR)/tb/oracle/ap68030 -I$(TOP_DIR)/tb/oracle/ap68030/core
else
CPU_SRCS := \
	$(RTL_DIR)/cpu/mc68030/mc68030_pkg.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_ucode_rom.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_pipe_au.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_regfile.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_eu.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_pmmu.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_cache_biu.sv \
	$(RTL_DIR)/cpu/mc68030/mc68030_top.sv
CPU_VFLAGS := -I$(RTL_DIR)/cpu/mc68030
endif

FPU_SRCS := \
	$(RTL_DIR)/fpu/mc68882/mc68882_pkg.sv \
	$(RTL_DIR)/fpu/mc68882/mc68882_reg_rom.sv \
	$(RTL_DIR)/fpu/mc68882/mc68882_apu.sv \
	$(RTL_DIR)/fpu/mc68882/mc68882_cir_biu.sv \
	$(RTL_DIR)/fpu/mc68882/mc68882_top.sv

RTL_SRCS := \
	$(RTL_DIR)/pkg/iifx_pkg.sv \
	$(CPU_SRCS) \
	$(FPU_SRCS) \
	$(RTL_DIR)/bus/iifx_clocks.sv \
	$(RTL_DIR)/bus/iifx_oss.sv \
	$(RTL_DIR)/bus/iifx_biu30.sv \
	$(RTL_DIR)/mem/iifx_fmc.sv \
	$(RTL_DIR)/mem/iifx_rpu.sv \
	$(RTL_DIR)/mem/iifx_sdram.sv \
	$(RTL_DIR)/mem/iifx_ddram_arb.sv \
	$(RTL_DIR)/iop/cpu65c02_cmos.sv \
	$(RTL_DIR)/iop/iifx_iop_344s1021.sv \
	$(RTL_DIR)/iop/iifx_adb_devices.sv \
	$(RTL_DIR)/io/via6522.sv \
	$(RTL_DIR)/io/z8530_scc.sv \
	$(RTL_DIR)/io/iifx_via1_rtc.sv \
	$(RTL_DIR)/io/iifx_scc_wrap.sv \
	$(RTL_DIR)/io/asc_344s0063.sv \
	$(RTL_DIR)/scsi/scsi_dma_344s0064.sv \
	$(RTL_DIR)/scsi/scsi_targets.sv \
	$(RTL_DIR)/floppy/iifx_floppy_subsys.sv \
	$(RTL_DIR)/nubus/nubus_jmfb_824.sv \
	$(RTL_DIR)/iifx_machine.sv \
	$(TOP_DIR)/tb/unit/mem_smoke/sdram_rank_model.sv \
	sim_iifx_top.sv

VFLAGS := --cc --exe --build -j 0 -O3 -Wall \
	$(TOP_DIR)/tb/common/verilator_vendor.vlt \
	$(CPU_VFLAGS) -I$(RTL_DIR)/fpu/mc68882 \
	--top-module sim_iifx_top \
	-MAKEFLAGS "OPT_FAST=-O3" \
	-CFLAGS "-O3 -std=c++17" \
	-LDFLAGS "-lz"

.PHONY: all build clean

all: build

build: obj_dir/Vsim_iifx_top

obj_dir/Vsim_iifx_top: $(RTL_SRCS) $(wildcard $(RTL_DIR)/cpu/mc68030/rom/*.memh) $(wildcard $(RTL_DIR)/fpu/mc68882/rom/*.memh) sim_iifx_top.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) sim_iifx_top.cpp

clean:
	rm -rf obj_dir
