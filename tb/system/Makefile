VERILATOR ?= verilator
TOP_DIR   := ../..
RTL_DIR   := $(TOP_DIR)/rtl

RTL_SRCS := \
	$(RTL_DIR)/pkg/iifx_pkg.sv \
	$(RTL_DIR)/cpu/ap68030/ap030_alu.v \
	$(RTL_DIR)/cpu/ap68030/ap030_bus.v \
	$(RTL_DIR)/cpu/ap68030/ap030_cache.v \
	$(RTL_DIR)/cpu/ap68030/ap030_core.v \
	$(RTL_DIR)/cpu/ap68030/ap030_memsys.v \
	$(RTL_DIR)/cpu/ap68030/ap030_mmu.v \
	$(RTL_DIR)/cpu/ap68030/ap030_muldiv.v \
	$(RTL_DIR)/cpu/ap68030/ap030_regfile.v \
	$(RTL_DIR)/cpu/ap68030/ap030_top.v \
	$(RTL_DIR)/fpu/ap040_fpu.v \
	$(wildcard $(RTL_DIR)/fpu/*.sv) \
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
	-I$(RTL_DIR)/cpu/ap68030 -I$(RTL_DIR)/cpu/ap68030/core -I$(RTL_DIR)/fpu \
	--top-module sim_iifx_top \
	-CFLAGS "-O3 -std=c++17" \
	-LDFLAGS "-lz"

.PHONY: all build clean

all: build

build: obj_dir/Vsim_iifx_top

obj_dir/Vsim_iifx_top: $(RTL_SRCS) sim_iifx_top.cpp
	$(VERILATOR) $(VFLAGS) $(RTL_SRCS) sim_iifx_top.cpp

clean:
	rm -rf obj_dir
