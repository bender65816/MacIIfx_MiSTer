# Verilator unit testbench for Apple 344S0064-C SCSI DMA + SCSI-2 Targets
VERILATOR ?= verilator
TOP       := tb_scsi_top
VLT       := ../../common/verilator_vendor.vlt
RTL       := ../../../rtl/scsi/scsi_dma_344s0064.sv ../../../rtl/scsi/scsi_targets.sv tb_scsi_top.sv
CPP       := tb_scsi_smoke.cpp
OBJ_DIR   := obj_dir
BIN       := $(OBJ_DIR)/V$(TOP)

.PHONY: all lint build run clean

all: run

lint:
	$(VERILATOR) --lint-only -Wall $(VLT) --top-module $(TOP) $(RTL)

build:
	$(VERILATOR) --cc --exe --build -j 0 -Wall $(VLT) --top-module $(TOP) \
		--Mdir $(OBJ_DIR) $(RTL) $(CPP)

run: build
	./$(BIN)

clean:
	rm -rf $(OBJ_DIR)
