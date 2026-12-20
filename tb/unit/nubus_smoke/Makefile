TOP       := nubus_jmfb_824
ROOT      := ../../..
OBJ_DIR   := obj_dir
VLT       := $(ROOT)/tb/common/verilator_vendor.vlt
RTL_SRCS  := $(ROOT)/rtl/pkg/iifx_pkg.sv $(ROOT)/rtl/nubus/nubus_jmfb_824.sv
CPP_SRCS  := tb_nubus_824.cpp

.PHONY: all lint run clean

all: run

lint:
	verilator --lint-only -Wall $(VLT) $(RTL_SRCS)

$(OBJ_DIR)/V$(TOP): $(RTL_SRCS) $(CPP_SRCS) $(VLT)
	verilator --cc --exe --build -j 0 -Wall --top-module $(TOP) \
		-Mdir $(OBJ_DIR) $(VLT) $(RTL_SRCS) $(CPP_SRCS)

run: $(OBJ_DIR)/V$(TOP)
	./$(OBJ_DIR)/V$(TOP) $(DECLROM_PATH)

clean:
	rm -rf $(OBJ_DIR)
