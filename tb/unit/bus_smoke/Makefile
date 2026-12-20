ROOT := ../../..
RTL  := $(ROOT)/rtl
VLT  := $(ROOT)/tb/common/verilator_vendor.vlt

SV_SRCS := \
	$(RTL)/pkg/iifx_pkg.sv \
	$(RTL)/bus/iifx_clocks.sv \
	$(RTL)/bus/iifx_oss.sv \
	$(RTL)/bus/iifx_biu30.sv \
	tb_bus_smoke.sv

OBJ_DIR := obj_dir
BIN     := $(OBJ_DIR)/Vtb_bus_smoke

.PHONY: all run lint clean

all: run

$(BIN): $(SV_SRCS) tb_bus_smoke.cpp $(VLT)
	verilator --cc --exe --build -j 0 -Wall -O3 \
		$(VLT) $(SV_SRCS) tb_bus_smoke.cpp \
		--top-module tb_bus_smoke -Mdir $(OBJ_DIR)

run: $(BIN)
	./$(BIN)

lint:
	verilator --lint-only -Wall $(VLT) $(SV_SRCS) --top-module tb_bus_smoke

clean:
	rm -rf $(OBJ_DIR)
