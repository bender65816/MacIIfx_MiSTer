TOP     := iifx_floppy_subsys
RTL     := ../../../rtl/floppy/iifx_floppy_subsys.sv
VLT     := ../../common/verilator_vendor.vlt
TB      := tb_floppy_smoke.cpp
OBJ_DIR := obj_dir
BIN     := $(OBJ_DIR)/V$(TOP)

VERILATOR_FLAGS := --cc --exe --build -j 0 -Wall --timing $(VLT) --top-module $(TOP)

.PHONY: all run lint clean

all: $(BIN)

$(BIN): $(RTL) $(TB) $(VLT)
	verilator $(VERILATOR_FLAGS) $(RTL) $(TB) -Mdir $(OBJ_DIR)

run: $(BIN)
	./$(BIN)

lint:
	verilator --lint-only -Wall $(VLT) $(RTL)

clean:
	rm -rf $(OBJ_DIR)
