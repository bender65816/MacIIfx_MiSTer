ROOT := ../../..
RTL  := $(ROOT)/rtl

SV_SRCS := \
	$(RTL)/cpu/mc68030/mc68030_pkg.sv \
	$(RTL)/cpu/mc68030/mc68030_pmmu.sv \
	tb_cpu_pmmu.sv

OBJ_DIR := obj_dir
BIN     := $(OBJ_DIR)/Vtb_cpu_pmmu

.PHONY: all run lint clean

all: run

$(BIN): $(SV_SRCS) tb_cpu_pmmu.cpp
	verilator --cc --exe --build -j 0 -Wall -O3 \
		$(SV_SRCS) tb_cpu_pmmu.cpp \
		--top-module tb_cpu_pmmu -Mdir $(OBJ_DIR)

run: $(BIN)
	./$(BIN)

lint:
	verilator --lint-only -Wall $(SV_SRCS) --top-module tb_cpu_pmmu

clean:
	rm -rf $(OBJ_DIR)
