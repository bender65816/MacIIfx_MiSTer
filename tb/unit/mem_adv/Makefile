VERILATOR ?= verilator
CXX       ?= g++
TOP_DIR   := ../../..
RTL_DIR   := $(TOP_DIR)/rtl
OBJ_DIR   := obj_dir

VFLAGS    := --cc --Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM -O2
VERILATOR_ROOT := $(shell $(VERILATOR) -getenv VERILATOR_ROOT)
VINC      := -isystem $(VERILATOR_ROOT)/include -isystem $(VERILATOR_ROOT)/include/vltstd -Wno-sign-compare -Wno-unused-parameter

FMC_MK    := $(OBJ_DIR)/fmc/Viifx_fmc.mk
RPU_MK    := $(OBJ_DIR)/rpu/Viifx_rpu.mk
ARB_MK    := $(OBJ_DIR)/arb/Viifx_ddram_arb.mk

FMC_LIB   := $(OBJ_DIR)/fmc/Viifx_fmc__ALL.a
RPU_LIB   := $(OBJ_DIR)/rpu/Viifx_rpu__ALL.a
ARB_LIB   := $(OBJ_DIR)/arb/Viifx_ddram_arb__ALL.a

TARGET    := $(OBJ_DIR)/tb_mem_adv

.PHONY: all build run clean

all: build

build: $(TARGET)

$(FMC_MK): $(RTL_DIR)/pkg/iifx_pkg.sv $(RTL_DIR)/mem/iifx_fmc.sv
	@mkdir -p $(OBJ_DIR)/fmc
	$(VERILATOR) $(VFLAGS) -Mdir $(OBJ_DIR)/fmc --top-module iifx_fmc $^

$(RPU_MK): $(RTL_DIR)/mem/iifx_rpu.sv
	@mkdir -p $(OBJ_DIR)/rpu
	$(VERILATOR) $(VFLAGS) -Mdir $(OBJ_DIR)/rpu --top-module iifx_rpu $^

$(ARB_MK): $(RTL_DIR)/pkg/iifx_pkg.sv $(RTL_DIR)/mem/iifx_ddram_arb.sv
	@mkdir -p $(OBJ_DIR)/arb
	$(VERILATOR) $(VFLAGS) -Mdir $(OBJ_DIR)/arb --top-module iifx_ddram_arb $^

$(FMC_LIB): $(FMC_MK)
	$(MAKE) -C $(OBJ_DIR)/fmc -f Viifx_fmc.mk Viifx_fmc__ALL.a

$(RPU_LIB): $(RPU_MK)
	$(MAKE) -C $(OBJ_DIR)/rpu -f Viifx_rpu.mk Viifx_rpu__ALL.a

$(ARB_LIB): $(ARB_MK)
	$(MAKE) -C $(OBJ_DIR)/arb -f Viifx_ddram_arb.mk Viifx_ddram_arb__ALL.a

$(TARGET): tb_mem_adv.cpp $(FMC_LIB) $(RPU_LIB) $(ARB_LIB)
	$(CXX) -std=c++17 -O2 -Wall -Wextra \
		$(VINC) -I$(OBJ_DIR)/fmc -I$(OBJ_DIR)/rpu -I$(OBJ_DIR)/arb \
		tb_mem_adv.cpp \
		$(VERILATOR_ROOT)/include/verilated.cpp \
		$(VERILATOR_ROOT)/include/verilated_threads.cpp \
		$(FMC_LIB) $(RPU_LIB) $(ARB_LIB) \
		-pthread -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(OBJ_DIR)
