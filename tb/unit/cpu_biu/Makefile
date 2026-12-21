VERILATOR ?= verilator
CXX       ?= g++
TOP_DIR   := ../../..
RTL_DIR   := $(TOP_DIR)/rtl
OBJ_DIR   := obj_dir

VFLAGS    := --cc --Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM -O2
VERILATOR_ROOT := $(shell $(VERILATOR) -getenv VERILATOR_ROOT)
VINC      := -isystem $(VERILATOR_ROOT)/include -isystem $(VERILATOR_ROOT)/include/vltstd -Wno-sign-compare -Wno-unused-parameter

BIU_MK    := $(OBJ_DIR)/biu/Vmc68030_cache_biu.mk
WRAP_MK   := $(OBJ_DIR)/wrap/Vtb_cpu_biu_fmc_wrap.mk

BIU_LIB   := $(OBJ_DIR)/biu/Vmc68030_cache_biu__ALL.a
WRAP_LIB  := $(OBJ_DIR)/wrap/Vtb_cpu_biu_fmc_wrap__ALL.a

TARGET    := $(OBJ_DIR)/tb_cpu_biu

.PHONY: all build run clean

all: build

build: $(TARGET)

$(BIU_MK): $(RTL_DIR)/cpu/mc68030/mc68030_pkg.sv $(RTL_DIR)/cpu/mc68030/mc68030_cache_biu.sv
	@mkdir -p $(OBJ_DIR)/biu
	$(VERILATOR) $(VFLAGS) -Mdir $(OBJ_DIR)/biu --top-module mc68030_cache_biu $^

$(WRAP_MK): $(RTL_DIR)/pkg/iifx_pkg.sv $(RTL_DIR)/cpu/mc68030/mc68030_pkg.sv $(RTL_DIR)/mem/iifx_fmc.sv $(RTL_DIR)/cpu/mc68030/mc68030_cache_biu.sv tb_cpu_biu_fmc_wrap.sv
	@mkdir -p $(OBJ_DIR)/wrap
	$(VERILATOR) $(VFLAGS) -Mdir $(OBJ_DIR)/wrap --top-module tb_cpu_biu_fmc_wrap $^

$(BIU_LIB): $(BIU_MK)
	$(MAKE) -C $(OBJ_DIR)/biu -f Vmc68030_cache_biu.mk Vmc68030_cache_biu__ALL.a

$(WRAP_LIB): $(WRAP_MK)
	$(MAKE) -C $(OBJ_DIR)/wrap -f Vtb_cpu_biu_fmc_wrap.mk Vtb_cpu_biu_fmc_wrap__ALL.a

$(TARGET): tb_cpu_biu.cpp $(BIU_LIB) $(WRAP_LIB)
	$(CXX) -std=c++17 -O2 -Wall -Wextra \
		$(VINC) -I$(OBJ_DIR)/biu -I$(OBJ_DIR)/wrap \
		tb_cpu_biu.cpp \
		$(VERILATOR_ROOT)/include/verilated.cpp \
		$(VERILATOR_ROOT)/include/verilated_threads.cpp \
		$(BIU_LIB) $(WRAP_LIB) \
		-pthread -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(OBJ_DIR)
