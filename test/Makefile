SIM ?= icarus
# Default RTL invocation gets one process and evidence directory per suite.
# GATES=yes and explicit module selections use cocotb's own make targets.
ifeq ($(strip $(filter yes,$(GATES)) $(COCOTB_TEST_MODULES) $(MAKECMDGOALS)),)
.DEFAULT_GOAL := regression
.PHONY: regression
regression:
	bash ../scripts/regress.sh
else
FST ?= -fst
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(CURDIR)/../src
VERIF_DIR = $(CURDIR)/../verif
# Canonical tapeout source list: mirrors info.yaml source_files (no golden
# model, no retired can_ctrl). The golden model is compiled only so tb.v can
# instantiate it for the differential smoke suite.
PROJECT_SOURCES = tt_um_pairlane.v host_spi.v lane.v imem.v pin_map.v

ifneq ($(GATES),yes)
SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(VERIF_DIR)/golden/tt_um_pair_lane.v
else
SIM_BUILD = sim_build/gl
PDK ?= ihp-sg13cmos5l
CELL = $(patsubst ihp-%,%,$(PDK))
REF = $(PDK_ROOT)/$(PDK)/libs.ref
STD = $(REF)/$(CELL)_stdcell/verilog/$(CELL)
COMPILE_ARGS += -DGL_TEST -DFUNCTIONAL -DSIM
VERILOG_SOURCES += $(REF)/$(CELL)_io/verilog/$(CELL)_io.v
VERILOG_SOURCES += $(wildcard $(STD)_udp.v) $(STD)_stdcell.v
VERILOG_SOURCES += $(CURDIR)/gate_level_netlist.v
COCOTB_TEST_MODULES ?= test,test_concurrency
endif

ifeq ($(SIM),verilator)
COMPILE_ARGS += --coverage-line --coverage-toggle -Wno-fatal --timing
else
COMPILE_ARGS += -g2012
endif
COMPILE_ARGS += -I$(SRC_DIR)
CUSTOM_COMPILE_DEPS += $(CURDIR)/monitor.svh
VERILOG_SOURCES += $(CURDIR)/tb.v
TOPLEVEL = tb
# Explicit single-simulation target. Full RTL discovery lives in regress.sh.
COCOTB_TEST_MODULES ?= test
export PYTHONPATH := $(CURDIR)/../driver:$(CURDIR):$(VERIF_DIR)/uart/test/testcase:$(VERIF_DIR)/uart/models:$(VERIF_DIR)/uart/prog:$(VERIF_DIR)/i2c/test/testcase:$(VERIF_DIR)/i2c/models:$(VERIF_DIR)/i2c/prog:$(VERIF_DIR)/spi:$(VERIF_DIR)/smbus/test/testcase:$(VERIF_DIR)/smbus/models:$(VERIF_DIR)/smbus/prog:$(VERIF_DIR)/can/models:$(PYTHONPATH)

include $(shell cocotb-config --makefiles)/Makefile.sim
endif
