# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v
# IHP's simulation models of the instruction and data memory macros (src/ has only
# their black boxes)
SRAM_MODELS = $(PWD)/models/RM_IHPSG13_2P_core_behavioral_bm_bist_ideal.v \
              $(PWD)/models/RM_IHPSG13_2P_256x16_c2_bm_bist.v \
              $(PWD)/models/RM_IHPSG13_1P_core_behavioral_bm_bist.v \
              $(PWD)/models/RM_IHPSG13_1P_1024x16_c2_bm_bist.v

ifneq ($(GATES),yes)

# RTL simulation. By default the instruction and data memories are behavioural
# models with the SRAM macros' timing. IMEM_SRAM=1 uses IHP's own models of the
# macros (test/models), as the ASIC is built; IMEM_LATCH=1 the old latch memory; both
# for the port-level tests only (test and test_scoreboard reach into the
# behavioural memory). CRC_PARALLEL=1 builds the 8-bit CRC datapath.
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
ifeq ($(IMEM_SRAM),1)
SIM_BUILD				= sim_build/rtl_sram
COMPILE_ARGS    += -DIMEM_SRAM -DDMEM_SRAM -DFIFO_LATCH -DFUNCTIONAL
VERILOG_SOURCES += $(SRAM_MODELS)
endif
ifeq ($(IMEM_LATCH),1)
SIM_BUILD				= sim_build/rtl_latch
COMPILE_ARGS    += -DIMEM_LATCH
endif
ifeq ($(CRC_PARALLEL),1)
SIM_BUILD				:= $(SIM_BUILD)_crcpar
COMPILE_ARGS    += -DCRC_PARALLEL
endif

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13g2/libs.ref/sg13g2_io/verilog/sg13g2_io.v
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13g2/libs.ref/sg13g2_stdcell/verilog/sg13g2_stdcell.v
VERILOG_SOURCES += $(SRAM_MODELS)

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Shared host library (host/pioemu.py), also used by the ESP32 scripts
export PYTHONPATH := $(PWD)/../host:$(PYTHONPATH)

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Testbench: tb (one chip, default), tb_pair (two chips, protocol tests) or
# tb_de1soc (the DE1-SoC rig top level). `make` runs tb; `make protocols` runs
# tb_pair and `make rig` runs tb_de1soc.
TB ?= tb
VERILOG_SOURCES += $(PWD)/$(TB).v
TOPLEVEL = $(TB)

ifeq ($(TB),tb_pair)
SIM_BUILD := $(SIM_BUILD)_pair
VERILOG_SOURCES += $(PWD)/../fpga/pio_pair.v
COCOTB_RESULTS_FILE = results_pair.xml
COCOTB_TEST_MODULES = test_protocols,test_usb,test_can,test_multi,test_uart_formats,test_jtag,test_swd,test_ps2,test_eth
else ifeq ($(TB),tb_de1soc)
SIM_BUILD := $(SIM_BUILD)_de1soc
VERILOG_SOURCES += $(PWD)/../fpga/pio_pair.v $(PWD)/../fpga/de1soc/de1soc_top.v
COCOTB_RESULTS_FILE = results_de1soc.xml
COCOTB_TEST_MODULES = test_de1soc
else
# List test modules to run, separated by commas and without the .py suffix.
# test and test_scoreboard poke internal signals, so gate level runs only the
# port-level tests in test_gl and test_spi.
ifneq ($(GATES),yes)
COCOTB_TEST_MODULES = test,test_scoreboard,test_gl,test_spi,test_two_sm,test_features,test_blocks,test_aux,test_improvements,test_dmem
else
COCOTB_TEST_MODULES = test_gl,test_spi,test_two_sm,test_features,test_blocks,test_aux,test_improvements,test_dmem
endif
endif

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim

# Protocol tests (UART / SPI / I2C programs) on the two-chip testbench
.PHONY: protocols
protocols:
	$(MAKE) TB=tb_pair

# DE1-SoC rig top level (fpga/de1soc) with the testbench playing the ESP32
.PHONY: rig
rig:
	$(MAKE) TB=tb_de1soc
