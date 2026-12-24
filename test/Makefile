# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = project.v pemu_core.v pemu_fifo.v pemu_imem.v pemu_host_spi.v pemu_regs.v pemu_pinmux.v

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_io/verilog/sg13cmos5l_io.v
VERILOG_SOURCES += $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog/sg13cmos5l_stdcell.v
VERILOG_SOURCES += $(wildcard $(PDK_ROOT)/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog/sg13cmos5l_udp.v)

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES ?= test,test_isa,test_shift,test_sys

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim

# Differential lock-step test (RTL vs model/pemu_iss.py), not part of the default suite.
# make diff [PEMU_SEED=n] [PEMU_SCENARIOS=n] [PEMU_CYCLES=n] [PEMU_SCEN_SEED=n]
.PHONY: diff
diff:
	$(MAKE) COCOTB_TEST_MODULES=test_diff COCOTB_PLUSARGS=+nodump COCOTB_RESULTS_FILE=results_diff.xml

# Firmware tests (fw/uart, fw/spi, fw/i2c, fw/demo on the RTL through the host SPI pins),
# ~1.5 min; kept out of the default suite to keep `make` short.  make fw
.PHONY: fw
fw:
	$(MAKE) COCOTB_TEST_MODULES=test_fw_uart,test_fw_spi,test_fw_i2c,test_fw_demo COCOTB_RESULTS_FILE=results_fw.xml
