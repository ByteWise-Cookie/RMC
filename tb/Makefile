# Block-level directed simulations (iverilog + vvp from OSS CAD Suite).
#   make tb BLK=wrr_arb      compile + run one block TB
#   make all                 run every block TB listed below
#   make clean
# Each block names its DUT sources, its TB file, and the TB top module.

OSS   ?= $(HOME)/.local/opt/oss-cad-suite
IV    := $(OSS)/bin/iverilog
VVP   := $(OSS)/bin/vvp
BUILD := build
PKG   := ../rtl/rtl_pkg_config/rmc_cfg_pkg.sv
IVFLAGS := -g2012 -gassertions -I .

# --- per-block registration (add a row as each TB lands) ---
SRC_wrr_arb := ../rtl/mc/mc_utils/rmc_mc_wrr_arb.sv
TB_wrr_arb  := tests/module_level/wrr_arb/rmc_mc_wrr_arb_tb.sv
TOP_wrr_arb := rmc_mc_wrr_arb_tb

SRC_fifo := ../rtl/utils/rmc_fifo.sv
TB_fifo  := tests/module_level/fifo/rmc_fifo_tb.sv
TOP_fifo := rmc_fifo_tb

SRC_async_fifo := ../rtl/utils/rmc_async_fifo.sv
TB_async_fifo  := tests/module_level/async_fifo/rmc_async_fifo_tb.sv
TOP_async_fifo := rmc_async_fifo_tb

SRC_sram := ../rtl/utils/rmc_sram.sv
TB_sram  := tests/module_level/sram/rmc_sram_tb.sv
TOP_sram := rmc_sram_tb

SRC_regfile := ../rtl/utils/rmc_regfile.sv
TB_regfile  := tests/module_level/regfile/rmc_regfile_tb.sv
TOP_regfile := rmc_regfile_tb

BLOCKS := wrr_arb fifo async_fifo sram regfile

BLK ?= wrr_arb

.PHONY: tb all clean
tb:
	@mkdir -p $(BUILD)
	$(IV) $(IVFLAGS) -s $(TOP_$(BLK)) -o $(BUILD)/$(BLK).vvp $(PKG) $(SRC_$(BLK)) $(TB_$(BLK))
	@$(VVP) $(BUILD)/$(BLK).vvp

all:
	@for b in $(BLOCKS); do echo "### $$b"; $(MAKE) --no-print-directory tb BLK=$$b || exit 1; done

clean:
	rm -rf $(BUILD)
