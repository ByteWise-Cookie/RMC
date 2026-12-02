# verif/mc_trace/Makefile
#
# Verilator C++ performance harness for rmc_mc_top (scheduler / command path only).
# Real DDR5-6400 timing (RMC_TIMING_DFLT) is the DUT's default T_INIT -- no override here.
#
#   make build                 # verilate + compile
#   make run [REQS=2000]        # build if needed, run all 7 traffic patterns
#   make clean
#
# Run from the repo root:  make -C verif/mc_trace run REQS=2000
# Verilator is expected on PATH from ~/.local/opt/oss-cad-suite/bin.

RTL        := ../../rtl
VERILATOR  ?= verilator
TOP        := mc_perf_top
REQS       ?= 2000
OBJ        := obj_dir

# package / util / mc source list = exactly what the scheduler TB builds with, + this wrapper
PKGS := \
  $(RTL)/rtl_pkg_config/rmc_cfg_pkg.sv \
  $(RTL)/rtl_pkg_config/rmc_mc_timing_pkg.sv \
  $(RTL)/rtl_pkg_config/rmc_cmd_pkg.sv

UTILS := \
  $(RTL)/utils/rmc_fifo.sv \
  $(RTL)/mc/mc_utils/rmc_mc_wrr_arb.sv \
  $(RTL)/mc/mc_utils/rmc_mc_pick2.sv

MC := \
  $(RTL)/mc/rmc_bank.sv \
  $(RTL)/mc/rmc_mc_bank_sb.sv \
  $(RTL)/mc/rmc_mc_bg_sb.sv \
  $(RTL)/mc/rmc_mc_rank_sb.sv \
  $(RTL)/mc/rmc_mc_maint.sv \
  $(RTL)/mc/rmc_mc_dfi_ca.sv \
  $(RTL)/mc/rmc_mc_timing_csr.sv \
  $(RTL)/mc/rmc_mc_packet_tcam.sv \
  $(RTL)/mc/rmc_mc_wlre.sv \
  $(RTL)/mc/rmc_mc_rank_d_abr.sv \
  $(RTL)/mc/rmc_mc_top.sv

SRCS := $(PKGS) $(UTILS) $(MC) mc_perf_top.sv

VFLAGS := --cc --exe --build -j 0 --timing \
  -Wno-fatal -Wno-PINMISSING -Wno-UNUSED -Wno-IMPORTSTAR -Wno-VARHIDDEN \
  -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
  --top-module $(TOP)

.PHONY: build run clean
build: $(OBJ)/V$(TOP)

$(OBJ)/V$(TOP): $(SRCS) sim_main.cpp
	$(VERILATOR) $(VFLAGS) $(SRCS) --exe sim_main.cpp

run: build
	@mkdir -p logs
	./$(OBJ)/V$(TOP) +reqs=$(REQS)

clean:
	rm -rf $(OBJ)
