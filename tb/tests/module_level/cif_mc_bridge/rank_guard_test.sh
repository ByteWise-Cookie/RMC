#!/usr/bin/env bash
# The bridge's parameter guards, in Icarus and Verilator, also when Verilator is told to ignore
# warnings. Legal values must elaborate, illegal ones must be rejected by their own guard:
#   N_RANKS      a power of two and >= 2
#   REQ_DEPTH    a power of two and >= 4
#   SYNC_STAGES  >= 2
# Run from the repo root:
#   bash tb/tests/module_level/cif_mc_bridge/rank_guard_test.sh <empty work directory>
W=${1:?give a work directory}
SRC="rtl/utils/rmc_async_fifo.sv rtl/utils/rmc_sram.sv rtl/rmc_cif_mc_bridge.sv"
PKG=rtl/rtl_pkg_config/rmc_cfg_pkg.sv
bad=0

# try <parameter> <value> <pass|fail>
try() {
  local param=$1 val=$2 want=$3 cfg=$PKG iv="" vl="" stop line tool got r log
  case $param in
    N_RANKS)
      cfg="$W/cfg_r$val.sv"
      sed "s/parameter int N_RANKS = [0-9]*;/parameter int N_RANKS = $val;/" $PKG > "$cfg"
      grep -q "N_RANKS = $val;" "$cfg" || { echo "could not set N_RANKS=$val"; exit 1; }
      stop=STOP_N_RANKS ;;
    *)
      iv="-Prmc_cif_mc_bridge.$param=$val"; vl="-G$param=$val"; stop="STOP_$param" ;;
  esac
  line=$(grep -n "localparam logic $stop" rtl/rmc_cif_mc_bridge.sv | cut -d: -f1)
  [ -n "$line" ] || { echo "guard for $param not found"; exit 1; }
  for tool in iverilog verilator verilator-all-warnings-off; do
    log="$W/$tool.$param.$val.log"
    case $tool in
      iverilog)  iverilog -g2012 -s rmc_cif_mc_bridge $iv -o "$W/r.vvp" "$cfg" $SRC ;;
      verilator) verilator --lint-only -Wno-fatal $vl --top-module rmc_cif_mc_bridge \
                   "$cfg" $SRC ;;
      *)         verilator --lint-only -Wno-fatal -Wno-lint -Wno-style -Wno-USERERROR \
                   -Wno-USERFATAL -Wno-MODMISSING $vl --top-module rmc_cif_mc_bridge \
                   "$cfg" $SRC ;;
    esac > "$log" 2>&1
    if [ $? -eq 0 ]; then got=pass; else got=fail; fi
    # a rejection must be the guard's, not some other error
    if [ $want = fail ] && ! grep -q "rmc_cif_mc_bridge.sv:$line:" "$log"; then
      got="$got-elsewhere"
    fi
    if [ $got = $want ]; then r=ok; else r=WRONG; bad=1; fi
    echo "$param=$val $tool: elaboration $got ($r)"
  done
}

for v in 2 4;     do try N_RANKS     $v pass; done
for v in 1 3;     do try N_RANKS     $v fail; done
for v in 4 8 16;  do try REQ_DEPTH   $v pass; done
for v in 2 6 12;  do try REQ_DEPTH   $v fail; done
for v in 2 3;     do try SYNC_STAGES $v pass; done
for v in 0 1;     do try SYNC_STAGES $v fail; done
if [ $bad -eq 0 ]; then echo "TEST PASSED"; else echo "TEST FAILED"; exit 1; fi
