// rmc_ddr4_timing_pkg.sv
// DDR4 (JESD79-4) scoreboard AC timing. STUB. DDR4 reuses the rmc_timing_t shape but with different
// numbers and without the DDR5-only fields (no per-bank-group REF/PRE partials, no RFM/RAA, no WCK).
// Fill DDR4_TIMING from the JESD79-4 AC tables; for now it mirrors the DDR5 default so the type
// resolves. TODO: real DDR4 numbers + drop the DDR5-only fields in the DDR4 scoreboard build.

package rmc_ddr4_timing_pkg;
  import rmc_mc_timing_pkg::rmc_timing_t;
  import rmc_mc_timing_pkg::RMC_TIMING_DFLT;

  localparam rmc_timing_t DDR4_TIMING = RMC_TIMING_DFLT;   // TODO: JESD79-4 values

endpackage : rmc_ddr4_timing_pkg
