// rmc_ddr5_timing_pkg.sv
// DDR5 (JESD79-5) scoreboard AC timing. The full field set (rmc_timing_t, groups 1-10) and its
// DDR5 default numbers live in rtl/rtl_pkg_config/rmc_mc_timing_pkg.sv today; this package re-exports
// them under the versioned name so the config tree is the single lookup point for "DDR5 timing".
// MIGRATION TODO: move the number table physically here and leave only the rmc_timing_t *type* in a
// common package, so each generation's timing is exactly one file under <gen>/timing.

package rmc_ddr5_timing_pkg;
  import rmc_mc_timing_pkg::rmc_timing_t;
  import rmc_mc_timing_pkg::RMC_TIMING_DFLT;

  localparam rmc_timing_t DDR5_TIMING = RMC_TIMING_DFLT;

endpackage : rmc_ddr5_timing_pkg
