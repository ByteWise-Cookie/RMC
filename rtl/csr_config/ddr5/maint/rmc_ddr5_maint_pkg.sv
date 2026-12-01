// rmc_ddr5_maint_pkg.sv
// DDR5 (JESD79-5) maintenance config values: refresh (tREFI, tRFC1/2/sb), refresh management RFM
// (the RAA rolling-ACT counters), and ZQ calibration. Owned by the maintenance engine. Placeholder
// nCK/count defaults - density/speed-bin exact values from the JESD79-5 tables. (These overlap the
// refresh/RFM/ZQ groups in rmc_mc_timing_pkg today; this is the maintenance engine's own view.)

package rmc_ddr5_maint_pkg;
  import rmc_csr_types_pkg::maint_cfg_t;

  function automatic maint_cfg_t ddr5_maint;
    ddr5_maint.t_refi  = 14'd12480;   // 3.9 us at the 1x rate
    ddr5_maint.t_rfc1  = 12'd1312;    // all-bank refresh (24Gb-ish)
    ddr5_maint.t_rfc2  = 10'd704;     // 2x mode
    ddr5_maint.t_rfcsb = 10'd416;     // same-bank refresh
    ddr5_maint.raaimt  = 7'd80;       // RFM initial mgmt threshold (ACTs)
    ddr5_maint.raammt  = 9'd480;      // RFM max mgmt threshold
    ddr5_maint.raadec  = 4'd8;        // RAA decrement per REF
    ddr5_maint.t_zqcal = 12'd3200;    // ZQCAL (~1 us)
    ddr5_maint.t_zqlat = 7'd96;       // ZQ latch
  endfunction

endpackage : rmc_ddr5_maint_pkg
