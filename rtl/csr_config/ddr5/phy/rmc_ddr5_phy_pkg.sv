// rmc_ddr5_phy_pkg.sv
// DDR5 (JESD79-5) PHY / DFI config values. Drives the command phaser + DFI encoders: gear ratio,
// CAS latencies, preamble, DFI command-to-data latency, WCK ratio, burst length. Placeholder
// DDR5-6400 defaults - exact per-speed-bin numbers come from the JESD79-5 AC tables / the PHY.

package rmc_ddr5_phy_pkg;
  import rmc_csr_types_pkg::phy_cfg_t;

  function automatic phy_cfg_t ddr5_phy;
    ddr5_phy.gear      = 2'b10;    // default 1:4 (quarter-rate controller, 2 cmd slots/bundle)
    ddr5_phy.cl        = 6'd46;    // tAA
    ddr5_phy.cwl       = 6'd44;
    ddr5_phy.rd_pre    = 2'd1;     // 2 tCK read preamble
    ddr5_phy.wr_pre    = 2'd1;
    ddr5_phy.wck_ratio = 2'd0;     // 0 = 2:1, 1 = 4:1
    ddr5_phy.dfi_wrlat = 6'd20;
    ddr5_phy.dfi_rdlat = 6'd24;
    ddr5_phy.bl_mode   = 2'd0;     // BL16
  endfunction

endpackage : rmc_ddr5_phy_pkg
