// rmc_ddr4_phy_pkg.sv
// DDR4 (JESD79-4) PHY config. STUB: fill from the JESD79-4 AC tables. DDR4 differs from DDR5 - no
// WCK (DQS-based), different gear options, different CL/CWL ranges, no per-bank-group refresh.

package rmc_ddr4_phy_pkg;
  import rmc_csr_types_pkg::phy_cfg_t;

  function automatic phy_cfg_t ddr4_phy;
    ddr4_phy.gear      = 2'b01;    // TODO: DDR4 gearing (often 1:2); placeholder
    ddr4_phy.cl        = 6'd22;    // TODO (JESD79-4)
    ddr4_phy.cwl       = 6'd16;    // TODO
    ddr4_phy.rd_pre    = 2'd0;
    ddr4_phy.wr_pre    = 2'd0;
    ddr4_phy.wck_ratio = 2'd0;     // n/a on DDR4 (DQS), kept 0
    ddr4_phy.dfi_wrlat = 6'd0;     // TODO
    ddr4_phy.dfi_rdlat = 6'd0;     // TODO
    ddr4_phy.bl_mode   = 2'd0;     // BL8 on DDR4 - re-map when the DDR4 command table lands
  endfunction

endpackage : rmc_ddr4_phy_pkg
