// rmc_csr_types_pkg.sv
// Version-agnostic CSR struct shapes. Each DDR generation fills these with its own values under
// csr_config/<gen>/. The timing field set is NOT redefined here - it is rmc_timing_t in
// rmc_mc_timing_pkg (groups 1-10); this package carries the config categories that live outside the
// scoreboard timing: PHY, mode-register shadow, and maintenance.

package rmc_csr_types_pkg;

  localparam int N_MR = 64;                 // DDR5 mode registers MR0..MR63

  // PHY / DFI-facing config - drives the phaser + DFI encoders (not the scoreboards)
  typedef struct packed {
    logic [1:0]  gear;        // 00 = 1:1, 01 = 1:2, 10 = 1:4
    logic [5:0]  cl;          // CAS read latency  (tAA, nCK)
    logic [5:0]  cwl;         // CAS write latency (nCK)
    logic [1:0]  rd_pre;      // read preamble  (1/2/3/4 tCK)
    logic [1:0]  wr_pre;      // write preamble
    logic [1:0]  wck_ratio;   // WCK:CK ratio (2:1 / 4:1)
    logic [5:0]  dfi_wrlat;   // DFI write command-to-data latency
    logic [5:0]  dfi_rdlat;   // DFI read  command-to-data latency
    logic [1:0]  bl_mode;     // BL16 / BL32 / OTF
  } phy_cfg_t;

  // Maintenance scheduling config - owned by the refresh/RFM/ZQ engines
  typedef struct packed {
    logic [13:0] t_refi;      // refresh interval (1x)
    logic [11:0] t_rfc1;      // all-bank refresh
    logic [9:0]  t_rfc2;      // 2x refresh
    logic [9:0]  t_rfcsb;     // same-bank refresh
    logic [6:0]  raaimt;      // RFM: rolling-accumulated-ACT initial mgmt threshold
    logic [8:0]  raammt;      // RFM: max mgmt threshold
    logic [3:0]  raadec;      // RFM: RAA decrement per REF
    logic [11:0] t_zqcal;     // ZQ calibration
    logic [6:0]  t_zqlat;     // ZQ latch
  } maint_cfg_t;

  // Mode-register shadow: what the controller programs into the DRAM at init (MRW). One byte per MR.
  typedef logic [N_MR-1:0][7:0] mode_cfg_t;

endpackage : rmc_csr_types_pkg
