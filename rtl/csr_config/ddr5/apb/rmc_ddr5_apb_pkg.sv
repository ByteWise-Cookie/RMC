// rmc_ddr5_apb_pkg.sv
// DDR5 APB register MAP - addresses/offsets only, no values. rmc_csr decodes paddr against these to
// route a host read/write to the right config block. Byte addresses; each block is a contiguous
// window. Keep blocks 0x100 apart so a block can grow without re-mapping.

package rmc_ddr5_apb_pkg;

  // block bases (byte offsets in the APB window)
  localparam int APB_TIMING_BASE = 'h000;   // scoreboard AC timing (rmc_timing_t fields)
  localparam int APB_PHY_BASE    = 'h100;   // phy_cfg_t: gear, CL/CWL, preamble, DFI latency
  localparam int APB_MAINT_BASE  = 'h200;   // maint_cfg_t: tREFI/tRFC*, RFM, ZQ
  localparam int APB_MODE_BASE   = 'h300;   // MR shadow (MR0..MR63), one reg per MR
  localparam int APB_CTRL_BASE   = 'h3C0;   // global enables: init_start, gear_cfg, scrub, etc
  localparam int APB_STATUS_BASE = 'h3E0;   // read-only status: init_done, error flags, cal_done

  // a few named control/status offsets (within their block)
  localparam int CTRL_INIT_START = APB_CTRL_BASE + 'h00;
  localparam int CTRL_GEAR_CFG   = APB_CTRL_BASE + 'h04;   // [1:0] gear (00/01/10)
  localparam int CTRL_REF_ENABLE = APB_CTRL_BASE + 'h08;
  localparam int STAT_INIT_DONE  = APB_STATUS_BASE + 'h00;
  localparam int STAT_ERR_FLAGS  = APB_STATUS_BASE + 'h04;

  // TODO: per-field offsets inside TIMING/PHY/MAINT/MODE as the register file is wired in rmc_csr.

endpackage : rmc_ddr5_apb_pkg
