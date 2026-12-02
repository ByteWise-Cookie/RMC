// rmc_mc_timing_csr.sv
//
// MC timing shadow registers, one rmc_timing_t per rank. Holds the DDR5 AC timing the scheduler
// scoreboards (and, later, the refresh / RFM / ZQ / mode-register / low-power / init engines) read.
// Reset loads the placeholder defaults from rmc_mc_timing_pkg; the per-rank shadow is then read-only
// to the rest of the MC.
//
// Update interface (upd_*): the PHY/firmware rewrites the shadow post-training, before normal
// traffic. That interface is NOT specified yet - the port is present so the register map is stable,
// but there is no field decode or handshake here. Until it lands the shadow holds the defaults.

import rmc_cfg_pkg::*;
import rmc_mc_timing_pkg::*;

module rmc_mc_timing_csr #(
  parameter int NR            = N_RANKS,
  parameter int DATA_W        = 20,         // widest shadow field (t_xpr); update data bus width
  parameter rmc_timing_t T_INIT = RMC_TIMING_DFLT  // reset-load value (sim can inject scaled timing)
)(
  input  logic                 clk,
  input  logic                 rst_n,

  // post-training update from the PHY/firmware (stubbed - see header)
  input  logic                 phy_csr_upd_valid,
  input  logic [RANK_W-1:0]    phy_csr_upd_rank,
  input  logic [7:0]           phy_csr_upd_sel,     // field selector (enum TBD with the update spec)
  input  logic [DATA_W-1:0]    phy_csr_upd_data,

  // per-rank timing shadow (read-only to the MC)
  output rmc_timing_t [NR-1:0] csr_mc_timing
);

  rmc_timing_t [NR-1:0] shadow;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int r = 0; r < NR; r++) shadow[r] <= T_INIT;
    end
    // TODO (post-training update spec): decode phy_csr_upd_sel into the addressed field of shadow[phy_csr_upd_rank]
    // on phy_csr_upd_valid. No write path yet; the shadow holds the reset defaults.
  end

  assign csr_mc_timing = shadow;

endmodule : rmc_mc_timing_csr
