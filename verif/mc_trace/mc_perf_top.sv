// mc_perf_top.sv
//
// Perf-harness wrapper around rmc_mc_top (command/scheduler path only), for the C++ driver.
// Port adapter: converts rmc_mc_top's packed per-rank port arrays ([N_RANKS-1:0][W-1:0]) into
// UNPACKED arrays ([W-1:0] foo [N_RANKS]) so Verilator exposes one addressable C++ element per
// rank (top->rd_pkt[r], top->dfi_address[r], ...). No logic. N_RANKS stays parametric.
//
// TIMING: rmc_mc_top is instantiated with RMC_TIMING_DFLT (the real DDR5-6400 nCK set) with ONE
// override -- t_refi forced to its 14-bit max. The RTL maintenance/refresh path is WIP and
// deadlocks at the first tREFI boundary, so the harness runs the DUT REFRESH-FREE (each
// measurement segment is kept below t_refi so the RTL maint engine never fires) and models
// refresh at the C++ level from the real tREFI=12480 / tRFC1=1312 numbers. Every other timing
// stays real. Verification-only wrapper: it does not modify any RTL and does not change refresh
// behaviour inside the DUT (refresh is simply never triggered).
//
// This is a NEW verification file; it does not modify any RTL.

module mc_perf_top
  import rmc_cfg_pkg::*;
  import rmc_mc_timing_pkg::*;
#(
  localparam int PKT_W = CFG_ROB_IDX_W + CFG_SLOT_W + DADDR_W,
  localparam int CA_W  = 14
)(
  input  logic              mclk,
  input  logic              mreset,

  // per-rank read intake
  input  logic [PKT_W-1:0]  rd_pkt   [N_RANKS],
  input  logic              rd_valid [N_RANKS],
  output logic              rd_ready [N_RANKS],

  // per-rank write intake
  input  logic [PKT_W-1:0]  wr_pkt   [N_RANKS],
  input  logic              wr_valid [N_RANKS],
  output logic              wr_ready [N_RANKS],

  // per-rank shared-bus DFI CA (winner rank's CS asserted; address broadcast)
  output logic              dfi_cs_n    [N_RANKS],
  output logic [CA_W-1:0]   dfi_address [N_RANKS]
);

  // real DDR5-6400 timing with t_refi maxed out so the WIP RTL refresh never fires (C models it)
  function automatic rmc_timing_t refresh_off_timing();
    refresh_off_timing        = RMC_TIMING_DFLT;
    refresh_off_timing.t_refi = 14'h3FFF;
  endfunction

  // packed views for the DUT
  logic [N_RANKS-1:0]            p_rd_valid, p_wr_valid, p_rd_ready, p_wr_ready;
  logic [N_RANKS-1:0][PKT_W-1:0] p_rd_pkt, p_wr_pkt;
  logic [N_RANKS-1:0]            p_cs_n;
  logic [N_RANKS-1:0][CA_W-1:0]  p_addr;

  always_comb begin
    for (int r = 0; r < N_RANKS; r++) begin
      p_rd_valid[r]  = rd_valid[r];
      p_wr_valid[r]  = wr_valid[r];
      p_rd_pkt[r]    = rd_pkt[r];
      p_wr_pkt[r]    = wr_pkt[r];
      rd_ready[r]    = p_rd_ready[r];
      wr_ready[r]    = p_wr_ready[r];
      dfi_cs_n[r]    = p_cs_n[r];
      dfi_address[r] = p_addr[r];
    end
  end

  rmc_mc_top #( .T_INIT(refresh_off_timing()) ) dut (
    // inputs
    .mclk(mclk), .mreset(mreset),
    .demux_mc_rd_valid(p_rd_valid), .demux_mc_rd_pkt(p_rd_pkt),
    .demux_mc_wr_valid(p_wr_valid), .demux_mc_wr_pkt(p_wr_pkt),

    // outputs
    .mc_demux_rd_ready(p_rd_ready), .mc_demux_wr_ready(p_wr_ready),
    .mc_fab_out_valid(), .mc_fab_out_is_read(), .mc_fab_out_packet(),
    .mc_fab_out_bank_vector(),
    .dfi_cs_n(p_cs_n), .dfi_address(p_addr)
  );

endmodule : mc_perf_top
