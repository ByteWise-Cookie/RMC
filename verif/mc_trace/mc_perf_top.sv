// mc_perf_top.sv
//
// Perf-harness wrapper around rmc_mc_top (command/scheduler path only), for the C++ driver.
// Purely a port adapter for the C++ driver: it converts rmc_mc_top's packed per-rank port
// arrays ([N_RANKS-1:0][W-1:0]) into UNPACKED arrays ([W-1:0] foo [N_RANKS]) so Verilator
// exposes one addressable C++ element per rank (top->rd_pkt[r], top->dfi_address[r], ...).
// No logic, no timing change: rmc_mc_top is instantiated with its DEFAULT T_INIT, which is
// rmc_mc_timing_pkg::RMC_TIMING_DFLT (the real DDR5-6400 nCK set). N_RANKS stays parametric.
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

  rmc_mc_top dut (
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
