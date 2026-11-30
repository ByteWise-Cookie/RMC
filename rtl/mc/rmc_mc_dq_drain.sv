// rmc_mc_dq_drain.sv
// Channel-wide "is the DQ bus drained?" tracker. One per MC core (the DQ bus is shared by all
// ranks).
//
// There is no data path or PHY feedback to report completion yet, so this works from the one event
// that makes DQ busy: a granted CAS. Each CAS keeps the bus busy for a programmed number of mclk
// cycles; the tracker holds the longest remaining time of all CAS issued so far. Request-queue
// occupancy is deliberately not used: a queue is empty while its last burst is still on the wires.
//
//   t_rd_dq : cycles after the grant cycle until the last read beat has been captured. Must cover
//             the PHY's MAXIMUM read latency (tphy_rdlat bound) plus the burst.
//   t_wr_dq : cycles after the grant cycle until the last write beat has reached the DRAM
//             (write latency + burst + PHY write-data completion delay).
// Both must be upper bounds. A value that is too small makes dq_drained early; 0 means the CAS is
// not tracked at all.
//
// dq_drained reflects CAS granted in EARLIER cycles. A consumer that must not race a CAS in the
// same cycle has to hold CAS off while it looks (the MRW driver does, via cas_hold).
//
// A down-counter, not an absolute deadline, so an old value can never wrap and read as busy.
// When read data capture and write data launch exist, their real done events can replace this.

module rmc_mc_dq_drain #(
  parameter int N_SRC   = 1,      // CAS grant sources (banks)
  parameter int TIMER_W = 11
)(
  input  logic               mclk,
  input  logic               mreset,       // async, active-low

  input  logic [N_SRC-1:0]   rd_cas,       // a read  CAS granted this cycle
  input  logic [N_SRC-1:0]   wr_cas,       // a write CAS granted this cycle
  input  logic [TIMER_W-1:0] t_rd_dq,
  input  logic [TIMER_W-1:0] t_wr_dq,

  output logic               dq_drained
);

  logic [TIMER_W-1:0] left, nxt;          // cycles the bus is still busy

  always_comb begin
    nxt = (left != '0) ? left - 1'b1 : '0;
    if (|rd_cas && t_rd_dq > nxt) nxt = t_rd_dq;
    if (|wr_cas && t_wr_dq > nxt) nxt = t_wr_dq;
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) left <= '0;
    else         left <= nxt;
  end

  assign dq_drained = (left == '0);

endmodule : rmc_mc_dq_drain
