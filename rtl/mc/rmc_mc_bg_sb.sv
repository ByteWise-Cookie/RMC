// rmc_mc_bg_sb.sv
//
// Per-bank-group timing scoreboard, one per {rank, bank-group}, above the per-bank cells. Tracks
// the same-group ("long") inter-bank spacing as ABSOLUTE deadlines against the shared free-running
// 20-bit global cycle counter (gc), the same timestamp scheme as rmc_mc_bank_sb (NOT down-counters):
// each constraint is the gc value at which it next becomes legal, eligibility a wrap-safe sign-bit
// compare.
//
//   next_act_bg = gc + tRRD_L     on any ACT in this bank-group   (row-to-row, same BG)
//   next_cas_bg = gc + tCCD_L     on any CAS in this bank-group   (column-to-column, same BG)
//
// The group arb drives at most one ACT and one CAS per cycle, so a single deadline each suffices -
// a later same-group command simply re-arms it. Read/write turnaround within the group is NOT here:
// tCCD_S / tRRD_S (cross-group short) and tWTR / tRTW (bus turnaround) are the rank scoreboard's job.
//
//   bgsb_bank_can_act / bgsb_bank_can_cas = gc_ge(gc, next_*_bg) = (gc - next_*_bg)[MSB] == 0
// which is gc >= next_*_bg modular, safe across the gc rollover. These AND with the per-bank can_*
// (and the rank-scope gates) upstream of the L1 arb.

module rmc_mc_bg_sb #(
  parameter int GC_W    = 20,               // global cycle counter width (spec)
  parameter int TIMER_W = 11                // CSR timing-value width (<= GC_W)
)(
  input  logic                mclk,
  input  logic                mreset,

  // free-running global cycle counter (shared, read-only here)
  input  logic [GC_W-1:0]     gc,

  // timing values in mclk cycles (CSR timing shadow; static after init)
  input  logic [TIMER_W-1:0]  t_rrd_l,      // ACT -> ACT, same bank-group
  input  logic [TIMER_W-1:0]  t_ccd_l,      // CAS -> CAS, same bank-group

  // command events seen by this bank-group (the arb grants to any of its banks this cycle)
  input  logic                arb_bgsb_grant_act,
  input  logic                arb_bgsb_grant_cas,

  // legality contribution for this bank-group
  output logic                bgsb_bank_can_act,
  output logic                bgsb_bank_can_cas
);

  // absolute deadlines (gc value at which the next same-group command becomes legal)
  logic [GC_W-1:0] next_act_bg, next_cas_bg;

  // gc + timing, in GC_W width
  wire [GC_W-1:0] d_rrd_l = gc + GC_W'(t_rrd_l);
  wire [GC_W-1:0] d_ccd_l = gc + GC_W'(t_ccd_l);

  // wraparound-safe "a >= b": (a - b) has a clear MSB within the half-range window
  function automatic logic gc_ge(input logic [GC_W-1:0] a, input logic [GC_W-1:0] b);
    logic [GC_W-1:0] diff;
    diff  = a - b;
    gc_ge = ~diff[GC_W-1];
  endfunction

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      next_act_bg <= '0;                    // gc=0 at reset -> gc_ge true -> group may ACT/CAS
      next_cas_bg <= '0;
    end else begin
      if (arb_bgsb_grant_act) next_act_bg <= d_rrd_l;
      if (arb_bgsb_grant_cas) next_cas_bg <= d_ccd_l;
    end
  end

  assign bgsb_bank_can_act = gc_ge(gc, next_act_bg);
  assign bgsb_bank_can_cas = gc_ge(gc, next_cas_bg);

endmodule : rmc_mc_bg_sb
