// rmc_mc_rank_sb.sv
//
// Rank-scope timing scoreboard, one per rank, at the top of the timing hierarchy (per-bank cell <
// bank-group < rank). Tracks the cross-group ("short") spacing, the activate window, bus turnaround
// and refresh as ABSOLUTE deadlines against the shared free-running 20-bit global cycle counter
// (gc), the same timestamp scheme as rmc_mc_bank_sb / rmc_mc_bg_sb (NOT down-counters): each
// constraint is the gc value at which it next becomes legal, eligibility a wrap-safe sign compare.
//
//   next_act_s  = gc + tRRD_S     on any ACT in the rank   (row-to-row, different bank-group)
//   next_cas_s  = gc + tCCD_S     on any CAS in the rank   (column-to-column, different bank-group)
//   next_wr     = gc + tRTW       on any READ   (read-to-write bus turnaround)
//   next_rd     = gc + tWTR       on any WRITE  (write-to-read bus turnaround)
//   faw_ring[]  = gc + tFAW       on any ACT    (rolling 4-deep: no 5th ACT inside the window)
//   refresh     pushes next_act_s / next_cas_s out by tRFC (whole rank stalls during a refresh)
//
// tFAW (four-activate window): at most FAW_N activates may start inside any tFAW span. A 4-deep ring
// holds each recent ACT's gc+tFAW deadline; the next ACT overwrites the oldest slot, so that slot IS
// the 4-ago ACT and the window is clear once gc reaches its deadline.
//
//   rsb_bank_can_act = gc_ge(gc, next_act_s) & faw_ok     (tRRD_S & tFAW & refresh)
//   rsb_bank_can_cas = gc_ge(gc, next_cas_s)              (tCCD_S & refresh)
//   rsb_bank_can_rd  = gc_ge(gc, next_rd)                 (tWTR: reads legal after a write)
//   rsb_bank_can_wr  = gc_ge(gc, next_wr)                 (tRTW: writes legal after a read)
// The gate at the top ANDs these with the per-bank and bank-group can_* upstream of the L1 arb; it
// also splits CAS by direction (a read CAS needs rsb_bank_can_cas & rsb_bank_can_rd, a write needs
// rsb_bank_can_cas & rsb_bank_can_wr) using the bank's head op - that split lives in the gate, not here.

module rmc_mc_rank_sb #(
  parameter int GC_W    = 20,               // global cycle counter width (spec)
  parameter int TIMER_W = 11,               // CSR timing-value width (<= GC_W)
  parameter int RFC_W   = 12,               // refresh timing width (tRFC exceeds the common field)
  parameter int FAW_N   = 4                 // activates allowed per tFAW window (JEDEC: 4)
)(
  input  logic                mclk,
  input  logic                mreset,

  // free-running global cycle counter (shared, read-only here)
  input  logic [GC_W-1:0]     gc,

  // timing values in mclk cycles (CSR timing shadow; static after init)
  input  logic [TIMER_W-1:0]  t_rrd_s,      // ACT -> ACT, different bank-group
  input  logic [TIMER_W-1:0]  t_ccd_s,      // CAS -> CAS, different bank-group
  input  logic [TIMER_W-1:0]  t_faw,        // four-activate window
  input  logic [TIMER_W-1:0]  t_wtr,        // WR  -> RD turnaround (effective, from write data end)
  input  logic [TIMER_W-1:0]  t_rtw,        // RD  -> WR turnaround
  input  logic [RFC_W-1:0]    t_rfc,        // refresh cycle (whole-rank stall)

  // command events seen by the rank (the arb grants to any bank this cycle)
  input  logic                arb_rsb_grant_act,
  input  logic                arb_rsb_grant_rd,   // granted CAS that is a read
  input  logic                arb_rsb_grant_wr,   // granted CAS that is a write
  input  logic                arb_rsb_grant_ref,  // refresh issued to the rank

  // legality contribution for the rank
  output logic                rsb_bank_can_act,
  output logic                rsb_bank_can_cas,
  output logic                rsb_bank_can_rd,
  output logic                rsb_bank_can_wr
);

  localparam int FAW_PTR_W = (FAW_N > 1) ? $clog2(FAW_N) : 1;

  // gc + timing, in GC_W width
  wire [GC_W-1:0] d_rrd_s = gc + GC_W'(t_rrd_s);
  wire [GC_W-1:0] d_ccd_s = gc + GC_W'(t_ccd_s);
  wire [GC_W-1:0] d_faw   = gc + GC_W'(t_faw);
  wire [GC_W-1:0] d_wtr   = gc + GC_W'(t_wtr);
  wire [GC_W-1:0] d_rtw   = gc + GC_W'(t_rtw);
  wire [GC_W-1:0] d_rfc   = gc + GC_W'(t_rfc);

  // wraparound-safe "a >= b": (a - b) has a clear MSB within the half-range window
  function automatic logic gc_ge(input logic [GC_W-1:0] a, input logic [GC_W-1:0] b);
    logic [GC_W-1:0] diff;
    diff  = a - b;
    gc_ge = ~diff[GC_W-1];
  endfunction

  // keep the later of two deadlines (modular max): a new event never pulls a deadline in
  function automatic logic [GC_W-1:0] dmax(input logic [GC_W-1:0] cand, input logic [GC_W-1:0] cur);
    dmax = gc_ge(cand, cur) ? cand : cur;
  endfunction

  logic [GC_W-1:0]      next_act_s, next_cas_s, next_rd, next_wr;
  logic [GC_W-1:0]      faw_ring [FAW_N];
  logic [FAW_PTR_W-1:0] faw_ptr;

  wire any_cas = arb_rsb_grant_rd | arb_rsb_grant_wr;

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      next_act_s <= '0;                     // gc=0 at reset -> gc_ge true -> rank may ACT/CAS/RD/WR
      next_cas_s <= '0;
      next_rd    <= '0;
      next_wr    <= '0;
      faw_ptr    <= '0;
      for (int i = 0; i < FAW_N; i++) faw_ring[i] <= '0;
    end else begin
      // ACT: short row spacing + log into the FAW ring (overwrite the oldest slot, advance)
      if (arb_rsb_grant_act) begin
        next_act_s        <= dmax(d_rrd_s, next_act_s);
        faw_ring[faw_ptr] <= d_faw;
        faw_ptr           <= (int'(faw_ptr) == FAW_N-1) ? '0 : faw_ptr + 1'b1;
      end
      // CAS (either direction): short column spacing
      if (any_cas)        next_cas_s <= dmax(d_ccd_s, next_cas_s);
      // bus turnaround: a read defers the next write (tRTW), a write defers the next read (tWTR)
      if (arb_rsb_grant_rd)  next_wr    <= dmax(d_rtw, next_wr);
      if (arb_rsb_grant_wr)  next_rd    <= dmax(d_wtr, next_rd);
      // refresh stalls the whole rank for tRFC (push both command deadlines out)
      if (arb_rsb_grant_ref) begin
        next_act_s <= dmax(d_rfc, next_act_s);
        next_cas_s <= dmax(d_rfc, next_cas_s);
      end
    end
  end

  // FAW gate: the slot about to be overwritten holds the 4-ago ACT's deadline
  wire faw_ok = gc_ge(gc, faw_ring[faw_ptr]);

  assign rsb_bank_can_act = gc_ge(gc, next_act_s) & faw_ok;
  assign rsb_bank_can_cas = gc_ge(gc, next_cas_s);
  assign rsb_bank_can_rd  = gc_ge(gc, next_rd);
  assign rsb_bank_can_wr  = gc_ge(gc, next_wr);

endmodule : rmc_mc_rank_sb
