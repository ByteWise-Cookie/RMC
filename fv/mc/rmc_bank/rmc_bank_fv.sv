// rmc_bank_fv.sv
// Checker for the open-page bank cell. Reference: the DRAM's own row state (from the grants alone)
// and two symbolic watched packets, tagged by unique sptr values. A watched packet must come out
// exactly once, with its col/op, while ITS row is open; two packets to one line keep admit order.

import rmc_cfg_pkg::*;

module rmc_bank_fv #(
  parameter int SPTR_W     = 10,
  parameter int MAX_WEIGHT = 8
)(
  input logic              clk, rst_n,
  input logic              admit_valid, admit_ready, admit_rdy_any,
  input logic [ROW_W-1:0]  admit_row,
  input logic [COL_W-1:0]  admit_col,
  input logic              admit_op,
  input logic [SPTR_W-1:0] admit_sptr,
  input logic              can_act, can_cas, can_pre,
  input logic              maint_pending, maint_done,
  input logic              act_rdy, cas_rdy, pre_rdy,
  input logic              grant_act, grant_cas, grant_pre, grant_maint,
  input logic [ROW_W-1:0]  out_row,
  input logic [COL_W-1:0]  out_col,
  input logic              out_op,
  input logic [SPTR_W-1:0] out_sptr,
  // internals
  input logic              cas_src_hit, cas_empty, rm_empty, idle, maint
);
`define ASSERT(name, expr) name: assert property (@(posedge clk) disable iff (!rst_n) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge clk) disable iff (!rst_n) (expr))
`define ASSUME(name, expr) name: assume property (@(posedge clk) (expr))

  logic fv_started = 1'b0;
  always_ff @(posedge clk) fv_started <= 1'b1;
  `ASSUME(m_reset_first, fv_started || !rst_n);

  // the arb: a command only where the bank asked, one per cycle; the TCAM: admit only with room
  `ASSUME(m_one,   32'(grant_act) + 32'(grant_cas) + 32'(grant_pre) + 32'(grant_maint) <= 1);
  `ASSUME(m_act,   !grant_act   || act_rdy);
  `ASSUME(m_cas,   !grant_cas   || cas_rdy);
  `ASSUME(m_pre,   !grant_pre   || pre_rdy);
  `ASSUME(m_maint, !grant_maint || (maint_pending && idle));
  `ASSUME(m_admit, !admit_valid || admit_rdy_any);

  wire adm = admit_valid & admit_ready;

  // the DRAM row, from commands only
  logic             d_open;
  logic [ROW_W-1:0] d_row;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n)         d_open <= 1'b0;
    else if (grant_act) begin d_open <= 1'b1; d_row <= out_row; end
    else if (grant_pre) d_open <= 1'b0;

  // watched tags: free, held, distinct
  logic [SPTR_W-1:0] t0, t1;
  always_ff @(posedge clk) begin t0 <= t0; t1 <= t1; end
  `ASSUME(m_tags, t0 != t1);
  logic s0, s1, o0, o1;                       // admitted / issued
  logic [ROW_W-1:0] r0, r1;  logic [COL_W-1:0] c0, c1;  logic w0, w1;
  wire a0 = adm && admit_sptr == t0, a1 = adm && admit_sptr == t1;
  wire i0 = grant_cas && out_sptr == t0, i1 = grant_cas && out_sptr == t1;
  `ASSUME(m_uniq, !(admit_valid && ((admit_sptr == t0 && s0) || (admit_sptr == t1 && s1))));
  `ASSUME(m_seq,  !(admit_valid && admit_sptr == t1) || s0);          // t0 is the older one
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) {s0, s1, o0, o1} <= '0;
    else begin
      if (a0) begin s0 <= 1'b1; r0 <= admit_row; c0 <= admit_col; w0 <= admit_op; end
      if (a1) begin s1 <= 1'b1; r1 <= admit_row; c1 <= admit_col; w1 <= admit_op; end
      if (i0) o0 <= 1'b1;
      if (i1) o1 <= 1'b1;
    end

  `ASSERT(a_once,    !i0 || (s0 && !o0));
  `ASSERT(a_payload, !i0 || (out_col == c0 && out_op == w0));
  `ASSERT(a_room,    !admit_valid || admit_ready);              // rdy_any really covers hit and miss
  `ASSERT(a_cas_open, !grant_cas || d_open);
  `ASSERT(a_act_shut, !grant_act || !d_open);
  `ASSERT(a_mnt_shut, !grant_maint || !d_open);
  `ASSERT(a_mnt_quiet, !maint || !(act_rdy || cas_rdy || pre_rdy));
`ifdef FV_ROW
  `ASSERT(a_cas_row, !i0 || d_row == r0);                       // the packet's own row is open
`endif
`ifdef FV_ORDER
  // same line, at least one write: admit order holds
  `ASSERT(a_order, !i1 || o0 || !(r0 == r1 && c0 == c1 && (w0 || w1)));
`endif

  // streak cap: row-hit CASes since the page opened, while something else waits
  logic [7:0] hits;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n)                     hits <= '0;
    else if (grant_pre)             hits <= '0;
    else if (grant_cas && cas_src_hit && !(&hits)) hits <= hits + 1'b1;
  `ASSERT(a_cap, !(grant_cas && cas_src_hit && (!rm_empty || maint_pending)) || 32'(hits) < MAX_WEIGHT);

  `COVER(c_hit,      grant_cas && cas_src_hit);
  `COVER(c_switch,   grant_act && $past(d_open, 1) == 1'b0 && o0);
  `COVER(c_cap,      grant_pre && !cas_empty);
  `COVER(c_maint,    maint && o0);
  `COVER(c_both_out, o0 && o1 && r0 != r1);
`undef ASSERT
`undef COVER
`undef ASSUME
endmodule : rmc_bank_fv
