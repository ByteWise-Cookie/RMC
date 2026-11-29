// rmc_mc_bank_sb_fv.sv
// Checker for the per-bank scoreboard. The reference is elapsed time, not deadlines: saturating
// cycle counts since the last ACT / RD / WR / PRE, so it has no rollover of its own. can_* must be
// low before every constraint is met and high after (a bank left idle must stay usable).

module rmc_mc_bank_sb_fv #(
  parameter int GC_W    = 20,
  parameter int TIMER_W = 11
)(
  input logic               mclk, mreset,
  input logic [GC_W-1:0]    gc,
  input logic [TIMER_W-1:0] t_rcd, t_rp, t_ras, t_rtp, t_wr,
  input logic               grant_act, grant_cas, grant_pre, cas_is_write,
  input logic               can_act, can_cas, can_pre
);
  localparam int EL_W = TIMER_W + 1;

  logic fv_started = 1'b0;
  always_ff @(posedge mclk) fv_started <= 1'b1;
  m_reset_first: assume property (@(posedge mclk) fv_started || !mreset);

  // the free-running counter and the static timing values
  m_gc:   assume property (@(posedge mclk) !fv_started ||
    gc == ($past(mreset) ? GC_W'($past(gc) + 1'b1) : '0));
  m_gc0:  assume property (@(posedge mclk) mreset || gc == '0);
  m_tim:  assume property (@(posedge mclk) !fv_started || ($stable(t_rcd) && $stable(t_rp) && $stable(t_ras)
                                                        && $stable(t_rtp) && $stable(t_wr)));
  // timing values stay under half the counter range (the gc_ge window)
  m_half: assume property (@(posedge mclk) 32'(t_rcd) < (1 << (GC_W-1)) && 32'(t_rp) < (1 << (GC_W-1))
    && 32'(t_ras) < (1 << (GC_W-1)) && 32'(t_rtp) < (1 << (GC_W-1)) && 32'(t_wr) < (1 << (GC_W-1)));

  // row state; the bank FSM grants legally: ACT closed, CAS/PRE open, one at a time, when allowed
  logic open;
  m_one: assume property (@(posedge mclk) 32'(grant_act) + 32'(grant_cas) + 32'(grant_pre) <= 1);
  m_act: assume property (@(posedge mclk) !grant_act || (!open && can_act));
  m_cas: assume property (@(posedge mclk) !grant_cas || (open && can_cas));
  m_pre: assume property (@(posedge mclk) !grant_pre || (open && can_pre));

  // cycles since each event, saturating; saturated at reset = no constraint
  logic [EL_W-1:0] e_act, e_rd, e_wr, e_pre;
  function automatic logic [EL_W-1:0] tick(input logic [EL_W-1:0] e, input logic ev);
    return ev ? EL_W'(1) : (&e) ? e : e + 1'b1;
  endfunction
  always_ff @(posedge mclk or negedge mreset)
    if (!mreset) begin
      open <= 1'b0; e_act <= '1; e_rd <= '1; e_wr <= '1; e_pre <= '1;
    end else begin
      open  <= grant_act | (open & ~grant_pre);
      e_act <= tick(e_act, grant_act);
      e_rd  <= tick(e_rd,  grant_cas & ~cas_is_write);
      e_wr  <= tick(e_wr,  grant_cas &  cas_is_write);
      e_pre <= tick(e_pre, grant_pre);
    end

  wire ok_cas = e_act >= EL_W'(t_rcd);
  wire ok_act = e_pre >= EL_W'(t_rp);
  wire ok_pre = e_act >= EL_W'(t_ras) && e_rd >= EL_W'(t_rtp) && e_wr >= EL_W'(t_wr);

`ifdef FV_REFRESH
  // refresh closes a row well inside half the counter range
  m_open: assume property (@(posedge mclk) !open || 32'(e_act) < (1 << (GC_W-1)) - (1 << TIMER_W));
`endif

  // safety: never early (checked where the command is meaningful)
  a_cas_early: assert property (@(posedge mclk) disable iff (!mreset) !(open && can_cas) || ok_cas);
  a_act_early: assert property (@(posedge mclk) disable iff (!mreset) !(!open && can_act) || ok_act);
  a_pre_early: assert property (@(posedge mclk) disable iff (!mreset) !(open && can_pre) || ok_pre);
`ifdef FV_AVAIL
  // availability: once the constraints are met the command stays legal, however long the bank idles
  a_cas_avail: assert property (@(posedge mclk) disable iff (!mreset) !(open && ok_cas) || can_cas);
  a_act_avail: assert property (@(posedge mclk) disable iff (!mreset) !(!open && ok_act) || can_act);
  a_pre_avail: assert property (@(posedge mclk) disable iff (!mreset) !(open && ok_pre) || can_pre);
`endif

  c_wr_pre:  cover property (@(posedge mclk) disable iff (!mreset) grant_pre && 32'(t_wr) > 2 && e_wr == EL_W'(t_wr));
  c_ras_pre: cover property (@(posedge mclk) disable iff (!mreset) grant_pre && 32'(t_ras) > 2 && e_act == EL_W'(t_ras));
  c_react:   cover property (@(posedge mclk) disable iff (!mreset) grant_act && 32'(t_rp) > 2 && e_pre == EL_W'(t_rp));
  c_roll:    cover property (@(posedge mclk) disable iff (!mreset) grant_cas && $past(gc) == '1);
endmodule : rmc_mc_bank_sb_fv
