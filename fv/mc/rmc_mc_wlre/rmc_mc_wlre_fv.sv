// rmc_mc_wlre_fv.sv
// Checker for the direction selector: dry hand-over, stay while issuing, and the quantum bound -
// while the other side keeps work waiting, the active side gets at most QUANTUM issues.

module rmc_mc_wlre_fv #(
  parameter int QUANTUM = 8,
  parameter int GCNT_W  = 3
)(
  input logic              mclk,
  input logic              mreset,
  input logic              rd_has_ready,
  input logic              wr_has_ready,
  input logic              rd_issued,
  input logic              wr_issued,
  input logic              mode,
  input logic [GCNT_W-1:0] grant_cnt
);

  logic fv_started = 1'b0;
  always_ff @(posedge mclk) fv_started <= 1'b1;
  m_reset_first: assume property (@(posedge mclk) fv_started || !mreset);

  wire active_ready = mode ? rd_has_ready : wr_has_ready;
  wire other_ready  = mode ? wr_has_ready : rd_has_ready;
  wire issued       = mode ? rd_issued    : wr_issued;

  // the TCAM: only the active half fires, and it fires whenever it has a ready entry
  m_rd_fire: assume property (@(posedge mclk) rd_issued == (mode && rd_has_ready));
  m_wr_fire: assume property (@(posedge mclk) wr_issued == (!mode && wr_has_ready));

  // issues by the active side since the other side started waiting
  logic [7:0] fv_run;
  logic       fv_mode_q;
  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      fv_run    <= '0;
      fv_mode_q <= 1'b1;
    end else begin
      fv_mode_q <= mode;
      fv_run    <= (mode != fv_mode_q) ? 8'(issued && other_ready)
                 : !other_ready ? '0
                 : issued ? fv_run + 8'd1 : fv_run;
    end
  end

  a_reset: assert property (@(posedge mclk) $past(mreset) || (mode && grant_cnt == '0));
  a_quantum: assert property (@(posedge mclk) disable iff (!mreset) 32'(fv_run) <= QUANTUM);
  a_dry_hand: assert property (@(posedge mclk) disable iff (!mreset)
    !$past(mreset) || $past(active_ready) || mode != $past(mode));
  a_stay: assert property (@(posedge mclk) disable iff (!mreset)
    !$past(mreset) || !$past(active_ready) || !$past(!other_ready) || mode == $past(mode));
  // induction helpers
  a_h_mode: assert property (@(posedge mclk) disable iff (!mreset) fv_mode_q == $past(mode) || !$past(mreset));
  // the counter wraps cleanly only at a power of 2; a wider counter is what a_quantum catches
  if ((QUANTUM & (QUANTUM-1)) == 0) begin : g_pow2
    a_h_run: assert property (@(posedge mclk) disable iff (!mreset)
      mode != fv_mode_q || fv_run <= 8'(grant_cnt));
  end

  c_switch_dry: cover property (@(posedge mclk) disable iff (!mreset) !active_ready && other_ready);
  c_quantum:    cover property (@(posedge mclk) disable iff (!mreset)
    issued && other_ready && 32'(grant_cnt) == QUANTUM-1);
  c_wrap:       cover property (@(posedge mclk) disable iff (!mreset)
    issued && !other_ready && 32'(grant_cnt) == QUANTUM-1);

endmodule : rmc_mc_wlre_fv
