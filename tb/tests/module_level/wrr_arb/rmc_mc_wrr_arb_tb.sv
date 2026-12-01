// rmc_mc_wrr_arb_tb.sv
// Directed TB for the weighted-RR / priority arbiter. Two DUTs: u_wrr (aging WRR, PRIORITY_EN=0)
// and u_pri (strict priority, PRIORITY_EN=1). Each [TEST] block names a scenario; the checks under
// it say what that scenario proves. Golden behaviour matches the proven FV harness
// (fv/mc/rmc_mc_wrr_arb): grant_valid == |ready, one-hot grant, winner is ready, winner is the
// max-key entry with ties to the lowest index; in WRR mode a consumed grant ages the losers.

`include "tb_util.svh"

module rmc_mc_wrr_arb_tb;

  localparam int IW = 4;     // INPUT_WIDTH
  localparam int WW = 2;     // WEIGHT_WIDTH  (CAP = 3)
  localparam int PW = 2;     // PRIO_WIDTH
  localparam int SELW = (IW > 1) ? $clog2(IW) : 1;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  // ---- WRR-mode DUT ----
  logic [IW-1:0]      w_ready;
  logic               w_taken;
  logic               w_gvalid;
  logic [IW-1:0]      w_goh;
  logic [SELW-1:0]    w_gidx;

  rmc_mc_wrr_arb #(.INPUT_WIDTH(IW), .WEIGHT_WIDTH(WW), .PRIO_WIDTH(PW), .PRIORITY_EN(1'b0)) u_wrr (
    // inputs
    .mclk(clk), .mreset(rst_n), .ready_vector(w_ready), .prio('0), .grant_taken(w_taken),
    // outputs
    .grant_valid(w_gvalid), .grant_oh(w_goh), .grant_idx(w_gidx)
  );

  // ---- priority-mode DUT ----
  logic [IW-1:0]           p_ready;
  logic [IW-1:0][PW-1:0]   p_prio;
  logic                    p_gvalid;
  logic [IW-1:0]           p_goh;
  logic [SELW-1:0]         p_gidx;

  rmc_mc_wrr_arb #(.INPUT_WIDTH(IW), .WEIGHT_WIDTH(WW), .PRIO_WIDTH(PW), .PRIORITY_EN(1'b1)) u_pri (
    // inputs
    .mclk(clk), .mreset(rst_n), .ready_vector(p_ready), .prio(p_prio), .grant_taken(1'b0),
    // outputs
    .grant_valid(p_gvalid), .grant_oh(p_goh), .grant_idx(p_gidx)
  );

  // helpers
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask
  task automatic do_reset;
    begin rst_n = 0; w_ready = '0; w_taken = 0; p_ready = '0; p_prio = '0; step(3); rst_n = 1; step(1); end
  endtask

  // generic safety checks, callable on either DUT's sampled outputs
  function automatic bit onehot0(input logic [IW-1:0] v);
    return ($countones(v) <= 1);
  endfunction

  integer wins[IW];  // RR fairness tally

  initial begin
    do_reset;

    `TEST("no ready -> no grant")
      w_ready = '0; step(1);
      `CHK(w_gvalid === 1'b0, "grant_valid low when nothing is ready");
      `CHK(w_goh   === '0,    "grant one-hot is zero");

    `TEST("single ready input is granted")
      w_ready = 4'b0100; step(1);
      `CHK(w_gvalid === 1'b1,          "grant_valid high");
      `CHK(w_gidx  === 2'd2,           "winner index = the only ready input");
      `CHK(w_goh   === 4'b0100,        "one-hot points at index 2");
      `CHK(w_goh[w_gidx] === 1'b1,     "one-hot bit matches grant_idx");

    `TEST("tie at equal weight -> lowest index wins")
      // fresh reset: all weights 0, so two ready inputs tie and the lower index must win
      do_reset;
      w_ready = 4'b1010; step(1);
      `CHK(w_gidx === 2'd1, "indices 1 and 3 tie at weight 0 -> index 1 wins");

    `TEST("no consume -> aging frozen, keeps lowest index")
      do_reset;
      w_ready = 4'b1111; w_taken = 1'b0;
      repeat (6) begin step(1); `CHK(w_gidx === 2'd0, "without grant_taken the weights stay 0 -> index 0 every cycle"); end

    `TEST("WRR fairness: every input wins when grants are consumed")
      do_reset;
      foreach (wins[i]) wins[i] = 0;
      w_ready = 4'b1111; w_taken = 1'b1;          // all ready, each grant consumed
      repeat (4*((1<<WW)-1) + IW) begin            // enough cycles for the aging to rotate all
        step(1);
        `CHK(w_gvalid === 1'b1,        "grant valid while all ready");
        `CHK(onehot0(w_goh),           "grant one-hot0");
        `CHK(w_ready[w_gidx] === 1'b1, "winner is a ready input");
        wins[w_gidx] = wins[w_gidx] + 1;
      end
      w_taken = 1'b0;
      `CHK(wins[0] > 0 && wins[1] > 0 && wins[2] > 0 && wins[3] > 0, "no input starved: all four won at least once");

    `TEST("saturating weight: a held loser does not grant forever elsewhere")
      // index 0 always ready and always consumed would starve 3; instead keep 0 and 1 ready,
      // consume every cycle, confirm index 1 (the loser initially) eventually wins.
      do_reset;
      foreach (wins[i]) wins[i] = 0;
      w_ready = 4'b0011; w_taken = 1'b1;
      repeat (3*((1<<WW)-1)) begin step(1); wins[w_gidx] = wins[w_gidx] + 1; end
      w_taken = 1'b0;
      `CHK(wins[1] > 0, "the initially-losing input 1 wins after aging to the cap");

    // ---- priority mode ----
    `TEST("priority mode: highest prio wins regardless of index")
      p_ready = 4'b1111;
      p_prio[0] = 2'd1; p_prio[1] = 2'd3; p_prio[2] = 2'd2; p_prio[3] = 2'd0;
      step(1);
      `CHK(p_gvalid === 1'b1,      "grant valid");
      `CHK(p_gidx  === 2'd1,       "index 1 has the top priority (3) -> it wins");
      `CHK(p_goh   === 4'b0010,    "one-hot on index 1");

    `TEST("priority mode: tie in prio -> lowest index")
      p_ready = 4'b1111;
      p_prio[0] = 2'd2; p_prio[1] = 2'd2; p_prio[2] = 2'd2; p_prio[3] = 2'd2;
      step(1);
      `CHK(p_gidx === 2'd0, "all equal priority -> lowest index 0 wins");

    `TEST("priority mode honours ready mask")
      p_ready = 4'b1100;            // only 2 and 3 ready
      p_prio[0] = 2'd3; p_prio[1] = 2'd3; p_prio[2] = 2'd1; p_prio[3] = 2'd0;
      step(1);
      `CHK(p_ready[p_gidx] === 1'b1, "winner is among the ready inputs only");
      `CHK(p_gidx === 2'd2,          "of {2,3}, index 2 has higher prio -> wins");

    `TB_SUMMARY;
    $finish;
  end

endmodule : rmc_mc_wrr_arb_tb
