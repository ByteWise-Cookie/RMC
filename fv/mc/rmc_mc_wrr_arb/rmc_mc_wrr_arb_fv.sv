// rmc_mc_wrr_arb_fv.sv
// Checker for the weighted-RR / priority arbiter. Safety (both modes): one-hot grant, valid iff any
// ready, the winner is ready, and the winner is the max-key entry with ties to the lowest index.
// Aging (WRR mode only): weights hold unless a grant is consumed; on a consumed grant the winner
// resets and each ready loser climbs (saturating). key == the aging weight in WRR mode, so the
// internal weight is checked through key.

module rmc_mc_wrr_arb_fv #(
  parameter int INPUT_WIDTH  = 4,
  parameter int WEIGHT_WIDTH = 2,
  parameter int PRIO_WIDTH   = 2,
  parameter bit PRIORITY_EN  = 1'b0,
  parameter int SEL_W        = 2,
  parameter int KEY_W        = 2
)(
  input logic                          mclk,
  input logic                          mreset,
  input logic [INPUT_WIDTH-1:0]        ready_vector,
  input logic                          grant_taken,
  input logic                          grant_valid,
  input logic [INPUT_WIDTH-1:0]        grant_oh,
  input logic [SEL_W-1:0]              grant_idx,
  input logic [INPUT_WIDTH-1:0][KEY_W-1:0] key
);

  logic fv_started = 1'b0;
  always_ff @(posedge mclk) fv_started <= 1'b1;
  m_reset_first: assume property (@(posedge mclk) fv_started || !mreset);

  // winner is the max key among the ready set, ties to the lowest index: no ready entry has a
  // strictly higher key, and none with an equal key sits at a lower index.
  logic fv_best_ok;
  always_comb begin
    fv_best_ok = 1'b1;
    if (grant_valid)
      for (int i = 0; i < INPUT_WIDTH; i++)
        if (ready_vector[i]) begin
          if (key[i] > key[grant_idx])                         fv_best_ok = 1'b0;
          if (key[i] == key[grant_idx] && i < int'(grant_idx)) fv_best_ok = 1'b0;
        end
  end

  // ---- safety, both modes ----
  a_valid:  assert property (@(posedge mclk) disable iff (!mreset) grant_valid == (|ready_vector));
  a_oh0:    assert property (@(posedge mclk) disable iff (!mreset) $onehot0(grant_oh));
  a_winrdy: assert property (@(posedge mclk) disable iff (!mreset)
    !grant_valid || (grant_oh[grant_idx] && ready_vector[grant_idx]));
  a_best:   assert property (@(posedge mclk) disable iff (!mreset) !grant_valid || fv_best_ok);

  // ---- aging, WRR mode only (key == weight) ----
  if (!PRIORITY_EN) begin : g_age
    wire fv_commit = grant_taken & grant_valid;

    a_reset_w: assert property (@(posedge mclk) $past(mreset) || key == '0);
    a_hold:    assert property (@(posedge mclk) disable iff (!mreset)
      !($past(mreset) && !$past(fv_commit)) || key == $past(key));
    a_winrst:  assert property (@(posedge mclk) disable iff (!mreset)
      !($past(mreset) && $past(fv_commit)) || key[$past(grant_idx)] == '0);

    // no starvation: grants lost by a watched, continuously ready input (free, held index)
    logic [SEL_W-1:0] fv_k;
    logic [7:0]       fv_lost;
    always_ff @(posedge mclk) fv_k <= fv_k;
    m_k: assume property (@(posedge mclk) int'(fv_k) < INPUT_WIDTH);
    always_ff @(posedge mclk or negedge mreset)
      if (!mreset)                                                    fv_lost <= '0;
      else if (!ready_vector[fv_k] || (fv_commit && grant_idx == fv_k)) fv_lost <= '0;
      else if (fv_commit && !(&fv_lost))                              fv_lost <= fv_lost + 1'b1;
    // once the watched input is saturated every rival wins at most once before it: srv = rivals
    // served since, fv_n = how many, since = grants consumed after that rival's own
    localparam int CAP = (1 << WEIGHT_WIDTH) - 1;
    logic [INPUT_WIDTH-1:0]      srv;
    logic [INPUT_WIDTH-1:0][7:0] since;
    logic [7:0]                  fv_n;
    always_ff @(posedge mclk or negedge mreset)
      if (!mreset) begin srv <= '0; fv_n <= '0; end
      else if (!ready_vector[fv_k] || (fv_commit && grant_idx == fv_k)) begin srv <= '0; fv_n <= '0; end
      else if (fv_commit && int'(fv_lost) >= CAP) begin
        fv_n <= fv_n + 1'b1;
        for (int i = 0; i < INPUT_WIDTH; i++) since[i] <= since[i] + 1'b1;
        srv[grant_idx]   <= 1'b1;
        since[grant_idx] <= '0;
      end
    if (INPUT_WIDTH <= CAP + 1) begin : g_starve      // wider than this, high inputs do starve
      a_starve: assert property (@(posedge mclk) disable iff (!mreset) int'(fv_lost) <= CAP + INPUT_WIDTH - 1);
      a_h_key:  assert property (@(posedge mclk) disable iff (!mreset)
        int'(key[fv_k]) >= (int'(fv_lost) < CAP ? int'(fv_lost) : CAP));
      a_h_n:    assert property (@(posedge mclk) disable iff (!mreset)
        int'(fv_n) == $countones(srv) && !srv[fv_k]
        && int'(fv_lost) == (fv_n == '0 ? int'(fv_lost) : CAP + int'(fv_n)) && (fv_n != '0 || int'(fv_lost) <= CAP));
      for (genvar gi = 0; gi < INPUT_WIDTH; gi++) begin : g_srv
        a_h_srv: assert property (@(posedge mclk) disable iff (!mreset)
          !srv[gi] || (since[gi] < fv_n && int'(key[gi]) <= int'(since[gi])));
      end
    end else begin : g_wide
      a_starve: assert property (@(posedge mclk) disable iff (!mreset) int'(fv_lost) < 8 * INPUT_WIDTH);
    end

    for (genvar gi = 0; gi < INPUT_WIDTH; gi++) begin : g_i
      a_age: assert property (@(posedge mclk) disable iff (!mreset)
        !($past(mreset) && $past(fv_commit) && $past(ready_vector[gi]) && gi != int'($past(grant_idx)))
        || key[gi] == ($past(&key[gi]) ? $past(key[gi]) : KEY_W'($past(key[gi]) + 1'b1)));
      a_idle: assert property (@(posedge mclk) disable iff (!mreset)
        !($past(mreset) && $past(fv_commit) && !$past(ready_vector[gi]) && gi != int'($past(grant_idx)))
        || key[gi] == $past(key[gi]));
    end
  end

  // ---- covers ----
  c_allrdy: cover property (@(posedge mclk) disable iff (!mreset) &ready_vector);
  c_tie:    cover property (@(posedge mclk) disable iff (!mreset)
    grant_valid && $countones(ready_vector) >= 2);
  if (!PRIORITY_EN) begin : g_cov
    c_sat: cover property (@(posedge mclk) disable iff (!mreset) grant_valid && (&key[grant_idx]));
  end

endmodule : rmc_mc_wrr_arb_fv
