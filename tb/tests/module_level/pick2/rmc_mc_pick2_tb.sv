// rmc_mc_pick2_tb.sv
// Directed TB for the pick-2 selector (combinational, stateless). Golden behaviour from the FV
// checker (fv/mc/rmc_mc_pick2): g0 is the lowest set ready bit, g1 the next, both one-hot and
// disjoint, both subsets of ready, nothing ready below g0, nothing below g1 except g0, and the
// valids track the ready popcount (>=1, >=2).

`include "tb_util.svh"

module rmc_mc_pick2_tb;
  localparam int WIDTH = 8, SEL_W = 3;

  logic [WIDTH-1:0] ready;
  logic             g0_valid, g1_valid;
  logic [WIDTH-1:0] g0_oh, g1_oh;
  logic [SEL_W-1:0] g0_idx, g1_idx;

  rmc_mc_pick2 #(.WIDTH(WIDTH)) dut (
    // inputs
    .ready_vector(ready),
    // outputs
    .g0_valid(g0_valid), .g0_oh(g0_oh), .g0_idx(g0_idx),
    .g1_valid(g1_valid), .g1_oh(g1_oh), .g1_idx(g1_idx)
  );

  initial begin
    `TEST("nothing ready -> no winners")
      ready = 8'h00; #1;
      `CHK(g0_valid === 1'b0 && g1_valid === 1'b0, "both valids low");
      `CHK(g0_oh === '0 && g1_oh === '0,           "both one-hots zero");

    `TEST("one ready -> only g0")
      ready = 8'b0000_1000; #1;   // bit 3
      `CHK(g0_valid === 1'b1,   "g0 valid");
      `CHK(g0_idx === 3'd3,     "g0 index = the only ready bit");
      `CHK(g0_oh === 8'h08,     "g0 one-hot on bit 3");
      `CHK(g1_valid === 1'b0,   "g1 invalid with a single ready input");
      `CHK(g1_oh === '0,        "g1 one-hot zero");

    `TEST("two ready -> g0 lowest, g1 next")
      ready = 8'b0010_0100; #1;  // bits 2 and 5
      `CHK(g0_idx === 3'd2, "g0 = lowest set bit (2)");
      `CHK(g1_idx === 3'd5, "g1 = second-lowest set bit (5)");
      `CHK(g1_valid === 1'b1,          "g1 valid with two ready");
      `CHK((g0_oh & g1_oh) === '0,     "winners disjoint");
      `CHK(((g0_oh | g1_oh) & ~ready) === '0, "both winners are ready inputs");

    `TEST("three ready -> picks the two lowest, ignores the rest")
      ready = 8'b1001_0010; #1;  // bits 1,4,7
      `CHK(g0_idx === 3'd1, "g0 = bit 1");
      `CHK(g1_idx === 3'd4, "g1 = bit 4 (bit 7 left unpicked)");
      `CHK((ready & (g0_oh - 1'b1)) === '0,     "no ready bit below g0");
      `CHK((ready & (g1_oh - 1'b1)) === g0_oh,  "below g1, only g0 is ready");

    `TEST("all ready -> g0=0, g1=1")
      ready = 8'hFF; #1;
      `CHK(g0_idx === 3'd0, "g0 = index 0");
      `CHK(g1_idx === 3'd1, "g1 = index 1");
      `CHK(g0_valid && g1_valid, "both valid when >=2 ready");

    `TEST("g1 reaches the top index")
      ready = 8'b1000_0001; #1;  // bits 0 and 7
      `CHK(g0_idx === 3'd0, "g0 = bit 0");
      `CHK(g1_idx === 3'd7, "g1 = bit 7, the highest input");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_pick2_tb
