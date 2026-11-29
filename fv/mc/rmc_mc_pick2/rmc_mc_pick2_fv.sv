// rmc_mc_pick2_fv.sv
// Checker for pick-2: the winners are the lowest and second-lowest ready bits, stated as "nothing
// ready below" rather than by repeating the scan.

module rmc_mc_pick2_fv #(
  parameter int WIDTH = 8,
  parameter int SEL_W = 3
)(
  input logic             clk,
  input logic [WIDTH-1:0] ready_vector,
  input logic             g0_valid, g1_valid,
  input logic [WIDTH-1:0] g0_oh, g1_oh,
  input logic [SEL_W-1:0] g0_idx, g1_idx
);
  wire [WIDTH-1:0] below0 = g0_oh - 1'b1;
  wire [WIDTH-1:0] below1 = g1_oh - 1'b1;

  a_v0:  assert property (@(posedge clk) g0_valid == ($countones(ready_vector) >= 1));
  a_v1:  assert property (@(posedge clk) g1_valid == ($countones(ready_vector) >= 2));
  a_oh0: assert property (@(posedge clk) g0_oh == (g0_valid ? WIDTH'(1) << g0_idx : '0));
  a_oh1: assert property (@(posedge clk) g1_oh == (g1_valid ? WIDTH'(1) << g1_idx : '0));
  a_in:  assert property (@(posedge clk) ((g0_oh | g1_oh) & ~ready_vector) == '0);
  a_dis: assert property (@(posedge clk) (g0_oh & g1_oh) == '0);
  a_lo0: assert property (@(posedge clk) !g0_valid || (ready_vector & below0) == '0);
  a_lo1: assert property (@(posedge clk) !g1_valid || (ready_vector & below1) == g0_oh);

  c_two: cover property (@(posedge clk) g1_valid && g1_idx == SEL_W'(WIDTH-1));
  c_one: cover property (@(posedge clk) g0_valid && !g1_valid);
endmodule : rmc_mc_pick2_fv
