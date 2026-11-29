// rmc_mc_pick2_bind.sv
// The DUT is combinational; any net serves as the sampling clock.
module rmc_mc_pick2_top #(parameter int WIDTH = 8, localparam int SEL_W = (WIDTH > 1) ? $clog2(WIDTH) : 1)(
  input logic clk, input logic [WIDTH-1:0] ready_vector);
  logic g0_valid, g1_valid;
  logic [WIDTH-1:0] g0_oh, g1_oh;
  logic [SEL_W-1:0] g0_idx, g1_idx;
  rmc_mc_pick2    #(.WIDTH (WIDTH)) u_dut (.*);
  rmc_mc_pick2_fv #(.WIDTH (WIDTH), .SEL_W (SEL_W)) u_fv (.*);
endmodule : rmc_mc_pick2_top
