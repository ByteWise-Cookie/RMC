// rmc_mc_pick2.sv
// Pick two ready inputs (the two lowest-index set bits of ready_vector). Combinational, stateless -
// the PRE path selects up to two precharge candidates per rank. g0 is the first winner, g1 the
// second (ready with g0 masked out); each carries valid + one-hot + index. g1_valid=0 when fewer
// than two inputs are ready.

module rmc_mc_pick2 #(
  parameter int WIDTH = 8,
  localparam int SEL_W = (WIDTH > 1) ? $clog2(WIDTH) : 1
)(
  input  logic [WIDTH-1:0] ready_vector,

  output logic             g0_valid,
  output logic [WIDTH-1:0] g0_oh,
  output logic [SEL_W-1:0] g0_idx,

  output logic             g1_valid,
  output logic [WIDTH-1:0] g1_oh,
  output logic [SEL_W-1:0] g1_idx
);

  // first winner: lowest set bit (decreasing scan, last write at i=0 wins)
  always_comb begin
    g0_valid = 1'b0;
    g0_idx   = '0;
    for (int i = WIDTH-1; i >= 0; i--)
      if (ready_vector[i]) begin
        g0_valid = 1'b1;
        g0_idx   = SEL_W'(i);
      end
  end
  assign g0_oh = g0_valid ? (WIDTH'(1) << g0_idx) : '0;

  // second winner: lowest set bit of ready with the first masked out
  wire [WIDTH-1:0] rem = ready_vector & ~g0_oh;
  always_comb begin
    g1_valid = 1'b0;
    g1_idx   = '0;
    for (int i = WIDTH-1; i >= 0; i--)
      if (rem[i]) begin
        g1_valid = 1'b1;
        g1_idx   = SEL_W'(i);
      end
  end
  assign g1_oh = g1_valid ? (WIDTH'(1) << g1_idx) : '0;

endmodule : rmc_mc_pick2
