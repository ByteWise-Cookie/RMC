// rmc_mc_wrr_arb.sv
// Weighted round-robin arbiter with a parallel priority request. Grants the ready input with the
// highest key; ties go to the lowest index. The key is {prio, weight}: a prio-asserted input
// outranks any non-prio input, and among inputs of equal prio the higher aging weight (least-
// recently-granted) wins, so a starved input eventually gets served. prio is a per-input single-bit
// request that runs PARALLEL to the weights (not a compile-time mode): hold it low for plain WRR,
// raise it (e.g. on maint_pending) to jump an input ahead; two prio inputs at once are still ranked
// by weight between them. The aging weight: winner resets to 0, every other ready-but-waiting input
// climbs (saturating); prio does not age.

module rmc_mc_wrr_arb #(
  parameter int INPUT_WIDTH  = 4,                 // number of requesters
  // aging-counter width. Must satisfy 2^WEIGHT_WIDTH >= INPUT_WIDTH, else the counter saturates
  // before every waiter can out-age the pack and high-index inputs starve. Self-sized to that bound
  // with a floor of 2 for timing-pick headroom; override UPWARD for more aging range, never below.
  parameter int WEIGHT_WIDTH = ($clog2(INPUT_WIDTH) < 2) ? 2 : $clog2(INPUT_WIDTH),
  localparam int SEL_W = (INPUT_WIDTH > 1) ? $clog2(INPUT_WIDTH) : 1,
  localparam int KEY_W = 1 + WEIGHT_WIDTH         // {prio, weight}
)(
  input  logic                       mclk,
  input  logic                       mreset,

  input  logic [INPUT_WIDTH-1:0]     ready_vector,  // requester i asks when it can go
  input  logic [INPUT_WIDTH-1:0]     prio,          // per-input priority request (1 bit); 0 = plain WRR
  input  logic                       grant_taken,   // winner consumed -> advance aging

  output logic                       grant_valid,   // some input won this cycle
  output logic [INPUT_WIDTH-1:0]     grant_oh,      // winner one-hot
  output logic [SEL_W-1:0]           grant_idx      // winner index
);

  logic [INPUT_WIDTH-1:0][WEIGHT_WIDTH-1:0] weight;
  logic [INPUT_WIDTH-1:0][KEY_W-1:0]        key;

  // rank by {prio, weight}: prio in the MSB jumps an input ahead of all non-prio inputs; the weight
  // in the low bits breaks ties (including between two prio inputs) toward the oldest waiter.
  always_comb
    for (int i = 0; i < INPUT_WIDTH; i++) key[i] = {prio[i], weight[i]};

  // pick: highest key among the ready set, ties to the lowest index (first strict-max wins)
  logic [KEY_W-1:0] best_key;
  always_comb begin
    grant_valid = 1'b0;
    grant_idx   = '0;
    best_key    = '0;
    for (int i = 0; i < INPUT_WIDTH; i++)
      if (ready_vector[i] & (~grant_valid | (key[i] > best_key))) begin
        grant_valid = 1'b1;
        grant_idx   = SEL_W'(i);
        best_key    = key[i];
      end
  end

  always_comb begin
    grant_oh = '0;
    if (grant_valid) grant_oh[grant_idx] = 1'b1;
  end

  // aging: winner resets, ready waiters climb (saturating), non-ready hold. weight only.
  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      for (int i = 0; i < INPUT_WIDTH; i++) weight[i] <= '0;
    end else if (grant_taken & grant_valid) begin
      for (int i = 0; i < INPUT_WIDTH; i++) begin
        if (SEL_W'(i) == grant_idx)      weight[i] <= '0;                 // served -> back of line
        else if (ready_vector[i])        weight[i] <= (&weight[i]) ? weight[i]        // saturate
                                                                   : weight[i] + 1'b1; // age up
        // not ready -> hold
      end
    end
  end

endmodule : rmc_mc_wrr_arb
