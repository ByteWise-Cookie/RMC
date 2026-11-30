// rmc_mc_wrr_arb_tb.sv
// No-starvation test for the aging arbiter at the default weight width, for several sizes: some
// requesters stay ready for the whole run while the others come and go and grants are sometimes
// not taken. Every continuously ready requester must be granted within
// (2^WEIGHT_WIDTH - 1) + INPUT_WIDTH taken grants of the previous one. Also checks the basic grant
// rules and that PRIORITY_EN mode still grants the highest priority (lowest index on a tie).
//
//   iverilog -g2012 -s rmc_mc_wrr_arb_tb -o /tmp/arb.vvp rtl/mc/mc_utils/rmc_mc_wrr_arb.sv \
//     tb/tests/module_level/cmd_prereq/rmc_mc_wrr_arb_tb.sv && vvp /tmp/arb.vvp

`timescale 1ns/1ps

module wrr_check #(parameter int N = 64) (
  input  logic mclk,
  input  logic mreset,
  output int   errors,
  output int   worst,
  output int   grants,
  output logic finished
);
  localparam int W = (N > 8) ? $clog2(N) : 3;
  localparam int BOUND = (1 << W) - 1 + N;

  logic [N-1:0]        ready_vector, grant_oh, sticky;
  logic [N-1:0][2:0]   prio = '0;
  logic                grant_taken, grant_valid;
  logic [$clog2(N)-1:0] grant_idx;

  rmc_mc_wrr_arb #(.INPUT_WIDTH(N)) dut (.*);

  int wait_n [N];
  int phase, mode, i;

  initial begin
    errors = 0; worst = 0; grants = 0; finished = 0; ready_vector = '0; grant_taken = 0;
    for (i = 0; i < N; i++) wait_n[i] = 0;
    sticky = '0;
    wait (mreset === 1'b1);
    for (phase = 0; phase < 40; phase++) begin
      @(negedge mclk);
      mode = phase % 4;
      // which requesters never drop out this phase: all, the highest one, a random set, two
      for (i = 0; i < N; i++) begin
        sticky[i] = (mode == 0) || (mode == 1 && i == N-1) || (mode == 2 && $urandom % 4 == 0) ||
                    (mode == 3 && (i == N-1 || i == N/2));
        wait_n[i] = 0;
      end
      repeat (3000) begin
        for (i = 0; i < N; i++)
          ready_vector[i] = sticky[i] | (mode == 1 ? ($urandom % 8 != 0) : 1'($urandom));
        grant_taken = ($urandom % 8 != 0);
        #4;
        if (grant_valid !== (ready_vector != '0)) errors++;
        if (grant_valid && (!ready_vector[grant_idx] || grant_oh !== (N'(1) << grant_idx))) errors++;
        if (grant_valid && grant_taken) begin
          grants++;
          for (i = 0; i < N; i++) begin
            if (!sticky[i]) continue;
            if (32'(grant_idx) == i) wait_n[i] = 0;
            else begin
              wait_n[i]++;
              if (wait_n[i] > worst) worst = wait_n[i];
              if (wait_n[i] == BOUND + 1) begin
                errors++;
                if (errors <= 3) $display("FAIL N=%0d: requester %0d starved (phase %0d)", N, i, phase);
              end
            end
          end
        end
        @(negedge mclk);
      end
    end
    $display("N=%0d width=%0d grants=%0d worst_wait=%0d bound=%0d errors=%0d", N, W, grants, worst, BOUND, errors);
    finished = 1;
  end
endmodule

module rmc_mc_wrr_arb_tb;
  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;
  initial begin repeat (3) @(negedge mclk); mreset = 1; end

  int   e2, e8, e9, e32, e64, e96, w2, w8, w9, w32, w64, w96, g2, g8, g9, g32, g64, g96;
  logic f2, f8, f9, f32, f64, f96;
  wrr_check #(2)  c2  (mclk, mreset, e2,  w2,  g2,  f2);
  wrr_check #(8)  c8  (mclk, mreset, e8,  w8,  g8,  f8);
  wrr_check #(9)  c9  (mclk, mreset, e9,  w9,  g9,  f9);
  wrr_check #(32) c32 (mclk, mreset, e32, w32, g32, f32);
  wrr_check #(64) c64 (mclk, mreset, e64, w64, g64, f64);
  wrr_check #(96) c96 (mclk, mreset, e96, w96, g96, f96);

  // priority mode unchanged
  logic [7:0]      p_ready = '0, p_oh;
  logic [7:0][2:0] p_prio = '0;
  logic            p_valid;
  logic [2:0]      p_idx;
  int              ep = 0;
  rmc_mc_wrr_arb #(.INPUT_WIDTH(8), .PRIORITY_EN(1'b1)) u_prio (.mclk(mclk), .mreset(mreset),
    .ready_vector(p_ready), .prio(p_prio), .grant_taken(1'b1), .grant_valid(p_valid),
    .grant_oh(p_oh), .grant_idx(p_idx));
  always @(negedge mclk) if (mreset) begin
    int best, bi;
    p_ready = 8'($urandom);
    for (int k = 0; k < 8; k++) p_prio[k] = 3'($urandom);
    #4;
    best = -1; bi = 0;
    for (int k = 0; k < 8; k++) if (p_ready[k] && int'(p_prio[k]) > best) begin best = int'(p_prio[k]); bi = k; end
    if (p_valid !== (p_ready != 0) || (p_valid && int'(p_idx) != bi)) ep++;
  end

  initial begin
    wait (f2 && f8 && f9 && f32 && f64 && f96);
    if (ep != 0) $display("FAIL priority mode: %0d", ep);
    if (e2 + e8 + e9 + e32 + e64 + e96 + ep == 0 && g64 > 50000) $display("TEST PASSED");
    else $display("TEST FAILED");
    $finish;
  end
  initial begin #20_000_000; $display("TEST FAILED: timeout"); $finish; end
endmodule : rmc_mc_wrr_arb_tb
