// rmc_master_reset_tb.sv
// Self-checking testbench for rmc_master_reset. Three DUTs (SYNC_STAGES = 2, 3, 4) share the
// clocks and the external reset; each has its own checker.
//
// Checks:
//   - edge-accurate reference model of both outputs, compared after every clock edge and every
//     reset change
//   - assertion is asynchronous (including with both clocks stopped)
//   - outputs only rise on an edge of their own clock
//   - aresetn is never high while mreset is low
//   - exact release latency, in clock edges
//   - re-assertion mid-release restarts the full sequence
//   - unrelated clock ratios and phases
//
// Time grid (1 ps units): mclk edges end in 2, aclk edges in 0, arst_n changes in 5. No two ever
// coincide, so the model has no sampling race. Real metastability is not modelled.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_master_reset_tb -o /tmp/mrst.vvp \
//     rtl/utils/rmc_master_reset.sv tb/tests/module_level/reset/rmc_master_reset_tb.sv
//   vvp /tmp/mrst.vvp

`timescale 1ps/1ps

// reference model + checks for one DUT
module rmc_master_reset_chk #(
  parameter int N = 2
)(
  input logic arst_n,
  input logic mclk,
  input logic aclk,
  input logic mreset,
  input logic aresetn
);

  int     errors = 0;
  int     checks = 0;
  int     m_cnt  = 0;           // mclk edges seen with arst_n high (saturates at N)
  int     a_cnt  = 0;           // aclk edges that sampled the expected mreset high
  longint t_medge = -1;         // time of the last mclk / aclk rising edge
  longint t_aedge = -1;

  function automatic logic exp_m(); return arst_n === 1'b1 && m_cnt >= N; endfunction
  function automatic logic exp_a(); return arst_n === 1'b1 && a_cnt >= N; endfunction

  task automatic check(input string where);
    checks++;
    if (mreset !== exp_m() || aresetn !== exp_a()) begin
      errors++;
      if (errors <= 5)
        $display("FAIL N=%0d %s t=%0t arst_n=%b mreset=%b(exp %b) aresetn=%b(exp %b)",
                 N, where, $time, arst_n, mreset, exp_m(), aresetn, exp_a());
    end
  endtask

  always @(arst_n) begin
    if (arst_n !== 1'b1) begin m_cnt = 0; a_cnt = 0; end
    #1 check("reset change");
  end

  // a stage counts up one per edge; the aclk count only advances once the MC side is released
  always @(posedge mclk) begin
    t_medge = $time;
    if (arst_n === 1'b1 && m_cnt < N) m_cnt++;
    #1 check("mclk edge");
  end

  always @(posedge aclk) begin
    t_aedge = $time;
    if (arst_n === 1'b1 && exp_m() && a_cnt < N) a_cnt++;
    #1 check("aclk edge");
  end

  // independent invariants, not derived from the model
  always @(posedge mreset)
    if ($time != t_medge) begin errors++; $display("FAIL N=%0d mreset rose off an mclk edge t=%0t", N, $time); end

  always @(posedge aresetn)
    if ($time != t_aedge) begin errors++; $display("FAIL N=%0d aresetn rose off an aclk edge t=%0t", N, $time); end

  always @(mreset or aresetn)
    if (aresetn === 1'b1 && mreset !== 1'b1) begin
      #0;                         // let both settle when they fall together
      if (aresetn === 1'b1 && mreset !== 1'b1) begin
        errors++; $display("FAIL N=%0d aresetn high while mreset low t=%0t", N, $time);
      end
    end

endmodule : rmc_master_reset_chk


module rmc_master_reset_tb;

  logic arst_n = 1'b1;
  logic mclk   = 1'b0;
  logic aclk   = 1'b0;

  // half periods in ps, always multiples of 10; run bits stop a clock (held low)
  int   mhalf = 500, ahalf = 700;
  logic mrun  = 1'b1, arun = 1'b1;

  initial begin
    #2;                                         // mclk grid offset
    forever begin #(mhalf); mclk = mrun ? ~mclk : 1'b0; end
  end
  initial forever begin #(ahalf); aclk = arun ? ~aclk : 1'b0; end

  logic mreset2, aresetn2, mreset3, aresetn3, mreset4, aresetn4;

  rmc_master_reset                    u2 (.arst_n, .mclk, .aclk, .mreset(mreset2), .aresetn(aresetn2)); // default depth
  rmc_master_reset #(.SYNC_STAGES(3)) u3 (.arst_n, .mclk, .aclk, .mreset(mreset3), .aresetn(aresetn3));
  rmc_master_reset #(.SYNC_STAGES(4)) u4 (.arst_n, .mclk, .aclk, .mreset(mreset4), .aresetn(aresetn4));

  rmc_master_reset_chk #(.N(2)) c2 (.arst_n, .mclk, .aclk, .mreset(mreset2), .aresetn(aresetn2));
  rmc_master_reset_chk #(.N(3)) c3 (.arst_n, .mclk, .aclk, .mreset(mreset3), .aresetn(aresetn3));
  rmc_master_reset_chk #(.N(4)) c4 (.arst_n, .mclk, .aclk, .mreset(mreset4), .aresetn(aresetn4));

  wire [2:0] mr = {mreset4,  mreset3,  mreset2};
  wire [2:0] ar = {aresetn4, aresetn3, aresetn2};

  int errors = 0;
  int n_async = 0, n_latency = 0, n_re_pre_m = 0, n_re_pre_a = 0, n_re_run = 0, n_ratio = 0;

  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) begin errors++; $display("FAIL %s t=%0t mreset=%b aresetn=%b", what, $time, mr, ar); end
  endtask

  // move to the next time ending in 5, where arst_n is allowed to change
  task automatic to_reset_grid();
    longint t;
    t = $time % 10;
    #((15 - t) % 10);
  endtask

  task automatic assert_reset();
    to_reset_grid();
    arst_n = 1'b0;
    #2;
    expect_true(mr === 3'b000 && ar === 3'b000, "assertion must be immediate");
    n_async++;
  endtask

  task automatic release_reset();
    to_reset_grid();
    arst_n = 1'b1;
  endtask

  // count edges to release for the DUT with depth n (bit n-2), from a held reset
  task automatic check_latency(input int n);
    int i, m_edges, a_edges;
    i = n - 2;
    assert_reset();
    repeat (3) @(posedge mclk);
    release_reset();
    m_edges = 0;
    while (mr[i] !== 1'b1) begin
      @(posedge mclk); #1; m_edges++;
      if (m_edges > 20) break;
    end
    expect_true(m_edges == n, $sformatf("mreset latency N=%0d got %0d mclk edges", n, m_edges));
    expect_true(ar[i] === 1'b0, "aresetn must still be low when mreset rises");
    a_edges = 0;
    while (ar[i] !== 1'b1) begin
      @(posedge aclk); #1; a_edges++;
      if (a_edges > 20) break;
    end
    expect_true(a_edges == n, $sformatf("aresetn latency N=%0d got %0d aclk edges", n, a_edges));
    n_latency++;
  endtask

  task automatic wait_released();
    int guard;
    guard = 0;
    while (ar !== 3'b111) begin
      @(posedge aclk); #1;
      guard++;
      if (guard > 2000) break;
    end
    expect_true(mr === 3'b111 && ar === 3'b111, "all outputs must release");
  endtask

  initial begin
    // power-up: assert before anything has happened
    #3; assert_reset();
    repeat (5) @(posedge mclk);
    repeat (5) @(posedge aclk);
    expect_true(mr === 3'b000 && ar === 3'b000, "held in reset while arst_n low");
    release_reset();
    wait_released();

    // 1. asynchronous assertion with BOTH clocks stopped
    mrun = 1'b0; arun = 1'b0;
    #5000;
    expect_true(mr === 3'b111 && ar === 3'b111, "stays released with clocks stopped");
    assert_reset();
    #5000; release_reset(); #5000;
    expect_true(mr === 3'b000 && ar === 3'b000, "no release without clocks");

    // 2. ordering: aclk running alone must not release the CIF
    arun = 1'b1;
    repeat (20) @(posedge aclk); #1;
    expect_true(mr === 3'b000 && ar === 3'b000, "aresetn must wait for the MC release");

    //    mclk running alone releases the MC side only
    arun = 1'b0; mrun = 1'b1;
    repeat (20) @(posedge mclk); #1;
    expect_true(mr === 3'b111 && ar === 3'b000, "mreset releases without aclk, aresetn does not");
    arun = 1'b1;
    wait_released();

    // 3. exact latency per depth, at several ratios
    for (int r = 0; r < 4; r++) begin
      case (r)
        0: begin mhalf = 500;  ahalf = 700;  end
        1: begin mhalf = 2500; ahalf = 130;  end   // aclk much faster
        2: begin mhalf = 130;  ahalf = 2500; end   // aclk much slower
        3: begin mhalf = 500;  ahalf = 510;  end   // nearly equal, drifting phase
      endcase
      repeat (3) @(posedge mclk);
      for (int n = 2; n <= 4; n++) check_latency(n);
    end

    // 4. re-assert before any release: partial mclk chain must be cleared
    mhalf = 500; ahalf = 700;
    assert_reset(); #2000; release_reset();
    @(posedge mclk); #1;
    expect_true(mr === 3'b000, "no release after one edge");
    assert_reset(); n_re_pre_m++;
    check_latency(2); check_latency(3); check_latency(4);

    // 5. re-assert after mreset released but before aresetn: partial aclk chain cleared
    assert_reset(); #2000; release_reset();
    wait (mr[0] === 1'b1);
    @(posedge aclk); #1;
    expect_true(mr[0] === 1'b1 && ar[0] === 1'b0, "window between the two releases");
    assert_reset(); n_re_pre_a++;
    check_latency(2); check_latency(3); check_latency(4);

    // 6. short reset pulse while running, with no clock edge inside it
    wait_released();
    @(posedge mclk); #1;
    to_reset_grid(); arst_n = 1'b0; #10; arst_n = 1'b1; #1;
    expect_true(mr === 3'b000 && ar === 3'b000, "short pulse must reset both");
    n_re_run++;
    wait_released();

    // 7. unrelated ratios, random re-assertion points and pulse widths
    for (int k = 0; k < 2000; k++) begin
      mhalf = 10 * $urandom_range(5, 300);
      ahalf = 10 * $urandom_range(5, 300);
      #($urandom_range(1, 6000));
      assert_reset();
      #($urandom_range(1, 3000));
      release_reset();
      #($urandom_range(1, 20000));          // may or may not finish releasing
      if (k % 4 == 0) wait_released();
      n_ratio++;
    end
    assert_reset(); #1000; release_reset(); wait_released();

    errors += c2.errors + c3.errors + c4.errors;
    $display("scenarios: async_assert=%0d latency=%0d reassert_before_mreset=%0d reassert_before_aresetn=%0d runt_pulse=%0d random=%0d",
             n_async, n_latency, n_re_pre_m, n_re_pre_a, n_re_run, n_ratio);
    $display("model checks: N2=%0d N3=%0d N4=%0d", c2.checks, c3.checks, c4.checks);
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  // watchdog
  initial begin
    #500_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_master_reset_tb
