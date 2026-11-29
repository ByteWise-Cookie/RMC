// rmc_bank_tb.sv
// Regression for rmc_bank: a queued row hit must never be issued against a different row.
//
// The testbench plays the scheduler (admits only while admit_rdy_any, as the packet TCAM does) and
// the command arbiter (grants combinationally, one command per cycle). It keeps its own model of
// the DRAM page: every CAS must hit the row its packet asked for, every admitted packet must be
// issued exactly once, and a waiting row or refresh must not be starved.
//
// It does not check ordering between two accesses to the same row.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_bank_tb -o /tmp/bank.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_bank.sv tb/tests/module_level/bank/rmc_bank_tb.sv
//   vvp /tmp/bank.vvp

`timescale 1ns/1ps

module rmc_bank_tb;
  import rmc_cfg_pkg::*;

  localparam int Q      = BANK_Q_DEPTH;
  localparam int SPTR_W = 10;
  localparam int MAXW   = 8;                    // rmc_bank MAX_WEIGHT
  localparam int BOUND  = MAXW + 2*Q;           // CAS allowed after another party starts waiting

  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  // scheduler side
  logic              want = 0;
  logic              admit_valid, admit_ready, admit_rdy_any;
  logic [ROW_W-1:0]  admit_row = '0;
  logic [COL_W-1:0]  admit_col = '0;
  logic              admit_op = 0;
  logic [SPTR_W-1:0] admit_sptr = '0;
  // timing, maintenance, arbiter
  logic can_act = 1, can_cas = 1, can_pre = 1;
  logic maint_pending = 0, maint_done = 0;
  logic bank_idle, cas_hold = 0;
  logic act_rdy, cas_rdy, pre_rdy;
  logic en_act = 0, en_cas = 0, en_pre = 0, en_maint = 0, pre_first = 0;
  logic grant_act, grant_cas, grant_pre, grant_maint;
  logic [ROW_W-1:0]  out_row;
  logic [COL_W-1:0]  out_col;
  logic              out_op;
  logic [SPTR_W-1:0] out_sptr;

  rmc_bank #(.SPTR_W(SPTR_W), .MAX_WEIGHT(MAXW)) dut (.*);

  assign admit_valid = want & admit_rdy_any;

  // one grant per cycle
  assign grant_maint = en_maint & maint_pending & (int'(dut.state) == 0);
  assign grant_cas   = en_cas & cas_rdy & ~(pre_first & en_pre & pre_rdy);
  assign grant_pre   = en_pre & pre_rdy & ~grant_cas;
  assign grant_act   = en_act & act_rdy & ~grant_maint;

  // ------------------------------------------------------------------ scoreboard
  logic              live   [1 << SPTR_W];
  logic [ROW_W-1:0]  p_row  [1 << SPTR_W];
  logic [COL_W-1:0]  p_col  [1 << SPTR_W];
  logic              p_op   [1 << SPTR_W];
  logic              page_open = 0;
  logic [ROW_W-1:0]  page_row = '0;
  int outstanding = 0, errors = 0, waited_cas = 0, other_waiting = 0;
  int n_admit = 0, n_cas = 0, n_pre = 0, n_hit_with_pre = 0, n_cap = 0, n_maint = 0, max_wait = 0;

  task automatic fail(input string what);
    errors++;
    if (errors <= 10) $display("FAIL %s t=%0t", what, $time);
  endtask

  always @(posedge clk) if (rst_n) begin
    if (admit_valid && admit_ready !== 1'b1) fail("admit_rdy_any high but the packet is not taken");
    if (grant_pre && admit_valid && page_open && admit_row == page_row) n_hit_with_pre++;
    if (dut.weight_cap && grant_pre) n_cap++;
    if (grant_maint) n_maint++;

    if (grant_act) begin
      if (page_open) fail("ACT on an open page");
      page_open = 1; page_row = out_row;
    end
    if (grant_cas) begin
      n_cas++;
      if (!live[out_sptr])                 fail("CAS for a packet not outstanding");
      else begin
        if (!page_open)                    fail("CAS with no open page");
        else if (page_row !== p_row[out_sptr]) begin
          fail($sformatf("CAS to wrong row: col %0d wants row %0d, row %0d is open",
                         out_col, p_row[out_sptr], page_row));
        end
        if (out_col !== p_col[out_sptr] || out_op !== p_op[out_sptr]) fail("CAS payload");
        live[out_sptr] = 0; outstanding--;
      end
    end
    if (grant_pre) begin
      if (!page_open) fail("PRE with no open page");
      page_open = 0; n_pre++;
    end
    if (admit_valid && admit_ready) begin
      if (live[admit_sptr]) fail("testbench reused a live pointer");
      live[admit_sptr] = 1; p_row[admit_sptr] = admit_row; p_col[admit_sptr] = admit_col;
      p_op[admit_sptr] = admit_op; outstanding++; n_admit++;
    end

    // starvation: count CAS on the open page while a different row, or a refresh, waits
    other_waiting = maint_pending;
    for (int i = 0; i < (1 << SPTR_W); i++)
      if (live[i] && page_open && p_row[i] != page_row) other_waiting = 1;
    if (!page_open || other_waiting == 0) waited_cas = 0;
    else if (grant_cas) begin
      waited_cas++;
      if (waited_cas > max_wait) max_wait = waited_cas;
      if (waited_cas == BOUND + 1) fail("waiting row or refresh starved");
    end
  end

  // queued hits only ever exist while their page is open
  always @(negedge clk) if (rst_n) begin
    #4;
    if (int'(dut.state) != 2 && !dut.cas_empty) fail("row-hit queue not empty outside OPEN");
  end

  // ------------------------------------------------------------------ helpers
  int   next_ptr = 0;
  logic admit_valid_q = 0;                   // was the offered packet taken on the last edge?
  logic ending_maint  = 0;
  always @(posedge clk) admit_valid_q <= admit_valid & admit_ready;

  task automatic tick(input int n = 1); repeat (n) @(negedge clk); endtask

  task automatic do_reset();
    rst_n = 0; want = 0; en_act = 0; en_cas = 0; en_pre = 0; en_maint = 0; pre_first = 0;
    maint_pending = 0; maint_done = 0; can_act = 1; can_cas = 1; can_pre = 1;
    page_open = 0; outstanding = 0; waited_cas = 0;
    for (int i = 0; i < (1 << SPTR_W); i++) live[i] = 0;
    tick(2); rst_n = 1; tick(1);
  endtask

  task automatic new_packet(input int row, input int col, input logic op);
    next_ptr = (next_ptr + 1) % (1 << SPTR_W);
    admit_row = ROW_W'(row); admit_col = COL_W'(col); admit_op = op; admit_sptr = SPTR_W'(next_ptr);
  endtask

  // offer one packet and wait until it is taken
  task automatic admit(input int row, input int col);
    int g = 0;
    new_packet(row, col, 1'b0);
    want = 1;
    while (!admit_rdy_any && g < 100) begin tick(1); g++; end
    expect_true(admit_rdy_any, "bank never ready");
    tick(1);
    want = 0;
  endtask

  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  task automatic run(); en_act = 1; en_cas = 1; en_pre = 1; endtask
  task automatic stop(); en_act = 0; en_cas = 0; en_pre = 0; endtask

  task automatic drain_all(input string what);
    int g = 0;
    want = 0; run(); maint_pending = 0; can_act = 1; can_cas = 1; can_pre = 1;
    while (outstanding != 0 && g < 500) begin maint_done = (int'(dut.state) == 4); tick(1); g++; end
    maint_done = 0;
    expect_true(outstanding == 0, {what, ": packets stranded in the bank"});
  endtask

  // open row 1, then serve exactly MAXW queued hits so the streak cap is reached
  task automatic fill_to_cap();
    admit(1, 0); run(); tick(6);
    for (int k = 0; k < MAXW; k += Q) begin
      stop();
      for (int i = 0; i < Q && k + i < MAXW; i++) admit(1, 1 + k + i);
      run(); tick(Q + 2);
    end
    stop();
    expect_true(dut.weight_cap, "setup: streak cap not reached");
  endtask

  // ------------------------------------------------------------------ tests
  initial begin
    // 1. M-4 as first found: hits still queued when the streak cap closes the page
    do_reset();
    fill_to_cap();
    admit(1, 100); admit(1, 101);            // two more hits queued behind the cap
    admit(2, 200);                           // another row now waits
    run();                                   // arbiter on: more hits keep arriving while it closes
    admit(1, 102); admit(1, 103);
    drain_all("cap close");

    // 2. a hit admitted in the very cycle the page is precharged
    do_reset();
    admit(1, 10); run(); tick(6); stop();
    admit(2, 20);                            // miss: PRE becomes due, row-hit queue empty
    expect_true(pre_rdy, "setup: PRE not ready");
    new_packet(1, 11, 1'b0); want = 1; en_pre = 1;
    #1 expect_true(grant_pre && admit_valid, "setup: PRE and hit not in the same cycle");
    tick(1); want = 0; en_pre = 0;
    drain_all("hit with PRE");

    // 3. refresh requested while the cap is reached and hits are queued
    do_reset();
    fill_to_cap();
    admit(1, 50); admit(1, 51);
    maint_pending = 1; run(); en_maint = 1;
    for (int g = 0; g < 40 && int'(dut.state) != 4; g++) tick(1);
    expect_true(int'(dut.state) == 4, "refresh never entered");
    maint_pending = 0; maint_done = 1; tick(1); maint_done = 0; en_maint = 0;
    drain_all("refresh");

    // 4. an endless stream of hits must not starve a waiting row
    do_reset();
    admit(1, 0); run(); tick(6);
    admit(2, 7);
    want = 1;
    for (int c = 0; c < 60; c++) begin new_packet(1, c, 1'b0); tick(1); end
    want = 0;
    drain_all("hit stream");

    // 5. random traffic over a few rows, random arbiter and timing, refresh requests
    do_reset();
    for (int c = 0; c < 300000; c++) begin
      if (!want || admit_valid_q) begin
        want = ($urandom % 3 != 0);
        new_packet(1 + $urandom % ((c / 20000) % 3 + 1), $urandom % 1024, 1'($urandom));
      end
      en_act = ($urandom % 4 != 0); en_cas = ($urandom % 4 != 0); en_pre = ($urandom % 3 != 0);
      en_maint = ($urandom % 2 == 0); pre_first = ($urandom % 2 == 0);
      can_act = ($urandom % 5 != 0); can_cas = ($urandom % 5 != 0); can_pre = ($urandom % 5 != 0);
      if (!maint_pending && $urandom % 200 == 0) maint_pending = 1;
      maint_done = (int'(dut.state) == 4) && ($urandom % 4 == 0);
      ending_maint = maint_done;
      tick(1);
      if (ending_maint) begin maint_pending = 0; maint_done = 0; end
    end
    en_maint = 1;
    if (maint_pending) begin
      run(); for (int g = 0; g < 100 && int'(dut.state) != 4; g++) tick(1);
      maint_done = 1; tick(1); maint_done = 0;
    end
    en_maint = 0;
    drain_all("random");

    $display("admitted=%0d cas=%0d pre=%0d capped_closes=%0d hit_with_pre=%0d refresh=%0d max_cas_while_waiting=%0d (bound %0d)",
             n_admit, n_cas, n_pre, n_cap, n_hit_with_pre, n_maint, max_wait, BOUND);
    if (n_admit < 20000 || n_cap < 50 || n_hit_with_pre < 50 || n_maint < 50) fail("coverage too low");

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #20_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_bank_tb
