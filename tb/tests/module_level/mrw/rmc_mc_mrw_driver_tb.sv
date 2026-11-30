// rmc_mc_mrw_driver_tb.sv
// Self-checking testbench for rmc_mc_mrw_driver.
//
// A reference model, written as request flags rather than the DUT's state enum, predicts every
// output each cycle. Independent monitors check the gate_mr / gate_pwr exclusion and that a
// presented issue never changes before it is acknowledged. gate_pwr comes from a small Power Mgmt
// stand-in that is registered and only takes a rank while it samples gate_mr==0, as the DUT header
// requires; one directed test breaks that rule on purpose.
//
// rank_idle and dq_drained are driven directly; the real bank / DQ handshake is covered by
// tb/tests/module_level/mrw_drain. Parameter MR_ADDR_W can be overridden. N_RANKS comes from rmc_cfg_pkg; the tests
// adapt to 1, 2 or 4.
//
// Inputs change on the falling edge; outputs are checked just before the next rising edge.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_mrw_driver_tb -o /tmp/mrw.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/mc/rmc_mc_mrw_driver.sv tb/tests/module_level/mrw/rmc_mc_mrw_driver_tb.sv
//   vvp /tmp/mrw.vvp
// Other widths: add  -Prmc_mc_mrw_driver_tb.MR_ADDR_W=8

`timescale 1ns/1ps

module rmc_mc_mrw_driver_tb #(
  parameter int MR_ADDR_W = 8
);
  import rmc_cfg_pkg::*;

  localparam int GC_W      = 20;
  localparam int TR        = N_RANKS - 1;                 // rank the directed tests target

  logic mclk = 1'b0;
  always #5 mclk = ~mclk;

  logic                                            mreset = 1'b0;
  logic                                            init_done = 1'b0;
  logic [GC_W-1:0]                                 gc = '0;
  logic [13:0]                                     t_mrd = 14'd16;
  logic                                            mr_wr_req = 1'b0;
  logic                                            mr_wr_ready;
  logic [MR_ADDR_W-1:0]                            mr_wr_addr = '0;
  logic [7:0]                                      mr_wr_data = '0;
  logic [RANK_W-1:0]                               mr_wr_rank = '0;
  logic                                            mr_wr_require_idle = 1'b0;
  logic                                            mr_wr_busy, mr_wr_done, mr_wr_error;
  logic [N_RANKS-1:0]                              gate_pwr;
  logic [N_RANKS-1:0]                              rank_busy = '0;   // ranks with a bank not idle
  logic                                            dq_busy = 0;
  wire  [N_RANKS-1:0]                              rank_idle  = ~rank_busy;
  wire                                             dq_drained = ~dq_busy;
  logic [N_RANKS-1:0]                              close_req;
  logic                                            cas_hold;
  logic [N_RANKS-1:0]                              gate_mr;
  logic                                            issue_pending;
  logic [RANK_W-1:0]                               req_rank;
  logic [MR_ADDR_W-1:0]                            req_mr_addr;
  logic [7:0]                                      req_mr_data;
  logic                                            sched_ack = 1'b0;

  // MRR side held idle: MRR is covered by tb/tests/module_level/mrr
  logic                  mrr_req = 0, rd_done = 0;
  logic [MR_ADDR_W-1:0]  mrr_req_addr = '0;
  logic [RANK_W-1:0]     mrr_req_rank = '0;
  logic [13:0]           t_mrr = 14'd4;
  logic [GC_W-1:0]       t_mrr_timeout = 20'd100;
  logic                  mrr_ready, mrr_busy, mr_fatal, rd_start, rd_abort, req_is_read;

  rmc_mc_mrw_driver #(.MR_ADDR_W(MR_ADDR_W)) dut (.*);

  // free-running gc with a programmable step; loadable to test wrap
  int gc_step = 1;
  always @(negedge mclk) gc <= gc + GC_W'(gc_step);

  // ------------------------------------------------------------------ Power Mgmt stand-in
  logic [N_RANKS-1:0] pm_want = '0;     // ranks Power Mgmt would like to take
  logic               pm_illegal = 0;   // 1 = ignore gate_mr (protocol violation, directed test only)
  always @(posedge mclk or negedge mreset)
    if (!mreset)         gate_pwr <= '0;
    else if (pm_illegal) gate_pwr <= pm_want;
    else                 gate_pwr <= pm_want & (gate_pwr | ~gate_mr);

  // ------------------------------------------------------------------ reference model
  // waiting for a request -> open -> gate check passed -> issued -> spacing met -> closed
  logic                 m_wait = 0, m_open = 0, m_cleared = 0, m_issued = 0, m_finish = 0, m_done = 0;
  logic [RANK_W-1:0]    m_rank = '0;
  logic [MR_ADDR_W-1:0] m_addr = '0;
  logic [7:0]           m_data = '0;
  int                   m_igc = 0;

  int errors = 0, checks = 0;
  int n_accept = 0, n_ignored_busy = 0, n_ignored_notready = 0, n_issue = 0, n_complete = 0;
  int n_pwr_stall = 0, n_idle_stall = 0, n_reset_mid = 0, n_b2b = 0, n_held = 0;
  int n_pm_won = 0, n_mr_won = 0;

  function automatic logic m_pass();
    return m_open && !m_cleared && !gate_pwr[m_rank] && rank_idle[m_rank] && dq_drained;
  endfunction
  function automatic logic m_pending(); return m_open && m_cleared && !m_issued; endfunction
  function automatic logic [N_RANKS-1:0] m_gate();
    m_gate = '0;
    if (m_pass() || (m_open && m_cleared && !m_finish)) m_gate[m_rank] = 1'b1;
  endfunction

  function automatic logic [N_RANKS-1:0] m_close();
    m_close = '0;
    if (m_open && !m_finish && (m_cleared || !gate_pwr[m_rank])) m_close[m_rank] = 1'b1;
  endfunction
  function automatic logic m_hold();
    return m_open && !m_issued && !m_finish && (m_cleared || (!gate_pwr[m_rank] && rank_idle[m_rank]));
  endfunction

  task automatic model_reset();
    m_wait = 0; m_open = 0; m_cleared = 0; m_issued = 0; m_finish = 0; m_done = 0;
    m_rank = '0; m_addr = '0; m_data = '0;
  endtask

  always @(negedge mreset) model_reset();

  always @(posedge mclk) begin
    if (!mreset) model_reset();
    else begin
      logic take, was_idle;
      take     = mr_wr_req && m_wait;
      was_idle = !m_open && !m_wait;

      if (mr_wr_req && !take) begin
        if (m_open) n_ignored_busy++;
        else        n_ignored_notready++;
      end

      if (m_finish) begin
        m_open = 0; m_cleared = 0; m_issued = 0; m_finish = 0; m_done = 1; n_complete++;
      end else if (m_issued) begin
        if (((int'(gc) - m_igc) & ((1 << GC_W) - 1)) >= int'(t_mrd)) m_finish = 1;
      end else if (m_cleared) begin
        if (sched_ack) begin m_issued = 1; m_igc = int'(gc); n_issue++; end
      end else if (m_open) begin
        if (m_pass())              m_cleared = 1;
        else if (gate_pwr[m_rank]) n_pwr_stall++;
        else                       n_idle_stall++;
      end

      if (take) begin
        m_wait = 0; m_open = 1; m_done = 0; n_accept++;
        m_rank = (N_RANKS > 1) ? mr_wr_rank : '0;
        m_addr = mr_wr_addr; m_data = mr_wr_data;
      end else if (was_idle && init_done) begin
        m_wait = 1;
      end
    end
  end

  task automatic fail(input string what);
    errors++;
    if (errors <= 10) $display("FAIL %s t=%0t", what, $time);
  endtask

  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  // compare with the model 1 ns before every rising edge
  always @(negedge mclk) begin
    #4;
    checks++;
    if (mr_wr_ready   !== m_wait)      fail("ready");
    if (mr_wr_busy    !== m_open)      fail("busy");
    if (mr_wr_done    !== m_done)      fail("done");
    if (mr_wr_error   !== 1'b0)        fail("error must stay 0 without verify");
    if (issue_pending !== m_pending()) fail("issue_pending");
    if (gate_mr       !== m_gate())    fail("gate_mr");
    if (close_req     !== m_close())   fail("close_req");
    if (cas_hold      !== m_hold())    fail("cas_hold");
    if (issue_pending && !(cas_hold && close_req[req_rank])) fail("issue without drain held");
    if (req_rank !== m_rank || req_mr_addr !== m_addr || req_mr_data !== m_data) fail("captured request");
    // invariants, independent of the model
    if (!pm_illegal && (gate_mr & gate_pwr) !== '0) fail("gate_mr and gate_pwr both set");
    if (issue_pending && !gate_mr[req_rank]) fail("issue without gate_mr");
    if ((gate_mr & (gate_mr - 1'b1)) !== '0) fail("gate_mr more than one rank");
    if (gate_mr != '0 && !mr_wr_busy) fail("gate_mr without busy");
    if (mr_wr_ready && mr_wr_busy) fail("ready while busy");
  end

  // a presented, unacknowledged issue must be unchanged on the next edge, unless reset
  logic hold = 0;
  logic [RANK_W+MR_ADDR_W+8-1:0] hold_payload;
  always @(negedge mreset) hold = 0;
  always @(posedge mclk) begin
    if (!mreset) hold = 0;
    else begin
      if (hold) begin
        n_held++;
        if (issue_pending !== 1'b1 || {req_rank, req_mr_addr, req_mr_data} !== hold_payload)
          fail("issue changed before acknowledge");
      end
      hold         = issue_pending && !sched_ack;
      hold_payload = {req_rank, req_mr_addr, req_mr_data};
    end
  end

  // ------------------------------------------------------------------ helpers
  task automatic tick(input int n = 1); repeat (n) @(negedge mclk); endtask

  function automatic logic [N_RANKS-1:0] rbit(input int r); return N_RANKS'(1) << r; endfunction

  task automatic do_reset();
    mreset = 1'b0; init_done = 1'b0; mr_wr_req = 0; sched_ack = 0; rank_busy = '0; dq_busy = 0;
    pm_want = '0; pm_illegal = 0;
    tick(3);
    mreset = 1'b1;
    tick(1);
  endtask

  task automatic boot();
    do_reset();
    init_done = 1'b1;
    tick(2);
  endtask

  task automatic drive_fields(input int rank, input int addr, input int data, input logic ridle);
    mr_wr_rank = RANK_W'(rank); mr_wr_addr = MR_ADDR_W'(addr); mr_wr_data = 8'(data);
    mr_wr_require_idle = ridle;
  endtask

  task automatic scramble_fields();
    mr_wr_rank = RANK_W'($urandom); mr_wr_addr = MR_ADDR_W'($urandom); mr_wr_data = 8'($urandom);
    mr_wr_require_idle = 1'($urandom);
  endtask

  // one-cycle pulse whether or not the DUT is ready
  task automatic pulse(input int rank, input int addr, input int data, input logic ridle);
    drive_fields(rank, addr, data, ridle);
    mr_wr_req = 1'b1;
    tick(1);
    mr_wr_req = 1'b0;
    scramble_fields();
  endtask

  // contract-following request: wait for ready, transfer in that cycle
  task automatic request(input int rank, input int addr, input int data, input logic ridle);
    int g = 0;
    while (!mr_wr_ready && g < 100) begin tick(1); g++; end
    expect_true(mr_wr_ready, "ready never rose");
    pulse(rank, addr, data, ridle);
    expect_true(mr_wr_busy && !mr_wr_ready, "transfer not taken");
  endtask

  task automatic wait_pending();
    int g = 0;
    while (!issue_pending && g < 100) begin tick(1); g++; end
    expect_true(issue_pending, "issue_pending never rose");
  endtask

  // acknowledge now; return the gc sampled with the acknowledge
  task automatic ack(output logic [GC_W-1:0] at);
    sched_ack = 1'b1;
    #4; at = gc;
    tick(1);
    sched_ack = 1'b0;
  endtask

  task automatic wait_done();
    int g = 0;
    while (!mr_wr_done && g < 20000) begin tick(1); g++; end
    expect_true(mr_wr_done && !mr_wr_busy, "request never completed");
  endtask

  task automatic finish_request();
    logic [GC_W-1:0] at;
    wait_pending(); ack(at); wait_done();
  endtask

  // exact spacing: gate_mr stays up until gc has advanced by at least t units, and no longer
  task automatic check_tmrd(input int t, input int step, input logic [GC_W-1:0] start_gc);
    logic [GC_W-1:0] at;
    int cycles, expected;
    boot();
    gc_step = step; t_mrd = 14'(t);
    @(posedge mclk); gc = start_gc; tick(1);
    request(TR, 'h22, 'h5A, 1'b0);
    wait_pending();
    ack(at);
    cycles = 0;
    while (gate_mr[TR] && cycles < 20000) begin cycles++; tick(1); end
    expected = (t == 0) ? 1 : (t + step - 1) / step;
    expect_true(cycles == expected, $sformatf("tMRD t=%0d step=%0d: held %0d, expected %0d", t, step, cycles, expected));
    expect_true(mr_wr_busy && !mr_wr_done, "DONE cycle: still busy, done not yet set");
    tick(1);
    expect_true(!mr_wr_busy && mr_wr_done && !mr_wr_ready, "after DONE: one IDLE cycle, not ready");
    tick(1);
    expect_true(mr_wr_ready, "ready one cycle after done");
    gc_step = 1;
  endtask

  // Power Mgmt asks for the target rank `offset` cycles after the transfer
  task automatic race(input int offset, input logic ridle);
    boot(); t_mrd = 14'd4;
    if (offset < 0) begin pm_want = rbit(TR); tick(2); end
    request(TR, 9, 9, ridle);
    if (offset >= 0) begin tick(offset); pm_want = rbit(TR); end
    sched_ack = 1'b1;
    tick(20);
    if (gate_pwr[TR] && !mr_wr_done) begin
      n_pm_won++;
      expect_true(mr_wr_busy && !issue_pending && gate_mr == '0, "rank taken first: MR write waits");
      pm_want = '0;
    end else begin
      n_mr_won++;
    end
    wait_done();
    sched_ack = 1'b0;
  endtask

  // ------------------------------------------------------------------ tests
  logic [GC_W-1:0] at;
  int              base;

  initial begin
    $display("config: MR_ADDR_W=%0d N_RANKS=%0d", $bits(dut.req_mr_addr), N_RANKS);
    expect_true($bits(dut.req_mr_addr) == MR_ADDR_W, "parameter override");

    // 1. not ready during reset (even with init_done high) or before init_done
    mreset = 1'b0; init_done = 1'b1; tick(3);
    expect_true(!mr_wr_ready, "ready during reset");
    do_reset(); tick(3);
    expect_true(!mr_wr_ready, "ready before init_done");
    pulse(0, 5, 7, 0); tick(3);
    expect_true(!mr_wr_busy, "pulse before init_done has no effect");
    drive_fields(TR, 6, 8, 0); mr_wr_req = 1'b1; tick(5);        // held across init_done
    base = n_accept;
    init_done = 1'b1; tick(2);
    expect_true(mr_wr_busy && n_accept == base + 1 && req_mr_addr == MR_ADDR_W'(6), "held request transfers once");
    mr_wr_req = 1'b0;
    finish_request();

    // 2. capture, busy, handshake, payload held
    boot(); t_mrd = 14'd16;
    sched_ack = 1'b1; tick(3); sched_ack = 1'b0;                 // stray ack with nothing pending
    request(TR, 'h2A, 'hC3, 0);
    expect_true(req_rank == RANK_W'(TR) && req_mr_addr == MR_ADDR_W'('h2A) && req_mr_data == 8'hC3, "capture");
    wait_pending();
    tick(20);
    expect_true(issue_pending && gate_mr == rbit(TR), "holds until acknowledged");
    pulse(0, 1, 'h11, 0);                                        // ignored while busy
    expect_true(req_mr_addr == MR_ADDR_W'('h2A) && req_mr_data == 8'hC3, "pulse while busy ignored");
    ack(at);
    expect_true(!issue_pending, "pending drops after ack");
    sched_ack = 1'b1; tick(3); sched_ack = 1'b0;                 // extra acks do nothing
    wait_done();
    tick(5);
    expect_true(mr_wr_done && mr_wr_ready, "done sticky, ready again");

    // 3. ack already high when ISSUE_MRW is reached; full address range
    sched_ack = 1'b1;
    request(0, (1 << MR_ADDR_W) - 1, 'hFF, 0);
    expect_true(!mr_wr_done && req_mr_addr == {MR_ADDR_W{1'b1}}, "all address bits captured; done cleared");
    wait_done();
    sched_ack = 1'b0;

    // 4. held request while busy: no queue in the DUT, taken once at the next ready
    boot(); t_mrd = 14'd4;
    request(TR, 1, 1, 0);
    drive_fields(0, 2, 2, 0); mr_wr_req = 1'b1;
    base = n_accept;
    tick(5);
    expect_true(n_accept == base && req_mr_addr == MR_ADDR_W'(1), "held request waits");
    sched_ack = 1'b1;
    while (n_accept == base) tick(1);
    mr_wr_req = 1'b0;
    expect_true(mr_wr_busy && req_mr_addr == MR_ADDR_W'(2), "held request taken");
    wait_done(); tick(10);
    expect_true(n_accept == base + 1, "taken exactly once");
    sched_ack = 1'b0;

    // 5. back-to-back with a contract-following requester
    boot(); t_mrd = 14'd4;
    for (int k = 0; k < 20; k++) begin
      request(k % N_RANKS, k, k * 7, 0);
      expect_true(req_mr_addr == MR_ADDR_W'(k) && req_rank == RANK_W'(k % N_RANKS), "back-to-back capture");
      wait_pending();
      expect_true(gate_mr == rbit(k % N_RANKS), "gate_mr on the requested rank");
      finish_request();
      n_b2b++;
    end

    // 6. rank taken before the request: wait in GATE_CHECK without gate_mr; other ranks no effect
    boot();
    pm_want = rbit(TR); tick(2);
    request(TR, 1, 2, 0); tick(10);
    expect_true(!issue_pending && gate_mr == '0 && gate_pwr == rbit(TR) && mr_wr_busy, "gate_pwr blocks");
    pm_want = '0;
    finish_request();
    if (N_RANKS > 1) begin
      pm_want = rbit(0); tick(2);
      request(TR, 1, 2, 0); wait_pending();
      expect_true(gate_pwr == rbit(0), "other rank may be powered down");
      finish_request();
    end

    // 7. the race: gate_mr is already up in the cycle the gate check passes
    boot(); t_mrd = 14'd4;
    request(TR, 3, 3, 0);                                        // now in the GATE_CHECK cycle
    pm_want = rbit(TR);
    #1 expect_true(gate_mr == rbit(TR) && !issue_pending, "gate_mr combinational on passing check");
    tick(1);
    expect_true(gate_pwr == '0 && issue_pending, "Power Mgmt locked out");
    finish_request();
    tick(1);
    expect_true(gate_pwr == rbit(TR), "Power Mgmt takes the rank after completion");
    for (int o = -1; o <= 6; o++) begin race(o, 1'b0); race(o, 1'b1); end

    // 8. same race when the rank becomes idle in the cycle Power Mgmt asks
    boot(); t_mrd = 14'd4;
    rank_busy = rbit(TR);
    request(TR, 4, 4, 1); tick(5);
    expect_true(!issue_pending && gate_mr == '0, "waiting for idle without gate_mr (no deadlock)");
    expect_true(close_req == rbit(TR) && !cas_hold, "closing: close_req up, CAS still allowed");
    rank_busy = '0; pm_want = rbit(TR);
    tick(1);
    expect_true(gate_pwr == '0 && issue_pending, "idle and request in one cycle: gate_mr wins");
    finish_request();

    // 9. Power Mgmt may take a rank whose MR write is still waiting for idle (v1.9.11 A.13)
    boot();
    rank_busy = rbit(TR);
    request(TR, 4, 4, 1); tick(3);
    pm_want = rbit(TR); tick(3);
    expect_true(gate_pwr == rbit(TR) && gate_mr == '0 && close_req == '0, "taken while waiting");
    rank_busy = '0; tick(5);
    expect_true(!issue_pending && gate_mr == '0 && !cas_hold, "idle but powered down: still waiting");
    pm_want = '0;
    finish_request();

    // 10. a presented issue is not withdrawn even if gate_pwr rises (protocol violation)
    boot();
    request(TR, 'h15, 'h77, 0); wait_pending();
    pm_illegal = 1'b1; pm_want = rbit(TR); tick(8);
    expect_true(gate_pwr == rbit(TR) && issue_pending && gate_mr == rbit(TR) &&
                req_mr_addr == MR_ADDR_W'('h15) && req_mr_data == 8'h77, "issue not withdrawn");
    ack(at);
    expect_true(!issue_pending && mr_wr_busy, "still acknowledged normally");
    pm_want = '0; tick(2); pm_illegal = 1'b0;
    wait_done();

    // 11. both rank idle and DQ drain are required, for either value of require_idle
    for (int ri = 0; ri <= 1; ri++) begin
      boot();
      rank_busy = rbit(TR); dq_busy = 1;
      request(TR, 4, 5, 1'(ri)); tick(5);
      expect_true(!issue_pending && close_req == rbit(TR) && !cas_hold, "rank not idle blocks");
      dq_busy = 0; tick(5);
      expect_true(!issue_pending, "drained DQ is not enough with a bank still open");
      rank_busy = '0; dq_busy = 1; tick(5);
      expect_true(!issue_pending && cas_hold, "idle rank is not enough while DQ is busy; CAS held");
      if (N_RANKS > 1) begin rank_busy = rbit(0); tick(1); end   // another rank open: no effect
      dq_busy = 0;
      finish_request();
      rank_busy = '0;
    end

    // 12. single rank: the rank field is ignored
    if (N_RANKS == 1) begin
      pm_want = rbit(0); tick(2);
      request(1, 7, 7, 0); tick(4);
      expect_true(req_rank == '0 && !issue_pending, "rank forced to 0 and its gate_pwr honoured");
      pm_want = '0; wait_pending();
      expect_true(gate_mr == 1'b1, "gate_mr for the only rank");
      finish_request();
    end

    // 13. exact tMRD spacing in gc units: several values, gc wrap, gc steps 2 and 4
    check_tmrd(0,  1, 20'd100);
    check_tmrd(1,  1, 20'd100);
    check_tmrd(2,  1, 20'd100);
    check_tmrd(16, 1, 20'd100);
    check_tmrd(34, 1, 20'd100);
    check_tmrd(16, 1, 20'hFFFF8);
    check_tmrd(16, 2, 20'hFFFF6);
    check_tmrd(16, 4, 20'd64);
    check_tmrd(17, 4, 20'hFFFFE);
    check_tmrd(5000, 1, 20'd0);

    // 14. reset in every phase returns to a clean idle, with nothing remembered
    t_mrd = 14'd30;
    for (int phase = 0; phase < 4; phase++) begin
      boot();
      if (phase == 0) begin pm_want = rbit(TR); tick(2); end
      request(TR, 33, 99, 0);
      case (phase)
        0: tick(3);                                                          // GATE_CHECK
        1: wait_pending();                                                   // ISSUE_MRW
        2: begin wait_pending(); ack(at); tick(3); end                       // WAIT_TMRD
        3: begin wait_pending(); ack(at); while (gate_mr != '0) tick(1); end // DONE
      endcase
      #2 mreset = 1'b0;                                          // asynchronous: no clock edge needed
      #1;
      expect_true(!mr_wr_busy && !mr_wr_done && !mr_wr_ready && !issue_pending && gate_mr == '0 &&
                  req_mr_addr == '0, $sformatf("async reset in phase %0d", phase));
      n_reset_mid++;
      boot(); tick(40);
      expect_true(!mr_wr_busy && !mr_wr_done && gate_mr == '0, "nothing resumes after reset");
      request(TR, 7, 8, 0); finish_request();
    end

    // 15. random
    boot();
    for (int c = 0; c < 200000; c++) begin
      mr_wr_req = ($urandom % 4 == 0);
      scramble_fields();
      sched_ack = ($urandom % 3 == 0);
      if ($urandom % 8 == 0) pm_want = N_RANKS'($urandom & $urandom);
      if ($urandom % 4 == 0) rank_busy = N_RANKS'($urandom & $urandom);
      if ($urandom % 4 == 0) dq_busy = ($urandom % 3 == 0);
      if (!mr_wr_busy && $urandom % 16 == 0) begin t_mrd = 14'($urandom % 40); gc_step = 1 << ($urandom % 3); end
      if ($urandom % 3000 == 0) boot();
      tick(1);
    end

    $display("accepted=%0d issued=%0d completed=%0d ignored_busy=%0d ignored_not_ready=%0d",
             n_accept, n_issue, n_complete, n_ignored_busy, n_ignored_notready);
    $display("pwr_stall=%0d idle_stall=%0d held_issue_cycles=%0d race_pm_won=%0d race_mr_won=%0d b2b=%0d reset_phases=%0d checks=%0d",
             n_pwr_stall, n_idle_stall, n_held, n_pm_won, n_mr_won, n_b2b, n_reset_mid, checks);
    // a pass also needs the scenarios to have actually run
    if (checks < 200000 || n_accept < 1000 || n_complete < 1000 || n_b2b != 20 || n_reset_mid != 4 ||
        n_ignored_busy == 0 || n_ignored_notready == 0 || n_pwr_stall == 0 || n_idle_stall == 0 ||
        n_held == 0 || n_pm_won == 0 || n_mr_won == 0) begin
      errors++;
      $display("FAIL coverage too low");
    end

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #20_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_mrw_driver_tb
