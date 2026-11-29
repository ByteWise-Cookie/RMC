// rmc_csr_tb.sv
// Self-checking testbench for rmc_csr, connected to the real rmc_mc_mrw_driver.
//
// A reference model of the register block predicts pslverr and prdata for every APB transfer and
// the request outputs every cycle. A monitor checks the request contract (request and payload
// unchanged until accepted). A stub can replace the driver's ready/status to reach cases the real
// driver cannot (long not-ready windows, a non-zero error flag).
//
// pclk is also the driver's mclk. Inputs change on the falling edge; outputs are checked just
// before the next rising edge.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_csr_tb -o /tmp/csr.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/csr_config/rmc_csr.sv rtl/mc/rmc_mc_mrw_driver.sv tb/tests/module_level/csr/rmc_csr_tb.sv
//   vvp /tmp/csr.vvp

`timescale 1ns/1ps

module rmc_csr_tb #(
  parameter int SYNC_STAGES = 2
);
  import rmc_cfg_pkg::*;
  localparam int LAUNCH = SYNC_STAGES + 2;   // cycles from a write to mr_wr_req / init_kick


  // register addresses (project allocation)
  localparam int R_INIT_KICK = 'h0000, R_TRAIN_EN = 'h0004, R_SOFT_RESET = 'h0008, R_MRR_POLL = 'h0204;
  localparam int R_INIT_STATUS = 'h000C;
  localparam int R_REQ = 'h1000, R_ADDR = 'h1004, R_DATA = 'h1008, R_RANK = 'h100C, R_RIDLE = 'h1010;
  localparam int R_VERIFY = 'h1014, R_BUSY = 'h1018, R_DONE = 'h101C, R_ERROR = 'h1020;

  logic pclk = 1'b0;
  always #5 pclk = ~pclk;

  logic        presetn = 1'b0, mreset = 1'b0;
  logic        psel = 0, penable = 0, pwrite = 0;
  logic [12:0] paddr = '0;
  logic [31:0] pwdata = '0, prdata;
  logic        pready, pslverr, init_kick;

  logic              mr_wr_req, mr_wr_ready;
  logic [7:0]        mr_wr_addr;
  logic [7:0]        mr_wr_data;
  logic [RANK_W-1:0] mr_wr_rank;
  logic              mr_wr_require_idle;
  logic              mr_wr_busy, mr_wr_done, mr_wr_error;

  // stub control
  logic use_stub = 0, st_ready = 0, st_busy = 0, st_done = 0, st_error = 0;

  // driver side
  logic                                          init_done = 0, sched_ack = 0;
  logic [19:0]                                   gc = '0;
  logic [13:0]                                   t_mrd = 14'd16;
  logic [N_RANKS-1:0]                            gate_pwr = '0, gate_mr;
  logic [N_RANKS-1:0]                            rank_idle = '1;   // banks closed, DQ quiet
  logic                                          dq_drained = 1;
  logic                                          drv_ready, drv_busy, drv_done, drv_error, issue_pending;
  logic [RANK_W-1:0]                             req_rank;
  logic [7:0]                                    req_mr_addr;
  logic [7:0]                                    req_mr_data;
  always @(negedge pclk) gc <= gc + 1'b1;

  // INIT status inputs: driven directly (init_done is also the MR driver's, above)
  logic       init_busy = 0, init_error = 0;
  logic       init_err_phy_timeout = 0, init_err_phy_lost = 0, init_err_cfg = 0;
  logic [3:0] init_state = '0;
  logic [19:0] mrr_poll_interval, m_poll = '0;

  assign mr_wr_ready = use_stub ? st_ready : drv_ready;
  assign mr_wr_busy  = use_stub ? st_busy  : drv_busy;
  assign mr_wr_done  = use_stub ? st_done  : drv_done;
  assign mr_wr_error = use_stub ? st_error : drv_error;

  rmc_csr #(.SYNC_STAGES(SYNC_STAGES)) dut (.*);

  rmc_mc_mrw_driver u_drv (
    .mclk(pclk), .mreset(mreset), .init_done(init_done), .gc(gc), .t_mrd(t_mrd),
    .mr_wr_req(mr_wr_req & ~use_stub), .mr_wr_ready(drv_ready),
    .mr_wr_addr(mr_wr_addr), .mr_wr_data(mr_wr_data), .mr_wr_rank(mr_wr_rank),
    .mr_wr_require_idle(mr_wr_require_idle),
    .mr_wr_busy(drv_busy), .mr_wr_done(drv_done), .mr_wr_error(drv_error),
    .gate_pwr(gate_pwr), .rank_idle(rank_idle), .dq_drained(dq_drained), .gate_mr(gate_mr),
    .close_req(), .cas_hold(),
    .t_mrr(14'd4), .t_mrr_timeout(20'd100), .mrr_req(1'b0), .mrr_ready(), .mrr_req_addr(8'h0),
    .mrr_req_rank(1'b0), .mrr_busy(), .mr_fatal(), .rd_start(), .rd_done(1'b0), .rd_abort(),
    .req_is_read(),
    .issue_pending(issue_pending), .req_rank(req_rank), .req_mr_addr(req_mr_addr),
    .req_mr_data(req_mr_data), .sched_ack(sched_ack)
  );

  // ------------------------------------------------------------------ reference model
  logic [7:0]        m_saddr = '0, m_paddr_q = '0;
  logic [7:0]        m_sdata = '0, m_pdata_q = '0;
  logic [RANK_W-1:0] m_srank = '0, m_prank_q = '0;
  logic              m_sridle = 1, m_sverify = 0, m_pridle_q = 0;
  logic              m_pending = 0, m_txn = 0;
  int                m_age = 0;                          // edges since the request was taken
  logic [LAUNCH-1:0] m_kicks = '0;                       // kick delay line
  logic [SYNC_STAGES-1:0] m_cap = '0, m_alive = '1;      // the two presetn synchroniser stages
  // staging values sampled just before each edge
  logic [7:0]        m_saddr_pre = '0;
  logic [7:0]        m_sdata_pre = '0;
  logic [RANK_W-1:0] m_srank_pre = '0;
  logic              m_sridle_pre = 1;
  function automatic logic m_req(); return m_pending && m_age >= LAUNCH; endfunction

  int errors = 0, checks = 0, n_xfer = 0, n_taken = 0, n_accept = 0, n_dropped = 0;
  int n_err_resp = 0, n_ignored_busy = 0, n_verify_rej = 0, n_kick = 0, n_held = 0, n_done_seen = 0;

  function automatic logic m_reserved(input int a);
    return a == R_TRAIN_EN || a == R_SOFT_RESET;
  endfunction
  function automatic logic m_mapped(input int a);
    return a == R_INIT_KICK || a == R_REQ || a == R_ADDR || a == R_DATA || a == R_RANK ||
           a == R_RIDLE || a == R_VERIFY || a == R_BUSY || a == R_DONE || a == R_ERROR ||
           a == R_INIT_STATUS || a == R_MRR_POLL;
  endfunction
  function automatic logic m_busy();  return m_pending || mr_wr_busy; endfunction
  function automatic logic m_acc_err();
    int a;
    a = int'(paddr);
    return (a % 4 != 0) || !m_mapped(a) || (pwrite && (a == R_BUSY || a == R_DONE || a == R_ERROR || a == R_INIT_STATUS));
  endfunction
  function automatic logic m_err();
    return m_acc_err() || (pwrite && int'(paddr) == R_REQ && pwdata[0] && m_sverify);
  endfunction
  function automatic logic [31:0] m_rdata();
    if (m_acc_err()) return 32'h0;
    case (int'(paddr))
      R_INIT_STATUS: return {20'b0, init_state, 2'b0, init_err_cfg, init_err_phy_lost,
                             init_err_phy_timeout, init_error, init_done, init_busy};
      R_MRR_POLL: return 32'(m_poll);
      R_ADDR:   return 32'(m_saddr);
      R_DATA:   return 32'(m_sdata);
      R_RANK:   return 32'(m_srank);
      R_RIDLE:  return 32'(m_sridle);
      R_VERIFY: return 32'(m_sverify);
      R_BUSY:   return 32'(m_busy());
      R_DONE:   return 32'(m_txn && !m_pending && mr_wr_done);
      R_ERROR:  return 32'(m_txn && !m_pending && mr_wr_error);
      default:  return 32'h0;
    endcase
  endfunction

  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL %s t=%0t paddr=%h", what, $time, paddr);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  task automatic model_regs_reset();
    m_saddr = '0; m_sdata = '0; m_srank = '0; m_sridle = 1; m_sverify = 0;
  endtask

  // MRR_POLL_INTERVAL: live register, cleared by mreset only
  always @(negedge mreset) m_poll = '0;
  always @(posedge pclk)
    if (mreset && psel && penable && pwrite && !m_err() && int'(paddr) == R_MRR_POLL) m_poll = pwdata[19:0];
  always @(negedge pclk) begin
    #4;
    if (mrr_poll_interval !== m_poll) fail("mrr_poll_interval output");
  end

  // mreset clears the request side at once
  always @(negedge mreset) begin
    if (m_pending) n_dropped++;
    m_pending = 0; m_txn = 0; m_age = 0; m_kicks = '0; m_alive = '1;
    m_paddr_q = '0; m_pdata_q = '0; m_prank_q = '0; m_pridle_q = 0;
  end
  // presetn clears the first synchroniser stage and, through it, the staging registers
  always @(negedge presetn) begin m_cap = '0; model_regs_reset(); end

  always @(posedge pclk) begin
    logic wr, take, kick, acc, busy_now, alive_pre, cap_pre;
    m_saddr_pre = m_saddr; m_sdata_pre = m_sdata; m_srank_pre = m_srank; m_sridle_pre = m_sridle;
    wr        = psel && penable && pwrite && !m_err();
    busy_now  = m_busy();
    alive_pre = m_alive[SYNC_STAGES-1];
    cap_pre   = m_cap[SYNC_STAGES-1];
    take      = wr && int'(paddr) == R_REQ && pwdata[0] && !busy_now;
    kick      = wr && int'(paddr) == R_INIT_KICK && pwdata[0];
    acc       = m_req() && mr_wr_ready;

    if (psel && penable) begin
      if (m_err()) n_err_resp++;
      if (pwrite && int'(paddr) == R_REQ && pwdata[0]) begin
        if (m_sverify)     n_verify_rej++;
        else if (busy_now) n_ignored_busy++;
      end
    end

    // staging registers (reset-synchronised domain)
    if (!cap_pre) model_regs_reset();
    else if (wr) begin
      case (int'(paddr))
        R_ADDR:   m_saddr   = pwdata[7:0];
        R_DATA:   m_sdata   = pwdata[7:0];
        R_RANK:   m_srank   = pwdata[RANK_W-1:0];
        R_RIDLE:  m_sridle  = pwdata[0];
        R_VERIFY: m_sverify = pwdata[0];
        default:  ;
      endcase
    end

    // request side
    if (mreset) begin
      if (!alive_pre) begin
        if (m_pending) begin
          if (acc) n_accept++; else n_dropped++;      // the driver may take it on the dropping edge
        end
        m_pending = 0; m_txn = 0; m_age = 0; m_kicks = '0;
      end else begin
        if (m_kicks[LAUNCH-2]) n_kick++;
        m_kicks = {m_kicks[LAUNCH-2:0], kick};
        if (take) begin
          m_pending = 1; m_age = 0; m_txn = 1; n_taken++;
          m_paddr_q = m_saddr_pre; m_pdata_q = m_sdata_pre;
          m_prank_q = m_srank_pre; m_pridle_q = m_sridle_pre;
        end else begin
          if (m_pending && m_age < LAUNCH) m_age++;
          if (acc) begin m_pending = 0; n_accept++; end
        end
      end
      m_alive = {m_alive[SYNC_STAGES-2:0], cap_pre};
    end
    if (presetn) m_cap = {m_cap[SYNC_STAGES-2:0], 1'b1};
  end

  // outputs against the model, 1 ns before each rising edge
  always @(negedge pclk) begin
    #4;
    checks++;
    if (pready !== 1'b1) fail("pready");
    if (mr_wr_req !== m_req()) fail("mr_wr_req");
    if (init_kick !== m_kicks[LAUNCH-1]) fail("init_kick");
    if ({mr_wr_addr, mr_wr_data, mr_wr_rank, mr_wr_require_idle} !==
        {m_paddr_q, m_pdata_q, m_prank_q, m_pridle_q}) fail("request payload");
    if (!(psel && penable) && pslverr !== 1'b0) fail("pslverr outside access phase");
    if (psel && penable) begin
      if (pslverr !== m_err()) fail("pslverr");
      if (!pwrite && prdata !== m_rdata()) fail("prdata");
    end
  end

  // request contract. An unaccepted request keeps its payload; it may only disappear through
  // mreset, or through an APB reset within a bounded number of edges. The payload registers never
  // change while mr_wr_req is high, APB reset or not.
  logic hold = 0;
  logic [16+RANK_W:0] hold_payload;
  int   since_presetn = 1000;          // edges since presetn was last low
  int   low_edges = 0;                 // consecutive edges with presetn low
  always @(negedge mreset)  hold = 0;
  always @(negedge presetn) since_presetn = 0;
  always @(posedge pclk) begin
    if (!mreset) hold = 0;
    else begin
      if (hold) begin
        n_held++;
        if ({mr_wr_addr, mr_wr_data, mr_wr_rank, mr_wr_require_idle} !== hold_payload)
          fail("payload changed while requested");
        if (mr_wr_req !== 1'b1 && since_presetn > 2*SYNC_STAGES + 1)
          fail("request withdrawn without a reset");
      end
      hold         = mr_wr_req && !mr_wr_ready;
      hold_payload = {mr_wr_addr, mr_wr_data, mr_wr_rank, mr_wr_require_idle};
    end
    since_presetn = presetn ? since_presetn + 1 : 0;
    low_edges     = presetn ? 0 : low_edges + 1;
  end
  // request-valid and the kick must not remain asserted during an APB reset
  always @(negedge pclk) begin
    #4;
    if (!presetn && low_edges > SYNC_STAGES && (mr_wr_req !== 1'b0 || init_kick !== 1'b0))
      fail("request or kick still asserted during APB reset");
  end

  // ------------------------------------------------------------------ APB master
  task automatic tick(input int n = 1); repeat (n) @(negedge pclk); endtask

  // one transfer: setup then access. keep_sel leaves psel high for a back-to-back transfer.
  task automatic xfer(input logic write, input int addr, input logic [31:0] data,
                      output logic [31:0] rd, output logic err, input logic keep_sel = 1'b0);
    psel = 1'b1; penable = 1'b0; pwrite = write; paddr = 13'(addr); pwdata = data;
    tick(1);
    penable = 1'b1;
    #4; rd = prdata; err = pslverr;
    tick(1);
    penable = 1'b0;
    if (!keep_sel) psel = 1'b0;
    n_xfer++;
  endtask

  task automatic wr(input int addr, input logic [31:0] data, input logic exp_err = 1'b0);
    logic [31:0] rd; logic err;
    xfer(1'b1, addr, data, rd, err);
    expect_true(err === exp_err, $sformatf("write %h: pslverr %b expected %b", addr, err, exp_err));
  endtask

  task automatic rdx(input int addr, input logic [31:0] exp, input logic exp_err = 1'b0);
    logic [31:0] rd; logic err;
    xfer(1'b0, addr, 32'h0, rd, err);
    expect_true(err === exp_err, $sformatf("read %h: pslverr %b expected %b", addr, err, exp_err));
    expect_true(rd === exp, $sformatf("read %h: got %h expected %h", addr, rd, exp));
  endtask

  task automatic wait_req();
    int g = 0;
    while (!mr_wr_req && g < 3*LAUNCH) begin tick(1); g++; end
    expect_true(mr_wr_req, "mr_wr_req never rose");
  endtask

  task automatic reset_all();
    psel = 0; penable = 0; use_stub = 0; st_ready = 0; st_busy = 0; st_done = 0; st_error = 0;
    init_done = 0; sched_ack = 0;
    presetn = 0; mreset = 0; tick(3);
    presetn = 1; mreset = 1; tick(2*SYNC_STAGES + 1);
  endtask

  task automatic boot();
    reset_all();
    init_done = 1; tick(2);
  endtask

  task automatic setup_mr(input int addr, input int data, input int rank, input logic ridle);
    wr(R_ADDR, 32'(addr)); wr(R_DATA, 32'(data)); wr(R_RANK, 32'(rank)); wr(R_RIDLE, 32'(ridle));
  endtask

  // acknowledge the driver's issue and wait for completion
  task automatic complete();
    int g = 0;
    while (!issue_pending && g < 200) begin tick(1); g++; end
    expect_true(issue_pending, "driver never presented the issue");
    sched_ack = 1; tick(1); sched_ack = 0;
    g = 0;
    while (!drv_done && g < 200) begin tick(1); g++; end
    expect_true(drv_done, "driver never completed");
    n_done_seen++;
  endtask

  task automatic expect_status(input logic busy, input logic done, input logic err);
    rdx(R_BUSY, 32'(busy)); rdx(R_DONE, 32'(done)); rdx(R_ERROR, 32'(err));
  endtask

  // ------------------------------------------------------------------ tests
  logic [31:0] rd;
  logic        err;
  int          base, a;
  int          n_edge_accepted = 0, n_edge_cancelled = 0;
  int          pool[18] = '{R_INIT_STATUS, R_INIT_KICK, R_TRAIN_EN, R_SOFT_RESET, R_MRR_POLL, R_REQ, R_REQ, R_ADDR,
                            R_DATA, R_RANK, R_RIDLE, R_VERIFY, R_BUSY, R_DONE, R_ERROR,
                            'h0200, 'h1024, 'h1006};

  initial begin
    // 1. reset values
    reset_all();
    rdx(R_INIT_KICK, 0); rdx(R_REQ, 0); rdx(R_ADDR, 0); rdx(R_DATA, 0); rdx(R_RANK, 0);
    rdx(R_RIDLE, 1); rdx(R_VERIFY, 0);
    expect_status(0, 0, 0);

    // 2. read/write, field widths, upper bits ignored
    wr(R_ADDR, 32'hFFFF_FFFF);  rdx(R_ADDR, 32'hFF);
    wr(R_DATA, 32'hABCD_12A5);  rdx(R_DATA, 32'hA5);
    wr(R_RANK, 32'hFFFF_FFFF);  rdx(R_RANK, 32'((1 << RANK_W) - 1));
    wr(R_RIDLE, 32'hFFFF_FFFE); rdx(R_RIDLE, 0);
    wr(R_VERIFY, 32'h3);        rdx(R_VERIFY, 1);
    wr(R_VERIFY, 32'h2);        rdx(R_VERIFY, 0);

    // 3. a setup phase alone must not write
    psel = 1; penable = 0; pwrite = 1; paddr = 13'(R_ADDR); pwdata = 32'h15; tick(3);
    expect_true(pslverr === 1'b0, "pslverr in setup");
    psel = 0; tick(1);
    rdx(R_ADDR, 32'hFF);

    // 4. back-to-back transfers with psel held
    xfer(1, R_ADDR, 32'h11, rd, err, 1);
    xfer(1, R_DATA, 32'h22, rd, err, 1);
    xfer(0, R_ADDR, 0,      rd, err, 1); expect_true(rd == 32'h11 && !err, "b2b read ADDR");
    xfer(0, R_DATA, 0,      rd, err, 1); expect_true(rd == 32'h22 && !err, "b2b read DATA");
    xfer(1, R_ADDR, 32'h33, rd, err, 1);
    xfer(0, R_ADDR, 0,      rd, err, 0); expect_true(rd == 32'h33 && !err, "b2b write-read");

    // 5. errors: reserved, unmapped, unaligned, read-only
    rdx(R_TRAIN_EN, 0, 1); rdx(R_SOFT_RESET, 0, 1);
    wr(R_TRAIN_EN, 1, 1);  wr(R_SOFT_RESET, 1, 1);
    // MRR_POLL_INTERVAL: 20 bits, RW, kept through an APB reset, cleared by mreset
    rdx(R_MRR_POLL, 0); wr(R_MRR_POLL, 32'hFFF_FFFF); rdx(R_MRR_POLL, 32'hF_FFFF);
    wr(R_MRR_POLL + 2, 32'h1, 1); rdx(R_MRR_POLL, 32'hF_FFFF);
    psel = 0; presetn = 0; tick(3); presetn = 1; tick(8);
    rdx(R_MRR_POLL, 32'hF_FFFF);
    mreset = 0; tick(2); mreset = 1; tick(8);
    rdx(R_MRR_POLL, 0);
    wr(R_ADDR, 32'h33);
    rdx('h0010, 0, 1); rdx('h0200, 0, 1); rdx('h0100, 0, 1); rdx('h1024, 0, 1); rdx('h1FFC, 0, 1);
    wr('h0200, 1, 1);  wr('h1FFC, 1, 1);
    rdx(R_ADDR + 1, 0, 1); rdx(R_ADDR + 2, 0, 1); rdx(R_ADDR + 3, 0, 1);
    wr(R_ADDR + 2, 32'h0, 1); wr(R_REQ + 1, 1, 1);
    rdx(R_ADDR, 32'h33);                                     // erroring writes changed nothing
    wr(R_BUSY, 1, 1); wr(R_DONE, 1, 1); wr(R_ERROR, 1, 1);
    expect_status(0, 0, 0);
    expect_true(!mr_wr_req, "no request from erroring writes");

    // INIT_STATUS: every bit in its place, live, read only
    for (int i = 0; i < 6; i++) begin
      {init_err_cfg, init_err_phy_lost, init_err_phy_timeout, init_error, init_done, init_busy} = 6'(1 << i);
      init_state = 4'(i + 9);
      rdx(R_INIT_STATUS, (32'(i + 9) << 8) | (32'h1 << i));
    end
    wr(R_INIT_STATUS, 32'hFFF, 1);
    {init_err_cfg, init_err_phy_lost, init_err_phy_timeout, init_error, init_done, init_busy} = '0;
    init_state = '0;
    rdx(R_INIT_STATUS, 0);
    rdx(R_INIT_STATUS + 2, 0, 1);

    // 6. INIT_KICK: one cycle per write of 1, after the launch delay
    base = n_kick;
    wr(R_INIT_KICK, 1);
    for (int k = 0; k <= LAUNCH + 1; k++) begin
      expect_true(init_kick === (k == LAUNCH - 1), "init_kick: one pulse after the launch delay");
      tick(1);
    end
    wr(R_INIT_KICK, 0); tick(LAUNCH + 2);
    wr(R_INIT_KICK, 1); wr(R_INIT_KICK, 1); tick(LAUNCH + 2);
    expect_true(n_kick == base + 3, "one pulse per successful write of 1");
    rdx(R_INIT_KICK, 0);

    // 7. request with the driver ready; BUSY, DONE
    boot();
    setup_mr(6'h2A, 8'hC3, 1, 0);
    wr(R_REQ, 0);
    expect_status(0, 0, 0);                                  // write of 0 does nothing
    base = n_accept;
    wr(R_REQ, 1);
    for (int k = 0; k < LAUNCH; k++) begin
      expect_true(!mr_wr_req, "request visible before the launch delay");
      tick(1);
    end
    expect_true(mr_wr_req, "request raised after the launch delay");
    tick(1);
    expect_true(!mr_wr_req && drv_busy && n_accept == base + 1, "accepted at once");
    // with one rank the driver ignores the rank field
    expect_true(req_mr_addr == 6'h2A && req_mr_data == 8'hC3 && req_rank == RANK_W'(N_RANKS > 1), "driver payload");
    expect_status(1, 0, 0);
    complete();
    expect_status(0, 1, 0);
    tick(10);
    rdx(R_DONE, 1);                                          // sticky; reads do not clear it
    expect_true(n_accept == base + 1, "exactly one acceptance");

    // 8. a new request hides the old DONE at once; a write while busy is ignored with OKAY
    setup_mr(6'h05, 8'h5A, 0, 0);
    wr(R_REQ, 1);
    expect_status(1, 0, 0);
    tick(LAUNCH);
    setup_mr(6'h3E, 8'hEE, 1, 1);                            // staging writable while busy
    base = n_accept;
    wr(R_REQ, 1);                                            // ignored, no error
    expect_true(req_mr_addr == 6'h05 && req_mr_data == 8'h5A, "active payload not overwritten");
    complete();
    tick(20);
    expect_true(n_accept == base && !drv_busy, "ignored write is not queued");
    rdx(R_ADDR, 32'h3E);

    // 9. request held before init_done, payload stable while staging changes
    reset_all();
    setup_mr(6'h19, 8'h77, 1, 0);
    base = n_accept;
    wr(R_REQ, 1);
    expect_status(1, 0, 0);
    setup_mr(6'h00, 8'h00, 0, 1);
    wr(R_REQ, 1);                                            // already outstanding: ignored
    tick(50);
    expect_true(mr_wr_req && !mr_wr_ready && n_accept == base, "held before init_done");
    expect_true(mr_wr_addr == 6'h19 && mr_wr_data == 8'h77 && mr_wr_rank == RANK_W'(1) &&
                !mr_wr_require_idle, "payload stable");
    expect_status(1, 0, 0);
    init_done = 1;
    complete();
    expect_true(n_accept == base + 1 && req_mr_addr == 6'h19 && req_mr_data == 8'h77, "delivered once");
    tick(20);
    expect_true(n_accept == base + 1 && !mr_wr_req, "not repeated");
    expect_status(0, 1, 0);

    // 10. request written right after completion, while the driver is not yet ready again
    boot();
    setup_mr(1, 1, 0, 0);
    wr(R_REQ, 1); complete();
    base = n_accept;
    wr(R_DATA, 2);
    wr(R_REQ, 1); complete();
    expect_true(n_accept == base + 1 && req_mr_data == 8'd2, "back-to-back request");

    // 11. VERIFY=1 is refused: error, nothing issued, previous status untouched
    wr(R_VERIFY, 1);
    base = n_taken;
    wr(R_REQ, 1, 1);
    tick(10);
    expect_true(!mr_wr_req && !drv_busy && n_taken == base, "verify request issued nothing");
    expect_status(0, 1, 0);
    wr(R_REQ, 0);                                            // not a request: no error
    wr(R_VERIFY, 0);
    wr(R_REQ, 1); complete();

    // 12. mreset during a pending request: dropped at once, never replayed
    reset_all();
    setup_mr(6'h12, 8'h34, 1, 0);
    wr(R_REQ, 1); wait_req();
    base = n_accept;
    #2 mreset = 0;                                           // no clock edge needed
    #1 expect_true(!mr_wr_req, "pending dropped asynchronously");
    tick(5);
    expect_status(0, 0, 0);
    wr(R_REQ, 1);                                            // while in reset: OKAY, discarded
    tick(LAUNCH + 2);
    expect_true(!mr_wr_req, "no request taken during mreset");
    mreset = 1; init_done = 1;
    tick(60);
    expect_true(!mr_wr_req && !drv_busy && n_accept == base, "stale request replayed");
    expect_status(0, 0, 0);
    rdx(R_ADDR, 32'h12); rdx(R_RIDLE, 0);                    // staging survives mreset
    wr(R_REQ, 1); complete();                                // a fresh request works
    expect_status(0, 1, 0);

    // 13. a very short mreset pulse still drops the request
    reset_all();
    wr(R_REQ, 1); tick(2);
    @(negedge pclk); #1 mreset = 0; #1 mreset = 1;
    #1 expect_true(!mr_wr_req, "short mreset pulse");
    init_done = 1; tick(20);
    expect_true(!drv_busy, "nothing issued after short pulse");

    // 14. mreset after acceptance: driver and status return to idle, DONE stays 0
    boot();
    wr(R_REQ, 1); tick(LAUNCH + 2);
    expect_true(drv_busy, "driver active");
    mreset = 0; tick(2); mreset = 1; tick(10);
    expect_status(0, 0, 0);
    // ... and after completion, mreset clears DONE
    init_done = 1; tick(3);
    wr(R_REQ, 1); complete();
    rdx(R_DONE, 1);
    mreset = 0; tick(2); mreset = 1;
    expect_status(0, 0, 0);

    // 15. presetn while the driver is active: BUSY follows the driver, DONE stays 0 for that one
    boot();
    setup_mr(7, 7, 0, 0);
    wr(R_REQ, 1); tick(LAUNCH + 2);
    expect_true(drv_busy, "driver active before APB reset");
    presetn = 0; tick(2); presetn = 1; tick(2*SYNC_STAGES);
    rdx(R_ADDR, 0); rdx(R_RIDLE, 1);
    rdx(R_BUSY, 1); rdx(R_DONE, 0);
    base = n_taken;
    wr(R_REQ, 1);
    expect_true(n_taken == base, "ignored while the old write is still active");
    complete();
    expect_status(0, 0, 0);
    // presetn while pending drops it
    reset_all();
    wr(R_REQ, 1); wait_req();
    presetn = 0; tick(SYNC_STAGES + 1);
    expect_true(!mr_wr_req, "presetn dropped pending");
    tick(10); presetn = 1;
    init_done = 1; tick(20);
    expect_true(!mr_wr_req && !drv_busy, "not replayed after APB reset");

    // 16. APB reset swept from just after the REQ write to well past the driver's acceptance
    //     edge, 1 ns steps. Whatever the driver takes must be exactly what software asked for.
    for (int d = 1; d <= 10*LAUNCH + 30; d++) begin
      if (d % 10 == 5) continue;                       // never exactly on a clock edge
      boot();
      setup_mr(6'h2D, 8'hB7, 1, 0);
      wr(R_REQ, 1);
      #(d) presetn = 0;
      tick(SYNC_STAGES + 3);
      expect_true(!mr_wr_req, "request still up during APB reset");
      if (drv_busy || drv_done) begin
        n_edge_accepted++;
        expect_true(req_mr_addr == 6'h2D && req_mr_data == 8'hB7 && req_rank == RANK_W'(N_RANKS > 1),
                    $sformatf("torn payload accepted, delay %0d", d));
      end else begin
        n_edge_cancelled++;
      end
      presetn = 1; tick(20);
      expect_true(!mr_wr_req, "request replayed after APB reset");
    end
    expect_true(n_edge_accepted > 0 && n_edge_cancelled > 0, "sweep must see both outcomes");

    // 17. APB reset during the REQ write itself with the bus still driving the transfer (worst
    //     case: staging registers clear underneath the capture). Nothing may reach the driver.
    for (int off = 0; off <= 4; off++) begin
      boot();
      setup_mr(6'h2D, 8'hB7, 1, 0);
      base = n_accept;
      psel = 1; penable = 0; pwrite = 1; paddr = 13'(R_REQ); pwdata = 1;
      tick(1); penable = 1;
      #(off) presetn = 0;                              // 5..1 ns before the access edge
      tick(1); psel = 0; penable = 0;
      tick(20);
      expect_true(n_accept == base && !drv_busy && !mr_wr_req,
                  $sformatf("request from a reset write reached the driver, offset %0d", off));
      presetn = 1; tick(20);
      expect_true(n_accept == base && !drv_busy, "and was not replayed");
    end

    // 18. the same for INIT_KICK: a kick written as APB reset lands is not delivered
    boot();
    base = n_kick;
    psel = 1; penable = 0; pwrite = 1; paddr = 13'(R_INIT_KICK); pwdata = 1;
    tick(1); penable = 1;
    #2 presetn = 0;
    tick(1); psel = 0; penable = 0;
    tick(20); presetn = 1; tick(10);
    expect_true(n_kick == base, "kick from a reset write was delivered");

    // 19. a presetn pulse far shorter than a clock still cancels, and clears staging
    reset_all();                                           // init_done low: driver not ready
    setup_mr(6'h11, 8'h22, 0, 0);
    wr(R_REQ, 1); wait_req();
    @(negedge pclk); #1 presetn = 0; #1 presetn = 1;
    tick(SYNC_STAGES + 3);
    expect_true(!mr_wr_req, "short presetn pulse dropped the request");
    tick(8); rdx(R_ADDR, 0);
    init_done = 1; tick(20);
    expect_true(!drv_busy, "short presetn pulse: nothing issued");

    // 20. independent resets, nested both ways
    reset_all();
    wr(R_ADDR, 6'h0F);
    presetn = 0; tick(3); mreset = 0; tick(3); mreset = 1; tick(3);
    expect_true(!mr_wr_req && !init_kick, "mreset inside APB reset");
    presetn = 1; tick(2*SYNC_STAGES + 1); rdx(R_ADDR, 0);
    mreset = 0; tick(3); presetn = 0; tick(3); presetn = 1; tick(3); mreset = 1; tick(2*SYNC_STAGES + 1);
    init_done = 1; tick(3);
    wr(R_REQ, 1); complete(); expect_status(0, 1, 0);      // fully functional afterwards

    // 21. just after APB release a request is discarded (OKAY), not queued
    boot();
    presetn = 0; tick(5); presetn = 1;
    base = n_taken;
    wr(R_REQ, 1);
    tick(20);
    expect_true(n_taken == base && !mr_wr_req && !drv_busy, "request inside release window");
    wr(R_REQ, 1); complete();

    // 22. stub driver: arbitrary ready timing and the ERROR path
    reset_all();
    use_stub = 1;
    setup_mr(9, 8'h99, 1, 1);
    wr(R_REQ, 1); tick(30);
    expect_true(mr_wr_req, "held by stub");
    st_done = 1; st_error = 1;                               // stale driver flags while pending
    expect_status(1, 0, 0);
    st_ready = 1; tick(1); st_ready = 0;
    expect_true(!mr_wr_req, "single handshake");
    st_busy = 1; st_done = 0; st_error = 0;
    expect_status(1, 0, 0);
    st_busy = 0; st_done = 1; st_error = 1;
    expect_status(0, 1, 1);
    wr(R_REQ, 1);                                            // next request clears both
    expect_status(1, 0, 0);

    // 23. random: transfers, driver progress, both resets
    boot();
    for (int i = 0; i < 40000; i++) begin
      if ($urandom % 3 == 0) sched_ack = 1'($urandom);
      if ($urandom % 64 == 0) t_mrd = 14'($urandom % 12);
      a = pool[$urandom % 18];
      if ($urandom % 5 == 0) begin
        {init_busy, init_error, init_err_phy_timeout, init_err_phy_lost, init_err_cfg} = 5'($urandom);
        init_state = 4'($urandom);
      end
      if ($urandom % 20 == 0) a = $urandom % 8192;
      xfer(($urandom % 2) == 0 || a == R_REQ,
           a,
           (a == R_VERIFY) ? 32'(($urandom % 4) == 0) : (a == R_REQ) ? 32'(($urandom % 8) != 0) : $urandom,
           rd, err, 1'($urandom));
      if ($urandom % 4 == 0) begin psel = 0; tick($urandom % 4 + 1); end
      // frequent MC resets with a slow init_done, so requests are often caught still pending
      if ($urandom % 150 == 0) begin psel = 0; mreset = 0; init_done = 0; tick($urandom % 3 + 1); mreset = 1; end
      if (!init_done && $urandom % 40 == 0) init_done = 1;
      // APB reset at an arbitrary time with the bus idle (the master is reset with it)
      if ($urandom % 400 == 0) begin
        psel = 0; #($urandom % 4) presetn = 0; tick($urandom % 4 + 1); #($urandom % 4) presetn = 1; @(negedge pclk);
      end
    end

    // every taken request was accepted once, dropped by a reset, or is still pending
    expect_true(n_taken == n_accept + n_dropped + (m_pending ? 1 : 0), "request accounting");

    $display("transfers=%0d taken=%0d accepted=%0d dropped=%0d ignored_busy=%0d verify_rejected=%0d",
             n_xfer, n_taken, n_accept, n_dropped, n_ignored_busy, n_verify_rej);
    $display("error_responses=%0d kicks=%0d held_cycles=%0d checks=%0d", n_err_resp, n_kick, n_held, checks);
    $display("SYNC_STAGES=%0d apb_reset_sweep: accepted_intact=%0d cancelled=%0d",
             dut.SYNC_STAGES, n_edge_accepted, n_edge_cancelled);
    // a pass also needs the scenarios to have actually run
    if (n_xfer < 40000 || n_accept < 500 || n_dropped < 10 || n_ignored_busy < 100 || n_verify_rej < 50 ||
        n_err_resp < 1000 || n_kick < 100 || n_held < 100 || checks < 80000) begin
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

endmodule : rmc_csr_tb
