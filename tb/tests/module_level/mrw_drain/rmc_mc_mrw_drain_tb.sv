// rmc_mc_mrw_drain_tb.sv
// Mode-register-write drain, through the whole of rmc_mc_top: packet TCAMs, every bank of both
// ranks, the MR write driver and the DQ drain tracker.
//
// The testbench stands in for the blocks that do not exist yet: the command arbiter (it forces the
// tied-off arb_grant_cas / arb_grant_maint hooks, only when the bank says it is ready) and the
// refresh engine (ref_req / ref_done). ACT, PRE and the MR commands are issued by the core itself.
//
// It keeps its own model of every bank's page and of how long the DQ bus is busy, and checks:
//   - an MR write passes its gate and is issued only with every bank of the rank closed and no
//     data of any rank still on the DQ bus (queues being empty is not enough)
//   - no ACT on that rank while it is being closed, during issue and during tMRD
//   - no CAS anywhere from the moment the rank is idle until the MR write is issued
//   - refresh never starts on a rank that an MR write owns, and an MR write waits for refresh
//   - every MR write completes despite continuous traffic; every packet is issued once, to its row
//
// Packets use distinct addresses, so the TCAM's same-line ordering is not exercised here.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_mrw_drain_tb -o /tmp/drain.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/mc/rmc_cmd_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv rtl/mc/rmc_mc_bank_sb.sv \
//     rtl/mc/rmc_bank.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv rtl/mc/rmc_mc_rank_timing.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_mc_top.sv \
//     tb/tests/module_level/mrw_drain/rmc_mc_mrw_drain_tb.sv
//   vvp /tmp/drain.vvp

`timescale 1ns/1ps

module rmc_mc_mrw_drain_tb;
  import rmc_cfg_pkg::*;

  localparam int NR = N_RANKS, NB = N_BANK;
  localparam int PKT_W = 5 + 6 + DADDR_W;
  localparam int LIMIT = 4000;                 // cycles an MR write may take under traffic
  localparam int S_IDLE = 0, S_MAINT = 4;      // rmc_bank state encoding
  localparam int M_GATE = 2, M_ISSUE = 3, M_TMRD = 4;   // MR driver state encoding

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic [NR-1:0]            rd_pkt_valid = '0, wr_pkt_valid = '0, rd_tcam_ready, wr_tcam_ready;
  logic [NR-1:0][PKT_W-1:0] rd_pkt = '0, wr_pkt = '0;
  logic [NR-1:0]            out_valid, out_is_read;
  logic [NR-1:0][PKT_W-1:0] out_packet;
  logic [NR-1:0][NB-1:0]    out_bank_vector;
  logic [10:0]              t_rd_dq = 11'd12, t_wr_dq = 11'd20;
  logic [NR-1:0][NB-1:0]    ref_req = '0, ref_done = '0;
  logic                     init_done = 0;
  logic [13:0]              t_mrd = 14'd8;
  logic                     mr_wr_req = 0, mr_wr_ready, mr_wr_require_idle = 0;
  logic [7:0]               mr_wr_addr = '0, mr_issue_addr;
  logic [7:0]               mr_wr_data = '0, mr_issue_data;
  logic [RANK_W-1:0]        mr_wr_rank = '0, mr_issue_rank;
  logic                     mr_wr_busy, mr_wr_done, mr_wr_error, mr_issue_pending;
  logic [NR-1:0]            gate_pwr = '0, gate_mr, rank_idle;
  logic                     dq_drained;

  // MRR side held idle: covered by tb/tests/module_level/mrr
  logic                     mr_issue_is_read, mrr_req = 0, mrr_ready, mrr_busy, mrr_data_valid;
  logic [7:0]               mrr_req_addr = '0, mrr_data;
  logic [RANK_W-1:0]        mrr_req_rank = '0, mrr_rank;
  logic                     mrr_error, mr_fatal, rd_unexpected, dfi_init_start = 0, cfg_ui_hi_first = 0;
  logic [13:0]              t_mrr = 14'd8;
  logic [19:0]              t_mrr_timeout = 20'd1000;
  logic [7:0]               t_rddata_en = 8'd4, t_rddata_cs = 8'd0, t_rddata_cs_len = 8'd0;
  logic [4:0]               cfg_mrr_lane = '0;
  logic [3:0]               dfi_rddata_en;
  logic [3:0][NR-1:0]       dfi_rddata_cs;
  logic [3:0][63:0]         dfi_rddata = '0;
  logic [3:0][3:0]          dfi_rddata_valid = '0;

  // MR polling off here: covered by tb/tests/module_level/mr_poll
  logic [19:0]                poll_interval = '0;
  logic [7:0]                 cfg_poll_mr_addr = 8'd4;
  logic [NR-1:0]              cfg_poll_rank_en = '0;
  logic [7:0]                 cfg_poll_dev_en = '0;
  logic [7:0][4:0]            cfg_poll_lane = '0;
  logic                       poll_busy, poll_halted, poll_update;
  logic [NR-1:0][7:0][7:0]    poll_data;
  logic [NR-1:0][7:0]         poll_valid, poll_err, poll_mr_addr;
  logic [RANK_W-1:0]          poll_update_rank;

  // command issue: ACT enabled, with CAS (and refresh) stand-ins forced where noted
  logic                     cfg_act_enable = 1;
  logic [10:0]              t_rcd = 3, t_rp = 3, t_ras = 6, t_rtp = 2, t_wr = 8;
  logic [7:0]               t_rrd_s = 2, t_rrd_l = 3, t_faw = 10, t_ccd_s = 2, t_ccd_l = 3, t_ccd_l_wr = 8,
                            t_rtw = 4, t_wtr_s = 9, t_wtr_l = 12, t_cs_rr = 3, t_cs_ww = 3,
                            t_cs_rw = 4, t_cs_wr = 4;
  logic [3:0][NR-1:0]       dfi_cs;
  logic [3:0][13:0]         dfi_address;

  rmc_mc_top dut (.*);
  wire mr_sched_ack = dut.mr_on_pins;           // observed: generated inside the core

  logic rq [NR][NB], rd_ [NR][NB];             // refresh request / done, drive ref_req / ref_done
  logic mr_wr_ready_q = 0;
  always @(posedge mclk) mr_wr_ready_q <= mr_wr_ready;
  task automatic clear_req();  for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) rq[r][b]  = 0; endtask
  task automatic clear_done(); for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) rd_[r][b] = 0; endtask

  // ------------------------------------------------------------------ arbiter wiring
  logic ga [NR][NB], gc_ [NR][NB], gp [NR][NB], gm [NR][NB];                   // grants (TB)
  wire  act_rdy [NR][NB], cas_rdy [NR][NB], pre_rdy [NR][NB];
  wire  eff_act [NR][NB], eff_cas [NR][NB], eff_pre [NR][NB], eff_maint [NR][NB];
  wire  [2:0]                 bstate   [NR][NB];
  wire  cas_op [NR][NB], rm_empty [NR][NB];
  wire  [5:0]                 cas_sptr [NR][NB];
  wire  [ROW_W-1:0]           act_row  [NR][NB];

  for (genvar g = 0; g < NR; g++) begin : w_r
    for (genvar b = 0; b < NB; b++) begin : w_b
      always @* begin ref_req[g][b] = rq[g][b]; ref_done[g][b] = rd_[g][b]; end
      logic f_act = 0, f_cas = 0, f_pre = 0, f_maint = 0;      // %force needs a scalar source
      always @* begin f_act = ga[g][b]; f_cas = gc_[g][b]; f_pre = gp[g][b]; f_maint = gm[g][b]; end
      initial begin
        rq[g][b] = 0; rd_[g][b] = 0;
        ga[g][b] = 0; gc_[g][b] = 0; gp[g][b] = 0; gm[g][b] = 0;
        force dut.g_rank[g].g_bank[b].arb_grant_cas   = f_cas;
        force dut.g_rank[g].g_bank[b].arb_grant_maint = f_maint;
      end
      assign act_rdy[g][b]   = dut.g_rank[g].g_bank[b].u_bank.act_rdy;
      assign cas_rdy[g][b]   = dut.g_rank[g].g_bank[b].u_bank.cas_rdy;
      assign pre_rdy[g][b]   = dut.g_rank[g].g_bank[b].u_bank.pre_rdy;
      assign eff_act[g][b]   = dut.g_rank[g].g_bank[b].grant_act;
      assign eff_cas[g][b]   = dut.g_rank[g].g_bank[b].grant_cas;
      assign eff_pre[g][b]   = dut.g_rank[g].g_bank[b].grant_pre;
      assign eff_maint[g][b] = dut.g_rank[g].g_bank[b].grant_maint;
      assign bstate[g][b]    = dut.g_rank[g].g_bank[b].u_bank.state;
      assign cas_op[g][b]    = dut.g_rank[g].g_bank[b].u_bank.out_op;
      assign cas_sptr[g][b]  = dut.g_rank[g].g_bank[b].u_bank.out_sptr;
      assign act_row[g][b]   = dut.g_rank[g].g_bank[b].u_bank.out_row;
      assign rm_empty[g][b]  = dut.g_rank[g].g_bank[b].u_bank.rm_empty;
    end
  end

  // any bank of rank r
  function automatic logic any_act(input int r);   any_act = 0; for (int b = 0; b < NB; b++) any_act |= eff_act[r][b];  endfunction
  function automatic logic any_rdy(input int r);   any_rdy = 0; for (int b = 0; b < NB; b++) any_rdy |= act_rdy[r][b];  endfunction
  function automatic logic any_pre(input int r);   any_pre = 0; for (int b = 0; b < NB; b++) any_pre |= eff_pre[r][b];  endfunction
  function automatic logic any_casr(input int r);  any_casr = 0; for (int b = 0; b < NB; b++) any_casr |= eff_cas[r][b]; endfunction
  function automatic logic any_maint(input int r); any_maint = 0; for (int b = 0; b < NB; b++) any_maint |= eff_maint[r][b]; endfunction
  function automatic logic any_cas_all();          any_cas_all = 0; for (int r = 0; r < NR; r++) any_cas_all |= any_casr(r); endfunction
  function automatic logic req_pending();          req_pending = 0; for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) req_pending |= rq[r][b]; endfunction

  // ------------------------------------------------------------------ models and checks
  logic             live  [NR][2][64];            // outstanding packet {rank, is_write, slot}
  logic [ROW_W-1:0] p_row [NR][2][64];
  int               p_bank[NR][2][64];
  logic             page_open [NR][NB];
  logic [ROW_W-1:0] page_row  [NR][NB];

  longint cyc = 0, dq_busy_until = -1, mr_start = 0;
  int errors = 0;
  int n_sent = 0, n_cas = 0, n_mr = 0, n_mr_done = 0, n_act_withheld = 0, n_dq_wait = 0;
  int n_other_cas_while_closing = 0, n_hold = 0, n_ref = 0, n_ref_masked = 0, n_mr_waited_ref = 0;
  int n_mr_rank[NR], n_pre_closing = 0, worst_mr = 0, n_idle_queue_empty_dq_busy = 0;
  logic gate_mr_any_q = 0, was_busy = 0;

  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL cyc=%0d %s", cyc, what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  function automatic logic rank_closed(input int r);
    for (int b = 0; b < NB; b++)
      if (page_open[r][b] || int'(bstate[r][b]) != S_IDLE) return 0;
    return 1;
  endfunction
  function automatic int outstanding();
    int n = 0;
    for (int r = 0; r < NR; r++) for (int d = 0; d < 2; d++) for (int s = 0; s < 64; s++) n += live[r][d][s];
    return n;
  endfunction

  // sampled just before each rising edge, after the arbiter has set its grants
  always @(negedge mclk) if (mreset) begin
    int st, r;
    logic closing, passing, any_cas, any_idle_bank_queue;
    #4;
    cyc++;
    st = int'(dut.u_mrw.state);
    r  = int'(mr_issue_rank);
    closing = (st == M_GATE && !gate_pwr[r]) || st == M_ISSUE || st == M_TMRD;
    passing = (st == M_GATE) && gate_mr[r];
    any_cas = any_cas_all();

    for (int k = 0; k < NR; k++) begin
      logic all_idle;
      all_idle = 1;
      for (int b = 0; b < NB; b++) if (int'(bstate[k][b]) != S_IDLE) all_idle = 0;
      if (rank_idle[k] !== all_idle) fail("rank_idle does not match bank states");
    end

    // MR write: gate and issue only with the rank closed and the DQ bus quiet
    if (passing || (mr_issue_pending && mr_sched_ack)) begin
      if (!rank_closed(r))       fail("MR write with a bank of the rank open or busy");
      if (cyc <= dq_busy_until)  fail($sformatf("MR write with DQ busy until %0d", dq_busy_until));
    end
    if ((passing || st == M_ISSUE) && any_cas) fail("CAS issued between drain check and MR issue");
    if (st == M_ISSUE) n_hold++;

    // nothing reopens the rank from the start of closing to the end of tMRD
    if (closing) begin
      if (any_act(r)) fail("ACT on a rank being drained for an MR write");
      if (any_rdy(r)) fail("act_rdy on a rank being drained");
      for (int b = 0; b < NB; b++)
        if (int'(bstate[r][b]) == S_IDLE && !rm_empty[r][b]) n_act_withheld++;   // queued, held off
      if (st == M_GATE && any_pre(r)) n_pre_closing++;
      if (st == M_TMRD && !rank_closed(r) ) fail("rank not closed during tMRD");
      if (st == M_GATE) for (int k = 0; k < NR; k++) if (k != r && any_casr(k)) n_other_cas_while_closing++;
    end
    if (st == M_GATE && rank_closed(r) && cyc <= dq_busy_until) n_dq_wait++;
    if (st == M_GATE) begin
      for (int b = 0; b < NB; b++) if (int'(bstate[r][b]) == S_MAINT) begin n_mr_waited_ref++; break; end
    end

    // refresh may not start on a rank an MR write owns
    for (int k = 0; k < NR; k++) begin
      if (gate_mr[k] && any_maint(k)) fail("refresh started during an MR write");
      for (int b = 0; b < NB; b++) begin
        if (gm[k][b] && gate_mr[k] && rq[k][b]) n_ref_masked++;
        if (eff_maint[k][b]) begin
          n_ref++;
          if (int'(bstate[k][b]) != S_IDLE || page_open[k][b]) fail("refresh on a bank that is not idle");
        end
      end
    end

    // page model and DQ model, from the commands actually granted this cycle
    for (int k = 0; k < NR; k++) for (int b = 0; b < NB; b++) begin
      if (eff_act[k][b]) begin
        if (page_open[k][b]) fail("ACT on an open page");
        page_open[k][b] = 1; page_row[k][b] = act_row[k][b];
      end
      if (eff_cas[k][b]) begin
        int d, s;
        longint until_;
        d = int'(cas_op[k][b]); s = int'(cas_sptr[k][b]);
        n_cas++;
        if (!live[k][d][s]) fail("CAS for a packet not outstanding");
        else begin
          if (p_bank[k][d][s] != b)              fail("CAS on the wrong bank");
          if (!page_open[k][b])                  fail("CAS with no open page");
          else if (page_row[k][b] !== p_row[k][d][s]) fail("CAS to the wrong row");
          live[k][d][s] = 0;
        end
        until_ = cyc + (d ? t_wr_dq : t_rd_dq);
        if (until_ > dq_busy_until) dq_busy_until = until_;
      end
      if (eff_pre[k][b]) begin
        if (!page_open[k][b]) fail("PRE with no open page");
        page_open[k][b] = 0;
      end
    end
    // queues all empty yet data still on the bus: exactly what must not read as drained
    if (outstanding() == 0 && cyc < dq_busy_until && dq_drained === 1'b0) n_idle_queue_empty_dq_busy++;

    // completion and starvation
    if (mr_wr_busy && !was_busy) begin mr_start = cyc; n_mr++; n_mr_rank[int'(mr_issue_rank)]++; end
    if (!mr_wr_busy && was_busy) begin
      n_mr_done++;
      if (int'(cyc - mr_start) > worst_mr) worst_mr = int'(cyc - mr_start);
    end
    if (mr_wr_busy && cyc - mr_start == LIMIT) fail("MR write starved");
    was_busy = mr_wr_busy;
  end

  // ------------------------------------------------------------------ stimulus control
  logic traffic_on = 0, arb_on = 0, ref_random = 0, mr_random = 0;
  int   arb_pct = 100;
  int   hot_banks[6] = '{0, 1, 5, 13, 30, 31};
  int   ref_age[NR][NB];

  // one command per rank per cycle, chosen from a random starting bank
  task automatic arbitrate();
    for (int r = 0; r < NR; r++) begin
      for (int b = 0; b < NB; b++) begin ga[r][b] = 0; gc_[r][b] = 0; gp[r][b] = 0; gm[r][b] = 0; end
    end
    cfg_act_enable = arb_on;                        // paused: no new pages (PRE still issues)
    #1;                                             // let the forced zeros settle
    for (int r = 0; r < NR; r++) begin
      int start;
      logic picked;
      start = $urandom % NB; picked = 0;
      if (!arb_on || ($urandom % 100) >= arb_pct) continue;
      for (int i = 0; i < NB && !picked; i++) begin
        int b;
        b = (start + i) % NB;
        picked = 1;
        // maintenance is offered even during an MR write, to check that the top masks it
        if      (rq[r][b] && int'(bstate[r][b]) == S_IDLE) gm[r][b] = 1;
        else if (cas_rdy[r][b]) gc_[r][b] = 1;
        else picked = 0;
      end
    end
  endtask

  // ref_req held until the bank has sat in MAINTING for a while, then a done pulse
  task automatic refresh_engine();
    clear_done();
    for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
      if (rq[r][b] && int'(bstate[r][b]) == S_MAINT) begin
        ref_age[r][b]++;
        if (ref_age[r][b] > 12) begin rd_[r][b] = 1; rq[r][b] = 0; ref_age[r][b] = 0; end
      end
    end
    if (ref_random && $urandom % 40 == 0) begin
      int r, b;
      r = $urandom % NR; b = hot_banks[$urandom % 6];
      if (int'(bstate[r][b]) != S_MAINT) rq[r][b] = 1;
    end
  endtask

  // the column is {direction, slot}, so each direction gets the slots that fit in COL_W - 1 bits
  // (at most 64, the size of the live[] table and of the slot field)
  localparam int SLOTS = (COL_W > 6) ? 64 : (1 << (COL_W - 1));

  task automatic make_pkt(input int r, input int d, input int b, input int row, output logic ok,
                          output logic [PKT_W-1:0] pkt);
    ok = 0; pkt = '0;
    for (int s = 0; s < SLOTS && !ok; s++) if (!live[r][d][s]) begin
      // no two outstanding packets share an address
      pkt = {5'(s), 6'(s), RANK_W'(r), BANK_W'(b), ROW_W'(row), COL_W'(d * SLOTS + s)};
      live[r][d][s] = 1; p_row[r][d][s] = ROW_W'(row); p_bank[r][d][s] = b;
      ok = 1; n_sent++;
    end
  endtask

  task automatic traffic();
    for (int r = 0; r < NR; r++) begin
      logic ok; logic [PKT_W-1:0] p;
      rd_pkt_valid[r] = 0; wr_pkt_valid[r] = 0;
      if (traffic_on && rd_tcam_ready[r] && $urandom % 2) begin
        make_pkt(r, 0, hot_banks[$urandom % 6], 1 + $urandom % 3, ok, p);
        rd_pkt[r] = p; rd_pkt_valid[r] = ok;
      end
      if (traffic_on && wr_tcam_ready[r] && $urandom % 2) begin
        make_pkt(r, 1, hot_banks[$urandom % 6], 1 + $urandom % 3, ok, p);
        wr_pkt[r] = p; wr_pkt_valid[r] = ok;
      end
    end
  endtask

  // one clock cycle: drive everything at the falling edge
  task automatic tick(input int n = 1);
    repeat (n) begin
      @(negedge mclk);
      refresh_engine();
      if (mr_random) begin
        if (mr_wr_req && mr_wr_ready_q) mr_wr_req = 0;
        if (!mr_wr_req && !mr_wr_busy && $urandom % 60 == 0) begin
          mr_wr_req = 1; mr_wr_rank = RANK_W'($urandom); mr_wr_addr = 8'($urandom);
          mr_wr_data = 8'($urandom); mr_wr_require_idle = 1'($urandom);
        end
      end
      traffic();
      #1 arbitrate();
    end
  endtask

  task automatic send(input int r, input int d, input int b, input int row);
    logic ok; logic [PKT_W-1:0] p; int g = 0;
    while (!(d ? wr_tcam_ready[r] : rd_tcam_ready[r]) && g < 100) begin tick(1); g++; end
    @(negedge mclk);
    make_pkt(r, d, b, row, ok, p);
    expect_true(ok, "no free slot");
    if (d) begin wr_pkt[r] = p; wr_pkt_valid[r] = 1; end
    else   begin rd_pkt[r] = p; rd_pkt_valid[r] = 1; end
    #1 arbitrate();
    @(negedge mclk); wr_pkt_valid = '0; rd_pkt_valid = '0; #1 arbitrate();
  endtask

  task automatic do_reset();
    mreset = 0; init_done = 0; arb_on = 0; traffic_on = 0; ref_random = 0; mr_random = 0; arb_pct = 100;
    rd_pkt_valid = '0; wr_pkt_valid = '0; clear_done(); clear_req(); mr_wr_req = 0;
    for (int r = 0; r < NR; r++) begin
      for (int b = 0; b < NB; b++) begin page_open[r][b] = 0; ref_age[r][b] = 0;
                                         ga[r][b] = 0; gc_[r][b] = 0; gp[r][b] = 0; gm[r][b] = 0; end
      for (int d = 0; d < 2; d++) for (int s = 0; s < 64; s++) live[r][d][s] = 0;
    end
    dq_busy_until = -1; was_busy = 0;
    repeat (3) @(negedge mclk);
    mreset = 1; init_done = 1;
    tick(3);
  endtask

  task automatic mr_request(input int rank, input logic ridle);
    int g = 0;
    while (!mr_wr_ready && g < 50) begin tick(1); g++; end
    expect_true(mr_wr_ready, "driver never ready");
    mr_wr_rank = RANK_W'(rank); mr_wr_require_idle = ridle; mr_wr_addr = 6'h2A; mr_wr_data = 8'h5C;
    mr_wr_req = 1; tick(1); mr_wr_req = 0;
  endtask

  task automatic wait_mr_done(input string what);
    int g = 0;
    while (!mr_wr_done && g < LIMIT) begin tick(1); g++; end
    expect_true(mr_wr_done, {what, ": MR write did not complete"});
  endtask

  task automatic drain_traffic(input string what);
    int g = 0;
    traffic_on = 0; ref_random = 0; mr_random = 0; mr_wr_req = 0; arb_on = 1; arb_pct = 100;
    while ((outstanding() != 0 || mr_wr_busy || req_pending()) && g < 20000) begin tick(1); g++; end
    expect_true(outstanding() == 0, {what, ": packets never issued"});
    expect_true(!mr_wr_busy && !req_pending(), {what, ": MR write or refresh stuck"});
    tick(2);                                       // let the monitor see the last completion
    expect_true(n_mr_done == n_mr, {what, ": accepted MR writes not all completed"});
  endtask

  // ------------------------------------------------------------------ tests
  int base, waited, t0;

  initial begin
    // 1. open rows in several banks of both ranks, work queued behind them, then an MR write
    do_reset(); arb_on = 1;
    t_rd_dq = 12; t_wr_dq = 20; t_mrd = 10;
    for (int r = 0; r < NR; r++) for (int i = 0; i < 6; i++) send(r, i % 2, hot_banks[i], 1);
    tick(40);
    expect_true(!rank_idle[0] && outstanding() == 0, "setup: pages open with nothing outstanding");
    arb_on = 0;
    for (int i = 0; i < 6; i++) begin
      send(0, 0, hot_banks[i], 1); send(0, 0, hot_banks[i], 2);
      send(NR-1, 1, hot_banks[i], 1);
    end
    mr_request(0, 1'b0);                       // require_idle=0 must not skip the drain
    tick(10);
    expect_true(!mr_issue_pending && mr_wr_busy && !rank_idle[0], "waits while pages are open");
    base = n_act_withheld;
    arb_on = 1;
    wait_mr_done("multi-bank");
    expect_true(n_act_withheld > base, "queued misses were never held off from ACT");
    drain_traffic("multi-bank");

    // 2. empty queues are not a drained bus: one write CAS, then an MR write to the other rank
    do_reset(); arb_on = 1;
    t_wr_dq = 60;
    send(NR-1, 1, 0, 3);
    for (int g = 0; g < 50 && outstanding() != 0; g++) tick(1);
    expect_true(outstanding() == 0 && !dq_drained, "setup: queues empty, write data still on the bus");
    t0 = int'(cyc);
    mr_request(0, 1'b1);
    expect_true(rank_idle[0], "setup: target rank already idle");
    for (waited = 0; waited < 200 && !mr_issue_pending; waited++) tick(1);
    expect_true(mr_issue_pending && waited > 50, $sformatf("issued after %0d cycles, bus busy for ~60", waited));
    wait_mr_done("write drain");
    t_wr_dq = 20;
    drain_traffic("write drain");

    // 3. refresh in progress on the target rank: the MR write waits for it
    do_reset(); arb_on = 1;
    rq[0][5] = 1;
    for (int g = 0; g < 20 && int'(bstate[0][5]) != S_MAINT; g++) tick(1);
    expect_true(int'(bstate[0][5]) == S_MAINT && !rank_idle[0], "refreshing bank is not idle");
    mr_request(0, 1'b0); tick(4);
    expect_true(!mr_issue_pending && mr_wr_busy, "MR write must wait for refresh");
    wait_mr_done("after refresh");
    drain_traffic("after refresh");

    // 4. refresh requested during tMRD: held until the MR write is over, then runs
    do_reset(); arb_on = 1;
    t_mrd = 60;
    mr_request(0, 1'b0);
    for (int g = 0; g < 50 && int'(dut.u_mrw.state) != M_TMRD; g++) tick(1);
    rq[0][1] = 1;
    base = n_ref;
    tick(30);
    expect_true(int'(bstate[0][1]) == S_IDLE && n_ref == base, "refresh held off during tMRD");
    wait_mr_done("refresh during tMRD");
    for (int g = 0; g < 40 && n_ref == base; g++) tick(1);
    expect_true(n_ref == base + 1, "refresh runs after the MR write");
    t_mrd = 8;
    drain_traffic("refresh during tMRD");

    // 5. random: continuous traffic on both ranks, MR writes, refreshes, varying DQ times
    do_reset();
    arb_on = 1; traffic_on = 1; mr_random = 1; ref_random = 1;
    for (int phase = 0; phase < 40; phase++) begin
      int guard;
      guard = 0;
      mr_random = 0; mr_wr_req = 0;
      while (mr_wr_busy && guard < LIMIT) begin tick(1); guard++; end
      t_rd_dq = 11'(1 + $urandom % 40); t_wr_dq = 11'(1 + $urandom % 60); t_mrd = 14'($urandom % 30);
      arb_pct = 60 + $urandom % 41;
      mr_random = 1;
      tick(1500);
    end
    drain_traffic("random");

    $display("packets=%0d cas=%0d mr_writes=%0d completed=%0d (rank0=%0d rank%0d=%0d) refreshes=%0d worst_mr_cycles=%0d",
             n_sent, n_cas, n_mr, n_mr_done, n_mr_rank[0], NR-1, n_mr_rank[NR-1], n_ref, worst_mr);
    $display("act_withheld=%0d pre_while_closing=%0d other_rank_cas_while_closing=%0d dq_wait=%0d cas_hold_cycles=%0d",
             n_act_withheld, n_pre_closing, n_other_cas_while_closing, n_dq_wait, n_hold);
    $display("refresh_masked=%0d mr_waited_on_refresh=%0d empty_queues_but_dq_busy=%0d",
             n_ref_masked, n_mr_waited_ref, n_idle_queue_empty_dq_busy);
    if (n_cas != n_sent) fail("packet count mismatch");
    if (n_mr_done < 200 || n_mr_rank[0] < 50 || n_mr_rank[NR-1] < 50 || n_act_withheld == 0 ||
        n_pre_closing == 0 || n_other_cas_while_closing == 0 || n_dq_wait == 0 || n_ref < 100 ||
        n_ref_masked == 0 || n_mr_waited_ref == 0 || n_idle_queue_empty_dq_busy == 0)
      fail("coverage too low");

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #3_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_mrw_drain_tb
