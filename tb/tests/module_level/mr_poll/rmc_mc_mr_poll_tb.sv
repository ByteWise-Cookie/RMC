// rmc_mc_mr_poll_tb.sv
// MR polling through the whole of rmc_mc_top: poller, software arbitration, MR driver, read
// capture, drain and banks. The testbench stands in for the arbiter, command channel, PHY/DRAM and
// refresh engine (as tb/tests/module_level/mrr does). Every read returns a different value from
// each of four x8 devices; result slots 0-3 sample their even DQs, slots 4-7 their odd (inverted)
// DQs.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_mr_poll_tb -o /tmp/poll.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv \
//     rtl/mc/rmc_mc_bank_sb.sv rtl/mc/rmc_bank.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_cmd_pkg.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv \
//     rtl/mc/rmc_mc_rank_timing.sv rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv \
//     rtl/mc/rmc_mc_top.sv tb/tests/module_level/mr_poll/rmc_mc_mr_poll_tb.sv
//   vvp /tmp/poll.vvp

`timescale 1ns/1ps

module rmc_mc_mr_poll_tb;
  import rmc_cfg_pkg::*;

  localparam int NR = N_RANKS, NB = N_BANK, PHASES = 4;
  localparam int PKT_W = 5 + 6 + DADDR_W;
  // rmc_mc_mrw_driver state encoding
  localparam int M_IDLE = 0, M_WAITREQ = 1, M_GATE = 2, M_ISSUE = 3, M_TMRD = 4, M_DONE = 5,
                 M_RDATA = 6, M_FATAL = 7;
  localparam int LIMIT = 3000;

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic [NR-1:0]            rd_pkt_valid, wr_pkt_valid, rd_tcam_ready, wr_tcam_ready;
  logic [NR-1:0][PKT_W-1:0] rd_pkt, wr_pkt;
  logic [NR-1:0]            out_valid, out_is_read;
  logic [NR-1:0][PKT_W-1:0] out_packet;
  logic [NR-1:0][NB-1:0]    out_bank_vector;
  logic [10:0]              t_rd_dq = 11'd12, t_wr_dq = 11'd20;
  logic [NR-1:0][NB-1:0]    ref_req, ref_done;
  logic                     init_done = 0;
  logic [13:0]              t_mrd = 14'd8, t_mrr = 14'd10;
  logic [19:0]              t_mrr_timeout = 20'd120;
  logic                     mr_wr_req = 0, mr_wr_ready, mr_wr_require_idle = 0;
  logic [7:0]               mr_wr_addr = '0, mr_wr_data = '0, mr_issue_addr, mr_issue_data;
  logic [RANK_W-1:0]        mr_wr_rank = '0, mr_issue_rank;
  logic                     mr_wr_busy, mr_wr_done, mr_wr_error, mr_issue_pending, mr_issue_is_read;
  logic [NR-1:0]            gate_pwr = '0, gate_mr, rank_idle;
  logic                     dq_drained;
  logic                     mrr_req = 0, mrr_ready, mrr_busy, mrr_data_valid, mrr_error, mr_fatal, rd_unexpected;
  logic [7:0]               mrr_req_addr = '0, mrr_data;
  logic [RANK_W-1:0]        mrr_req_rank = '0, mrr_rank;
  logic [7:0]               t_rddata_en = 8'd6, t_rddata_cs = 8'd4, t_rddata_cs_len = 8'd10;
  logic [4:0]               cfg_mrr_lane = '0;
  logic                     cfg_ui_hi_first = 0;
  logic                     dfi_init_start = 0;
  logic [PHASES-1:0]        dfi_rddata_en;
  logic [PHASES-1:0][NR-1:0] dfi_rddata_cs;
  logic [PHASES-1:0][63:0]  dfi_rddata;
  logic [PHASES-1:0][3:0]   dfi_rddata_valid;

  logic [19:0]                poll_interval = '0;
  logic [7:0]                 cfg_poll_mr_addr = 8'd4;
  logic [NR-1:0]              cfg_poll_rank_en = '1;
  logic [7:0]                 cfg_poll_dev_en = '1;
  logic [7:0][4:0]            cfg_poll_lane;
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

  function automatic int lane_of(input int d); return (d < 4) ? d * 8 : (d - 4) * 8 + 1; endfunction
  initial for (int d = 0; d < 8; d++) cfg_poll_lane[d] = 5'(lane_of(d));

  // ------------------------------------------------------------------ shadows and bank wiring
  logic [PKT_W-1:0] s_pkt [NR][2];
  logic             s_val [NR][2];
  logic [63:0]      s_d   [PHASES];
  logic             s_dv  [PHASES];
  logic             rq [NR][NB], rdn [NR][NB], ga [NR][NB], gca [NR][NB], gp [NR][NB], gm [NR][NB];
  wire              act_rdy [NR][NB], cas_rdy [NR][NB], pre_rdy [NR][NB];
  wire              e_act [NR][NB], e_cas [NR][NB], e_maint [NR][NB], cas_op [NR][NB];
  wire  [2:0]       bstate [NR][NB];
  wire              hits_queued [NR][NB];

  for (genvar p = 0; p < PHASES; p++) begin : s_ph
    initial begin s_d[p] = '0; s_dv[p] = 0; end
    always @* begin dfi_rddata[p] = s_d[p]; dfi_rddata_valid[p] = {4{s_dv[p]}}; end
  end
  for (genvar g = 0; g < NR; g++) begin : w_r
    initial begin s_val[g][0] = 0; s_val[g][1] = 0; s_pkt[g][0] = '0; s_pkt[g][1] = '0; end
    always @* begin
      rd_pkt[g] = s_pkt[g][0]; rd_pkt_valid[g] = s_val[g][0];
      wr_pkt[g] = s_pkt[g][1]; wr_pkt_valid[g] = s_val[g][1];
    end
    for (genvar b = 0; b < NB; b++) begin : w_b
      logic f_a = 0, f_c = 0, f_p = 0, f_m = 0;
      always @* begin f_a = ga[g][b]; f_c = gca[g][b]; f_p = gp[g][b]; f_m = gm[g][b]; end
      always @* begin ref_req[g][b] = rq[g][b]; ref_done[g][b] = rdn[g][b]; end
      initial begin
        rq[g][b] = 0; rdn[g][b] = 0; ga[g][b] = 0; gca[g][b] = 0; gp[g][b] = 0; gm[g][b] = 0;
        force dut.g_rank[g].g_bank[b].arb_grant_cas   = f_c;
        force dut.g_rank[g].g_bank[b].arb_grant_maint = f_m;
      end
      assign act_rdy[g][b] = dut.g_rank[g].g_bank[b].u_bank.act_rdy;
      assign cas_rdy[g][b] = dut.g_rank[g].g_bank[b].u_bank.cas_rdy;
      assign pre_rdy[g][b] = dut.g_rank[g].g_bank[b].u_bank.pre_rdy;
      assign e_act[g][b]   = dut.g_rank[g].g_bank[b].grant_act;
      assign e_cas[g][b]   = dut.g_rank[g].g_bank[b].grant_cas;
      assign e_maint[g][b] = dut.g_rank[g].g_bank[b].grant_maint;
      assign cas_op[g][b]  = dut.g_rank[g].g_bank[b].u_bank.out_op;
      assign bstate[g][b]  = dut.g_rank[g].g_bank[b].u_bank.state;
      assign hits_queued[g][b] = ~dut.g_rank[g].g_bank[b].u_bank.cas_empty;
    end
  end

  wire [7:0] pd [NR][8];                       // poll results, unpacked for variable indexing
  wire [7:0] pv [NR], pe [NR], pa [NR];
  for (genvar r = 0; r < NR; r++) begin : s_res
    assign pv[r] = poll_valid[r]; assign pe[r] = poll_err[r]; assign pa[r] = poll_mr_addr[r];
    for (genvar d = 0; d < 8; d++) begin : s_res_d
      assign pd[r][d] = poll_data[r][d];
    end
  end
  logic [7:0] exp_v [4];                       // what each x8 device returns for the current read
  int         read_no = 0;
  int         bad_dq = -1;                     // a DQ whose flag UIs are corrupted
  int         n_slow = 0;

  // ------------------------------------------------------------------ scoreboard
  int errors = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 15) $display("FAIL t=%0t st=%0d poll=%0d %s", $time, int'(dut.u_mrw.state), int'(dut.u_poll.state), what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask
  function automatic logic [7:0] mr_value(input int r, input int a, input int dev);
    return 8'((a * 37) ^ (r * 101) ^ (dev * 53) ^ 8'h5A);
  endfunction

  longint cyc = 0, busy_rise = -1, prev_rise = -1;
  int  n_poll_issue = 0, n_sw_issue = 0, n_poll_upd = 0, n_sw_res = 0, n_sw_acc = 0, n_wr = 0;
  int  n_cas = 0, n_refresh = 0, n_sw_waited = 0, n_err_slots = 0, n_rounds = 0, n_resets = 0;
  int  n_fatal = 0, n_skipped = 0, n_held_ack = 0;
  // the transaction in flight
  logic sw_pending_issue = 0, in_flight = 0, flight_poll = 0;
  int   f_rank, f_addr;
  logic [7:0] acc_addr;
  logic [7:0] f_v [4];
  logic [7:0] f_bad_slots;
  int   o_rank, o_addr;                          // the software read accepted last
  // what the poll results must look like
  logic [7:0] m_data [NR][8];
  logic [7:0] m_valid [NR], m_err [NR], m_addr [NR];
  logic [7:0] u_v [4];
  int   u_rank, u_addr;
  logic [7:0] u_bad;
  logic upd_due = 0;
  int   polls_since_sw = 0;
  logic prev_busy = 0;

  task automatic sb_reset();
    sw_pending_issue = 0; in_flight = 0; upd_due = 0; busy_rise = -1; prev_rise = -1; prev_busy = 0;
    polls_since_sw = 0;
    for (int r = 0; r < NR; r++) begin
      m_valid[r] = 0; m_err[r] = 0; m_addr[r] = 0;
      for (int d = 0; d < 8; d++) m_data[r][d] = 0;
    end
  endtask

  task automatic check_results(input string what);
    for (int r = 0; r < NR; r++) begin
      if (pv[r] !== m_valid[r] || pe[r] !== m_err[r] || pa[r] !== m_addr[r])
        fail($sformatf("%s: rank %0d flags %h/%h expected %h/%h", what, r, pv[r], pe[r], m_valid[r], m_err[r]));
      for (int d = 0; d < 8; d++)
        if (pd[r][d] !== m_data[r][d])
          fail($sformatf("%s: rank %0d slot %0d = %h expected %h", what, r, d, pd[r][d], m_data[r][d]));
    end
  endtask

  always @(negedge mclk) begin : mon
    int st;
    #4;
    if (mreset !== 1'b1) disable mon;
    cyc++;
    st = int'(dut.u_mrw.state);
    for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
      if (e_cas[r][b]) n_cas++;
      if (e_maint[r][b]) n_refresh++;
    end

    // software accepts, and who gets served when
    if (mrr_req && mrr_ready) begin
      n_sw_acc++; o_rank = int'(mrr_req_rank); o_addr = int'(mrr_req_addr); sw_pending_issue = 1;
    end
    if (mr_wr_req && mr_wr_ready) n_wr++;
    if ((mrr_req && mrr_ready) || (mr_wr_req && mr_wr_ready)) polls_since_sw = 0;
    if ((mrr_req || mr_wr_req) && (st != 1) && st != 7 && dut.u_mrw.req_is_read && dut.owner_poll)
      n_sw_waited++;
    if (dut.u_poll.req && dut.u_poll.ready) begin
      acc_addr = cfg_poll_mr_addr;
      if (!cfg_poll_rank_en[dut.u_poll.rank]) fail("requested a disabled rank");
      if (gate_pwr[dut.u_poll.rank])          fail("requested a power-gated rank");
      if (poll_interval == 0 || cfg_poll_dev_en == 0) fail("requested while off");
    end
    // the poller's request is never accepted over a waiting software request
    if (dut.u_poll.req && dut.u_poll.ready && (mrr_req || mr_wr_req)) fail("poll accepted before software");

    if (mr_issue_pending && !mr_sched_ack) n_held_ack++;
    if (mr_issue_pending && mr_sched_ack && mr_issue_is_read) begin
      if (in_flight) fail("second MRR issued before the first returned");
      in_flight = 1; flight_poll = !sw_pending_issue;
      f_rank = int'(mr_issue_rank); f_addr = int'(mr_issue_addr);
      for (int d = 0; d < 4; d++) f_v[d] = exp_v[d];
      f_bad_slots = 0;
      for (int d = 0; d < 8; d++) f_bad_slots[d] = (bad_dq == lane_of(d));
      if (flight_poll) begin
        n_poll_issue++;
        if (f_addr != int'(acc_addr)) fail("poll address");
      end else begin
        n_sw_issue++; sw_pending_issue = 0;
        if (f_rank != o_rank || f_addr != o_addr) fail("software rank/address");
      end
    end

    // software only ever sees its own reads
    if (mrr_busy && (dut.owner_poll === 1'b1)) fail("poll read shows as software busy");
    if (mrr_data_valid) begin
      n_sw_res++;
      if (!in_flight || flight_poll) fail("software result for a poll read");
      else if (int'(mrr_rank) != f_rank || mrr_data !== f_v[cfg_mrr_lane/8]) fail("software value");
    end
    if (mrr_error && (!in_flight || flight_poll)) fail("software error for a poll read");

    // poll results appear one cycle after the update pulse's cause
    if (poll_update) begin
      n_poll_upd++;
      if (!upd_due) fail("poll_update without a poll read");
      else begin
        if (int'(poll_update_rank) != u_rank) fail("update rank");
        m_addr[u_rank] = 8'(u_addr);
        for (int d = 0; d < 8; d++) begin
          if (cfg_poll_dev_en[d] && !u_bad[d]) m_data[u_rank][d] = u_v[lane_of(d)/8];
          m_valid[u_rank][d] = cfg_poll_dev_en[d] & ~u_bad[d];
          m_err[u_rank][d]   = cfg_poll_dev_en[d] &  u_bad[d];
          if (cfg_poll_dev_en[d] && u_bad[d]) n_err_slots++;
        end
      end
      upd_due = 0;
    end else if (upd_due && !poll_halted) fail("poll read not stored");
    check_results("results");

    if (dut.rd_done) begin
      if (!in_flight) fail("capture done with nothing in flight");
      if (flight_poll) begin
        upd_due = 1; u_rank = f_rank; u_addr = f_addr; u_bad = f_bad_slots;
        for (int d = 0; d < 4; d++) u_v[d] = f_v[d];
      end
      in_flight = 0;
    end

    if (poll_busy && !prev_busy) begin prev_rise = busy_rise; busy_rise = cyc; n_rounds++; end
    prev_busy = poll_busy;
    if (poll_halted && dut.u_poll.req) fail("request after halt");
  end

  // ------------------------------------------------------------------ command channel, PHY, refresh
  int   phy_delay_min = 4, phy_delay_max = 40;
  logic phy_mute = 0;
  int   phy_wait = -1, phy_sent = 0, phy_ptr = 0, phy_rank, phy_addr;
  logic arb_on = 0, traffic_on = 0, ref_random = 0;
  int   ref_age[NR][NB];
  int   col_ctr = 0;
  int   hot[5] = '{0, 3, 9, 17, 31};
  logic [63:0] phy_burst [8];

  task automatic make_burst(input int r, input int a);
    logic [31:0] ui [16];
    read_no++;
    for (int d = 0; d < 4; d++) exp_v[d] = mr_value(r, a, d) ^ 8'(read_no * 7);
    for (int dq = 0; dq < 32; dq++) begin
      logic inv; logic [7:0] v;
      inv = dq[0]; v = exp_v[dq / 8];
      for (int u = 0; u < 16; u++) ui[u][dq] = (u < 8) ? inv : (v[u-8] ^ inv);
    end
    if (bad_dq >= 0) ui[3][bad_dq] = ~ui[3][bad_dq];
    for (int w = 0; w < 8; w++)
      phy_burst[w] = cfg_ui_hi_first ? {ui[2*w], ui[2*w+1]} : {ui[2*w+1], ui[2*w]};
  endtask

  task automatic phy_step();
    for (int p = 0; p < PHASES; p++) begin s_dv[p] = 0; s_d[p] = {$urandom, $urandom}; end
    if (phy_wait > 0) phy_wait--;
    else if (phy_wait == 0 && !phy_mute) begin
      int n;
      n = $urandom % (PHASES + 1);
      if (n > 8 - phy_sent) n = 8 - phy_sent;
      for (int k = 0; k < n; k++) begin
        int w;
        w = (phy_ptr + k) % PHASES;
        s_d[w] = phy_burst[phy_sent + k]; s_dv[w] = 1;
      end
      phy_ptr = (phy_ptr + n) % PHASES;
      phy_sent += n;
      if (phy_sent == 8) phy_wait = -1;
    end
  endtask

  task automatic arbitrate();
    for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
      ga[r][b] = 0; gca[r][b] = 0; gp[r][b] = 0; gm[r][b] = 0;
    end
    cfg_act_enable = arb_on;
    #1;
    for (int r = 0; r < NR; r++) begin
      int start; logic picked;
      start = $urandom % NB; picked = 0;
      if (!arb_on) continue;
      for (int i = 0; i < NB && !picked; i++) begin
        int b;
        b = (start + i) % NB;
        picked = 1;
        if      (rq[r][b] && int'(bstate[r][b]) == 0) gm[r][b] = 1;
        else if (cas_rdy[r][b]) gca[r][b] = 1;
        else picked = 0;
      end
    end
  endtask

  // everything is driven at the falling edge
  task automatic tick(input int n = 1);
    repeat (n) begin
      @(negedge mclk);
      // command channel: accept after a random delay; the PHY starts from that command
      if (mr_sched_ack && mr_issue_is_read) begin
        make_burst(int'(mr_issue_rank), int'(mr_issue_addr));
        phy_wait = phy_delay_min + $urandom % (phy_delay_max - phy_delay_min + 1);
        if (phy_wait > 60) n_slow++;
        phy_sent = 0;
      end
      phy_step();
      for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
        rdn[r][b] = 0;
        if (rq[r][b] && int'(bstate[r][b]) == 4) begin
          ref_age[r][b]++;
          if (ref_age[r][b] > 10) begin rdn[r][b] = 1; rq[r][b] = 0; ref_age[r][b] = 0; end
        end
      end
      if (ref_random && $urandom % 40 == 0) begin
        int r, b;
        r = $urandom % NR; b = hot[$urandom % 5];
        if (int'(bstate[r][b]) != 4) rq[r][b] = 1;
      end
      for (int r = 0; r < NR; r++) for (int d = 0; d < 2; d++) begin
        s_val[r][d] = 0;
        if (traffic_on && (d ? wr_tcam_ready[r] : rd_tcam_ready[r]) && $urandom % 3 == 0) begin
          col_ctr++;
          s_pkt[r][d] = {5'(col_ctr), 6'(col_ctr), RANK_W'(r), BANK_W'(hot[$urandom % 5]),
                         ROW_W'(1 + $urandom % 3), COL_W'(col_ctr)};
          s_val[r][d] = 1;
        end
      end
      #1 arbitrate();
    end
  endtask

  task automatic do_reset();
    mreset = 0; init_done = 0; arb_on = 0; traffic_on = 0; ref_random = 0; mr_wr_req = 0; mrr_req = 0;
    phy_wait = -1; phy_sent = 0; phy_ptr = 0; phy_mute = 0;
    for (int p = 0; p < PHASES; p++) s_dv[p] = 0;
    for (int r = 0; r < NR; r++) begin
      s_val[r][0] = 0; s_val[r][1] = 0;
      for (int b = 0; b < NB; b++) begin rq[r][b] = 0; rdn[r][b] = 0; ref_age[r][b] = 0;
                                         ga[r][b] = 0; gca[r][b] = 0; gp[r][b] = 0; gm[r][b] = 0; end
    end
    bad_dq = -1; gate_pwr = '0; sb_reset();
    repeat (3) @(negedge mclk);
    expect_true(!mr_issue_pending && !mrr_busy && !mr_fatal && !mrr_data_valid && !poll_busy &&
                !poll_halted && !poll_update && poll_valid === '0 && poll_err === '0 && poll_data === '0 &&
                gate_mr === '0, "reset state");
    mreset = 1; init_done = 1;
    tick(3);
  endtask

  task automatic sw_mrr(input int rank, input int addr);
    int g, p0, res0;
    g = 0; p0 = n_poll_issue; res0 = n_sw_res;
    mrr_req_rank = RANK_W'(rank); mrr_req_addr = 8'(addr); mrr_req = 1;
    #1;
    while (!mrr_ready && g < LIMIT) begin tick(1); g++; end
    expect_true(mrr_ready, "software MRR never accepted");
    tick(1); mrr_req = 0;
    // at most the poll read that was already under way goes ahead of it
    expect_true(n_poll_issue - p0 <= 1, "software overtaken by more than one poll");
    g = 0;
    while (n_sw_res == res0 && g < LIMIT) begin tick(1); g++; end
    expect_true(n_sw_res == res0 + 1, "software MRR got no result");
  endtask

  task automatic wait_updates(input int n, input string what);
    int base, g;
    base = n_poll_upd; g = 0;
    while (n_poll_upd < base + n && g < 20000) begin tick(1); g++; end
    expect_true(n_poll_upd >= base + n, {what, ": too few poll results"});
  endtask

  task automatic quiet(input int n, input string what);
    int base;
    base = n_poll_issue;
    tick(n);
    expect_true(n_poll_issue == base && !poll_busy, {what, ": polled while off"});
  endtask

  task automatic boot(input int interval);
    do_reset(); arb_on = 1; phy_delay_min = 4; phy_delay_max = 30;
    cfg_poll_mr_addr = 8'd4; cfg_poll_rank_en = '1; cfg_poll_dev_en = '1; cfg_mrr_lane = '0;
    poll_interval = 20'(interval);
  endtask

  int base, k;
  longint t0;
  logic mrr_ready_q = 0, wr_ready_q = 0;
  always @(posedge mclk) begin mrr_ready_q <= mrr_ready & mrr_req; wr_ready_q <= mr_wr_ready & mr_wr_req; end

  initial begin
    sb_reset();
    // 1. off in every disabled combination
    boot(0);   quiet(600, "interval 0");
    boot(100); cfg_poll_rank_en = '0; quiet(600, "no ranks");
    boot(100); cfg_poll_dev_en = '0;  quiet(600, "no devices");
    boot(100); init_done = 0; quiet(600, "before init_done"); init_done = 1; wait_updates(NR, "after init_done");

    // 2. first round one interval after enable, then exact period; every rank, every slot
    boot(0); tick(5);
    poll_interval = 20'd300; t0 = cyc;
    for (int g = 0; g < 1000 && !poll_busy; g++) tick(1);
    tick(1);
    expect_true(busy_rise - t0 >= 300 && busy_rise - t0 <= 303, $sformatf("first round after %0d", busy_rise - t0));
    for (int i = 0; i < 8; i++) begin
      for (int g = 0; g < 1000 && poll_busy; g++) tick(1);
      for (int g = 0; g < 1000 && !poll_busy; g++) tick(1);
      tick(1);
      expect_true(busy_rise - prev_rise == 300, $sformatf("period %0d", busy_rise - prev_rise));
    end
    expect_true(poll_valid === '1 && poll_err === '0, "all slots valid");

    // 3. device-enable mask, one rank only, another register
    boot(60); cfg_poll_dev_en = 8'b0101_1010; cfg_poll_rank_en = NR'(1) << (NR-1); cfg_poll_mr_addr = 8'd46;
    wait_updates(5, "mask");
    expect_true(pv[NR-1] == 8'b0101_1010 && pa[NR-1] == 8'd46, "mask result");
    if (NR > 1) expect_true(pv[0] == 0, "disabled rank untouched");

    // 4. backpressure: slow command channel, slow data, interval shorter than a round
    boot(5); phy_delay_min = 80; phy_delay_max = 100;
    wait_updates(8, "backpressure");

    // 5. a badly formed lane: error on that slot only, old value kept
    boot(80); wait_updates(2*NR, "before bad lane");
    bad_dq = 16; wait_updates(2*NR, "bad lane");
    expect_true(pe[0] == 8'b0000_0100 && pv[0] == 8'b1111_1011, "bad lane flags");
    bad_dq = -1; wait_updates(2*NR, "recovered lane");
    expect_true(poll_err === '0 && poll_valid === '1, "error clears");

    // 6. power-gated rank is skipped, others carry on
    if (NR > 1) begin
      boot(70); gate_pwr = NR'(1); k = n_poll_issue; wait_updates(6, "gated rank"); n_skipped += 6;
      expect_true(pv[0] == 0 && pv[1 % NR] != 0, "gated rank has no result");
      gate_pwr = '0; wait_updates(2*NR, "ungated");
      expect_true(pv[0] != 0, "polled again");
    end

    // 7. software MRR and MRW while polling back to back
    boot(1); traffic_on = 1; tick(100);
    for (int i = 0; i < 40; i++) begin
      cfg_mrr_lane = 5'($urandom);
      sw_mrr($urandom % NR, $urandom % 256);
      tick($urandom % 40);
    end
    for (int i = 0; i < 20; i++) begin
      int g, p0;
      p0 = n_poll_issue; g = 0;
      mr_wr_req = 1; mr_wr_addr = 8'($urandom); mr_wr_data = 8'($urandom); mr_wr_rank = RANK_W'($urandom);
      #1;
      while (!mr_wr_ready && g < LIMIT) begin tick(1); g++; end
      tick(1); mr_wr_req = 0;
      expect_true(g < LIMIT && n_poll_issue - p0 <= 1, "software write held back by polling");
      tick($urandom % 40);
    end
    k = n_poll_upd; tick(400);
    expect_true(n_poll_upd > k, "polling stopped after software traffic");

    // 8. disable while waiting, requesting and mid-read
    for (int i = 0; i < 12; i++) begin
      boot(40); phy_delay_min = 30; phy_delay_max = 40;
      tick(35 + $urandom % 80);
      case (i % 3)
        0: poll_interval = '0;
        1: cfg_poll_rank_en = '0;
        default: cfg_poll_dev_en = '0;
      endcase
      tick(200);                                    // anything accepted finishes
      quiet(400, "after disable");
      expect_true(!in_flight && !mr_fatal, "left a read outstanding");
      cfg_poll_rank_en = '1; cfg_poll_dev_en = '1; poll_interval = 20'd40;
      wait_updates(NR, "re-enabled");
    end

    // 9. fatal during a poll read: halted, values kept, nothing more requested
    boot(60); wait_updates(2*NR, "before fatal"); phy_mute = 1;
    for (int g = 0; g < 2000 && !mr_fatal; g++) tick(1);
    tick(3);
    expect_true(mr_fatal && poll_halted && !poll_busy && poll_valid === '1, "poll halt");
    phy_mute = 0; k = n_poll_issue; base = n_poll_upd; phy_wait = 0; tick(500);
    expect_true(poll_halted && n_poll_issue == k && n_poll_upd == base, "activity after halt");
    expect_true(!mrr_data_valid && !mrr_busy, "software side after halt");
    n_fatal++;
    // fatal caused by a software read halts the poller too
    boot(0); phy_mute = 1; mrr_req = 1; mrr_req_addr = 8'd5; mrr_req_rank = '0;
    tick(2); mrr_req = 0;
    for (int g = 0; g < 2000 && !mr_fatal; g++) tick(1);
    poll_interval = 20'd30; k = n_poll_issue; tick(400);
    expect_true(poll_halted && n_poll_issue == k, "poller ran after a software fatal");
    n_fatal++;
    boot(60); wait_updates(NR, "after fatal reset");

    // 10. reset at every phase of a poll read
    for (int i = 0; i < 60; i++) begin
      boot(30); phy_delay_min = 10; phy_delay_max = 40;
      tick(25 + i * 3);
      do_reset(); n_resets++;
      poll_interval = 20'd30; arb_on = 1;
      wait_updates(NR, "after reset");
    end

    // 11. random: everything at once
    boot(90); traffic_on = 1; ref_random = 1;
    for (int c = 0; c < 60000; c++) begin
      if (c % 1500 == 0 && !mrr_busy && !mrr_req) begin
        cfg_mrr_lane = 5'($urandom);
        poll_interval = 20'(1 + $urandom % 200);
      end
      if (mrr_req && mrr_ready_q) mrr_req = 0;
      if (mr_wr_req && wr_ready_q) mr_wr_req = 0;
      if (!mrr_req && !mrr_busy && $urandom % 120 == 0 && c < 59000) begin
        mrr_req = 1; mrr_req_addr = 8'($urandom); mrr_req_rank = RANK_W'($urandom);
      end
      if (!mr_wr_req && $urandom % 150 == 0 && c < 59000) begin
        mr_wr_req = 1; mr_wr_addr = 8'($urandom); mr_wr_data = 8'($urandom); mr_wr_rank = RANK_W'($urandom);
      end
      tick(1);
    end
    mrr_req = 0; mr_wr_req = 0; traffic_on = 0; ref_random = 0; poll_interval = '0; tick(600);
    expect_true(!poll_busy && !mrr_busy && !mr_wr_busy && !mr_fatal && !rd_unexpected, "not quiet");
    expect_true(n_sw_res >= n_sw_issue - n_fatal, "software reads without results");

    $display("rounds=%0d poll_reads=%0d poll_results=%0d sw_reads=%0d sw_results=%0d sw_writes=%0d",
             n_rounds, n_poll_issue, n_poll_upd, n_sw_issue, n_sw_res, n_wr);
    $display("cas=%0d refresh=%0d held_ack=%0d sw_waited_on_poll=%0d bad_slots=%0d resets=%0d fatal=%0d",
             n_cas, n_refresh, n_held_ack, n_sw_waited, n_err_slots, n_resets, n_fatal);
    if (n_poll_upd < 500 || n_sw_res < 150 || n_wr < 100 || n_cas < 2000 || n_refresh < 100 ||
        n_sw_waited == 0 || n_err_slots == 0 || n_resets < 60 || n_held_ack == 0)
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #6_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_mr_poll_tb
