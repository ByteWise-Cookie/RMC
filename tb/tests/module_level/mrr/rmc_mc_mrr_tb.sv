// rmc_mc_mrr_tb.sv
// Mode-register reads through the whole of rmc_mc_top (4 phases): MR driver, read capture, DQ
// drain tracker, banks and packet schedulers.
//
// The testbench stands in for what does not exist: column commands and refresh (forces
// arb_grant_cas / arb_grant_maint), the PHY and DRAM (returns
// the mode-register burst after a delay, or never) and the refresh engine.
//
// Checks: serialisation and handshakes; rank and 8-bit address at issue; value, rank and one result
// per request; rank closed and DQ quiet at issue; from issue until release no CAS anywhere and no
// ACT or refresh on the target rank; release not before data, t_mrr and the DQ time; timeout is
// sticky and blocks CAS for ever; reset in every driver state.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_mrr_tb -o /tmp/mrr.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/mc/rmc_cmd_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv rtl/mc/rmc_mc_bank_sb.sv \
//     rtl/mc/rmc_bank.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv rtl/mc/rmc_mc_rank_timing.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_mc_top.sv \
//     tb/tests/module_level/mrr/rmc_mc_mrr_tb.sv
//   vvp /tmp/mrr.vvp

`timescale 1ns/1ps

module rmc_mc_mrr_tb;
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

  // ------------------------------------------------------------------ scoreboard
  int errors = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 15) $display("FAIL t=%0t st=%0d %s", $time, int'(dut.u_mrw.state), what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  // DRAM: mode register contents, per rank, address and x8 device
  function automatic logic [7:0] mr_value(input int r, input int a, input int dev);
    return 8'((a * 37) ^ (r * 101) ^ (dev * 53) ^ 8'h5A);
  endfunction

  int  n_rd_req = 0, n_rd_res = 0, n_wr_req = 0, n_wr_issue = 0, n_rd_issue = 0, n_cas = 0;
  int  n_held_ack = 0, n_refresh = 0, n_ref_masked = 0, n_wait_dq = 0, n_both = 0, n_alt = 0;
  int  n_cas_wanted = 0, n_resets = 0, n_fatal = 0, n_slow = 0, n_hi_addr = 0, n_en = 0;
  longint cyc = 0, dq_busy_until = -1, issue_cyc = -1, data_cyc = -1;
  logic outstanding_rd = 0;                 // an MRR has been issued and not yet released
  int   o_rank, o_addr, last_accept_kind = -1;
  logic prev_pending = 0, prev_ack = 0;
  logic [RANK_W+8+8:0] prev_payload;

  function automatic logic rank_closed(input int r);
    rank_closed = 1;
    for (int b = 0; b < NB; b++) if (int'(bstate[r][b]) != 0) rank_closed = 0;
  endfunction

  always @(negedge mclk) begin : mon
    int st;
    logic any_cas, any_cas_rdy_masked;
    #4;
    if (mreset !== 1'b1) disable mon;
    cyc++;
    st = int'(dut.u_mrw.state);
    any_cas = 0;
    for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
      if (e_cas[r][b]) begin
        longint u;
        any_cas = 1; n_cas++;
        u = cyc + (cas_op[r][b] ? t_wr_dq : t_rd_dq);
        if (u > dq_busy_until) dq_busy_until = u;
      end
      if (e_maint[r][b]) n_refresh++;
      if (gm[r][b] && rq[r][b] && gate_mr[r]) n_ref_masked++;
    end

    // issue boundary: payload stable until accepted
    if (prev_pending && !prev_ack) begin
      if (!mr_issue_pending) fail("issue withdrawn before sched_ack");
      else if ({mr_issue_is_read, mr_issue_rank, mr_issue_addr, mr_issue_data} !== prev_payload)
        fail("issue payload changed");
      else n_held_ack++;
    end
    prev_pending = mr_issue_pending; prev_ack = mr_sched_ack;
    prev_payload = {mr_issue_is_read, mr_issue_rank, mr_issue_addr, mr_issue_data};

    if (mr_issue_pending) begin
      if (any_cas) fail("CAS while a mode-register command is pending");
      if (!rank_closed(int'(mr_issue_rank))) fail("MR command with a bank open");
      if (cyc <= dq_busy_until) fail("MR command with data still on DQ");
    end
    if (st == M_GATE && rank_closed(int'(mr_issue_rank)) && cyc <= dq_busy_until) n_wait_dq++;

    if (mr_issue_pending && mr_sched_ack) begin
      if (mr_issue_is_read) begin
        n_rd_issue++;
        if (int'(mr_issue_rank) != o_rank || int'(mr_issue_addr) != o_addr) fail("MRR rank/address at issue");
        if (mr_issue_data !== '0) fail("MRR carries data");
        outstanding_rd = 1; issue_cyc = cyc; data_cyc = -1;
        if (cyc + t_rd_dq > dq_busy_until) dq_busy_until = cyc + t_rd_dq;
      end else n_wr_issue++;
    end

    // while the MRR is outstanding
    if (outstanding_rd && cyc > issue_cyc && st != M_FATAL) begin
      if (st != M_RDATA) begin
        // released: only after the data, t_mrr and the DQ time
        if (data_cyc < 0)                    fail("released before the data");
        if (cyc - issue_cyc < t_mrr)         fail($sformatf("released %0d cycles after issue, t_mrr %0d", cyc - issue_cyc, t_mrr));
        if (cyc <= issue_cyc + t_rd_dq)      fail("released while the MRR burst is on DQ");
        outstanding_rd = 0;
      end else begin
        if (any_cas)                         fail("CAS during an outstanding MRR");
        for (int b = 0; b < NB; b++) begin
          if (e_act[o_rank][b])              fail("ACT on the target rank during MRR");
          if (e_maint[o_rank][b])            fail("refresh on the target rank during MRR");
          if (int'(bstate[o_rank][b]) != 0)  fail("target bank not idle during MRR");
        end
      end
    end
    if (st == M_FATAL && any_cas) fail("CAS after a fatal MRR timeout");
    if (st == M_RDATA || st == M_FATAL)
      for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++)
        if (int'(bstate[r][b]) == 2 && hits_queued[r][b]) n_cas_wanted++;

    if (dfi_rddata_en != '0) begin
      n_en++;
      if (!outstanding_rd && cyc != issue_cyc) fail("rddata_en without an MRR");
    end
    for (int p = 0; p < PHASES; p++)
      if (dfi_rddata_cs[p] !== '1 && dfi_rddata_cs[p] !== ~(NR'(1) << o_rank)) fail("rddata_cs rank");

    // results
    if (mrr_data_valid) begin
      n_rd_res++;
      if (!outstanding_rd) fail("result without an outstanding MRR");
      if (data_cyc >= 0)   fail("two results for one MRR");
      data_cyc = cyc;
      if (int'(mrr_rank) != o_rank) fail("result rank");
      if (mrr_data !== mr_value(o_rank, o_addr, cfg_mrr_lane / 8))
        fail($sformatf("MR%0d = %h expected %h", o_addr, mrr_data, mr_value(o_rank, o_addr, cfg_mrr_lane / 8)));
    end
    if (mrr_error) fail("format error");

    // accepts
    if (mr_wr_req && mr_wr_ready && mrr_req && mrr_ready) fail("both accepted at once");
    if (mr_wr_req && mrr_req && (mr_wr_ready || mrr_ready)) begin
      n_both++;
      if (last_accept_kind >= 0) begin
        if ((mrr_ready ? 1 : 0) == last_accept_kind) fail("no alternation between MRR and MRW");
        else n_alt++;
      end
    end
    if (mrr_req && mrr_ready) begin
      n_rd_req++; last_accept_kind = 1;
      o_rank = int'(mrr_req_rank); o_addr = int'(mrr_req_addr);
      if (mrr_req_addr > 8'd63) n_hi_addr++;
    end
    if (mr_wr_req && mr_wr_ready) begin n_wr_req++; last_accept_kind = 0; end
    if (mr_wr_busy && mrr_busy) fail("MRR and MRW busy together");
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
    for (int dq = 0; dq < 32; dq++) begin
      logic inv; logic [7:0] v;
      inv = dq[0]; v = mr_value(r, a, dq / 8);
      for (int u = 0; u < 16; u++) ui[u][dq] = (u < 8) ? inv : (v[u-8] ^ inv);
    end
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
    dq_busy_until = -1; outstanding_rd = 0; prev_pending = 0; prev_ack = 0; last_accept_kind = -1;
    repeat (3) @(negedge mclk);
    expect_true(!mr_issue_pending && !mrr_busy && !mr_fatal && !mrr_data_valid && !rd_unexpected &&
                gate_mr === '0 && dfi_rddata_en === '0 && dfi_rddata_cs === '1 && !mrr_ready, "reset state");
    mreset = 1; init_done = 1;
    tick(3);
  endtask

  task automatic mrr(input int rank, input int addr);
    int g;
    g = 0;
    mrr_req_rank = RANK_W'(rank); mrr_req_addr = 8'(addr); mrr_req = 1;
    #1;
    while (!mrr_ready && g < LIMIT) begin tick(1); g++; end
    expect_true(mrr_ready, "MRR never accepted");
    tick(1);
    mrr_req = 0;
  endtask

  task automatic wait_result(input int base, input string what);
    int g;
    g = 0;
    while ((n_rd_res == base || mrr_busy) && !mr_fatal && g < LIMIT) begin tick(1); g++; end
    expect_true(n_rd_res == base + 1 && !mrr_busy && !mr_fatal, {what, ": no result"});
  endtask

  task automatic wait_state(input int s, input string what);
    int g;
    g = 0;
    while (int'(dut.u_mrw.state) != s && g < LIMIT) begin tick(1); g++; end
    expect_true(int'(dut.u_mrw.state) == s, {what, ": state not reached"});
  endtask

  int base, k;
  logic mrr_ready_q = 0, wr_ready_q = 0;       // was the request taken on the last edge?
  always @(posedge mclk) begin mrr_ready_q <= mrr_ready & mrr_req; wr_ready_q <= mr_wr_ready & mr_wr_req; end

  initial begin
    // 1. directed: ranks, 8-bit addresses, every lane, both UI orders
    do_reset(); arb_on = 1;
    for (int i = 0; i < 64; i++) begin
      cfg_mrr_lane = 5'(i); cfg_ui_hi_first = 1'(i >> 5);
      base = n_rd_res;
      mrr(i % NR, (i < 4) ? 8'hFE + i % 2 : $urandom % 256);
      wait_result(base, "directed");
    end
    cfg_mrr_lane = '0; cfg_ui_hi_first = 0;

    // 2. repeated reads (the command channel is the core's own and cannot be slowed)
    do_reset(); arb_on = 1;
    for (int i = 0; i < 6; i++) begin base = n_rd_res; mrr(i % NR, 8'(100 + i)); wait_result(base, "slow ack"); end
   

    // 3. open pages and a write still on DQ
    do_reset(); arb_on = 1; traffic_on = 1; t_wr_dq = 40; tick(80); traffic_on = 0;
    base = n_rd_res; mrr(0, 4); wait_result(base, "open pages");
    t_wr_dq = 20;

    // 4. data just inside the timeout, and the longest t_mrr / DQ time
    do_reset(); arb_on = 1; phy_delay_min = 100; phy_delay_max = 105;
    for (int i = 0; i < 4; i++) begin base = n_rd_res; mrr(i % NR, 8'(i)); wait_result(base, "late data"); end
    phy_delay_min = 4; phy_delay_max = 40;
    t_mrr = 14'd90; base = n_rd_res; mrr(0, 7); wait_result(base, "long t_mrr"); t_mrr = 14'd10;
    t_rd_dq = 11'd90; base = n_rd_res; mrr(1 % NR, 7); wait_result(base, "long DQ"); t_rd_dq = 11'd12;

    // 5. refresh requested on the target rank while the MRR is outstanding
    do_reset(); arb_on = 1; phy_delay_min = 60; phy_delay_max = 60;
    base = n_rd_res; mrr(0, 9); wait_state(M_RDATA, "refresh");
    rq[0][3] = 1; k = n_refresh; tick(30);
    expect_true(n_refresh == k && int'(bstate[0][3]) == 0, "refresh held off");
    wait_result(base, "refresh");
    for (int g = 0; g < 40 && n_refresh == k; g++) tick(1);
    expect_true(n_refresh == k + 1, "refresh runs afterwards");
    // and one already running when the MRR is requested
    do_reset(); arb_on = 1; rq[0][17] = 1; wait_state(M_WAITREQ, "idle");
    for (int g = 0; g < 20 && int'(bstate[0][17]) != 4; g++) tick(1);
    base = n_rd_res; mrr(0, 11); tick(3);
    expect_true(!mr_issue_pending, "MRR waits for a running refresh");
    wait_result(base, "after refresh");
    phy_delay_min = 4; phy_delay_max = 40;

    // 6. writes and reads serialised: both held requesting
    do_reset(); arb_on = 1;
    mr_wr_req = 1; mr_wr_addr = 8'hC8; mr_wr_data = 8'h11; mrr_req = 1; mrr_req_addr = 8'd5; mrr_req_rank = '0;
    k = n_wr_req; base = n_rd_req; tick(1200);
    mr_wr_req = 0; mrr_req = 0; tick(300);
    expect_true(n_wr_req - k >= 5 && n_rd_req - base >= 5 &&
                (n_wr_req - k) - (n_rd_req - base) <= 1 && (n_rd_req - base) - (n_wr_req - k) <= 1,
                "writes and reads did not share the driver");

    // 7. missing data: fatal, sticky, no CAS ever again, late data ignored, no more transactions
    do_reset(); arb_on = 1; traffic_on = 1; phy_mute = 1;
    tick(50);
    base = n_rd_res; mrr(0, 4);
    wait_state(M_FATAL, "timeout");
    expect_true(cyc - issue_cyc >= t_mrr_timeout && cyc - issue_cyc <= t_mrr_timeout + 3,
                $sformatf("timeout after %0d cycles", cyc - issue_cyc));
    n_fatal++;
    k = n_cas;
    tick(200);
    expect_true(mr_fatal && !mrr_busy && n_cas == k, "CAS after fatal");
    expect_true(gate_mr === '0 && !mr_issue_pending, "fatal holds more than DQ");
    phy_mute = 0; phy_wait = 0; tick(100);                     // the data arrives after all
    expect_true(n_rd_res == base && mr_fatal && n_cas == k, "late data delivered or CAS released");
    mr_wr_req = 1; mrr_req = 1; tick(100);
    expect_true(!mr_wr_ready && !mrr_ready && !mr_issue_pending && mr_fatal, "accepted after fatal");
    mr_wr_req = 0; mrr_req = 0;
    traffic_on = 0; rq[0][0] = 0; rq[0][31] = 1; k = n_refresh;
    for (int g = 0; g < 200 && n_refresh == k; g++) tick(1);
    n_fatal++;
    // a reset recovers
    do_reset(); arb_on = 1;
    base = n_rd_res; mrr(0, 33); wait_result(base, "after fatal");

    // 8. reset in every driver state
    begin
      int states[7];
      states[0] = M_GATE; states[1] = M_ISSUE; states[2] = M_TMRD; states[3] = M_DONE;
      states[4] = M_RDATA; states[5] = M_FATAL; states[6] = M_WAITREQ;
      for (int i = 0; i < 7; i++) for (int kind = 0; kind < 2; kind++) begin
        if ((states[i] == M_TMRD && kind == 1) || (states[i] == M_RDATA && kind == 0) ||
            (states[i] == M_FATAL && kind == 0)) continue;
        do_reset(); arb_on = 1;
        if (states[i] == M_FATAL) phy_mute = 1;
        phy_delay_min = 30; phy_delay_max = 30;
        if (states[i] != M_WAITREQ) begin
          if (kind == 1) mrr(0, 8'h55);
          else begin mr_wr_req = 1; mr_wr_addr = 8'h66; tick(1); mr_wr_req = 0; end
        end
        wait_state(states[i], "reset target");
        if (states[i] == M_RDATA) tick($urandom % 20);
        do_reset(); arb_on = 1; n_resets++;
        base = n_rd_res; mrr(1 % NR, 8'hAA); wait_result(base, "after reset");
      end
    end
    phy_delay_min = 4; phy_delay_max = 40;

    // 9. random: traffic, refresh, MRR and MRW at once
    do_reset(); arb_on = 1; traffic_on = 1; ref_random = 1;
    for (int c = 0; c < 60000; c++) begin
      if (c % 2000 == 0 && !mrr_busy && !mrr_req) begin
        cfg_mrr_lane = 5'($urandom);
        t_mrr = 14'(1 + $urandom % 30); t_rd_dq = 11'(1 + $urandom % 40); t_wr_dq = 11'(1 + $urandom % 60);
      end
      if (mrr_req && mrr_ready_q) mrr_req = 0;
      if (mr_wr_req && wr_ready_q) mr_wr_req = 0;
      if (!mrr_req && $urandom % 50 == 0 && c < 59000) begin
        mrr_req = 1; mrr_req_addr = 8'($urandom); mrr_req_rank = RANK_W'($urandom);
      end
      if (!mr_wr_req && $urandom % 80 == 0 && c < 59000) begin
        mr_wr_req = 1; mr_wr_addr = 8'($urandom); mr_wr_data = 8'($urandom); mr_wr_rank = RANK_W'($urandom);
      end
      tick(1);
    end
    mrr_req = 0; mr_wr_req = 0; traffic_on = 0; ref_random = 0; tick(600);
    expect_true(!mrr_busy && !mr_wr_busy && !mr_fatal && !rd_unexpected, "random: not quiet at the end");

    $display("mrr: accepted=%0d issued=%0d results=%0d hi_addr=%0d  mrw: accepted=%0d issued=%0d",
             n_rd_req, n_rd_issue, n_rd_res, n_hi_addr, n_wr_req, n_wr_issue);
    $display("cas=%0d refresh=%0d ref_masked=%0d dq_wait=%0d held_ack=%0d both=%0d alternated=%0d",
             n_cas, n_refresh, n_ref_masked, n_wait_dq, n_held_ack, n_both, n_alt);
    $display("cas_wanted_during_mrr=%0d resets=%0d rddata_en_cycles=%0d", n_cas_wanted, n_resets, n_en);
    if (n_rd_res < 300 || n_wr_issue < 150 || n_cas < 2000 || n_refresh < 100 || n_ref_masked == 0 ||
        n_wait_dq == 0 || n_held_ack == 0 || n_alt < 20 || n_cas_wanted == 0 || n_resets < 11 ||
        n_hi_addr < 100)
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

endmodule : rmc_mc_mrr_tb
