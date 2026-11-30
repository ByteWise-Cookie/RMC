// rmc_cif_mc_bridge_contract_tb.sv
// The bridge's two contracts, on channel 0, both directions at once:
//   completion bound  the completion FIFO does not overflow while every outstanding request owns a
//                     different one of the 64 slots, even with the slot reused as early as possible
//                     and a completion in the cycle after the MC receives the request
//   reset             both resets together (idle and under traffic) leaves the bridge clean;
//                     ONE reset alone is UNSUPPORTED: the test shows the stale traffic it causes
// Icarus and Verilator. The "ASSERT FAIL" lines are expected after the markers that say so.
//
//   iverilog -g2012 -s rmc_cif_mc_bridge_contract_tb -o tb.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/utils/rmc_async_fifo.sv rtl/utils/rmc_sram.sv rtl/utils/rmc_master_reset.sv \
//     rtl/rmc_cif_mc_bridge.sv tb/tests/module_level/cif_mc_bridge/rmc_cif_mc_bridge_contract_tb.sv
//   vvp tb.vvp

`timescale 1ns/1ns

// One direction. A request is two lines: rob_index r holds slots 2r and 2r+1, and both are free
// again the moment its second completion arrives.
module ct_dir
  import rmc_cfg_pkg::*;
#(
  localparam int PKT_W = 5 + 6 + DADDR_W
)(
  input  logic                          aclk,
  input  logic                          aresetn,
  input  logic                          mclk,
  input  logic                          mreset,
  input  logic                          mc_take,      // MC accepts requests
  input  logic                          mc_release,   // complete queued ones, oldest first, from the
                                                      // cycle after the handshake
  input  logic                          mc_random,    // randomise take and release
  output logic                          req_valid,
  input  logic                          req_ready,
  output logic [4:0]                    req_rob,
  output logic [DADDR_W-1:0]            req_daddr,
  output logic [5:0]                    req_slot,
  input  logic                          cmpl_valid,
  input  logic [4:0]                    cmpl_rob,
  input  logic [N_RANKS-1:0]            pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0] pkt,
  output logic [N_RANKS-1:0]            tcam_ready,
  output logic                          mc_cmpl_valid,
  output logic [4:0]                    mc_cmpl_rob
);

  // set by the test
  int budget = 0;                    // lines the CIF may still send
  int rogue = 0;                     // lines to send that ignore slot ownership

  // monitors: never reset, so that stale traffic around a reset is seen
  int n_sent = 0, n_dlv = 0, n_cmpl = 0;
  logic [DADDR_W-1:0] dlv_log [16];

  logic busy [32];
  int   done_cnt [32];
  int   rob, line;
  logic offering, is_rogue;
  logic [DADDR_W-1:0] seq = '0;

  wire pop = |(pkt_valid & tcam_ready);

  // flops hold no defined value until the first reset has been applied (Verilator starts them at 0,
  // which reads as "not empty"), so the monitors start inside that first reset
  logic armed = 0;
  initial begin
    #100;
    armed = 1;
  end

  always @(posedge aclk) begin
    if (armed && cmpl_valid) n_cmpl++;
    if (aresetn && req_valid && req_ready) begin
      n_sent++;
      offering = 1'b0;
      if (!is_rogue) line = line + 1;
    end
    if (aresetn && cmpl_valid && busy[cmpl_rob]) begin
      done_cnt[cmpl_rob]++;
      if (done_cnt[cmpl_rob] == 2) busy[cmpl_rob] = 1'b0;
    end
  end

  always @(negedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      req_valid = 0; offering = 0; is_rogue = 0; rob = 0; line = 0;
      for (int i = 0; i < 32; i++) busy[i] = 1'b0;
    end else begin
      if (line == 2) begin line = 0; rob = (rob + 1) % 32; end
      if (!offering) begin
        if (rogue > 0) begin
          rogue--; is_rogue = 1; offering = 1;
          req_rob = 0; req_slot = 0; seq++; req_daddr = seq;
        end else if (budget > 0 && (line == 1 || !busy[rob])) begin
          if (line == 0) begin busy[rob] = 1'b1; done_cnt[rob] = 0; end
          budget--; is_rogue = 0; offering = 1;
          req_rob = 5'(rob); req_slot = 6'(2 * rob + line);
          seq++; req_daddr = seq;
          req_daddr[DADDR_W-1] = seq[1];             // alternate the ranks
        end
      end
      req_valid = offering;
    end
  end

  // MC
  logic [4:0] q [256];
  int q_wr, q_rd;
  logic       take_now, push_q;
  logic [4:0] push_rob;

  assign tcam_ready    = {N_RANKS{take_now}};
  assign mc_cmpl_valid = push_q;
  assign mc_cmpl_rob   = push_rob;

  always @(posedge mclk) begin
    if (armed && pop) begin
      dlv_log[n_dlv % 16] = pkt[0][DADDR_W-1:0];
      n_dlv++;
      if (mreset) begin q[q_wr % 256] = pkt[0][PKT_W-1 -: 5]; q_wr++; end
    end
  end

  always @(negedge mclk or negedge mreset) begin
    if (!mreset) begin
      q_wr = 0; q_rd = 0; push_q = 0; take_now = 0;
    end else begin
      take_now = mc_take && (!mc_random || ($urandom % 3 != 0));
      push_q = 0;
      if (mc_release && q_rd != q_wr && (!mc_random || ($urandom % 2 == 0))) begin
        push_q = 1; push_rob = q[q_rd % 256]; q_rd++;
      end
    end
  end

endmodule : ct_dir


module rmc_cif_mc_bridge_contract_tb
  import rmc_cfg_pkg::*;
;
  localparam int PKT_W = 5 + 6 + DADDR_W;

  logic aclk = 0, mclk = 0, arst_n = 0;
  logic m_aresetn, m_mreset, kill_a = 0, kill_m = 0;
  wire  aresetn = m_aresetn & ~kill_a;       // kill_* assert one reset alone
  wire  mreset  = m_mreset  & ~kill_m;
  int   ha = 5, hm = 7;
  logic aclk_en = 1;
  always begin #(ha); aclk = aclk_en ? ~aclk : 1'b0; end
  always begin #(hm); mclk = ~mclk; end

  rmc_master_reset u_rst (.arst_n(arst_n), .mclk(mclk), .aclk(aclk), .mreset(m_mreset),
                          .aresetn(m_aresetn));

  logic mc_take = 0, mc_release = 0, mc_random = 0;

  logic rv, rr, wv, wr, rcv, wcv, mrv, mwv;
  logic [4:0] rrob, wrob, rcrob, wcrob, mrrob, mwrob;
  logic [DADDR_W-1:0] rda, wda;
  logic [5:0] rsl, wsl;
  logic [N_CH-1:0] rd_ready, wr_ready, rd_cv, wr_cv, rd_ce, wr_ce, ovf;
  logic [N_CH-1:0][4:0] rd_crob, wr_crob;
  logic [N_CH-1:0][N_RANKS-1:0]            rdp_v, wrp_v, rdp_r, wrp_r;
  logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0] rdp, wrp;
  logic [N_RANKS-1:0] rd_take, wr_take;

  assign rr = rd_ready[0];   assign wr = wr_ready[0];
  assign rcv = rd_cv[0];     assign wcv = wr_cv[0];
  assign rcrob = rd_crob[0]; assign wcrob = wr_crob[0];
  assign rdp_r = (N_CH * N_RANKS)'(rd_take);
  assign wrp_r = (N_CH * N_RANKS)'(wr_take);

  // channel 0 is driven, the others stay idle
  rmc_cif_mc_bridge u_dut (
    .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
    .async_mc_rd_req_valid(N_CH'(rv)), .async_mc_rd_req_ready(rd_ready),
    .async_mc_rd_req_rob_index((N_CH*5)'(rrob)), .async_mc_rd_req_daddr((N_CH*DADDR_W)'(rda)),
    .async_mc_rd_req_slot((N_CH*6)'(rsl)),
    .async_mc_wr_req_valid(N_CH'(wv)), .async_mc_wr_req_ready(wr_ready),
    .async_mc_wr_req_rob_index((N_CH*5)'(wrob)), .async_mc_wr_req_daddr((N_CH*DADDR_W)'(wda)),
    .async_mc_wr_req_slot((N_CH*6)'(wsl)),
    .async_mc_rd_cmpl_valid(rd_cv), .async_mc_rd_cmpl_rob_index(rd_crob),
    .async_mc_rd_cmpl_err(rd_ce),
    .async_mc_wr_cmpl_valid(wr_cv), .async_mc_wr_cmpl_rob_index(wr_crob),
    .async_mc_wr_cmpl_err(wr_ce),
    .wdb_we('0), .wdb_addr('0), .wdb_din('0), .wdb_dstrb('0),
    .rdb_re('0), .rdb_addr('0), .rdb_dout(),
    .rd_pkt_valid(rdp_v), .rd_pkt(rdp), .rd_tcam_ready(rdp_r),
    .wr_pkt_valid(wrp_v), .wr_pkt(wrp), .wr_tcam_ready(wrp_r),
    .mc_wdb_re('0), .mc_wdb_raddr('0), .mc_wdb_rdata(), .mc_wdb_rstrb(),
    .mc_rdb_we('0), .mc_rdb_waddr('0), .mc_rdb_wdata('0),
    .mc_rd_cmpl_valid(N_CH'(mrv)), .mc_rd_cmpl_rob_index((N_CH*5)'(mrrob)), .mc_rd_cmpl_err('0),
    .mc_wr_cmpl_valid(N_CH'(mwv)), .mc_wr_cmpl_rob_index((N_CH*5)'(mwrob)), .mc_wr_cmpl_err('0),
    .cmpl_overflow(ovf)
  );

  ct_dir u_r (
    .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
    .mc_take(mc_take), .mc_release(mc_release), .mc_random(mc_random),
    .req_valid(rv), .req_ready(rr), .req_rob(rrob), .req_daddr(rda), .req_slot(rsl),
    .cmpl_valid(rcv), .cmpl_rob(rcrob), .pkt_valid(rdp_v[0]), .pkt(rdp[0]), .tcam_ready(rd_take),
    .mc_cmpl_valid(mrv), .mc_cmpl_rob(mrrob)
  );
  ct_dir u_w (
    .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
    .mc_take(mc_take), .mc_release(mc_release), .mc_random(mc_random),
    .req_valid(wv), .req_ready(wr), .req_rob(wrob), .req_daddr(wda), .req_slot(wsl),
    .cmpl_valid(wcv), .cmpl_rob(wcrob), .pkt_valid(wrp_v[0]), .pkt(wrp[0]), .tcam_ready(wr_take),
    .mc_cmpl_valid(mwv), .mc_cmpl_rob(mwrob)
  );

  // completion FIFO fill as its write side sees it (pops arrive late)
  function automatic int g2b(input logic [6:0] g);
    logic [6:0] b;
    b[6] = g[6];
    for (int i = 5; i >= 0; i--) b[i] = b[i+1] ^ g[i];
    return int'(b);
  endfunction
  int max_seen = 0;
  always @(posedge mclk)
    if (mreset && mrv) begin
      int occ;
      occ = (int'(u_dut.g_ch[0].u_rd.u_cmpl_fifo.wbin)
             - g2b(u_dut.g_ch[0].u_rd.u_cmpl_fifo.rgray_at_w) + 128) % 128 + 1;
      if (occ > max_seen) max_seen = occ;
    end

  int errors = 0;
  task automatic check(input logic ok, input string msg);
    if (ok !== 1'b1) begin errors++; $display("FAIL @%0t: %s", $time, msg); end
  endtask

  function automatic int sva_total();
    int t;
    t = 0;
    for (int c = 0; c < N_CH; c++) t += u_dut.sim_chk_rd[c] + u_dut.sim_chk_wr[c];
    return t;
  endfunction

  task automatic mc_mode(input logic take, input logic rel, input logic rnd);
    @(negedge mclk);
    mc_take = take; mc_release = rel; mc_random = rnd;
  endtask

  task automatic both_reset;
    u_r.budget = 0; u_w.budget = 0; u_r.rogue = 0; u_w.rogue = 0;
    arst_n = 0; aclk_en = 1;
    #400;
    @(negedge mclk); arst_n = 1;
    wait (m_aresetn === 1'b1);
    repeat (4) @(posedge aclk);
  endtask

  // exactly n new lines each way, all delivered, completed and consumed
  task automatic traffic(input int n, input string what);
    int d_r, d_w, c_r, c_w;
    mc_mode(1, 1, 0);
    d_r = u_r.n_dlv; d_w = u_w.n_dlv; c_r = u_r.n_cmpl; c_w = u_w.n_cmpl;
    u_r.budget = n; u_w.budget = n;
    #5000;
    check(u_r.n_dlv - d_r == n && u_w.n_dlv - d_w == n, {what, ": requests delivered"});
    check(u_r.n_cmpl - c_r == n && u_w.n_cmpl - c_w == n, {what, ": completions consumed"});
    for (int i = 0; i < n && i < 16; i++) begin        // fresh addresses, nothing replayed
      check(u_r.dlv_log[(u_r.n_dlv - 1 - i) % 16][DADDR_W-2:0] == (DADDR_W-1)'(u_r.seq - i),
            {what, ": stale or reordered read request"});
    end
  endtask

  task automatic expect_quiet(input string what);
    int d_r, d_w, c_r, c_w;
    mc_mode(1, 0, 0);
    d_r = u_r.n_dlv; d_w = u_w.n_dlv; c_r = u_r.n_cmpl; c_w = u_w.n_cmpl;
    #3000;
    check(u_r.n_dlv == d_r && u_w.n_dlv == d_w, {what, ": stale request after reset"});
    check(u_r.n_cmpl == c_r && u_w.n_cmpl == c_w, {what, ": stale completion after reset"});
    check(ovf === '0, {what, ": overflow after reset"});
  endtask

  int s0, d_r, d_w, c_r, c_w, lines0;
  logic [DADDR_W-1:0] old_addr [4];

  initial begin
    both_reset;

    // ---------------- completion bound: all 64 slots of both directions outstanding at once
    mc_mode(1, 0, 0);
    u_r.budget = 64; u_w.budget = 64;
    #6000;
    check(u_r.n_dlv == 64 && u_w.n_dlv == 64, "64 requests per direction with the MC");
    @(negedge aclk); aclk_en = 0;              // CIF consumes nothing
    mc_mode(1, 1, 0);
    repeat (80) @(negedge mclk);
    check(u_dut.g_ch[0].u_rd.u_cmpl_fifo.wfull === 1'b1 &&
          u_dut.g_ch[0].u_wr.u_cmpl_fifo.wfull === 1'b1, "both completion FIFOs exactly full");
    check(ovf === '0, "64 completions must fit");
    aclk_en = 1;
    #3000;
    check(u_r.n_cmpl == 64 && u_w.n_cmpl == 64, "all 64 completions delivered");
    check(max_seen == 64, "occupancy reached the bound");

    // ---------------- slot reused as early as possible, completion in the delivery cycle
    for (int k = 0; k < 6; k++) begin
      case (k)
        0: begin ha = 1;  hm = 20; end
        1: begin ha = 20; hm = 1;  end
        2: begin ha = 5;  hm = 5;  end
        3: begin ha = 5;  hm = 7;  end
        4: begin ha = 13; hm = 3;  end
        default: begin ha = 3; hm = 13; end
      endcase
      both_reset;
      lines0 = u_r.n_cmpl;
      mc_mode(1, 1, 0);                     // complete at once
      u_r.budget = 4000; u_w.budget = 4000;
      #40000;
      mc_mode(1, 1, 1);                     // queued, random release
      #40000;
      mc_mode(1, 0, 0);                     // pile up, then release in one run
      #4000;
      mc_mode(1, 1, 0);
      #20000;
      u_r.budget = 0; u_w.budget = 0;
      #20000;
      check(u_r.n_cmpl - lines0 > 1000, "too little reuse");
      check(u_r.n_sent == u_r.n_cmpl && u_w.n_sent == u_w.n_cmpl, "a completion is missing");
      check(ovf === '0, "overflow under legal slot reuse");
    end
    ha = 5; hm = 7;
    check(max_seen <= 64, "write-side occupancy above the FIFO depth");
    check(sva_total() == 0, "assertion during legal traffic");
    $display("completion bound: %0d lines, highest write-side occupancy %0d of 64",
             u_r.n_sent + u_w.n_sent, max_seen);

    // ---------------- a 65th outstanding request breaks A2 and must be caught
    both_reset;
    $display("negative test, 65 outstanding: ASSERT FAIL lines expected");
    mc_mode(1, 0, 0);
    s0 = sva_total();
    u_r.budget = 64;
    #6000;
    check(sva_total() == s0, "64 outstanding is legal");
    u_r.rogue = 1;
    #1000;
    // slot reused + more than 64 outstanding, on the CIF view and again on the MC view
    check(sva_total() - s0 == 4, "65th outstanding request not caught");

    // ---------------- reset, both together, idle
    both_reset;
    traffic(4, "before idle reset");
    s0 = sva_total();
    both_reset;
    expect_quiet("idle reset");
    traffic(8, "after idle reset");
    check(sva_total() == s0, "assertion around an idle reset");

    // ---------------- reset, both together, with entries in both FIFOs
    both_reset;
    mc_mode(1, 0, 0);
    u_r.budget = 40; u_w.budget = 40;
    #3000;                                     // MC owns 40, none completed
    @(negedge aclk); aclk_en = 0;
    mc_mode(1, 1, 0);
    repeat (6) @(negedge mclk);                // some completions now wait in the FIFO
    mc_mode(0, 0, 0);
    aclk_en = 1; u_r.budget = 20; u_w.budget = 20;
    repeat (2) @(posedge aclk);
    aclk_en = 0;                               // freeze with requests waiting too
    check(u_dut.g_ch[0].u_rd.u_cmpl_fifo.wbin !== u_dut.g_ch[0].u_rd.u_cmpl_fifo.rbin,
          "setup: completion FIFO should hold entries");
    aclk_en = 1;
    repeat (12) @(posedge aclk);
    check(u_dut.g_ch[0].u_rd.u_req_fifo.wbin !== u_dut.g_ch[0].u_rd.u_req_fifo.rbin,
          "setup: request FIFO should hold entries");
    mc_mode(1, 1, 0);                       // traffic running when reset hits
    u_r.budget = 20; u_w.budget = 20;
    repeat (3) @(negedge mclk);
    s0 = sva_total();
    both_reset;
    expect_quiet("reset under traffic");
    traffic(8, "after reset under traffic");
    check(sva_total() == s0, "assertion around a reset under traffic");

    // ---------------- UNSUPPORTED: aresetn alone
    both_reset;
    traffic(4, "before aresetn-only");
    mc_mode(1, 0, 0);                       // MC takes what appears, completes nothing
    $display("UNSUPPORTED, aresetn alone: ASSERT FAIL lines expected");
    d_r = u_r.n_dlv; d_w = u_w.n_dlv; c_r = u_r.n_cmpl; c_w = u_w.n_cmpl;
    s0 = sva_total();
    @(negedge aclk); kill_a = 1;
    #400; kill_a = 0;
    #4000;
    $display("  read: %0d requests the CIF never sent, %0d completions repeated",
             u_r.n_dlv - d_r, u_r.n_cmpl - c_r);
    $display("  write: %0d requests the CIF never sent, %0d completions repeated",
             u_w.n_dlv - d_w, u_w.n_cmpl - c_w);
    // request FIFO: 2*8 - 4 leftover entries replayed. completion FIFO: the 4 consumed ones again
    check(u_r.n_dlv - d_r == 12 && u_w.n_dlv - d_w == 12, "aresetn-only: phantom requests");
    check(u_r.n_cmpl - c_r == 4 && u_w.n_cmpl - c_w == 4, "aresetn-only: repeated completions");
    check(sva_total() > s0, "aresetn-only: not noticed by the assertions");
    both_reset;
    expect_quiet("both resets after aresetn-only");
    traffic(4, "both resets after aresetn-only");

    // ---------------- UNSUPPORTED: mreset alone
    both_reset;
    traffic(4, "before mreset-only");
    for (int i = 0; i < 4; i++) old_addr[i] = u_r.dlv_log[(u_r.n_dlv - 4 + i) % 16];
    mc_mode(1, 0, 0);
    $display("UNSUPPORTED, mreset alone: ASSERT FAIL lines expected");
    d_r = u_r.n_dlv; d_w = u_w.n_dlv; c_r = u_r.n_cmpl; c_w = u_w.n_cmpl;
    s0 = sva_total();
    @(negedge mclk); kill_m = 1;
    #400; kill_m = 0;
    #6000;
    $display("  read: %0d old requests replayed, %0d completions the MC never sent",
             u_r.n_dlv - d_r, u_r.n_cmpl - c_r);
    $display("  write: %0d old requests replayed, %0d completions the MC never sent",
             u_w.n_dlv - d_w, u_w.n_cmpl - c_w);
    check(u_r.n_dlv - d_r == 4 && u_w.n_dlv - d_w == 4, "mreset-only: replayed requests");
    for (int i = 0; i < 4; i++)
      check(u_r.dlv_log[(d_r + i) % 16] == old_addr[i], "mreset-only: replay is the old requests");
    // completion FIFO: read pointer at 4 of 128, write pointer back at 0
    check(u_r.n_cmpl - c_r == 124 && u_w.n_cmpl - c_w == 124, "mreset-only: phantom completions");
    check(sva_total() > s0, "mreset-only: not noticed by the assertions");
    both_reset;
    expect_quiet("both resets after mreset-only");
    traffic(4, "both resets after mreset-only");

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #3000000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_cif_mc_bridge_contract_tb
