// rmc_mc_subsys_tb.sv
// INIT integration: APB kick -> rmc_init -> APB status, and the scheduler grant gate in every
// channel's core. ACT and PRE come from each core's arbiter. The testbench forces the tied-off
// CAS and maintenance hooks to "grant whatever is ready" for the whole run, including before and
// during initialization, so only the init_done gate can stop a command. Also checks that the DFI
// command pins belong to rmc_init until init_done and to the cores afterwards.
//
// The CK-level DFI sequence itself is checked by tb/tests/module_level/init.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_subsys_tb -o /tmp/subsys.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/mc/rmc_cmd_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv rtl/mc/rmc_mc_bank_sb.sv \
//     rtl/mc/rmc_bank.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv rtl/mc/rmc_mc_rank_timing.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_mc_top.sv \
//     rtl/csr_config/rmc_csr.sv rtl/mc/rmc_init_cmd.sv rtl/mc/rmc_init.sv rtl/mc/rmc_mc_subsys.sv \
//     tb/tests/module_level/subsys/rmc_mc_subsys_tb.sv
//   vvp /tmp/subsys.vvp

`timescale 1ns/1ps

module rmc_mc_subsys_tb;
  import rmc_cfg_pkg::*;

  localparam int NC = N_CH, NR = N_RANKS, NB = N_BANK, PHASES = 4;
  localparam int PKT_W = 5 + 6 + DADDR_W;
  localparam int R_KICK = 'h0000, R_STATUS = 'h000C;

  logic mclk = 0, mreset = 0, presetn = 0;
  always #5 mclk = ~mclk;

  logic        psel = 0, penable = 0, pwrite = 0, pready, pslverr;
  logic [12:0] paddr = '0;
  logic [31:0] pwdata = '0, prdata;
  logic [23:0] t_phy_timeout = 24'd300, t_init1 = 24'd40, t_init3 = 24'd60, t_init4 = 24'd10,
               t_xpr = 24'd12, t_init_mrd = 24'd4, t_dllk = 24'd20, t_zqcal = 24'd30, t_zqlat = 24'd6;
  logic [3:0]       dllk_code = '0;
  logic [4:0]       mr_count = 5'd2;
  logic [15:0][7:0] mr_addr = '0, mr_data = '0;
  logic        init_done, init_error;
  logic [NC-1:0]                       dfi_init_start, dfi_init_complete = '0, dfi_2n_mode, dfi_dram_clk_disable;
  logic [NC-1:0][NR-1:0]               dfi_reset_n;
  logic [NC-1:0][PHASES-1:0][NR-1:0]   dfi_cs;
  logic [NC-1:0][PHASES-1:0][13:0]     dfi_address;
  logic [1:0]  dfi_cmd_freq_ratio, dfi_data_freq_ratio;
  logic        csr_mr_wr_req, csr_mr_wr_require_idle;
  logic        csr_mr_wr_ready = 0, csr_mr_wr_busy = 0, csr_mr_wr_done = 0, csr_mr_wr_error = 0;
  logic [7:0]  csr_mr_wr_addr;
  logic [7:0]  csr_mr_wr_data;
  logic [RANK_W-1:0] csr_mr_wr_rank;
  logic [NC-1:0][NR-1:0]               rd_pkt_valid, wr_pkt_valid, rd_tcam_ready, wr_tcam_ready;
  logic [NC-1:0][NR-1:0][PKT_W-1:0]    rd_pkt, wr_pkt;
  logic [NC-1:0][NR-1:0]               out_valid, out_is_read;
  logic [NC-1:0][NR-1:0][PKT_W-1:0]    out_packet;
  logic [NC-1:0][NR-1:0][NB-1:0]       out_bank_vector;
  logic [10:0] t_rd_dq = 11'd8, t_wr_dq = 11'd8;
  logic [NC-1:0][NR-1:0][NB-1:0]       ref_req = '0, ref_done = '0;
  logic [13:0] t_mrd = 14'd4;
  logic [NC-1:0] mr_wr_req = '0, mr_wr_ready, mr_wr_require_idle = '0, mr_wr_busy, mr_wr_done, mr_wr_error;
  logic [NC-1:0][7:0]         mr_wr_addr = '0, mr_issue_addr;
  logic [NC-1:0][7:0]         mr_wr_data = '0, mr_issue_data;
  logic [NC-1:0][RANK_W-1:0]  mr_wr_rank = '0, mr_issue_rank;
  logic [NC-1:0][NR-1:0]      gate_pwr = '0, gate_mr, rank_idle;
  logic [NC-1:0]              mr_issue_pending, dq_drained;

  // MRR side held idle: covered by tb/tests/module_level/mrr
  logic [NC-1:0]              mr_issue_is_read, mrr_req = '0, mrr_ready, mrr_busy, mrr_data_valid;
  logic [NC-1:0][7:0]         mrr_req_addr = '0, mrr_data;
  logic [NC-1:0][RANK_W-1:0]  mrr_req_rank = '0, mrr_rank;
  logic [NC-1:0]              mrr_error, mr_fatal, rd_unexpected;
  logic [13:0]                t_mrr = 14'd8;
  logic [19:0]                t_mrr_timeout = 20'd1000;
  logic [7:0]                 t_rddata_en = 8'd4, t_rddata_cs = 8'd0, t_rddata_cs_len = 8'd0;
  logic [NC-1:0][4:0]         cfg_mrr_lane = '0;
  logic                       cfg_ui_hi_first = 0;
  logic [NC-1:0][3:0]         dfi_rddata_en;
  logic [NC-1:0][3:0][NR-1:0] dfi_rddata_cs;
  logic [NC-1:0][3:0][63:0]   dfi_rddata = '0;
  logic [NC-1:0][3:0][3:0]    dfi_rddata_valid = '0;

  // MR polling off here (the CSR interval resets to 0): see tb/tests/module_level/mr_poll
  logic [7:0]                       cfg_poll_mr_addr = 8'd4;
  logic [NR-1:0]                    cfg_poll_rank_en = '1;
  logic [7:0]                       cfg_poll_dev_en = '1;
  logic [NC-1:0][7:0][4:0]          cfg_poll_lane = '0;
  logic [NC-1:0]                    poll_busy, poll_halted, poll_update;
  logic [NC-1:0][NR-1:0][7:0][7:0]  poll_data;
  logic [NC-1:0][NR-1:0][7:0]       poll_valid, poll_err, poll_mr_addr;
  logic [NC-1:0][RANK_W-1:0]        poll_update_rank;

  // command issue: ACT enabled, with CAS (and refresh) stand-ins forced where noted
  logic                     cfg_act_enable = 1;
  logic [10:0]              t_rcd = 3, t_rp = 3, t_ras = 6, t_rtp = 2, t_wr = 8;
  logic [7:0]               t_rrd_s = 2, t_rrd_l = 3, t_faw = 10, t_ccd_s = 2, t_ccd_l = 3, t_ccd_l_wr = 8,
                            t_rtw = 4, t_wtr_s = 9, t_wtr_l = 12, t_cs_rr = 3, t_cs_ww = 3,
                            t_cs_rw = 4, t_cs_wr = 4;

  rmc_mc_subsys dut (.*);

  logic [PKT_W-1:0] s_pkt [NC][NR][2];           // packet shadows: [channel][rank][read/write]
  logic             s_val [NC][NR][2];
  for (genvar c = 0; c < NC; c++) begin : s_c
    for (genvar r = 0; r < NR; r++) begin : s_r
      initial begin s_val[c][r][0] = 0; s_val[c][r][1] = 0; s_pkt[c][r][0] = '0; s_pkt[c][r][1] = '0; end
      always @* begin
        rd_pkt[c][r] = s_pkt[c][r][0]; rd_pkt_valid[c][r] = s_val[c][r][0];
        wr_pkt[c][r] = s_pkt[c][r][1]; wr_pkt_valid[c][r] = s_val[c][r][1];
      end
    end
  end
  task automatic idle_intake();
    for (int c = 0; c < NC; c++) for (int r = 0; r < NR; r++) begin s_val[c][r][0] = 0; s_val[c][r][1] = 0; end
  endtask

  // ------------------------------------------------------------------ stand-in arbiter and monitor
  int errors = 0, early_rdy = 0, early_grant = 0, n_act[NC], n_cas[NC], n_pre[NC];
  logic ref_gm_early = 0;

  for (genvar c = 0; c < NC; c++) begin : w_c
    for (genvar r = 0; r < NR; r++) begin : w_r
      for (genvar b = 0; b < NB; b++) begin : w_b
        logic f_act = 0, f_cas = 0, f_pre = 0, f_maint = 0;
        initial begin
          force dut.g_ch[c].u_mc.g_rank[r].g_bank[b].arb_grant_cas   = f_cas;
          force dut.g_ch[c].u_mc.g_rank[r].g_bank[b].arb_grant_maint = f_maint;
        end
        always @(negedge mclk) begin
          #1;
          f_act = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.act_rdy;
          f_cas = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.cas_rdy;
          f_pre = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.pre_rdy;
          f_maint = ref_req[c][r][b];
          #2;
          if (mreset) begin
            if (!init_done) begin
              if (f_act) early_rdy++;
              if (dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_act ||
                  dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_cas ||
                  dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_pre ||
                  dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_maint) early_grant++;
              if (int'(dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.state) != 0) early_grant++;
            end
            if (dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_act) n_act[c]++;
            if (dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_cas) n_cas[c]++;
            if (dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_pre) n_pre[c]++;
          end
        end
      end
    end
  end

  // pin ownership
  int n_core_cmd = 0;
  always @(negedge mclk) begin
    #3;
    if (mreset) begin
      if (!init_done) begin
        if (dfi_cs !== dut.init_cs || dfi_address !== dut.init_addr) fail("pins not INIT's before init_done");
        if (dut.core_cs !== '1) fail("core drives a command before init_done");
      end else begin
        if (dfi_cs !== dut.core_cs || dfi_address !== dut.core_addr) fail("pins not the cores' after init_done");
        if (dut.core_cs !== '1) n_core_cmd++;
      end
    end
  end

  // PHY: complete a few cycles after start, unless disabled
  logic phy_on = 1;
  int   phy_cnt = 0;
  always @(posedge mclk or negedge mreset) begin
    if (!mreset) begin dfi_init_complete <= '0; phy_cnt <= 0; end
    else if (phy_on && (dfi_init_start != '0 || phy_cnt != 0)) begin
      if (phy_cnt < 25) phy_cnt <= phy_cnt + 1;
      else dfi_init_complete <= '1;
    end
  end

  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL t=%0t %s", $time, what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask
  task automatic tick(input int n = 1); repeat (n) @(negedge mclk); endtask

  task automatic apb(input logic write, input int addr, input logic [31:0] data, output logic [31:0] rd);
    psel = 1; penable = 0; pwrite = write; paddr = 13'(addr); pwdata = data;
    tick(1); penable = 1; #4 rd = prdata; expect_true(!pslverr, "pslverr");
    tick(1); psel = 0; penable = 0;
  endtask

  task automatic do_reset();
    mreset = 0; presetn = 0; psel = 0; penable = 0; idle_intake(); mr_wr_req = '0;
    tick(3); mreset = 1; presetn = 1; tick(8);
  endtask

  // one read and one write per channel and rank, each to its own bank
  task automatic send_traffic();
    for (int d = 0; d < 2; d++) begin
      for (int c = 0; c < NC; c++) for (int r = 0; r < NR; r++) begin
        logic [PKT_W-1:0] p;
        p = {5'(d), 6'(d), RANK_W'(r), BANK_W'(3 + d), ROW_W'(7 + c), COL_W'(d)};
        s_pkt[c][r][d] = p; s_val[c][r][d] = 1;
      end
      tick(1); idle_intake();
    end
  endtask

  logic [31:0] st;
  int          polls;

  initial begin
    for (int c = 0; c < NC; c++) begin n_act[c] = 0; n_cas[c] = 0; n_pre[c] = 0; end
    mr_addr[0] = 8'd0; mr_data[0] = 8'h08; mr_addr[1] = 8'd8; mr_data[1] = 8'h11;

    // 1. traffic queued before and during INIT stays put; it runs once INIT is done
    do_reset();
    apb(0, R_STATUS, 0, st); expect_true(st == 32'h0, "status after reset");
    send_traffic();
    tick(30);
    expect_true(!init_done && early_rdy > 0, "setup: banks never became ready before INIT");
    expect_true(dfi_reset_n === '0 && dfi_cs === '1, "DRAM pins before kick");
    mr_wr_req = '1; tick(3);
    expect_true(mr_wr_ready === '0 && mr_wr_busy === '0, "MR write accepted before init_done");
    mr_wr_req = '0;
    apb(1, R_KICK, 1, st);
    polls = 0; st = 0;
    while (!st[1] && !st[2] && polls < 500) begin
      apb(0, R_STATUS, 0, st);
      expect_true(!(st[0] && st[1]), "busy and done in one status read");
      polls++; tick(3);
    end
    expect_true(st[5:0] == 6'b000010 && st[11:8] == 4'd10, $sformatf("status at done %h", st));
    expect_true(init_done && !init_error, "init_done");
    expect_true(dfi_reset_n === '1 && dfi_2n_mode === '1, "DRAM released");
    tick(100);
    for (int c = 0; c < NC; c++)
      expect_true(n_act[c] == 2*NR && n_cas[c] == 2*NR,
                  $sformatf("channel %0d after release: %0d ACT %0d CAS", c, n_act[c], n_cas[c]));
    expect_true(early_grant == 0, "grant or bank activity before init_done");
    expect_true(n_core_cmd > 0, "no runtime command reached the pins");

    // 2. PHY never completes: error visible over APB, scheduler never released
    do_reset();
    for (int c = 0; c < NC; c++) begin n_act[c] = 0; n_cas[c] = 0; end
    phy_on = 0;
    send_traffic();
    ref_req[0][0][9] = 1;                       // maintenance must be held off too
    apb(1, R_KICK, 1, st);
    tick(400);
    apb(0, R_STATUS, 0, st);
    expect_true(st[5:0] == 6'b001100 && st[11:8] == 4'd11, $sformatf("status at timeout %h", st));
    phy_on = 1; apb(1, R_KICK, 1, st); tick(600);
    expect_true(init_error && !init_done, "failed INIT must stay blocked");
    for (int c = 0; c < NC; c++) expect_true(n_act[c] == 0 && n_cas[c] == 0, "command after failed INIT");
    expect_true(early_grant == 0, "grant after failed INIT");
    ref_req = '0;

    // 3. controller reset recovers
    do_reset();
    for (int c = 0; c < NC; c++) begin n_act[c] = 0; n_cas[c] = 0; end
    apb(1, R_KICK, 1, st);
    for (int g = 0; g < 800 && !init_done; g++) tick(1);
    send_traffic(); tick(100);
    expect_true(init_done && !init_error, "recovery after reset");
    for (int c = 0; c < NC; c++) expect_true(n_cas[c] == 2*NR, "traffic after recovery");
    expect_true(early_grant == 0, "early grant");

    $display("N_CH=%0d N_RANKS=%0d polls=%0d early_ready_samples=%0d", NC, NR, polls, early_rdy);
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #500_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_subsys_tb
