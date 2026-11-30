// rmc_mc_cmd_integ_tb.sv
// The integrated command path, through rmc_mc_subsys: INIT, both channel cores with their arbiters,
// MR write / read / poll, and the DFI command mux.
//
// A pin monitor decodes each channel's dfi_cs / dfi_address (JESD79-5 table 241, 2N) and keeps its
// own open-page and timing history from the pins alone. It checks:
//   - every committed command (bank grant or mr_take) is on the pins exactly one cycle later, and
//     nothing else ever is; at most one commit per channel per cycle; CS in phase 0 only
//   - bank state moves to ACTING / PREING exactly when granted
//   - tRP, tRAS, tRRD_S/L, tFAW at the pins; tRCD, tRTP, write recovery against the CAS stand-in;
//     MR commands only to a closed rank, tRP after its last PRE
//   - mr_on_pins (the MR driver's acknowledge) coincides with MRW / MRR on the pins, once each
//   - no ACT with cfg_act_enable low while PRE continues
//   - INIT owns the pins until init_done, and the handover puts no command on them
// Column commands and refresh do not exist: the testbench forces arb_grant_cas as a stand-in.
//
// Run from the repo root:
//   iverilog -g2012 -s rmc_mc_cmd_integ_tb -o /tmp/integ.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/mc/rmc_cmd_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv rtl/mc/rmc_mc_bank_sb.sv \
//     rtl/mc/rmc_bank.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv rtl/mc/rmc_mc_rank_timing.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_mc_top.sv rtl/csr_config/rmc_csr.sv \
//     rtl/mc/rmc_init_cmd.sv rtl/mc/rmc_init.sv rtl/mc/rmc_mc_subsys.sv \
//     tb/tests/module_level/cmd_integ/rmc_mc_cmd_integ_tb.sv
//   vvp /tmp/integ.vvp

`timescale 1ns/1ps

module rmc_mc_cmd_integ_tb;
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

  // ------------------------------------------------------------------ observation
  wire                 o_act [NC][NR][NB], o_pre [NC][NR][NB], o_cas [NC][NR][NB], o_maint [NC][NR][NB];
  wire                 o_casop [NC][NR][NB], o_actrdy [NC][NR][NB], o_actwant [NC][NR][NB], o_ready [NC][NR][NB];
  wire [2:0]           o_state [NC][NR][NB];
  wire [ROW_W-1:0]     o_row [NC][NR][NB];
  wire                 o_take [NC], o_onpins [NC], o_fire [NC], o_rdstart [NC];
  wire [3:0][NR-1:0]   pin_cs [NC];
  wire [3:0][13:0]     pin_ca [NC];
  wire                 pend [NC], pend_rd [NC];
  wire [RANK_W-1:0]    pend_rank [NC];
  wire [7:0]           pend_addr [NC], pend_data [NC];

  for (genvar c = 0; c < NC; c++) begin : w_c
    assign o_take[c] = dut.g_ch[c].u_mc.mr_take;
    assign o_onpins[c] = dut.g_ch[c].u_mc.mr_on_pins;
    assign o_fire[c] = dut.g_ch[c].u_mc.u_mrw.issue_fire;     // the driver takes the acknowledge
    assign o_rdstart[c] = dut.g_ch[c].u_mc.rd_start;          // the read capture starts
    assign pin_cs[c] = dfi_cs[c];
    assign pin_ca[c] = dfi_address[c];
    assign pend[c] = mr_issue_pending[c];
    assign pend_rd[c] = mr_issue_is_read[c];
    assign pend_rank[c] = mr_issue_rank[c];
    assign pend_addr[c] = mr_issue_addr[c];
    assign pend_data[c] = mr_issue_data[c];
    for (genvar r = 0; r < NR; r++) begin : w_r
      for (genvar b = 0; b < NB; b++) begin : w_b
        assign o_act[c][r][b]    = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_act;
        assign o_pre[c][r][b]    = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_pre;
        assign o_cas[c][r][b]    = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_cas;
        assign o_maint[c][r][b]  = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].grant_maint;
        assign o_casop[c][r][b]  = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.out_op;
        assign o_state[c][r][b]  = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.state;
        assign o_row[c][r][b]    = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.out_row;
        assign o_actrdy[c][r][b] = dut.g_ch[c].u_mc.g_rank[r].g_bank[b].bank_act_rdy;
        assign o_actwant[c][r][b] = dut.g_ch[c].u_mc.want_act[r*NB+b];
        assign o_ready[c][r][b]  = dut.g_ch[c].u_mc.ready_vector[r*NB+b];
        // stand-in for the column command: take it whenever the bank offers it (mostly)
        logic f_cas = 0;
        initial force dut.g_ch[c].u_mc.g_rank[r].g_bank[b].arb_grant_cas = f_cas;
        always @(negedge mclk) begin
          #1 f_cas = (dut.g_ch[c].u_mc.g_rank[r].g_bank[b].u_bank.cas_rdy === 1'b1) && ($urandom % 4 != 0);
        end
      end
    end
  end

  // ------------------------------------------------------------------ scoreboard
  int errors = 0;
  longint cyc = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 15) $display("FAIL cyc=%0d %s", cyc, what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  // what was committed last cycle, per channel
  localparam int K_NONE = 0, K_ACT = 1, K_PRE = 2, K_MRW = 3, K_MRR = 4;
  int         x_kind [NC], x_rank [NC], x_bank [NC], x_mra [NC], x_data [NC];
  logic [ROW_W-1:0] x_row [NC];
  // pin-side history
  logic             p_open [NC][NR][NB];
  longint           t_act [NC][NR][NB], t_pre [NC][NR][NB], t_rd [NC][NR][NB], t_wr_c [NC][NR][NB];
  longint           t_act_bg [NC][NR][N_BG], t_act_rank [NC][NR][4], t_pre_rank [NC][NR];
  // what the bank was granted last cycle
  logic             g_act_q [NC][NR][NB], g_pre_q [NC][NR][NB];
  logic [2:0]       st_q [NC][NR][NB];
  int               waited [NC][NR][NB];
  logic             done_q = 0, pend_q [NC];
  logic             was_idle_pins [NC];

  int n_act = 0, n_pre = 0, n_mrw = 0, n_mrr = 0, n_cas = 0, n_blocked_tracker = 0, n_both_ch = 0;
  int n_pre_actoff = 0, n_actoff = 0, n_b2b = 0, n_handover = 0, n_mr_txn = 0, n_mr_cmd = 0, worst_wait = 0;
  int n_rrd_edge = 0, n_faw_edge = 0, n_rp_edge = 0, n_ras_edge = 0, n_res = 0, n_wr_done = 0;

  longint act_off_since = 0;
  always @(negedge cfg_act_enable) act_off_since = cyc;

  task automatic sb_reset();
    for (int c = 0; c < NC; c++) begin
      x_kind[c] = K_NONE; pend_q[c] = 0; was_idle_pins[c] = 1;
      for (int r = 0; r < NR; r++) begin
        t_pre_rank[c][r] = -1000;
        for (int g = 0; g < N_BG; g++) t_act_bg[c][r][g] = -1000;
        for (int i = 0; i < 4; i++) t_act_rank[c][r][i] = -1000;
        for (int b = 0; b < NB; b++) begin
          p_open[c][r][b] = 0; t_act[c][r][b] = -1000; t_pre[c][r][b] = -1000;
          t_rd[c][r][b] = -1000; t_wr_c[c][r][b] = -1000; g_act_q[c][r][b] = 0; g_pre_q[c][r][b] = 0;
          st_q[c][r][b] = 0; waited[c][r][b] = 0;
        end
      end
    end
    done_q = 0;
  endtask

  // decode this cycle's pins of channel c and compare with the commit of the previous cycle
  task automatic check_pins(input int c);
    int rank, nlow, kind, bg, ba, bank, mra, data;
    logic [13:0] w0, w1;
    logic [ROW_W-1:0] row;
    nlow = 0; rank = -1; kind = K_NONE; bank = 0; mra = 0; data = 0; row = '0;
    for (int r = 0; r < NR; r++) if (pin_cs[c][0][r] === 1'b0) begin nlow++; rank = r; end
    if (nlow > 1) fail("two ranks selected");
    for (int p = 1; p < 4; p++) if (pin_cs[c][p] !== '1) fail($sformatf("CS low in phase %0d", p));
    if (nlow == 0) begin
      for (int p = 0; p < 4; p++) if (pin_ca[c][p] !== 14'h3FFF) fail("CA not deselect on an idle cycle");
    end else begin
      w0 = pin_ca[c][0]; w1 = pin_ca[c][2];
      if (pin_ca[c][1] !== w0) fail("word 0 not held");
      if (w0[1] === 1'b0) begin
        if (pin_ca[c][3] !== w1) fail("word 1 not held");
      end else if (pin_ca[c][2] !== 14'h3FFF || pin_ca[c][3] !== 14'h3FFF) fail("one-cycle tail");
      bg = {w0[10], w0[9], w0[8]}; ba = {w0[7], w0[6]};
      if (w0[0] == 0 && w0[1] == 0)      begin kind = K_ACT; bank = bg * N_BANK_PER_BG + ba;
                                               row = {w1[13], w1[12:0], w0[5], w0[4], w0[3], w0[2]}; end
      else if (w0[4:0] == 5'b11011)      begin kind = K_PRE; bank = bg * N_BANK_PER_BG + ba; end
      else if (w0[4:0] == 5'b00101)      begin kind = K_MRW; mra = w0[12:5]; data = w1[7:0]; end
      else if (w0[4:0] == 5'b10101)      begin kind = K_MRR; mra = w0[12:5]; end
      else fail($sformatf("command that is not ACT / PRE / MRW / MRR: %b", w0));
    end

    if (kind != x_kind[c]) fail($sformatf("ch%0d pins carry kind %0d, committed last cycle %0d", c, kind, x_kind[c]));
    else if (kind != K_NONE) begin
      if (rank != x_rank[c]) fail("rank on pins");
      if ((kind == K_ACT || kind == K_PRE) && bank != x_bank[c]) fail("bank on pins");
      if (kind == K_ACT && row !== x_row[c]) fail("row on pins");
      if ((kind == K_MRW || kind == K_MRR) && mra != x_mra[c]) fail("MR address on pins");
      if (kind == K_MRW && data != x_data[c]) fail("MR data on pins");
    end
    if (o_onpins[c] !== (kind == K_MRW || kind == K_MRR)) fail("MR acknowledge does not match the pins");
    if (o_fire[c] !== (kind == K_MRW || kind == K_MRR)) fail("MR driver acknowledged away from the command");
    if (o_rdstart[c] !== (kind == K_MRR)) fail("read capture not started with the MRR on the pins");

    // timing and page state, from the pins
    if (kind == K_ACT) begin
      n_act++; bg = bank / N_BANK_PER_BG;
      if (p_open[c][rank][bank]) fail("ACT to an open bank");
      if (cyc - t_pre[c][rank][bank] < t_rp) fail("tRP");
      if (cyc - t_pre[c][rank][bank] == t_rp + 1) n_rp_edge++;
      for (int g = 0; g < N_BG; g++) begin
        longint d;
        d = cyc - t_act_bg[c][rank][g];
        if (d < ((g == bg) ? t_rrd_l : t_rrd_s)) fail($sformatf("tRRD_%s: %0d cycles", (g == bg) ? "L" : "S", d));
        if (g != bg && d == t_rrd_s) n_rrd_edge++;
      end
      if (cyc - t_act_rank[c][rank][3] < t_faw) fail("tFAW");
      if (cyc - t_act_rank[c][rank][3] == t_faw) n_faw_edge++;
      for (int i = 3; i > 0; i--) t_act_rank[c][rank][i] = t_act_rank[c][rank][i-1];
      t_act_rank[c][rank][0] = cyc; t_act_bg[c][rank][bg] = cyc;
      p_open[c][rank][bank] = 1; t_act[c][rank][bank] = cyc;
    end
    if (kind == K_PRE) begin
      n_pre++;
      if (!cfg_act_enable && cyc - act_off_since > 3) n_pre_actoff++;
      if (!p_open[c][rank][bank]) fail("PRE to a closed bank");
      if (cyc - t_act[c][rank][bank] < t_ras) fail("tRAS");
      if (cyc - t_act[c][rank][bank] == t_ras) n_ras_edge++;
      if (cyc - t_rd[c][rank][bank] < t_rtp) fail("tRTP");
      if (cyc - t_wr_c[c][rank][bank] < t_wr) fail("write recovery");
      p_open[c][rank][bank] = 0; t_pre[c][rank][bank] = cyc; t_pre_rank[c][rank] = cyc;
    end
    if (kind == K_MRW || kind == K_MRR) begin
      n_mr_cmd++;
      if (kind == K_MRW) n_mrw++; else n_mrr++;
      for (int b = 0; b < NB; b++) if (p_open[c][rank][b]) fail("MR command with a bank open");
      if (cyc - t_pre_rank[c][rank] < t_rp) fail("MR command inside tRP");
    end
    if (!was_idle_pins[c] && kind != K_NONE) n_b2b++;
    was_idle_pins[c] = (kind == K_NONE);
  endtask

  always @(negedge mclk) begin : mon
    int n_commit, chans;
    #4;
    if (mreset !== 1'b1) disable mon;
    cyc++;
    chans = 0;
    for (int c = 0; c < NC; c++) begin
      if (!init_done) begin
        if (dfi_cs[c] !== dut.init_cs[c] || dfi_address[c] !== dut.init_addr[c]) fail("pins not INIT's");
        if (o_take[c]) fail("MR command taken before init_done");
      end else begin
        if (!done_q) begin
          n_handover++;
          if (x_kind[c] != K_NONE) fail("commit before init_done");
        end
        check_pins(c);
      end

      // commit of this cycle
      n_commit = o_take[c] ? 1 : 0;
      x_kind[c] = K_NONE;
      if (o_take[c]) begin
        x_kind[c] = pend_rd[c] ? K_MRR : K_MRW; x_rank[c] = int'(pend_rank[c]);
        x_mra[c] = int'(pend_addr[c]); x_data[c] = int'(pend_data[c]);
      end
      for (int r = 0; r < NR; r++) for (int b = 0; b < NB; b++) begin
        if (o_act[c][r][b]) begin n_commit++; x_kind[c] = K_ACT; x_rank[c] = r; x_bank[c] = b; x_row[c] = o_row[c][r][b];
                                  if (!cfg_act_enable) n_actoff++; end
        if (o_pre[c][r][b]) begin n_commit++; x_kind[c] = K_PRE; x_rank[c] = r; x_bank[c] = b; end
        if (o_maint[c][r][b]) fail("maintenance granted");
        if (o_cas[c][r][b]) begin                       // would be on the pins next cycle
          n_cas++;
          if (!p_open[c][r][b]) fail("column access to a closed bank");
          if (cyc + 1 - t_act[c][r][b] < t_rcd) fail("tRCD");
          if (o_casop[c][r][b]) t_wr_c[c][r][b] = cyc + 1; else t_rd[c][r][b] = cyc + 1;
        end

        // bank state follows grants, and only grants
        if (o_state[c][r][b] == 3'd1 && st_q[c][r][b] != 3'd1 && !g_act_q[c][r][b]) fail("ACTING without a grant");
        if (g_act_q[c][r][b] && o_state[c][r][b] != 3'd1) fail("granted ACT did not move the bank");
        if (o_state[c][r][b] == 3'd3 && st_q[c][r][b] != 3'd3 && !g_pre_q[c][r][b]) fail("PREING without a grant");
        if (g_pre_q[c][r][b] && o_state[c][r][b] != 3'd3) fail("granted PRE did not move the bank");
        g_act_q[c][r][b] = o_act[c][r][b]; g_pre_q[c][r][b] = o_pre[c][r][b]; st_q[c][r][b] = o_state[c][r][b];

        if (o_actrdy[c][r][b] && !o_actwant[c][r][b] && cfg_act_enable) n_blocked_tracker++;
        // an eligible bank is not left waiting for ever by the arbiter
        if (o_ready[c][r][b] && !o_act[c][r][b] && !o_pre[c][r][b]) begin
          waited[c][r][b]++;
          if (waited[c][r][b] > worst_wait) worst_wait = waited[c][r][b];
          if (waited[c][r][b] == 600) fail("eligible bank starved");
        end else if (o_act[c][r][b] || o_pre[c][r][b]) waited[c][r][b] = 0;
      end
      if (n_commit > 1) fail($sformatf("ch%0d: %0d commands committed in one cycle", c, n_commit));
      if (n_commit == 1) chans++;

      if (pend[c] && !pend_q[c]) n_mr_txn++;
      pend_q[c] = pend[c];
    end
    if (chans == NC) n_both_ch++;
    done_q = init_done;
  end

  wire rd_rdy [NC][NR], wr_rdy [NC][NR];
  for (genvar c = 0; c < NC; c++) begin : w_rdy
    for (genvar r = 0; r < NR; r++) begin : w_rdy_r
      assign rd_rdy[c][r] = rd_tcam_ready[c][r];
      assign wr_rdy[c][r] = wr_tcam_ready[c][r];
    end
  end

  // ------------------------------------------------------------------ stimulus
  logic traffic_on = 0, mr_random = 0;
  int   col_ctr = 0;
  int   phy_cnt = 0;
  int   rd_left [NC];                           // words still to return for the MRR on the pins

  always @(posedge mclk or negedge mreset) begin
    if (!mreset) begin dfi_init_complete <= '0; phy_cnt <= 0; end
    else if (dfi_init_start != '0 || phy_cnt != 0) begin
      if (phy_cnt < 6) phy_cnt <= phy_cnt + 1;
      else dfi_init_complete <= '1;
    end
  end

  // MR read data: all zeros, a few cycles after the command is seen on the pins (two full cycles)
  int rd_wait [NC];
  for (genvar c = 0; c < NC; c++) begin : w_phy
    always @(negedge mclk) begin
      #2;
      if (!mreset) begin rd_wait[c] = 0; rd_left[c] = 0; dfi_rddata_valid[c] <= '0; end
      else begin
        dfi_rddata_valid[c] <= '0;
        if (rd_wait[c] > 1) rd_wait[c]--;
        else if (rd_wait[c] == 1) begin
          dfi_rddata_valid[c] <= '1; rd_left[c] -= 4;
          if (rd_left[c] <= 0) rd_wait[c] = 0;
        end
        if (init_done && dfi_cs[c][0] != '1 && dfi_address[c][0][4:0] == 5'b10101) begin
          rd_wait[c] = 5 + $urandom % 20; rd_left[c] = 8;
        end
      end
    end
  end

  logic [NC-1:0] sw_wr_taken = '0, sw_rd_taken = '0;
  always @(posedge mclk) begin sw_wr_taken <= mr_wr_req & mr_wr_ready; sw_rd_taken <= mrr_req & mrr_ready; end
  always @(posedge mclk) if (mreset) for (int c = 0; c < NC; c++) if (mrr_data_valid[c]) n_res++;

  task automatic tick(input int n = 1);
    repeat (n) begin
      @(negedge mclk);
      idle_intake();
      for (int c = 0; c < NC; c++) begin
        for (int r = 0; r < NR; r++) for (int d = 0; d < 2; d++)
          if (traffic_on && (d ? wr_rdy[c][r] : rd_rdy[c][r]) && $urandom % 2 == 0) begin
            int bank;
            col_ctr++;
            // sometimes crowd one bank group, sometimes use them all
            bank = ($urandom % 3 == 0) ? 8 + $urandom % 4 : $urandom % NB;
            s_pkt[c][r][d] = {5'(col_ctr), 6'(col_ctr), RANK_W'(r), BANK_W'(bank), ROW_W'(1 + $urandom % 3),
                              COL_W'(col_ctr)};
            s_val[c][r][d] = 1;
          end
        if (sw_wr_taken[c]) mr_wr_req[c] = 0;
        if (sw_rd_taken[c]) mrr_req[c] = 0;
        if (mr_random && !mr_wr_req[c] && $urandom % 150 == 0) begin
          mr_wr_req[c] = 1; mr_wr_addr[c] = 8'($urandom); mr_wr_data[c] = 8'($urandom);
          mr_wr_rank[c] = RANK_W'($urandom);
        end
        if (mr_random && !mrr_req[c] && !mrr_busy[c] && $urandom % 150 == 0) begin
          mrr_req[c] = 1; mrr_req_addr[c] = 8'($urandom); mrr_req_rank[c] = RANK_W'($urandom);
        end
      end
    end
  endtask

  task automatic apb_wr(input int addr, input logic [31:0] data);
    psel = 1; penable = 0; pwrite = 1; paddr = 13'(addr); pwdata = data;
    tick(1); penable = 1; tick(1); psel = 0; penable = 0;
  endtask

  task automatic boot();
    mreset = 0; presetn = 0; psel = 0; penable = 0; traffic_on = 0; mr_random = 0; cfg_act_enable = 1;
    mr_wr_req = '0; mrr_req = '0; idle_intake();
    repeat (3) @(negedge mclk);
    #4 expect_true(dfi_cs === '1 && dfi_address === '1 && dfi_reset_n === '0, "pins in reset");
    sb_reset();
    mreset = 1; presetn = 1;
    tick(8);
    apb_wr(R_KICK, 1);
    for (int g = 0; g < 2000 && !init_done; g++) tick(1);
    expect_true(init_done && !init_error, "INIT");
  endtask

  task automatic set_timing(input int rcd, rp, ras, rtp, wr, rrds, rrdl, faw);
    t_rcd = 11'(rcd); t_rp = 11'(rp); t_ras = 11'(ras); t_rtp = 11'(rtp); t_wr = 11'(wr);
    t_rrd_s = 8'(rrds); t_rrd_l = 8'(rrdl); t_faw = 8'(faw);
  endtask

  int k, mark;

  initial begin
    sb_reset();
    t_mrr = 14'd8; t_mrd = 14'd6; t_mrr_timeout = 20'd400; t_rd_dq = 11'd14; t_wr_dq = 11'd18;
    cfg_poll_dev_en = 8'h0F; cfg_poll_lane = '0;
    for (int cfg = 0; cfg < 5; cfg++) begin
      case (cfg)
        0: set_timing(3, 3, 6, 3, 8, 2, 3, 10);
        1: set_timing(1, 1, 1, 1, 1, 1, 1, 1);          // nothing restricts beyond one per cycle
        2: set_timing(6, 7, 14, 5, 15, 4, 7, 40);       // activate window binds
        3: set_timing(2, 9, 4, 2, 4, 6, 9, 12);
        default: set_timing(4, 4, 8, 3, 9, 2, 5, 17);
      endcase
      boot();
      tick(5);
      traffic_on = 1; mr_random = 1;
      apb_wr('h0204, 32'(150 + 50 * cfg));              // MR polling on
      tick(2500);
      // ACT off: no new pages, open ones still precharge and MR work continues
      cfg_act_enable = 0;
      tick(5);
      k = n_pre_actoff; mark = n_mr_cmd;
      tick(900);
      expect_true(n_pre_actoff > k, "no PRE while ACT is disabled");
      cfg_act_enable = 1;
      tick(600);
      // controller reset in the middle of traffic, then again from scratch
      tick($urandom % 50);
    end
    // hardware setting: ACT tied low from the start; MR traffic still reaches the pins
    set_timing(3, 3, 6, 3, 8, 2, 3, 10);
    boot(); cfg_act_enable = 0; k = n_act; mark = n_mr_cmd;
    traffic_on = 1; mr_random = 1;
    apb_wr('h0204, 32'd120);
    tick(3000);
    expect_true(n_act == k, "ACT with cfg_act_enable low");
    expect_true(n_mr_cmd - mark > 20, "no MR commands with ACT disabled");

    for (int c = 0; c < NC; c++)
      expect_true(!mr_fatal[c] && !rd_unexpected[c], "MR error flags");
    expect_true(n_actoff == 0, "ACT granted while disabled");

    $display("pins: act=%0d pre=%0d mrw=%0d mrr=%0d (column stand-ins=%0d) back_to_back=%0d both_channels_same_cycle=%0d",
             n_act, n_pre, n_mrw, n_mrr, n_cas, n_b2b, n_both_ch);
    $display("tracker_blocked=%0d at_limit: rrd_s=%0d faw=%0d rp=%0d ras=%0d  pre_while_act_off=%0d handovers=%0d mr_txn=%0d mr_cmd=%0d mrr_results=%0d worst_wait=%0d",
             n_blocked_tracker, n_rrd_edge, n_faw_edge, n_rp_edge, n_ras_edge, n_pre_actoff, n_handover,
             n_mr_txn, n_mr_cmd, n_res, worst_wait);
    expect_true(n_mr_txn - n_mr_cmd >= 0 && n_mr_txn - n_mr_cmd <= 2 * NC, "MR transactions and pin commands differ");
    if (n_act < 3000 || n_pre < 2000 || n_mrw < 50 || n_mrr < 50 || n_b2b < 500 || n_both_ch < 200 ||
        n_blocked_tracker == 0 || n_rrd_edge == 0 || n_faw_edge == 0 || n_rp_edge == 0 || n_ras_edge == 0 ||
        n_pre_actoff == 0 || n_handover < 6 * NC)
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #2_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_cmd_integ_tb
