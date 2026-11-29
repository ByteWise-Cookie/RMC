// rmc_mc_cas_dir_tb.sv
// In rmc_mc_top the per-bank scoreboard must take the CAS direction from the bank being granted,
// not from whatever the scheduler is issuing that cycle. t_wr and t_rtp are set far
// apart and the time until PRE becomes legal is measured:
//   a WRITE CAS granted while a READ is on the issue port must still wait t_wr
//   a READ  CAS granted with the issue port idle        must only wait t_rtp
//
//   iverilog -g2012 -s rmc_mc_cas_dir_tb -o /tmp/cas.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/mc/rmc_cmd_pkg.sv \
//     rtl/utils/rmc_fifo.sv rtl/mc/rmc_mc_wlre.sv rtl/mc/rmc_mc_packet_tcam.sv rtl/mc/rmc_mc_bank_sb.sv \
//     rtl/mc/rmc_bank.sv rtl/mc/mc_utils/rmc_mc_wrr_arb.sv rtl/mc/rmc_mc_rank_timing.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_mc_mrw_driver.sv \
//     rtl/mc/rmc_mc_dq_drain.sv rtl/mc/rmc_mrr_extract.sv rtl/mc/rmc_mc_rd_capture.sv \
//     rtl/mc/rmc_mc_mr_poll.sv rtl/mc/rmc_mc_top.sv tb/tests/module_level/cmd_prereq/rmc_mc_cas_dir_tb.sv
//   vvp /tmp/cas.vvp

`timescale 1ns/1ps

module rmc_mc_cas_dir_tb;
  import rmc_cfg_pkg::*;

  localparam int NR = N_RANKS, NB = N_BANK;
  localparam int PKT_W = 5 + 6 + DADDR_W;
  localparam int LIMIT = 4000;                 // cycles an MR write may take under traffic
  localparam int S_IDLE = 0, S_MAINT = 4;      // rmc_bank state encoding
  localparam int M_GATE = 2, M_ISSUE = 3, M_TMRD = 4;   // MR driver state encoding

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic [NR-1:0]            rd_pkt_valid, wr_pkt_valid, rd_tcam_ready, wr_tcam_ready;
  logic [NR-1:0][PKT_W-1:0] rd_pkt, wr_pkt;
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
  logic [10:0]              t_rcd = 1, t_rp = 1, t_ras = 1, t_rtp = 3, t_wr = 40;
  logic [7:0]               t_rrd_s = 2, t_rrd_l = 3, t_faw = 10, t_ccd_s = 2, t_ccd_l = 3, t_ccd_l_wr = 8,
                            t_rtw = 4, t_wtr_s = 9, t_wtr_l = 12, t_cs_rr = 3, t_cs_ww = 3,
                            t_cs_rw = 4, t_cs_wr = 4;
  logic [3:0][NR-1:0]       dfi_cs;
  logic [3:0][13:0]         dfi_address;

  rmc_mc_top dut (.*);

  localparam int T_WR = 40, T_RTP = 3, BK = 3;
  logic f_cas = 0;                              // stand-in for the column command
  initial force dut.g_rank[0].g_bank[BK].arb_grant_cas = f_cas;

  int errors = 0;
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) begin errors++; $display("FAIL %s t=%0t", what, $time); end
  endtask
  task automatic tick(input int n = 1); repeat (n) @(negedge mclk); endtask

  logic [PKT_W-1:0] s_pkt [2];
  logic             s_val [2];
  initial begin s_val[0] = 0; s_val[1] = 0; end
  always @* begin
    rd_pkt = '0; wr_pkt = '0; rd_pkt_valid = '0; wr_pkt_valid = '0;
    rd_pkt[0] = s_pkt[0]; rd_pkt_valid[0] = s_val[0];
    wr_pkt[0] = s_pkt[1]; wr_pkt_valid[0] = s_val[1];
  end

  task automatic send(input int is_wr, input int bank, input int row, input int col);
    s_pkt[is_wr] = {5'(col), 6'(col), RANK_W'(0), BANK_W'(bank), ROW_W'(row), COL_W'(col)};
    s_val[is_wr] = 1; tick(1); s_val[is_wr] = 0;
  endtask

  // open row 1 for one access, grant its CAS, then queue another row and time PRE
  task automatic run(input int is_wr, input logic read_on_port, output int waited);
    int g;
    mreset = 0; tick(2); mreset = 1; init_done = 1; tick(2);
    send(is_wr, BK, 1, 1);                       // the core's arbiter issues the ACT
    for (g = 0; g < 50 && dut.g_rank[0].g_bank[BK].u_bank.cas_rdy !== 1'b1; g++) tick(1);
    expect_true(dut.g_rank[0].g_bank[BK].u_bank.out_op === 1'(is_wr), "setup: wrong CAS pending");
    if (read_on_port) begin
      // keep reads to another bank flowing and grant the CAS in a cycle the port shows one
      s_pkt[0] = {5'd9, 6'd9, RANK_W'(0), BANK_W'(BK + 4), ROW_W'(7), COL_W'(9)}; s_val[0] = 1;
      #1;
      for (g = 0; g < 50 && out_is_read[0] !== 1'b1; g++) begin tick(1); #1; end
    end else #1;
    expect_true(out_is_read[0] === read_on_port, "setup: issue port");
    f_cas = 1; tick(1); f_cas = 0; s_val[0] = 0;
    send(is_wr, BK, 2, 2);
    waited = 1;
    while (dut.g_rank[0].g_bank[BK].u_bank.pre_rdy !== 1'b1 && waited < 200) begin tick(1); waited++; end
  endtask

  int w;
  initial begin
    run(1, 1'b1, w); $display("write CAS with a read on the issue port: PRE legal after %0d (t_wr %0d)", w, T_WR);
    expect_true(w >= T_WR - 1 && w <= T_WR + 2, "write used the wrong timing");
    run(0, 1'b0, w); $display("read CAS with the issue port idle:       PRE legal after %0d (t_rtp %0d)", w, T_RTP);
    expect_true(w <= T_RTP + 2, "read used the wrong timing");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end
  initial begin #100_000; $display("TEST FAILED: timeout"); $finish; end
endmodule : rmc_mc_cas_dir_tb
