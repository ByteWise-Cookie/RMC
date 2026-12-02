// rmc_mc_rank_sb_tb.sv
// Directed TB for the rank-scope timing scoreboard. Absolute-deadline / wrap-safe compare scheme,
// covering every rank-level constraint: cross-group tRRD_S (ACT->ACT) and tCCD_S (CAS->CAS), the
// four-activate window tFAW (a 4-deep ring: a 5th ACT waits for the oldest to age out), bus
// turnaround tRTW (read -> next write) and tWTR (write -> next read), and refresh tRFC pushing both
// command deadlines out. Golden behaviour from fv/mc/rmc_mc_rank_sb: can_*_rank low before and high
// after each deadline; dmax keeps the later of two deadlines.

`include "tb_util.svh"

module rmc_mc_rank_sb_tb;
  localparam int GC_W = 20, TIMER_W = 11, RFC_W = 12, FAW_N = 4;
  localparam int RRD_S = 3, CCD_S = 4, FAW = 20, WTR = 7, RTW = 6, RFC = 40;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [GC_W-1:0] gc;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) gc <= '0; else gc <= gc + 1'b1;

  logic [TIMER_W-1:0] t_rrd_s, t_ccd_s, t_faw, t_wtr, t_rtw;
  logic [RFC_W-1:0]   t_rfc;
  logic               grant_act_rank, grant_rd_rank, grant_wr_rank, grant_ref_rank;
  logic               can_act_rank, can_cas_rank, can_rd_rank, can_wr_rank;

  rmc_mc_rank_sb #(.GC_W(GC_W), .TIMER_W(TIMER_W), .RFC_W(RFC_W), .FAW_N(FAW_N)) dut (
    // inputs
    .mclk(clk), .mreset(rst_n), .gc(gc),
    .t_rrd_s(t_rrd_s), .t_ccd_s(t_ccd_s), .t_faw(t_faw), .t_wtr(t_wtr), .t_rtw(t_rtw), .t_rfc(t_rfc),
    .arb_rsb_grant_act(grant_act_rank), .arb_rsb_grant_rd(grant_rd_rank),
    .arb_rsb_grant_wr(grant_wr_rank), .arb_rsb_grant_ref(grant_ref_rank),
    // outputs
    .rsb_bank_can_act(can_act_rank), .rsb_bank_can_cas(can_cas_rank),
    .rsb_bank_can_rd(can_rd_rank), .rsb_bank_can_wr(can_wr_rank)
  );

  logic [GC_W-1:0] ga;
  task automatic pulse_act; ga = gc; grant_act_rank = 1; step(1); grant_act_rank = 0; endtask
  task automatic pulse_rd;  ga = gc; grant_rd_rank  = 1; step(1); grant_rd_rank  = 0; endtask
  task automatic pulse_wr;  ga = gc; grant_wr_rank  = 1; step(1); grant_wr_rank  = 0; endtask
  task automatic pulse_ref; ga = gc; grant_ref_rank = 1; step(1); grant_ref_rank = 0; endtask
  task automatic run_to(input logic [GC_W-1:0] tgt);
    int g; g = 0; while (gc !== tgt && g < 8000) begin step(1); g++; end
  endtask

  logic [GC_W-1:0] g1st;

  initial begin
    rst_n=0; grant_act_rank=0; grant_rd_rank=0; grant_wr_rank=0; grant_ref_rank=0;
    t_rrd_s=RRD_S; t_ccd_s=CCD_S; t_faw=FAW; t_wtr=WTR; t_rtw=RTW; t_rfc=RFC;
    step(3); rst_n=1; step(1);

    `TEST("reset: rank idle, all commands legal")
      `CHK(can_act_rank && can_cas_rank && can_rd_rank && can_wr_rank, "all can_*_rank high out of reset");

    `TEST("cross-group ACT->ACT spaced by tRRD_S")
      pulse_act;
      `CHK(can_act_rank === 1'b0, "ACT blocked right after an ACT (tRRD_S)");
      run_to(ga + RRD_S);
      `CHK(can_act_rank === 1'b1, "ACT legal tRRD_S later (FAW not yet limiting)");

    `TEST("cross-group CAS->CAS spaced by tCCD_S")
      pulse_rd;
      `CHK(can_cas_rank === 1'b0, "CAS blocked right after a CAS (tCCD_S)");
      run_to(ga + CCD_S);
      `CHK(can_cas_rank === 1'b1, "CAS legal tCCD_S later");

    `TEST("read defers the next write by tRTW")
      pulse_rd;
      run_to(ga + RTW - 1);
      `CHK(can_wr_rank === 1'b0, "write blocked until tRTW after a read");
      run_to(ga + RTW);
      `CHK(can_wr_rank === 1'b1, "write legal tRTW after the read");

    `TEST("write defers the next read by tWTR")
      pulse_wr;
      run_to(ga + WTR - 1);
      `CHK(can_rd_rank === 1'b0, "read blocked until tWTR after a write");
      run_to(ga + WTR);
      `CHK(can_rd_rank === 1'b1, "read legal tWTR after the write");

    `TEST("tFAW: four ACTs fit, the fifth waits for the oldest to age out")
      // space the four ACTs by tRRD_S so only tFAW can gate the fifth
      pulse_act; g1st = ga;            // first ACT: its tFAW deadline is g1st + tFAW
      run_to(g1st + RRD_S);     pulse_act;
      run_to(gc + RRD_S);       pulse_act;
      run_to(gc + RRD_S);       pulse_act;   // fourth ACT done
      run_to(g1st + FAW - 1);
      `CHK(can_act_rank === 1'b0, "the fifth ACT is held by the four-activate window");
      run_to(g1st + FAW);
      `CHK(can_act_rank === 1'b1, "fifth ACT legal once the oldest ages past tFAW");

    `TEST("refresh stalls the whole rank for tRFC")
      pulse_ref;
      run_to(ga + RFC - 1);
      `CHK(can_act_rank === 1'b0, "ACT blocked during refresh");
      `CHK(can_cas_rank === 1'b0, "CAS blocked during refresh");
      run_to(ga + RFC);
      `CHK(can_act_rank === 1'b1, "ACT legal again after tRFC");
      `CHK(can_cas_rank === 1'b1, "CAS legal again after tRFC");

    `TEST("dmax: refresh never pulls a longer pending deadline in")
      // arm a long CAS deadline via refresh, then a short CAS must not shorten it
      pulse_ref; g1st = ga;            // next_cas_s = g1st + tRFC
      run_to(g1st + 2);
      pulse_rd;                        // candidate g1st+2+tCCD_S, earlier than g1st+tRFC
      run_to(g1st + RFC - 1);
      `CHK(can_cas_rank === 1'b0, "the short CAS deadline did not override the refresh stall");
      run_to(g1st + RFC);
      `CHK(can_cas_rank === 1'b1, "CAS legal at the refresh deadline");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_rank_sb_tb
