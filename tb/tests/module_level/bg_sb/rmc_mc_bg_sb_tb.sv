// rmc_mc_bg_sb_tb.sv
// Directed TB for the per-bank-group timing scoreboard. Same absolute-deadline / wrap-safe compare
// scheme as the per-bank cell, but only two same-group constraints: tRRD_L (ACT->ACT) and tCCD_L
// (CAS->CAS). Golden behaviour: can_*_bg low before the deadline and high after, and a later
// same-group command simply re-arms the single deadline.

`include "tb_util.svh"

module rmc_mc_bg_sb_tb;
  localparam int GC_W = 20, TIMER_W = 11;
  localparam int RRD_L = 5, CCD_L = 8;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [GC_W-1:0] gc;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) gc <= '0; else gc <= gc + 1'b1;

  logic [TIMER_W-1:0] t_rrd_l, t_ccd_l;
  logic               grant_act_bg, grant_cas_bg;
  logic               can_act_bg, can_cas_bg;

  rmc_mc_bg_sb #(.GC_W(GC_W), .TIMER_W(TIMER_W)) dut (
    // inputs
    .mclk(clk), .mreset(rst_n), .gc(gc),
    .t_rrd_l(t_rrd_l), .t_ccd_l(t_ccd_l),
    .arb_bgsb_grant_act(grant_act_bg), .arb_bgsb_grant_cas(grant_cas_bg),
    // outputs
    .bgsb_bank_can_act(can_act_bg), .bgsb_bank_can_cas(can_cas_bg)
  );

  logic [GC_W-1:0] ga;
  task automatic pulse_act; ga = gc; grant_act_bg = 1; step(1); grant_act_bg = 0; endtask
  task automatic pulse_cas; ga = gc; grant_cas_bg = 1; step(1); grant_cas_bg = 0; endtask
  task automatic run_to(input logic [GC_W-1:0] tgt);
    int g; g = 0; while (gc !== tgt && g < 4000) begin step(1); g++; end
  endtask

  initial begin
    rst_n=0; grant_act_bg=0; grant_cas_bg=0; t_rrd_l=RRD_L; t_ccd_l=CCD_L;
    step(3); rst_n=1; step(1);

    `TEST("reset: group idle, both commands legal")
      `CHK(can_act_bg === 1'b1 && can_cas_bg === 1'b1, "can_act_bg and can_cas_bg high out of reset");

    `TEST("same-group ACT->ACT spaced by tRRD_L")
      pulse_act;
      `CHK(can_act_bg === 1'b0, "next same-group ACT blocked right after an ACT");
      run_to(ga + RRD_L - 1);
      `CHK(can_act_bg === 1'b0, "still blocked one cycle short of tRRD_L");
      run_to(ga + RRD_L);
      `CHK(can_act_bg === 1'b1, "ACT legal exactly tRRD_L later");

    `TEST("same-group CAS->CAS spaced by tCCD_L")
      pulse_cas;
      `CHK(can_cas_bg === 1'b0, "next same-group CAS blocked right after a CAS");
      run_to(ga + CCD_L);
      `CHK(can_cas_bg === 1'b1, "CAS legal exactly tCCD_L later");

    `TEST("the ACT and CAS deadlines are independent")
      pulse_act;                       // arms next_act_bg only
      run_to(ga + 1);
      `CHK(can_cas_bg === 1'b1, "a group ACT does not block a CAS");
      `CHK(can_act_bg === 1'b0, "but it does block the next ACT");

    `TEST("a later same-group command re-arms the single deadline")
      pulse_cas;                       // first CAS
      run_to(ga + 2);
      pulse_cas;                       // second CAS re-arms; ga now holds its timestamp
      run_to(ga + CCD_L - 1);
      `CHK(can_cas_bg === 1'b0, "the re-armed deadline, not the first, governs");
      run_to(ga + CCD_L);
      `CHK(can_cas_bg === 1'b1, "legal tCCD_L after the most recent CAS");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_bg_sb_tb
