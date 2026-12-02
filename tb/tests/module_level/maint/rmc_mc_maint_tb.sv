// rmc_mc_maint_tb.sv
// Directed TB for the per-rank maintenance (all-bank refresh) engine. No FV harness; golden from the
// RTL FSM (S_CNT -> S_DRAIN -> S_REF) and the gc timestamp scheme. Covers: reset idle, a tREFI tick
// raising a pending refresh and asserting maint_pending, maint_req gated on all_banks_idle, the
// grant -> tRFC -> maint_done release, and postponement (missed intervals accrue credits so one
// refresh does not clear a backlog).

`include "tb_util.svh"

module rmc_mc_maint_tb;
  localparam int GC_W = 20, REFI_W = 14, RFC_W = 12, PEND_W = 4;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [GC_W-1:0] gc;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) gc <= '0; else gc <= gc + 1'b1;

  logic [REFI_W-1:0] t_refi;
  logic [RFC_W-1:0]  t_rfc;
  logic              all_banks_idle, maint_granted;
  logic              maint_req, maint_pending, maint_done;

  rmc_mc_maint #(.GC_W(GC_W), .REFI_W(REFI_W), .RFC_W(RFC_W), .PEND_W(PEND_W)) dut (
    // inputs
    .clk(clk), .rst_n(rst_n), .gc(gc), .t_refi(t_refi), .t_rfc(t_rfc),
    .bank_maint_all_idle(all_banks_idle), .arb_maint_granted(maint_granted),
    // outputs
    .maint_arb_req(maint_req), .maint_bank_pending(maint_pending), .maint_bank_done(maint_done)
  );

  task automatic do_reset(input int refi, input int rfc);
    rst_n=0; t_refi=REFI_W'(refi); t_rfc=RFC_W'(rfc); all_banks_idle=0; maint_granted=0;
    step(3); rst_n=1; step(1);
  endtask

  task automatic run_to(input logic [GC_W-1:0] tgt);
    int g; g = 0; while (gc !== tgt && g < 8000) begin step(1); g++; end
  endtask

  // grant the pending refresh (banks idle) and wait for maint_done
  task automatic service_one(output bit saw_done);
    int g; g = 0;
    while (!maint_req && g < 8000) begin step(1); g++; end   // wait until requested
    maint_granted = 1; step(1); maint_granted = 0;           // consume it -> run tRFC
    saw_done = 0; g = 0;
    while (!saw_done && g < 8000) begin step(1); if (maint_done) saw_done = 1; g++; end
  endtask

  bit done;

  initial begin
    do_reset(40, 10);

    `TEST("reset: no refresh owed, banks free")
      `CHK(maint_pending === 1'b0, "maint_pending low in S_CNT");
      `CHK(maint_req === 1'b0,     "maint_req low");
      `CHK(maint_done === 1'b0,    "maint_done low");

    `TEST("a tREFI interval raises a pending refresh and drains the banks")
      run_to(20'd40 + 3);           // first interval elapsed (t_refi=40)
      `CHK(maint_pending === 1'b1, "maint_pending asserted: banks told to stop activating and drain");

    `TEST("maint_req waits for all banks idle")
      `CHK(maint_req === 1'b0, "no request while banks are still draining");
      all_banks_idle = 1; #1;
      `CHK(maint_req === 1'b1, "request raised once the rank is fully precharged");

    `TEST("grant -> tRFC -> maint_done releases the banks")
      service_one(done);
      `CHK(done === 1'b1,          "maint_done pulsed after the refresh ran tRFC");
      `CHK(maint_pending === 1'b0, "banks released: a single owed refresh clears the pending state");
      `CHK(maint_req === 1'b0,     "no further request with nothing owed");

    `TEST("postponement: missed intervals accrue so one refresh does not clear the backlog")
      do_reset(6, 10);             // short interval, longer refresh -> a backlog builds
      all_banks_idle = 0;
      run_to(20'd6*3 + 3);         // let several intervals elapse unserviced
      `CHK(maint_pending === 1'b1, "multiple missed intervals keep a refresh pending");
      all_banks_idle = 1; #1;
      `CHK(maint_req === 1'b1,      "request asserts with the banks idle");
      service_one(done);
      `CHK(done === 1'b1,           "first refresh completes");
      `CHK(maint_pending === 1'b1, "still pending: more than one interval was owed");
      `CHK(maint_req === 1'b1,      "the engine immediately re-requests the next owed refresh");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_maint_tb
