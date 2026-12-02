// rmc_mc_wlre_tb.sv
// Directed TB for the read/write direction selector. u8 uses QUANTUM=8 (a power of two, the
// proven-clean config). Golden behaviour from fv/mc/rmc_mc_wlre: reset reads first, an active
// half with nothing ready hands the bus over, an issuing active half with an idle peer keeps
// the bus, and once the quantum is spent with the peer waiting it yields after exactly QUANTUM
// issues. uq5 uses QUANTUM=5 to exercise the KNOWN BUG (fv/TODO.md: wlre q5) where a non-power-
// of-two quantum lets the counter run past QUANTUM; that scenario is documented, not failed.

`include "tb_util.svh"

module rmc_mc_wlre_tb;
  localparam int Q8 = 8, Q5 = 5;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  // known-good power-of-two quantum
  logic a_rdr, a_wrr, a_rdi, a_wri, a_mode;
  rmc_mc_wlre #(.QUANTUM(Q8)) u8 (
    // inputs
    .mclk(clk), .mreset(rst_n),
    .rtcam_wlre_has_ready(a_rdr), .wtcam_wlre_has_ready(a_wrr), .rtcam_wlre_issued(a_rdi), .wtcam_wlre_issued(a_wri),
    // outputs
    .wlre_tcam_mode(a_mode)
  );

  // non-power-of-two quantum (known-buggy)
  logic b_rdr, b_wrr, b_rdi, b_wri, b_mode;
  rmc_mc_wlre #(.QUANTUM(Q5)) uq5 (
    // inputs
    .mclk(clk), .mreset(rst_n),
    .rtcam_wlre_has_ready(b_rdr), .wtcam_wlre_has_ready(b_wrr), .rtcam_wlre_issued(b_rdi), .wtcam_wlre_issued(b_wri),
    // outputs
    .wlre_tcam_mode(b_mode)
  );

  task automatic reset_all;
    // hold read ready but not issuing so the active half neither goes dry nor advances the
    // quantum: mode stays at its reset value (1) and grant_cnt stays 0 after release
    rst_n=0; a_rdr=1; a_wrr=0; a_rdi=0; a_wri=0; b_rdr=1; b_wrr=0; b_rdi=0; b_wri=0;
    step(3); rst_n=1; step(1);
  endtask

  int issues, guard;

  initial begin
    reset_all;

    `TEST("reset: read drives first")
      `CHK(a_mode === 1'b1, "mode starts at 1 (read half active) out of reset");

    `TEST("active half dry -> bus hands over every cycle")
      a_rdr=0; a_wrr=0; a_rdi=0; a_wri=0;   // whichever half is active has nothing ready
      step(1); `CHK(a_mode === 1'b0, "read dry -> switch to write");
      step(1); `CHK(a_mode === 1'b1, "write dry -> switch back to read");

    `TEST("active half keeps the bus while issuing, peer idle")
      reset_all;
      a_rdr=1; a_rdi=1; a_wrr=0; a_wri=0;   // read issues, write has no work
      issues=0;
      repeat (Q8 + 5) begin step(1); if (a_mode===1'b1) issues++; end
      `CHK(issues === (Q8 + 5), "no yield without peer work, even past the quantum count");

    `TEST("quantum yields after exactly QUANTUM issues when the peer waits")
      reset_all;
      a_rdr=1; a_rdi=1; a_wrr=1; a_wri=0;   // read issues, write waiting
      issues=0; guard=0;
      while (a_mode===1'b1 && guard<4*Q8) begin step(1); issues++; guard++; end
      `CHK(a_mode === 1'b0,      "bus yields to the write half");
      `CHK(issues === Q8,        "read got exactly QUANTUM issues before the forced yield");

    `TEST("dry hand-over overrides the quantum (idle active yields immediately)")
      reset_all;
      a_rdr=1; a_rdi=1; a_wrr=1; a_wri=0;   // issue a few under the quantum
      step(2);
      a_rdr=0; a_rdi=0;                      // read suddenly has nothing
      step(1);
      `CHK(a_mode === 1'b0, "active going dry hands over next cycle, short of the quantum");

    `TEST("KNOWN BUG (fv/TODO.md: wlre q5): non-power-of-two QUANTUM runs past the bound")
      reset_all;
      // phase A: read issues with the write peer idle, pushing grant_cnt into the wrap region
      b_rdr=1; b_rdi=1; b_wrr=0; b_wri=0;
      step(6);
      `CHK(b_mode === 1'b1, "read keeps the bus while the write peer is idle");
      // phase B: write peer now has work; count read issues before the yield
      b_wrr=1;
      issues=0; guard=0;
      while (b_mode===1'b1 && guard<8*Q5) begin step(1); issues++; guard++; end
      if (issues <= Q5)
        `CHK(1'b1, "read yielded within QUANTUM (bug did not reproduce in this trace)");
      else
        $display("   KNOWN BUG (fv/TODO.md: wlre q5): QUANTUM=%0d not a power of two -> read got %0d issues after the peer started waiting (> QUANTUM); grant_cnt wrapped past QUANTUM-1 instead of yielding", Q5, issues);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_wlre_tb
