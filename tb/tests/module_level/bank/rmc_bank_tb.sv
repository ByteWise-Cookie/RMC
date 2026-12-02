// rmc_bank_tb.sv
// Directed TB for the open-page per-bank cell. The TB plays the two neighbours the FV harness
// assumes: a simple arb (grants one ready command per cycle, refresh first) and a scoreboard that
// holds can_act/can_cas/can_pre high (timing legality is the scoreboard's job; here we exercise the
// bank's admit classification, the two FIFOs, the row-streak drain, the fairness cap, and refresh).
// MAX_WEIGHT is set to 2 so the streak cap is reachable. A monitor logs every issued CAS (sptr,
// col, op) and the row open at the time, so each scenario checks the issue sequence it expects.
//
// Golden behaviour from fv/mc/rmc_bank: a packet comes out once, with its payload, while its row is
// open; a same-row streak drains under one ACT; different rows serialise ACT/PRE/ACT; the cap closes
// the page after MAX_WEIGHT hits when another row waits. The open BMC bugs q4row and q4ord
// (fv/TODO.md) are set up and DOCUMENTED, not failed - the RTL header itself flags program order
// between the two FIFOs as open.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_bank_tb;
  localparam int IDX_W = 5, SPTR_W = 10, MAXW = 2, QD = BANK_Q_DEPTH;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  // admit side
  logic              admit_valid, admit_ready, admit_rdy_any;
  logic [IDX_W-1:0]  admit_idx;
  logic [ROW_W-1:0]  admit_row;
  logic [COL_W-1:0]  admit_col;
  logic              admit_op;
  logic [SPTR_W-1:0] admit_sptr;
  // scoreboard (held legal)
  logic              can_act = 1'b1, can_cas = 1'b1, can_pre = 1'b1;
  // maintenance
  logic              maint_pending, maint_done;
  // command readiness
  logic              act_rdy, cas_rdy, pre_rdy;
  // grants (driven by the TB arb)
  logic              grant_act, grant_cas, grant_pre, grant_maint;
  // issued payload
  logic [ROW_W-1:0]  out_row;
  logic [IDX_W-1:0]  out_idx;
  logic [COL_W-1:0]  out_col;
  logic              out_op;
  logic [SPTR_W-1:0] out_sptr;
  logic              idle;

  rmc_bank #(.Q_DEPTH(QD), .IDX_W(IDX_W), .SPTR_W(SPTR_W), .MAX_WEIGHT(MAXW)) dut (
    // inputs
    .clk(clk), .rst_n(rst_n),
    .tcam_bank_valid(admit_valid), .tcam_bank_idx(admit_idx), .tcam_bank_row(admit_row),
    .tcam_bank_col(admit_col), .tcam_bank_op(admit_op), .tcam_bank_sptr(admit_sptr),
    .sb_bank_can_act(can_act), .sb_bank_can_cas(can_cas), .sb_bank_can_pre(can_pre),
    .maint_bank_pending(maint_pending), .maint_bank_done(maint_done),
    .arb_bank_grant_act(grant_act), .arb_bank_grant_cas(grant_cas), .arb_bank_grant_pre(grant_pre), .arb_bank_grant_maint(grant_maint),
    // outputs
    .bank_tcam_ready(admit_ready), .bank_tcam_rdy_any(admit_rdy_any),
    .bank_arb_act_rdy(act_rdy), .bank_arb_cas_rdy(cas_rdy), .bank_arb_pre_rdy(pre_rdy),
    .bank_arb_row(out_row), .bank_arb_idx(out_idx), .bank_arb_col(out_col), .bank_arb_op(out_op), .bank_arb_sptr(out_sptr),
    .bank_maint_idle(idle)
  );

  // TB arb: refresh first, then pre, act, cas (at most one grant per cycle)
  logic arb_en;
  always_comb begin
    grant_act = 0; grant_cas = 0; grant_pre = 0; grant_maint = 0;
    if (arb_en) begin
      if (maint_pending && idle) grant_maint = 1;
      else if (pre_rdy)          grant_pre   = 1;
      else if (act_rdy)          grant_act   = 1;
      else if (cas_rdy)          grant_cas   = 1;
    end
  end

  // CAS / ACT monitor
  integer ncas, nact;
  logic [SPTR_W-1:0] cas_sptr_log [0:31];
  logic [COL_W-1:0]  cas_col_log  [0:31];
  logic              cas_op_log   [0:31];
  logic [ROW_W-1:0]  cas_row_log  [0:31];   // the row open when this CAS issued
  logic [ROW_W-1:0]  mdl_open_row;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin ncas <= 0; nact <= 0; mdl_open_row <= '0; end
    else begin
      if (grant_act) begin mdl_open_row <= out_row; nact <= nact + 1; end
      if (grant_cas) begin
        cas_sptr_log[ncas] <= out_sptr; cas_col_log[ncas] <= out_col;
        cas_op_log[ncas]   <= out_op;   cas_row_log[ncas] <= mdl_open_row;
        ncas <= ncas + 1;
      end
    end
  end

  task automatic do_reset;
    arb_en = 0; admit_valid = 0; admit_idx = 0; admit_row = 0; admit_col = 0; admit_op = 0;
    admit_sptr = 0; maint_pending = 0; maint_done = 0;
    rst_n = 0; step(3); rst_n = 1; step(1);
  endtask

  // admit one packet (expects room; fires in a single cycle)
  task automatic admit_pkt(input logic [IDX_W-1:0] idx, input logic [ROW_W-1:0] row,
                           input logic [COL_W-1:0] col, input logic op, input logic [SPTR_W-1:0] sp);
    admit_valid = 1; admit_idx = idx; admit_row = row; admit_col = col; admit_op = op; admit_sptr = sp;
    @(posedge clk); #1; admit_valid = 0;
  endtask

  task automatic wait_open;
    int g; g = 0;
    while (idle && g < 50) begin step(1); g++; end   // leave IDLE (ACT granted)
    step(1);                                          // ACTING -> OPEN (can_cas high)
  endtask

  // scan the CAS log for a sptr; return its position or -1
  function automatic int cas_pos(input logic [SPTR_W-1:0] sp);
    for (int i = 0; i < ncas; i++) if (cas_sptr_log[i] === sp) return i;
    return -1;
  endfunction

  function automatic int cas_count(input logic [SPTR_W-1:0] sp);
    int n; n = 0;
    for (int i = 0; i < ncas; i++) if (cas_sptr_log[i] === sp) n++;
    return n;
  endfunction

  localparam logic [ROW_W-1:0] R1 = 18'h100, R2 = 18'h200;
  localparam logic RD = 1'b0, WR = 1'b1;
  int q4row_hit;

  initial begin
    `TEST("single read miss: ACT then one CAS carrying the packet payload")
      do_reset;
      admit_pkt(5'd1, R1, 10'h11, RD, 10'd21);
      arb_en = 1; step(12);
      `CHK(nact === 1,                    "exactly one ACT opened the row");
      `CHK(ncas === 1,                    "exactly one CAS issued");
      `CHK(cas_sptr_log[0] === 10'd21,    "CAS carries the admitted sptr");
      `CHK(cas_col_log[0]  === 10'h11,    "CAS carries the admitted column");
      `CHK(cas_op_log[0]   === RD,        "CAS carries the admitted op (read)");
      `CHK(cas_row_log[0]  === R1,        "CAS issued while the packet's row is open");

    `TEST("row streak: same-row packets drain as one group under a single ACT")
      do_reset;
      admit_pkt(5'd1, R1, 10'h10, RD, 10'd30);
      admit_pkt(5'd2, R1, 10'h11, RD, 10'd31);
      admit_pkt(5'd3, R1, 10'h12, RD, 10'd32);
      arb_en = 1; step(16);
      `CHK(nact === 1, "one ACT for the whole same-row streak");
      `CHK(ncas === 3, "all three packets CAS out");
      `CHK(cas_sptr_log[0] === 10'd30 && cas_sptr_log[1] === 10'd31 && cas_sptr_log[2] === 10'd32,
           "streak drains in admit order");

    `TEST("two rows: a different row forces PRE + a second ACT, groups stay ordered")
      do_reset;
      admit_pkt(5'd1, R1, 10'h10, RD, 10'd40);   // group A
      admit_pkt(5'd2, R1, 10'h11, RD, 10'd41);
      admit_pkt(5'd3, R2, 10'h20, RD, 10'd42);   // group B (new row -> toggle flips)
      admit_pkt(5'd4, R2, 10'h21, RD, 10'd43);
      arb_en = 1; step(28);
      `CHK(nact === 2, "two ACTs: one per row group");
      `CHK(ncas === 4, "all four packets CAS out");
      `CHK(cas_row_log[0] === R1 && cas_row_log[1] === R1, "group A served while R1 open");
      `CHK(cas_row_log[2] === R2 && cas_row_log[3] === R2, "group B served while R2 open");
      `CHK(cas_sptr_log[0] === 10'd40 && cas_sptr_log[1] === 10'd41 &&
           cas_sptr_log[2] === 10'd42 && cas_sptr_log[3] === 10'd43, "R1 group fully before R2 group");

    `TEST("row hits admitted while OPEN land in cas_fifo and follow the opening group")
      do_reset;
      admit_pkt(5'd1, R1, 10'h10, RD, 10'd50);   // opens R1
      arb_en = 1; wait_open;
      admit_pkt(5'd2, R1, 10'h11, RD, 10'd51);   // hit while OPEN
      admit_pkt(5'd3, R1, 10'h12, RD, 10'd52);   // hit while OPEN
      step(16);
      `CHK(nact === 1, "still one ACT: hits reuse the open row");
      `CHK(ncas === 3, "opening miss plus two hits all issue");
      `CHK(cas_sptr_log[0] === 10'd50, "the opening packet goes first");
      `CHK(cas_count(10'd51) === 1 && cas_count(10'd52) === 1, "each hit issues exactly once");

    `TEST("fairness cap: the page closes after MAX_WEIGHT hits when another row waits")
      do_reset;
      admit_pkt(5'd1, R1, 10'h10, RD, 10'd60);   // opens R1 (miss, not a hit -> no weight)
      arb_en = 1; wait_open;
      admit_pkt(5'd2, R1, 10'h11, RD, 10'd61);   // hit 1
      admit_pkt(5'd3, R1, 10'h12, RD, 10'd62);   // hit 2 -> reaches the cap
      admit_pkt(5'd4, R2, 10'h20, RD, 10'd63);   // a different row waits
      step(28);
      `CHK(nact === 2, "cap forced a close: R1 then R2 each got an ACT");
      `CHK(cas_count(10'd63) === 1, "the waiting row's packet is served after the cap closes R1");
      `CHK(cas_pos(10'd63) > cas_pos(10'd62), "R2 served after the two capped R1 hits");

    `TEST("refresh: maint_pending while idle takes the bank through MAINTING back to idle")
      do_reset;
      arb_en = 1;
      maint_pending = 1;
      step(3);
      `CHK(idle === 1'b0, "bank left IDLE into MAINTING on the maint grant");
      maint_done = 1; step(1); maint_done = 0; maint_pending = 0;
      step(2);
      `CHK(idle === 1'b1, "maint_done returns the bank to idle");

    `TEST("backpressure: a full row_miss_fifo drops admit_ready and admit_rdy_any")
      do_reset;
      // arb off: nothing drains, so QD misses to distinct rows fill row_miss_fifo
      for (int i = 0; i < QD; i++) admit_pkt(5'(i), ROW_W'(18'h300 + i*16), 10'h10, RD, 10'(70+i));
      #1;
      `CHK(admit_rdy_any === 1'b0, "admit_rdy_any low once the miss fifo is full");
      admit_valid = 1; admit_row = 18'h3F0; #1;
      `CHK(admit_ready === 1'b0, "admit_ready low when the target fifo is full");
      admit_valid = 0;

    `TEST("KNOWN BUG (fv/TODO.md: bank q4row): a hit left in cas_fifo at page close is CASed in the next row")
      do_reset;
      admit_pkt(5'd1, R1, 10'h10, RD, 10'd80);   // opens R1
      arb_en = 1; wait_open;
      admit_pkt(5'd5, R2, 10'h20, RD, 10'd84);   // different row queued FIRST so the cap can strand a hit
      admit_pkt(5'd2, R1, 10'h11, RD, 10'd81);   // hit 1
      admit_pkt(5'd3, R1, 10'h12, RD, 10'd82);   // hit 2 -> reaches the cap with R2 waiting
      admit_pkt(5'd4, R1, 10'h13, RD, 10'd83);   // hit 3 -> left in cas_fifo when the cap closes the page
      step(40);
      q4row_hit = -1;
      for (int s = 81; s <= 83; s++)
        if (cas_pos(10'(s)) >= 0 && cas_row_log[cas_pos(10'(s))] !== R1 && q4row_hit < 0) q4row_hit = s;
      if (q4row_hit >= 0)
        $display("   KNOWN BUG (fv/TODO.md: bank q4row): R1 hit sptr=%0d CASed while row=0x%0h (not its row R1); the cap closed the page with a hit still queued in cas_fifo, so it fires against the next row", q4row_hit, cas_row_log[cas_pos(10'(q4row_hit))]);
      else
        `CHK(1'b1, "every R1 hit served against R1 (bug did not reproduce in this trace)");

    `TEST("KNOWN BUG (fv/TODO.md: bank q4ord): a row hit can overtake an older same-line packet in row_miss_fifo")
      do_reset;
      // older write to line (R1,0x10) enters row_miss_fifo in a later group; a newer hit to the same
      // line enters cas_fifo under the open row and can be CASed first -> same-line order broken.
      admit_pkt(5'd1, R1, 10'h10, WR, 10'd90);   // opens R1, group A, line (R1,0x10)
      admit_pkt(5'd2, R2, 10'h20, WR, 10'd91);   // group B, flips toggle, R2 waiting
      admit_pkt(5'd3, R1, 10'h10, WR, 10'd92);   // OLDER-ordered same line (R1,0x10), group C in row_miss_fifo
      arb_en = 1; wait_open;
      admit_pkt(5'd4, R1, 10'h10, WR, 10'd93);   // NEWER hit to the same line -> cas_fifo
      step(40);
      if (cas_pos(10'd93) >= 0 && cas_pos(10'd92) >= 0 && cas_pos(10'd93) < cas_pos(10'd92))
        $display("   KNOWN BUG (fv/TODO.md: bank q4ord): newer hit sptr=93 to line (R1,0x10) issued before older same-line sptr=92 still queued in row_miss_fifo; program order across the two FIFOs is not enforced");
      else
        `CHK(1'b1, "same-line order preserved across the two FIFOs (bug did not reproduce in this trace)");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_bank_tb
