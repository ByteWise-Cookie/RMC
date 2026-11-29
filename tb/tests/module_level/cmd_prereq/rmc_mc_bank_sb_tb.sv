// rmc_mc_bank_sb_tb.sv
// Deadline scoreboard against a reference that keeps absolute deadlines in unbounded time, with a
// short gc (GC_W=10, so it wraps every 1024 cycles) and long idle stretches. A second instance
// with the default 20-bit gc is left idle for more than two wraps.
//
//   iverilog -g2012 -s rmc_mc_bank_sb_tb -o /tmp/sb.vvp rtl/mc/rmc_mc_bank_sb.sv \
//     tb/tests/module_level/cmd_prereq/rmc_mc_bank_sb_tb.sv && vvp /tmp/sb.vvp

`timescale 1ns/1ps

module rmc_mc_bank_sb_tb;
  localparam int GC_W = 10, TW = 8, HALF = 1 << (GC_W - 1);

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  longint now = 0;                              // cycles since reset, never wraps
  logic [GC_W-1:0] gc;
  logic [19:0]     gc20;
  always @(posedge mclk or negedge mreset)
    if (!mreset) now <= 0; else now <= now + 1;
  assign gc   = GC_W'(now);
  assign gc20 = 20'(now);

  logic [TW-1:0] t_rcd = 0, t_rp = 0, t_ras = 0, t_rtp = 0, t_wr = 0;
  logic grant_act = 0, grant_cas = 0, grant_pre = 0, cas_is_write = 0;
  logic can_act, can_cas, can_pre, a20, c20, p20;

  rmc_mc_bank_sb #(.GC_W(GC_W), .TIMER_W(TW)) dut (.*);

  logic g20_act = 0, g20_pre = 0;
  rmc_mc_bank_sb u20 (.mclk(mclk), .mreset(mreset), .gc(gc20), .t_rcd(11'd5), .t_rp(11'd7),
    .t_ras(11'd9), .t_rtp(11'd3), .t_wr(11'd11), .grant_act(g20_act), .grant_cas(1'b0),
    .grant_pre(g20_pre), .cas_is_write(1'b0), .can_act(a20), .can_cas(c20), .can_pre(p20));

  // reference: earliest cycle at which each command is legal
  longint ref_act = 0, ref_cas = 0, ref_pre = 0;
  always @(posedge mclk) if (mreset) begin
    if (grant_act) begin ref_cas = now + t_rcd; ref_pre = now + t_ras; end
    else if (grant_cas) begin
      longint d;
      d = now + (cas_is_write ? t_wr : t_rtp);
      if (d > ref_pre) ref_pre = d;
    end
    if (grant_pre) ref_act = now + t_rp;
  end

  int errors = 0, n_act = 0, n_cas = 0, n_pre = 0, n_idle_wraps = 0, n_wr_hold = 0;
  longint last_event = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 10) $display("FAIL now=%0d %s", now, what);
  endtask

  always @(negedge mclk) if (mreset) begin
    #4;
    if (can_act !== (now >= ref_act)) fail($sformatf("can_act %b, legal from %0d", can_act, ref_act));
    if (can_cas !== (now >= ref_cas)) fail($sformatf("can_cas %b, legal from %0d", can_cas, ref_cas));
    if (can_pre !== (now >= ref_pre)) fail($sformatf("can_pre %b, legal from %0d", can_pre, ref_pre));
    if (now - last_event == 3 * (1 << GC_W)) n_idle_wraps++;
    if (!can_pre && cas_is_write) n_wr_hold++;
  end

  initial begin
    repeat (3) @(negedge mclk);
    mreset = 1;
    // random commands, separated now and then by idle stretches of several gc periods
    for (int i = 0; i < 200000; i++) begin
      @(negedge mclk);
      grant_act = 0; grant_cas = 0; grant_pre = 0;
      if (i % 200 == 0) begin
        t_rcd = TW'($urandom); t_rp = TW'($urandom); t_ras = TW'($urandom);
        t_rtp = TW'($urandom % 20); t_wr = TW'($urandom);
      end
      case ($urandom % 12)
        0: begin grant_act = 1; n_act++; end
        1, 2: begin grant_cas = 1; cas_is_write = 1'($urandom); n_cas++; end
        3: begin grant_pre = 1; n_pre++; end
        default: ;
      endcase
      if (grant_act || grant_cas || grant_pre) last_event = now;
      if ($urandom % 3000 == 0) begin
        grant_act = 0; grant_cas = 0; grant_pre = 0;
        repeat (HALF / 2 + ($urandom % (5 << GC_W))) @(negedge mclk);
      end
    end
    // the original failure: an idle bank with the 20-bit gc, past two wraps
    @(negedge mclk); grant_act = 0; grant_cas = 0; grant_pre = 0;
    g20_act = 1; @(negedge mclk); g20_act = 0; repeat (20) @(negedge mclk);
    g20_pre = 1; @(negedge mclk); g20_pre = 0; repeat (20) @(negedge mclk);
    for (int i = 0; i < 2300; i++) begin
      repeat (1000) @(negedge mclk);
      if (a20 !== 1'b1 || c20 !== 1'b1 || p20 !== 1'b1) begin
        fail($sformatf("idle bank lost eligibility: act=%b cas=%b pre=%b", a20, c20, p20));
        break;
      end
    end

    $display("act=%0d cas=%0d pre=%0d long_idles=%0d cycles=%0d", n_act, n_cas, n_pre, n_idle_wraps, now);
    if (n_act < 5000 || n_cas < 10000 || n_idle_wraps < 5 || n_wr_hold == 0 || now < 2_097_152)
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

endmodule : rmc_mc_bank_sb_tb
