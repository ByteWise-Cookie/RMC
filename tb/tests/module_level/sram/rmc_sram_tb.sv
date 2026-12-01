// rmc_sram_tb.sv
// Directed TB for the simple-dual-port RAM. Five DUTs pin down the parametric behaviour:
//   u0  RD_LAT=0  WRITE_FIRST  - combinational read + same-addr write bypass
//   u1w RD_LAT=1  WRITE_FIRST  - 1-cycle read, collision forwards the new word
//   u1r RD_LAT=1  READ_FIRST   - 1-cycle read, collision returns the old word
//   u1n RD_LAT=1  NO_CHANGE    - 1-cycle read, collision holds the previous output
//   u2  RD_LAT=2  WRITE_FIRST  - read + output register, data arrives one cycle later
// Each check states the read-latency or collision rule it proves.

`include "tb_util.svh"

module rmc_sram_tb;
  localparam int W = 8, D = 8, AW = 3;

  logic clk = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  // u0 - comb read, WRITE_FIRST
  logic         c_we, c_re; logic [AW-1:0] c_wa, c_ra; logic [W-1:0] c_wd, c_rd;
  rmc_sram #(.WIDTH(W), .DEPTH(D), .RD_LAT(0), .COLLIDE("WRITE_FIRST")) u0 (
    // inputs
    .clk(clk), .we(c_we), .waddr(c_wa), .wdata(c_wd), .re(c_re), .raddr(c_ra),
    // outputs
    .rdata(c_rd)
  );

  // u1w - 1-cycle, WRITE_FIRST
  logic         a_we, a_re; logic [AW-1:0] a_wa, a_ra; logic [W-1:0] a_wd, a_rd;
  rmc_sram #(.WIDTH(W), .DEPTH(D), .RD_LAT(1), .COLLIDE("WRITE_FIRST")) u1w (
    // inputs
    .clk(clk), .we(a_we), .waddr(a_wa), .wdata(a_wd), .re(a_re), .raddr(a_ra),
    // outputs
    .rdata(a_rd)
  );

  // u1r - 1-cycle, READ_FIRST
  logic         b_we, b_re; logic [AW-1:0] b_wa, b_ra; logic [W-1:0] b_wd, b_rd;
  rmc_sram #(.WIDTH(W), .DEPTH(D), .RD_LAT(1), .COLLIDE("READ_FIRST")) u1r (
    // inputs
    .clk(clk), .we(b_we), .waddr(b_wa), .wdata(b_wd), .re(b_re), .raddr(b_ra),
    // outputs
    .rdata(b_rd)
  );

  // u1n - 1-cycle, NO_CHANGE
  logic         n_we, n_re; logic [AW-1:0] n_wa, n_ra; logic [W-1:0] n_wd, n_rd;
  rmc_sram #(.WIDTH(W), .DEPTH(D), .RD_LAT(1), .COLLIDE("NO_CHANGE")) u1n (
    // inputs
    .clk(clk), .we(n_we), .waddr(n_wa), .wdata(n_wd), .re(n_re), .raddr(n_ra),
    // outputs
    .rdata(n_rd)
  );

  // u2 - 2-cycle, WRITE_FIRST
  logic         d_we, d_re; logic [AW-1:0] d_wa, d_ra; logic [W-1:0] d_wd, d_rd;
  rmc_sram #(.WIDTH(W), .DEPTH(D), .RD_LAT(2), .COLLIDE("WRITE_FIRST")) u2 (
    // inputs
    .clk(clk), .we(d_we), .waddr(d_wa), .wdata(d_wd), .re(d_re), .raddr(d_ra),
    // outputs
    .rdata(d_rd)
  );

  initial begin
    c_we=0; c_re=0; c_wa=0; c_ra=0; c_wd=0;
    a_we=0; a_re=0; a_wa=0; a_ra=0; a_wd=0;
    b_we=0; b_re=0; b_wa=0; b_ra=0; b_wd=0;
    n_we=0; n_re=0; n_wa=0; n_ra=0; n_wd=0;
    d_we=0; d_re=0; d_wa=0; d_ra=0; d_wd=0;
    step(2);

    `TEST("RD_LAT=0: combinational read returns the stored word")
      c_we=1; c_wa=3'd2; c_wd=8'h55; step(1); c_we=0;   // store, commits at the edge
      c_ra=3'd2; #1;
      `CHK(c_rd === 8'h55, "comb read of a written address returns its data with no clock");

    `TEST("RD_LAT=0: WRITE_FIRST bypasses a same-address write combinationally")
      c_ra=3'd4; c_we=1; c_wa=3'd4; c_wd=8'hC7; #1;      // write and read addr 4 same instant
      `CHK(c_rd === 8'hC7, "rdata forwards wdata on a same-address collision");
      c_we=0; #1;

    `TEST("RD_LAT=1: read data appears exactly one cycle after re")
      a_we=1; a_wa=3'd1; a_wd=8'h11; step(1); a_we=0;    // preload addr 1
      a_re=1; a_ra=3'd1; step(1); a_re=0;                // capture at this edge
      `CHK(a_rd === 8'h11, "registered read returns addr 1 one cycle later");

    `TEST("RD_LAT=1 WRITE_FIRST: a collision forwards the new word")
      a_we=1; a_wa=3'd1; a_wd=8'hAA; a_re=1; a_ra=3'd1; step(1); a_we=0; a_re=0;
      `CHK(a_rd === 8'hAA, "simultaneous write+read of addr 1 returns the new value");

    `TEST("RD_LAT=1 READ_FIRST: a collision returns the old word")
      b_we=1; b_wa=3'd1; b_wd=8'h11; step(1); b_we=0;    // preload 0x11
      b_we=1; b_wa=3'd1; b_wd=8'hAA; b_re=1; b_ra=3'd1; step(1); b_we=0; b_re=0;
      `CHK(b_rd === 8'h11, "read sees the pre-write value on a collision");
      b_re=1; b_ra=3'd1; step(1); b_re=0;
      `CHK(b_rd === 8'hAA, "the write still landed: next read returns 0xAA");

    `TEST("RD_LAT=1 NO_CHANGE: a collision holds the previous output")
      n_we=1; n_wa=3'd1; n_wd=8'h11; step(1); n_we=0;    // preload 0x11
      n_re=1; n_ra=3'd1; step(1); n_re=0;                // output now 0x11
      `CHK(n_rd === 8'h11, "primed output holds 0x11");
      n_we=1; n_wa=3'd1; n_wd=8'hAA; n_re=1; n_ra=3'd1; step(1); n_we=0; n_re=0;
      `CHK(n_rd === 8'h11, "collision leaves the output unchanged at 0x11");

    `TEST("RD_LAT=2: output register delays data by one extra cycle")
      d_we=1; d_wa=3'd2; d_wd=8'h7E; step(1); d_we=0;    // addr 2 = 0x7E
      d_we=1; d_wa=3'd5; d_wd=8'h30; step(1); d_we=0;    // addr 5 = 0x30
      d_re=1; d_ra=3'd5; step(1);                        // flush pipe with 0x30
      d_re=0; step(1);
      `CHK(d_rd === 8'h30, "pipeline primed: addr 5 = 0x30 at the output");
      d_re=1; d_ra=3'd2; step(1); d_re=0;                // one cycle after re
      `CHK(d_rd === 8'h30, "after 1 cycle the new word has not reached the output reg yet");
      step(1);
      `CHK(d_rd === 8'h7E, "after 2 cycles addr 2 = 0x7E arrives");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_sram_tb
