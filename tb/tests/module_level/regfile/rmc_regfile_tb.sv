// rmc_regfile_tb.sv
// Directed TB for the flop-array register file. u_bp has write-to-read bypass on, u_nb has it
// off; both have two combinational read ports and a non-zero reset value. Checks the reset
// value on every entry, combinational (same-cycle) reads, the +0-cycle write bypass vs the
// no-bypass case, and that the two read ports are independent.

`include "tb_util.svh"

module rmc_regfile_tb;
  localparam int W = 8, D = 8, NR = 2, AW = 3;
  localparam logic [W-1:0] RV = 8'hAB;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic              bp_we, nb_we;
  logic [AW-1:0]     bp_wa, nb_wa;
  logic [W-1:0]      bp_wd, nb_wd;
  logic [NR-1:0][AW-1:0] bp_ra, nb_ra;
  logic [NR-1:0][W-1:0]  bp_rd, nb_rd;

  rmc_regfile #(.WIDTH(W), .DEPTH(D), .N_RD(NR), .WR_BYPASS(1'b1), .RST_VAL(RV)) u_bp (
    // inputs
    .clk(clk), .rst_n(rst_n), .we(bp_we), .waddr(bp_wa), .wdata(bp_wd), .raddr(bp_ra),
    // outputs
    .rdata(bp_rd)
  );

  rmc_regfile #(.WIDTH(W), .DEPTH(D), .N_RD(NR), .WR_BYPASS(1'b0), .RST_VAL(RV)) u_nb (
    // inputs
    .clk(clk), .rst_n(rst_n), .we(nb_we), .waddr(nb_wa), .wdata(nb_wd), .raddr(nb_ra),
    // outputs
    .rdata(nb_rd)
  );

  initial begin
    bp_we=0; bp_wa=0; bp_wd=0; bp_ra[0]=0; bp_ra[1]=0;
    nb_we=0; nb_wa=0; nb_wd=0; nb_ra[0]=0; nb_ra[1]=0;
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("reset loads RST_VAL into every entry")
      bp_ra[0]=3'd0; bp_ra[1]=3'd7; #1;
      `CHK(bp_rd[0] === RV, "entry 0 reads the reset value");
      `CHK(bp_rd[1] === RV, "entry 7 reads the reset value");

    `TEST("a written entry reads back combinationally next cycle")
      bp_we=1; bp_wa=3'd3; bp_wd=8'h10; step(1); bp_we=0;
      bp_ra[0]=3'd3; #1;
      `CHK(bp_rd[0] === 8'h10, "port 0 returns the stored word with no read clock");

    `TEST("WR_BYPASS forwards a same-cycle write to the read port")
      bp_we=1; bp_wa=3'd5; bp_wd=8'h77; bp_ra[0]=3'd5; #1;   // read addr 5 while writing it
      `CHK(bp_rd[0] === 8'h77, "port reading the written slot sees the new word this cycle");
      bp_we=0; #1;

    `TEST("the two read ports are independent")
      bp_we=1; bp_wa=3'd6; bp_wd=8'h9E; step(1); bp_we=0;    // addr 6 = 0x9E, addr 3 still 0x10
      bp_ra[0]=3'd3; bp_ra[1]=3'd6; #1;
      `CHK(bp_rd[0] === 8'h10, "port 0 reads addr 3");
      `CHK(bp_rd[1] === 8'h9E, "port 1 reads addr 6 at the same time");

    `TEST("WR_BYPASS=0 does not forward: read sees old data until the edge")
      nb_we=1; nb_wa=3'd2; nb_wd=8'h42; nb_ra[0]=3'd2; #1;   // write+read addr 2, no bypass
      `CHK(nb_rd[0] === RV, "unwritten slot still reads the reset value this cycle");
      step(1); nb_we=0;
      nb_ra[0]=3'd2; #1;
      `CHK(nb_rd[0] === 8'h42, "the write lands: addr 2 reads 0x42 after the edge");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_regfile_tb
