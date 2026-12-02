// rmc_cif_w_accum_tb.sv
// Directed TB for the write accumulator. Beats merge into one 64 B line by their wstrb lanes (the
// line-wide bus means data lands by strobe, not by a shifted offset); the offset walk only paces
// when a line is "done" (its next beat would leave the line, or wlast). Golden from the RTL and
// fv/cif/rmc_cif_w_accum: mask = OR of the beats' wstrb, bytes = last strobing beat, a staged line
// is held until take, wready gates accept while a kept line waits, skip drains with no staging and
// pulses drain_done on wlast.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_w_accum_tb;
  localparam int OFF_W = PKT_OFF_W, DW = AXI_DW, STRB_W = DW/8;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic              wvalid, wready, wlast;
  logic [DW-1:0]     wdata, write_data;
  logic [STRB_W-1:0] wstrb, write_data_strobe;
  logic              stage_en, skip, drain_done;
  logic [OFF_W-1:0]  stage_len;
  logic [2:0]        stage_size;
  logic              stage_valid, take;

  rmc_cif_w_accum dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .wfifo_wacc_valid(wvalid), .wfifo_wacc_data(wdata), .wfifo_wacc_strb(wstrb), .wfifo_wacc_last(wlast),
    .wspl_wacc_stage_en(stage_en), .wspl_wacc_skip(skip), .wspl_wacc_stage_len(stage_len), .wspl_wacc_stage_size(stage_size), .wpkt_wacc_take(take),
    // outputs
    .wacc_wfifo_ready(wready), .wacc_wspl_drain_done(drain_done), .wacc_wpkt_stage_valid(stage_valid),
    .wacc_sram_write_data(write_data), .wacc_sram_write_strobe(write_data_strobe)
  );

  // send one W beat; waits until it is accepted (wready)
  task automatic send_beat(input logic [DW-1:0] d, input logic [STRB_W-1:0] s, input logic last);
    int g; g = 0;
    wvalid = 1; wdata = d; wstrb = s; wlast = last;
    do begin @(posedge clk); #1; g++; end while (!wready && g < 50);
    wvalid = 0;
  endtask
  task automatic do_take; take = 1; step(1); take = 0; endtask

  localparam logic [DW-1:0]     LOW_AA  = {STRB_W{8'hAA}};
  localparam logic [DW-1:0]     HIGH_BB = {STRB_W{8'hBB}};
  localparam logic [STRB_W-1:0] S_LOW   = {{(STRB_W/2){1'b0}}, {(STRB_W/2){1'b1}}}; // bytes 0..31
  localparam logic [STRB_W-1:0] S_HIGH  = {{(STRB_W/2){1'b1}}, {(STRB_W/2){1'b0}}}; // bytes 32..63

  initial begin
    rst_n=0; wvalid=0; wlast=0; wdata=0; wstrb=0; stage_en=0; skip=0; stage_len=0; stage_size=0; take=0;
    step(3); rst_n=1; step(1);

    `TEST("two 32 B beats merge into one 64 B line, mask = OR of their strobes")
      stage_en = 1; skip = 0; stage_len = 0; stage_size = 3'd5;   // 32 B beats
      send_beat(LOW_AA,  S_LOW,  1'b0);     // lower half
      `CHK(stage_valid === 1'b0, "line not done after the first (non-wrapping) beat");
      send_beat(HIGH_BB, S_HIGH, 1'b0);     // upper half -> offset wraps, line done
      `CHK(stage_valid === 1'b1, "line staged once the offset walk fills 64 B");
      `CHK(write_data[0  +: 8] === 8'hAA, "byte 0 from the low-half beat");
      `CHK(write_data[31*8 +: 8] === 8'hAA, "byte 31 from the low-half beat");
      `CHK(write_data[32*8 +: 8] === 8'hBB, "byte 32 from the high-half beat");
      `CHK(write_data[63*8 +: 8] === 8'hBB, "byte 63 from the high-half beat");
      `CHK(write_data_strobe === {STRB_W{1'b1}}, "strobe is the OR of both beats (full line)");

    `TEST("wready gates accept while a staged, un-taken line waits")
      `CHK(wready === 1'b0, "wready low: the kept line blocks further accept until take");
      do_take;
      `CHK(stage_valid === 1'b0, "take clears the staged line");

    `TEST("byte merge: a later beat to the same lane overwrites the earlier one")
      stage_en = 1; skip = 0; stage_len = 0; stage_size = 3'd5;
      send_beat({STRB_W{8'h11}}, S_LOW, 1'b0);   // low half = 0x11
      send_beat({STRB_W{8'h22}}, S_LOW, 1'b1);   // same lanes again, wlast closes the line
      `CHK(stage_valid === 1'b1,              "line staged on wlast");
      `CHK(write_data[0 +: 8] === 8'h22,      "the later beat's byte wins on a lane collision");
      `CHK(write_data_strobe[0] === 1'b1 && write_data_strobe[32] === 1'b0,
           "only the strobed low lanes are valid; untouched high lanes stay 0");
      do_take;

    `TEST("wlast closes a partial line early")
      stage_en = 1; skip = 0; stage_len = 0; stage_size = 3'd5;
      send_beat(LOW_AA, S_LOW, 1'b1);         // single beat, wlast -> line done half-full
      `CHK(stage_valid === 1'b1, "a single wlast beat stages immediately");
      do_take;

    `TEST("skip drains a dropped burst with no staging and pulses drain_done on wlast")
      stage_en = 1; skip = 1; stage_len = 0; stage_size = 3'd5;
      send_beat(LOW_AA, S_LOW, 1'b0);
      `CHK(stage_valid === 1'b0, "nothing staged for a dropped beat");
      // the dropping accumulator always accepts (drain fast)
      wvalid = 1; wdata = HIGH_BB; wstrb = S_HIGH; wlast = 1; @(posedge clk); #1;
      `CHK(drain_done === 1'b1, "drain_done pulses on the dropped burst's last beat");
      wvalid = 0; wlast = 0;
      step(1);
      `CHK(stage_valid === 1'b0, "still nothing staged after a fully drained drop");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_w_accum_tb
