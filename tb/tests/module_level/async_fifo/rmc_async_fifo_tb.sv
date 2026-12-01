// rmc_async_fifo_tb.sv
// Directed TB for the dual-clock CDC FIFO. wclk (period 10) and rclk (period 14) run
// independently; the TB waits out the Gray-pointer synchronizer latency before judging a
// crossing rather than fixing an exact cross-cycle. Covers reset flags, data crossing both
// ways in FIFO order, wfull throttle (writes dropped while full, no corruption), rempty
// reassert after drain, rd_valid == ~rempty, and the conservative almost flags.

`include "tb_util.svh"

module rmc_async_fifo_tb;
  localparam int W = 8, D = 4, SYNC = 2;

  logic wclk = 0, rclk = 0, wrst_n = 0, rrst_n = 0;
  always #5 wclk = ~wclk;
  always #7 rclk = ~rclk;

  logic           wr_en, wfull, walmost_full;
  logic [W-1:0]   wr_data;
  logic           rd_en, rd_valid, rempty, ralmost_empty;
  logic [W-1:0]   rd_data;

  rmc_async_fifo #(.WIDTH(W), .DEPTH(D), .SYNC_STAGES(SYNC)) u_af (
    // write domain
    .wclk(wclk), .wrst_n(wrst_n), .wr_en(wr_en), .wr_data(wr_data),
    .wfull(wfull), .walmost_full(walmost_full),
    // read domain
    .rclk(rclk), .rrst_n(rrst_n), .rd_en(rd_en), .rd_data(rd_data),
    .rd_valid(rd_valid), .rempty(rempty), .ralmost_empty(ralmost_empty)
  );

  // one word in on wclk; returns whether the write was accepted (not full)
  task automatic wpush(input logic [W-1:0] v, output bit took);
    @(posedge wclk); #1;
    took = ~wfull;
    wr_en = 1; wr_data = v;
    @(posedge wclk); #1;
    wr_en = 0;
  endtask

  // wait for a crossing to settle (SYNC stages + registered flag + margin)
  task automatic wsettle; repeat (SYNC + 3) @(posedge wclk); #1; endtask
  task automatic rsettle; repeat (SYNC + 3) @(posedge rclk); #1; endtask

  // pop the head once rempty is clear; returns the head word seen before the pop
  task automatic rpop(output logic [W-1:0] v);
    int guard; guard = 0;
    while (rempty && guard < 100) begin @(posedge rclk); #1; guard++; end
    v = rd_data;
    rd_en = 1; @(posedge rclk); #1; rd_en = 0;
  endtask

  logic [W-1:0] got;
  bit took;

  initial begin
    wr_en = 0; rd_en = 0; wr_data = 0;
    wrst_n = 0; rrst_n = 0;
    repeat (6) @(posedge rclk);
    wrst_n = 1; rrst_n = 1;
    repeat (3) @(posedge rclk); #1;

    `TEST("reset -> empty, not full")
      `CHK(rempty === 1'b1,   "rempty asserted out of reset");
      `CHK(wfull  === 1'b0,   "wfull low out of reset");
      `CHK(rd_valid === 1'b0, "rd_valid low when empty");

    `TEST("a single word crosses wclk->rclk and shows at the head (FWFT)")
      wpush(8'hA1, took);
      `CHK(took === 1'b1, "write accepted (fifo had room)");
      rsettle;
      `CHK(rempty === 1'b0,    "rempty clears after the write pointer syncs across");
      `CHK(rd_valid === 1'b1,  "rd_valid high once a word is visible");
      `CHK(rd_data === 8'hA1,  "head word equals what was written");
      // drain it back to empty for the next test
      rpop(got);
      rsettle;
      `CHK(rempty === 1'b1, "rempty reasserts after the lone word is popped");

    `TEST("multiple words cross in FIFO order")
      wpush(8'h11, took); wpush(8'h22, took); wpush(8'h33, took);
      rsettle;
      rpop(got); `CHK(got === 8'h11, "first out = first in");
      rpop(got); `CHK(got === 8'h22, "then second");
      rpop(got); `CHK(got === 8'h33, "then third");
      rsettle;
      `CHK(rempty === 1'b1, "empty after all three drained");

    `TEST("wfull throttles: DEPTH writes fill, the next is dropped")
      // reader idle, so the write side sees a full fifo after DEPTH words
      wpush(8'hD0, took); `CHK(took === 1'b1, "word 0 accepted");
      wpush(8'hD1, took); `CHK(took === 1'b1, "word 1 accepted");
      wpush(8'hD2, took); `CHK(took === 1'b1, "word 2 accepted");
      wpush(8'hD3, took); `CHK(took === 1'b1, "word 3 accepted");
      @(posedge wclk); #1;
      `CHK(wfull === 1'b1, "wfull asserted after DEPTH words with reader idle");
      `CHK(walmost_full === 1'b1, "walmost_full asserted at/near full");
      wpush(8'hEE, took);
      `CHK(took === 1'b0, "fifth write refused while full");

    `TEST("the dropped write did not corrupt the queue")
      rsettle;
      rpop(got); `CHK(got === 8'hD0, "drains D0..D3 in order, EE never stored");
      rpop(got); `CHK(got === 8'hD1, "D1");
      rpop(got); `CHK(got === 8'hD2, "D2");
      rpop(got); `CHK(got === 8'hD3, "D3");
      rsettle;
      `CHK(rempty === 1'b1, "empty again, exactly DEPTH words came out");

    `TEST("wfull releases once the reader drains")
      wsettle;
      `CHK(wfull === 1'b0, "wfull clears after the read pointer syncs back");

    `TEST("ralmost_empty flags a near-empty queue")
      wpush(8'h5A, took);
      rsettle;
      `CHK(ralmost_empty === 1'b1, "one word in flight -> almost_empty (occ <= AE_THRESH)");
      rpop(got);
      rsettle;
      `CHK(rempty === 1'b1, "back to empty");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_async_fifo_tb
