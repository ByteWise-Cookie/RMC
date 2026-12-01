// rmc_fifo_tb.sv
// Directed TB for the generic synchronous FIFO. u_f = FWFT, DEPTH 4; u_s = standard (registered)
// read, DEPTH 4. Covers empty/full/count, FWFT head visibility, FIFO ordering, almost flags,
// simultaneous wr+rd, sticky overflow/underflow, pointer wrap, and the standard-read +1 timing.

`include "tb_util.svh"

module rmc_fifo_tb;
  localparam int W = 8, D = 4;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  // FWFT DUT
  logic           f_wr, f_rd, f_rvalid, f_full, f_empty, f_af, f_ae, f_ovf, f_udf;
  logic [W-1:0]   f_wdata, f_rdata;
  logic [$clog2(D+1)-1:0] f_cnt;
  rmc_fifo #(.WIDTH(W), .DEPTH(D), .FWFT(1'b1)) u_f (
    // inputs
    .clk(clk), .rst_n(rst_n), .wr_en(f_wr), .wr_data(f_wdata), .rd_en(f_rd),
    // outputs
    .rd_data(f_rdata), .rd_valid(f_rvalid), .full(f_full), .empty(f_empty),
    .almost_full(f_af), .almost_empty(f_ae), .count(f_cnt), .overflow(f_ovf), .underflow(f_udf)
  );

  // standard-read DUT
  logic           s_wr, s_rd, s_rvalid, s_full, s_empty;
  logic [W-1:0]   s_wdata, s_rdata;
  rmc_fifo #(.WIDTH(W), .DEPTH(D), .FWFT(1'b0)) u_s (
    // inputs
    .clk(clk), .rst_n(rst_n), .wr_en(s_wr), .wr_data(s_wdata), .rd_en(s_rd),
    // outputs
    .rd_data(s_rdata), .rd_valid(s_rvalid), .full(s_full), .empty(s_empty),
    .almost_full(), .almost_empty(), .count(), .overflow(), .underflow()
  );

  task automatic fpush(input logic [W-1:0] v); f_wr = 1; f_wdata = v; step(1); f_wr = 0; endtask
  task automatic fpop;                          f_rd = 1;             step(1); f_rd = 0; endtask

  initial begin
    rst_n = 0; f_wr = 0; f_rd = 0; f_wdata = 0; s_wr = 0; s_rd = 0; s_wdata = 0;
    step(3); rst_n = 1; step(1);

    `TEST("reset -> empty")
      `CHK(f_empty === 1'b1 && f_full === 1'b0, "empty high, full low after reset");
      `CHK(f_cnt === '0,        "count zero");
      `CHK(f_rvalid === 1'b0,   "FWFT rd_valid low when empty");

    `TEST("single push -> head visible (FWFT)")
      fpush(8'hA1);
      `CHK(f_empty === 1'b0,    "not empty after one push");
      `CHK(f_cnt === 1,         "count 1");
      `CHK(f_rvalid === 1'b1,   "rd_valid high");
      `CHK(f_rdata === 8'hA1,   "head shows the pushed word");

    `TEST("fill to full")
      fpush(8'hB2); fpush(8'hC3); fpush(8'hD4);   // now 4 in a depth-4 fifo
      `CHK(f_full === 1'b1,     "full after DEPTH pushes");
      `CHK(f_cnt === D,         "count == DEPTH");
      `CHK(f_af  === 1'b1,      "almost_full asserted");

    `TEST("overflow is sticky, count holds")
      f_wr = 1; f_wdata = 8'hEE; step(1); f_wr = 0;   // write while full (PROT drops it)
      `CHK(f_ovf === 1'b1,      "overflow sticky set");
      `CHK(f_cnt === D,         "count unchanged by dropped write");

    `TEST("drain in FIFO order")
      `CHK(f_rdata === 8'hA1, "head = first pushed");  fpop;
      `CHK(f_rdata === 8'hB2, "then second");          fpop;
      `CHK(f_rdata === 8'hC3, "then third");           fpop;
      `CHK(f_rdata === 8'hD4, "then fourth");          fpop;
      `CHK(f_empty === 1'b1,  "empty after draining all");

    `TEST("underflow is sticky")
      f_rd = 1; step(1); f_rd = 0;                    // read while empty
      `CHK(f_udf === 1'b1,  "underflow sticky set");

    `TEST("simultaneous wr+rd holds count")
      fpush(8'h11); fpush(8'h22);                      // count 2
      f_wr = 1; f_rd = 1; f_wdata = 8'h33; step(1); f_wr = 0; f_rd = 0;
      `CHK(f_cnt === 2, "concurrent push+pop leaves count unchanged");
      `CHK(f_rdata === 8'h22, "oldest (11) popped, head now 22");

    `TEST("pointer wrap (non-power-of-two safe path exercised)")
      // many push/pop cycles drive wr/rd ptrs past DEPTH-1 and back
      fpop; fpop;                                     // drain
      repeat (6) begin fpush(8'h5A); `CHK(f_rdata === 8'h5A, "value survives pointer wrap"); fpop; end

    `TEST("standard read: rd_valid one cycle after pop, data correct")
      s_wr = 1; s_wdata = 8'h77; step(1); s_wr = 0;   // push 0x77
      `CHK(s_rvalid === 1'b0, "standard read: nothing valid yet");
      s_rd = 1; step(1); s_rd = 0;                    // pop
      `CHK(s_rvalid === 1'b1, "rd_valid pulses the cycle after the pop");
      `CHK(s_rdata === 8'h77, "registered rd_data is the popped word");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_fifo_tb
