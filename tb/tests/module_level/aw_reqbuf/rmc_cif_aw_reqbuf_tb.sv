// rmc_cif_aw_reqbuf_tb.sv
// Directed TB for the AW request buffer (in-order descriptor FIFO). DEPTH=4. Golden from the RTL /
// fv/cif/rmc_cif_aw_reqbuf data-order scoreboard: descriptors hand out in push order with their
// {id, addr, len, size, err} intact; full gates push; valid tracks occupancy; a push and pop can
// land together.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_aw_reqbuf_tb;
  localparam int DEPTH = 4, AW = SYS_ADDR_W, IDW = 8;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic              push, full, valid, pop;
  logic [IDW-1:0]    in_id,  out_id;
  logic [AW-1:0]     in_addr, out_addr;
  logic [7:0]        in_len,  out_len;
  logic [2:0]        in_size, out_size;
  logic [1:0]        in_err,  out_err;

  rmc_cif_aw_reqbuf #(.DEPTH(DEPTH), .AXI_AW(AW), .AXI_IDW(IDW)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .axi_awbuf_push(push), .axi_awbuf_id(in_id), .axi_awbuf_addr(in_addr), .axi_awbuf_len(in_len), .axi_awbuf_size(in_size), .val_awbuf_err(in_err),
    .wspl_awbuf_ready(pop),
    // outputs
    .awbuf_axi_full(full), .awbuf_wspl_valid(valid),
    .awbuf_wspl_id(out_id), .awbuf_wspl_addr(out_addr), .awbuf_wspl_len(out_len), .awbuf_wspl_size(out_size), .awbuf_wspl_err(out_err)
  );

  task automatic do_push(input logic [IDW-1:0] id, input logic [AW-1:0] a,
                         input logic [7:0] l, input logic [2:0] s, input logic [1:0] e);
    push = 1; in_id = id; in_addr = a; in_len = l; in_size = s; in_err = e; step(1); push = 0;
  endtask
  task automatic do_pop; pop = 1; step(1); pop = 0; endtask

  initial begin
    rst_n = 0; push = 0; pop = 0; in_id = 0; in_addr = 0; in_len = 0; in_size = 0; in_err = 0;
    step(3); rst_n = 1; step(1);

    `TEST("reset: empty, not full")
      `CHK(valid === 1'b0 && full === 1'b0, "no descriptor waiting, not full");

    `TEST("one descriptor passes through with its fields")
      do_push(8'hA5, 48'h1234, 8'd7, 3'd2, 2'b10);
      `CHK(valid === 1'b1,          "a descriptor is waiting");
      `CHK(out_id   === 8'hA5,      "id preserved");
      `CHK(out_addr === 48'h1234,   "addr preserved");
      `CHK(out_len  === 8'd7,       "len preserved");
      `CHK(out_size === 3'd2,       "size preserved");
      `CHK(out_err  === 2'b10,      "err (SLVERR) preserved");

    `TEST("fill to DEPTH asserts full")
      do_push(8'h02, 48'h2000, 8'd1, 3'd0, 2'b00);
      do_push(8'h03, 48'h3000, 8'd2, 3'd0, 2'b00);
      do_push(8'h04, 48'h4000, 8'd3, 3'd0, 2'b11);
      `CHK(full === 1'b1, "full after DEPTH pushes");

    `TEST("full gates push: an extra push is dropped")
      do_push(8'hEE, 48'hEEEE, 8'd9, 3'd3, 2'b00);   // dropped (do_push = push & ~full)
      `CHK(full === 1'b1, "still full; the extra descriptor was not stored");

    `TEST("descriptors pop in push order")
      `CHK(out_id === 8'hA5, "head = first pushed");                 do_pop;
      `CHK(out_id === 8'h02, "then second");                         do_pop;
      `CHK(out_id === 8'h03, "then third");                          do_pop;
      `CHK(out_id === 8'h04 && out_err === 2'b11, "then fourth, err preserved"); do_pop;
      `CHK(valid === 1'b0, "empty after draining all four");

    `TEST("simultaneous push and pop keep order")
      do_push(8'h11, 48'h1100, 8'd0, 3'd0, 2'b00);
      do_push(8'h22, 48'h2200, 8'd0, 3'd0, 2'b00);
      push = 1; in_id = 8'h33; in_addr = 48'h3300; pop = 1; step(1); push = 0; pop = 0;
      `CHK(out_id === 8'h22, "oldest (11) popped, head now 22");
      do_pop; `CHK(out_id === 8'h33, "then the concurrently-pushed 33");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_aw_reqbuf_tb
