// rmc_cif_w_data_fifo_tb.sv
// Directed TB for the write-data FIFO (in-order AXI W beats). DEPTH=4. Golden from the RTL /
// fv/cif/rmc_cif_w_data_fifo data-order scoreboard: {wdata, wstrb, wlast} come out in push order,
// s_ready gates the slave side (room), m_valid tracks a waiting beat, and a push+pop in one cycle
// holds occupancy.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_w_data_fifo_tb;
  localparam int DEPTH = 4, DW = AXI_DW, STRB_W = DW/8;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic               s_valid, s_ready, s_wlast;
  logic [DW-1:0]      s_wdata, m_wdata;
  logic [STRB_W-1:0]  s_wstrb, m_wstrb;
  logic               m_valid, m_ready, m_wlast;

  rmc_cif_w_data_fifo #(.DEPTH(DEPTH)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .axi_wfifo_valid(s_valid), .axi_wfifo_wdata(s_wdata), .axi_wfifo_wstrb(s_wstrb), .axi_wfifo_wlast(s_wlast), .wacc_wfifo_ready(m_ready),
    // outputs
    .wfifo_axi_ready(s_ready), .wfifo_wacc_valid(m_valid), .wfifo_wacc_data(m_wdata), .wfifo_wacc_strb(m_wstrb), .wfifo_wacc_last(m_wlast)
  );

  task automatic do_push(input logic [DW-1:0] d, input logic [STRB_W-1:0] st, input logic last);
    s_valid = 1; s_wdata = d; s_wstrb = st; s_wlast = last; step(1); s_valid = 0;
  endtask
  task automatic do_pop; m_ready = 1; step(1); m_ready = 0; endtask

  initial begin
    rst_n = 0; s_valid = 0; m_ready = 0; s_wdata = 0; s_wstrb = 0; s_wlast = 0;
    step(3); rst_n = 1; step(1);

    `TEST("reset: empty")
      `CHK(m_valid === 1'b0, "no beat waiting");
      `CHK(s_ready === 1'b1, "room for a beat");

    `TEST("one beat passes through with payload and wlast")
      do_push(DW'(64'hCAFE_0001), STRB_W'(64'hF), 1'b0);
      `CHK(m_valid === 1'b1,                   "beat waiting on the master side");
      `CHK(m_wdata === DW'(64'hCAFE_0001),     "wdata preserved");
      `CHK(m_wstrb === STRB_W'(64'hF),         "wstrb preserved");
      `CHK(m_wlast === 1'b0,                    "wlast preserved (0)");

    `TEST("fill to DEPTH clears s_ready")
      do_push(DW'(64'h2222), STRB_W'(64'h3), 1'b0);
      do_push(DW'(64'h3333), STRB_W'(64'h1), 1'b0);
      do_push(DW'(64'h4444), STRB_W'(64'hFF), 1'b1);   // last beat of the burst
      `CHK(s_ready === 1'b0, "s_ready low once the fifo is full");

    `TEST("beats drain in push order, wlast rides with its beat")
      `CHK(m_wdata === DW'(64'hCAFE_0001), "first out = first in"); do_pop;
      `CHK(m_wdata === DW'(64'h2222), "second");                    do_pop;
      `CHK(m_wdata === DW'(64'h3333), "third");                     do_pop;
      `CHK(m_wdata === DW'(64'h4444) && m_wlast === 1'b1, "fourth carries wlast=1"); do_pop;
      `CHK(m_valid === 1'b0, "empty after draining");

    `TEST("simultaneous push and pop hold occupancy and order")
      do_push(DW'(64'hAA), STRB_W'(64'hF), 1'b0);
      do_push(DW'(64'hBB), STRB_W'(64'hF), 1'b0);
      s_valid = 1; s_wdata = DW'(64'hCC); s_wstrb = STRB_W'(64'hF); s_wlast = 1'b1;
      m_ready = 1; step(1); s_valid = 0; m_ready = 0;
      `CHK(m_wdata === DW'(64'hBB), "oldest (AA) popped, head now BB");
      do_pop; `CHK(m_wdata === DW'(64'hCC) && m_wlast === 1'b1, "then the concurrently-pushed CC");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_w_data_fifo_tb
