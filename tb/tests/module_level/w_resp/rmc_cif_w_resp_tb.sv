// rmc_cif_w_resp_tb.sv
// Directed TB for the write-response assembler (AXI B, one-deep register slice). Golden from the RTL
// / fv/cif/rmc_cif_w_resp: a retired {id, resp} is captured and presented on B; RESP_READY is high
// when the slice is empty or draining; responses leave in retire order; the slice back-pressures
// RESP_READY while B stalls.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_w_resp_tb;
  localparam int IDW = 8;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic             RESP_VALID, RESP_READY;
  logic [IDW-1:0]   RESP_ID, bid;
  logic [1:0]       RESP_RESP, bresp;
  logic             bvalid, bready;

  rmc_cif_w_resp #(.AXI_IDW(IDW)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n), .wrob_wrsp_valid(RESP_VALID), .wrob_wrsp_id(RESP_ID), .wrob_wrsp_resp(RESP_RESP), .bready(bready),
    // outputs
    .wrsp_wrob_ready(RESP_READY), .bvalid(bvalid), .bid(bid), .bresp(bresp)
  );

  initial begin
    rst_n=0; RESP_VALID=0; RESP_ID=0; RESP_RESP=0; bready=0;
    step(3); rst_n=1; step(1);

    `TEST("reset: B idle, ready to accept a retire")
      `CHK(bvalid === 1'b0,     "bvalid low");
      `CHK(RESP_READY === 1'b1, "RESP_READY high when the slice is empty");

    `TEST("a retired response is captured and presented on B")
      RESP_VALID=1; RESP_ID=8'h5C; RESP_RESP=2'b10; step(1); RESP_VALID=0;
      `CHK(bvalid === 1'b1,   "bvalid high after capture");
      `CHK(bid   === 8'h5C,   "bid = retired id");
      `CHK(bresp === 2'b10,   "bresp = retired resp (SLVERR)");

    `TEST("the slice back-pressures RESP_READY while B stalls")
      `CHK(RESP_READY === 1'b0, "RESP_READY low: slice full and bready low");
      bready = 1; #1;
      `CHK(RESP_READY === 1'b1, "RESP_READY high again when B is draining");
      step(1); bready = 0;
      `CHK(bvalid === 1'b0, "the held beat drained off B");

    `TEST("responses leave in retire order")
      bready = 0;
      RESP_VALID=1; RESP_ID=8'h01; RESP_RESP=2'b00; step(1); RESP_VALID=0;   // capture first
      `CHK(bid === 8'h01, "first retired id presented first");
      RESP_VALID=1; RESP_ID=8'h02; RESP_RESP=2'b11; #1;                       // second waits
      `CHK(RESP_READY === 1'b0, "the second retire waits while the first is held");
      bready=1; step(1); RESP_VALID=0;                                        // drain first, capture second
      `CHK(bid === 8'h02 && bresp === 2'b11, "then the second (DECERR)");
      step(1);
      `CHK(bvalid === 1'b0, "B empty after both drain");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_w_resp_tb
