// rmc_cif_frptr_tb.sv
// Directed TB for the per-channel SRAM slot ring. N_SLOTS=4 so the ring fills quickly. Golden from
// the RTL / fv/cif/rmc_cif_frptr: write_in_ptr advances one per alloc and wraps at N_SLOTS-1;
// occupancy rises by one per alloc and falls by free_burst on a retire; sram_ready is "not full";
// alloc and a retire-time free in the same cycle net correctly.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_frptr_tb;
  localparam int N_SLOTS = 4;
  localparam int MAX_PKTS = MAX_REQ_PKTS;
  localparam int CNT_W = (MAX_PKTS > 1) ? $clog2(MAX_PKTS + 1) : 1;
  localparam int SLOT_W = (N_SLOTS > 1) ? $clog2(N_SLOTS) : 1;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [SLOT_W-1:0] write_in_ptr;
  logic              sram_ready;
  logic              alloc;
  logic              free_valid;
  logic [CNT_W-1:0]  free_burst;

  rmc_cif_frptr #(.N_SLOTS(N_SLOTS)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n), .wpkt_frp_alloc(alloc), .wrob_frp_free_valid(free_valid), .wrob_frp_free_burst(free_burst),
    // outputs
    .frp_wpkt_write_in_ptr(write_in_ptr), .frp_wpkt_sram_ready(sram_ready)
  );

  task automatic do_alloc; alloc = 1; step(1); alloc = 0; endtask
  task automatic do_free(input int n); free_valid = 1; free_burst = CNT_W'(n); step(1); free_valid = 0; endtask

  initial begin
    rst_n = 0; alloc = 0; free_valid = 0; free_burst = 0;
    step(3); rst_n = 1; step(1);

    `TEST("reset: ring empty, pointer at 0, space available")
      `CHK(write_in_ptr === '0, "write_in_ptr starts at slot 0");
      `CHK(sram_ready === 1'b1, "sram_ready high when empty");

    `TEST("alloc advances the write pointer and consumes space")
      do_alloc;
      `CHK(write_in_ptr === SLOT_W'(1), "pointer advanced to slot 1");
      do_alloc; do_alloc;
      `CHK(write_in_ptr === SLOT_W'(3), "pointer at slot 3 after three allocs");
      `CHK(sram_ready === 1'b1,         "still room (3 of 4 used)");

    `TEST("the ring reports full after N_SLOTS allocs")
      do_alloc;                         // 4th alloc fills the ring
      `CHK(sram_ready === 1'b0, "sram_ready low once every slot is in use");

    `TEST("the write pointer wraps at N_SLOTS-1")
      `CHK(write_in_ptr === '0, "pointer wrapped back to slot 0 after 4 allocs");

    `TEST("a retire frees a whole run and restores space")
      do_free(3);                       // free 3 slots
      `CHK(sram_ready === 1'b1, "sram_ready high again after freeing a run");

    `TEST("occupancy tracks alloc up and free down to empty")
      do_free(1);                       // free the remaining slot (occ back to 0)
      // fill and drain fully to confirm the counter is balanced
      do_alloc; do_alloc;
      do_free(2);
      `CHK(sram_ready === 1'b1, "ring empty and ready after balanced alloc/free");

    `TEST("simultaneous alloc and free net correctly")
      do_alloc; do_alloc; do_alloc;     // occ = 3
      alloc = 1; free_valid = 1; free_burst = CNT_W'(1); step(1); alloc = 0; free_valid = 0;
      `CHK(sram_ready === 1'b1, "alloc(+1) and free(-1) in one cycle leave occ at 3 (not full)");
      do_alloc;                         // one more -> occ 4
      `CHK(sram_ready === 1'b0, "the next alloc fills the ring");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_frptr_tb
