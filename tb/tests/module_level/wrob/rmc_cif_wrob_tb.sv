// rmc_cif_wrob_tb.sv
// Directed TB for the write reorder buffer. The splitter admits in two steps: ADMIT reserves the
// offered slot (ROB_IDX = alloc_ptr) with {id, resp} and clears its completion state; SEAL writes
// the per-channel target (SEG_NPKTS_CH) and marks the split done. Completions arrive ONE per DRAM
// channel, may beat the seal, and count on the already-entered slot. An entry retires in order once
// sealed and every channel's outflow reached its target; a back-end error forces SLVERR, else the
// stored front BRESP; a front error (npkts all 0) retires at once. Golden from the RTL and
// fv/cif/rmc_cif_wrob. Small ROB_DEPTH here to reach full / wrap in a few cycles.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_wrob_tb;
  localparam int ROB_DEPTH = 4, MAX_PKTS = 8, AXI_IDW = 8;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), CNT_W = $clog2(MAX_PKTS+1);

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [N_CH-1:0]                  cmpl_valid;
  logic [N_CH-1:0][ROB_IDX_W-1:0]   cmpl_rob_index;
  logic [N_CH-1:0]                  cmpl_err;
  logic [ROB_IDX_W-1:0]             ROB_IDX;
  logic                             rob_free;
  logic                             admit_valid;
  logic [AXI_IDW-1:0]               admit_id;
  logic [1:0]                       admit_resp;
  logic                             SEG_LAST;
  logic [ROB_IDX_W-1:0]             SEG_ROB_IDX;
  logic [N_CH-1:0][CNT_W-1:0]       SEG_NPKTS_CH;
  logic                             RESP_VALID;
  logic                             RESP_READY;
  logic [AXI_IDW-1:0]               RESP_ID;
  logic [1:0]                       RESP_RESP;
  logic [N_CH-1:0][CNT_W-1:0]       RESP_NPKTS_CH;

  rmc_cif_wrob #(.ROB_DEPTH(ROB_DEPTH), .MAX_PKTS(MAX_PKTS), .AXI_IDW(AXI_IDW)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .mc_wrob_cmpl_valid(cmpl_valid), .mc_wrob_cmpl_rob_index(cmpl_rob_index), .mc_wrob_cmpl_err(cmpl_err),
    .wspl_wrob_admit_valid(admit_valid), .wspl_wrob_admit_id(admit_id), .wspl_wrob_admit_resp(admit_resp),
    .wspl_wrob_seg_last(SEG_LAST), .wspl_wrob_seg_rob_idx(SEG_ROB_IDX), .wspl_wrob_seg_npkts_ch(SEG_NPKTS_CH),
    .wrsp_wrob_ready(RESP_READY),
    // outputs
    .wrob_wspl_rob_idx(ROB_IDX), .wrob_wspl_free(rob_free),
    .wrob_wrsp_valid(RESP_VALID), .wrob_wrsp_id(RESP_ID), .wrob_wrsp_resp(RESP_RESP), .wrob_frp_npkts_ch(RESP_NPKTS_CH)
  );

  // reserve the currently-offered slot with {id, resp}; returns the slot taken
  task automatic admit(input logic [AXI_IDW-1:0] id, input logic [1:0] resp,
                       output logic [ROB_IDX_W-1:0] slot);
    slot = ROB_IDX;
    admit_valid = 1; admit_id = id; admit_resp = resp; step(1); admit_valid = 0;
  endtask
  // seal a slot with its per-channel targets
  task automatic seal(input logic [ROB_IDX_W-1:0] idx,
                      input int n0, input int n1);
    SEG_LAST = 1; SEG_ROB_IDX = idx; SEG_NPKTS_CH[0] = CNT_W'(n0); SEG_NPKTS_CH[1] = CNT_W'(n1);
    step(1); SEG_LAST = 0;
  endtask
  // one completion on channel c for slot idx
  task automatic cmpl1(input int c, input logic [ROB_IDX_W-1:0] idx, input logic err);
    cmpl_valid = '0; cmpl_err = '0;
    cmpl_valid[c] = 1; cmpl_rob_index[c] = idx; cmpl_err[c] = err;
    step(1); cmpl_valid = '0; cmpl_err = '0;
  endtask
  // both channels complete the same cycle (possibly different slots)
  task automatic cmpl_both(input logic [ROB_IDX_W-1:0] i0, input logic [ROB_IDX_W-1:0] i1,
                           input logic e0, input logic e1);
    cmpl_valid = '1; cmpl_rob_index[0] = i0; cmpl_rob_index[1] = i1; cmpl_err[0] = e0; cmpl_err[1] = e1;
    step(1); cmpl_valid = '0; cmpl_err = '0;
  endtask
  task automatic do_retire; RESP_READY = 1; step(1); RESP_READY = 0; endtask

  logic [ROB_IDX_W-1:0] s0, s1, s2, s3;

  initial begin
    cmpl_valid='0; cmpl_rob_index='0; cmpl_err='0;
    admit_valid=0; admit_id=0; admit_resp=0; SEG_LAST=0; SEG_ROB_IDX=0; SEG_NPKTS_CH='0; RESP_READY=0;
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("idle: a free slot is offered at alloc_ptr 0, no response")
      `CHK(rob_free === 1'b1, "rob_free high when empty");
      `CHK(ROB_IDX === '0,    "offered slot is alloc_ptr = 0 after reset");
      `CHK(RESP_VALID === 1'b0, "no retire while empty");

    `TEST("admit reserves the offered slot and advances the offer")
      admit(8'hA5, 2'b00, s0);
      `CHK(s0 === '0,          "first request took slot 0");
      `CHK(ROB_IDX === 2'd1,   "offer advanced to slot 1 after admit");
      `CHK(RESP_VALID === 1'b0, "an admitted-but-unsealed slot does not retire");

    `TEST("seal sets the per-channel target; retire waits for every channel")
      seal(s0, 2, 0);                       // ch0 needs 2, ch1 needs 0
      `CHK(RESP_VALID === 1'b0, "sealed slot with an unmet ch0 target does not retire");
      cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b0, "one of two ch0 completions is not enough");
      cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b1,          "retire asserts once ch0 reaches its target (ch1 target 0 met)");
      `CHK(RESP_ID === 8'hA5,            "response carries the admitted id");
      `CHK(RESP_RESP === 2'b00,          "response is OK: no front or back error");
      `CHK(RESP_NPKTS_CH[0] === CNT_W'(2) && RESP_NPKTS_CH[1] === CNT_W'(0),
           "per-channel run freed to the frptr equals the sealed target");

    `TEST("response holds stable while RESP_READY is low")
      step(2);
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'hA5, "valid and payload stay put until accepted");
      do_retire;
      `CHK(RESP_VALID === 1'b0, "retire clears the head once accepted");
      `CHK(rob_free === 1'b1,   "slot returns to the free pool");

    `TEST("completions may beat the seal and still count")
      admit(8'h3C, 2'b00, s0);
      cmpl1(0, s0, 1'b0);                   // completion before the seal
      `CHK(RESP_VALID === 1'b0, "an unsealed slot never retires even with completions in");
      seal(s0, 2, 0);                       // target >= the one already counted
      `CHK(RESP_VALID === 1'b0, "still one ch0 completion short after the seal");
      cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b1, "retire once the pre-seal and post-seal completions reach the target");
      do_retire;

    `TEST("both channels complete in the same cycle")
      admit(8'h77, 2'b00, s0);
      seal(s0, 1, 1);                       // one per channel
      cmpl_both(s0, s0, 1'b0, 1'b0);        // ch0 and ch1 together
      `CHK(RESP_VALID === 1'b1,          "a slot needing one per channel retires on the shared cycle");
      `CHK(RESP_NPKTS_CH[0] === CNT_W'(1) && RESP_NPKTS_CH[1] === CNT_W'(1), "both per-channel runs are 1");
      do_retire;

    `TEST("a back-end completion error forces SLVERR over the stored OK resp")
      admit(8'h10, 2'b00, s0);              // front resp OK
      seal(s0, 1, 0);
      cmpl1(0, s0, 1'b1);                   // completion carries an error
      `CHK(RESP_VALID === 1'b1,  "slot retires with its single completion");
      `CHK(RESP_RESP === 2'b10,  "back-end error sticks SLVERR even though the front resp was OK");
      do_retire;

    `TEST("a front error seals npkts all zero and retires at once with its BRESP")
      admit(8'h55, 2'b11, s0);              // front DECERR
      seal(s0, 0, 0);                       // dropped request: no DRAM writes expected
      `CHK(RESP_VALID === 1'b1, "a zero-target sealed slot retires with no completions");
      `CHK(RESP_RESP === 2'b11, "response carries the front DECERR verdict");
      `CHK(RESP_NPKTS_CH[0] === '0 && RESP_NPKTS_CH[1] === '0, "nothing to free on a dropped request");
      do_retire;

    `TEST("retire is in order: a later slot finishing first does not jump the queue")
      admit(8'h11, 2'b00, s0);
      admit(8'h22, 2'b00, s1);
      `CHK(s1 === ((s0 + 1) % ROB_DEPTH), "second request took the next slot");
      seal(s0, 1, 0);
      seal(s1, 1, 0);
      cmpl1(0, s1, 1'b0);                   // finish the YOUNGER slot first
      `CHK(RESP_VALID === 1'b0, "the head (older) slot is still outstanding -> no retire yet");
      cmpl1(0, s0, 1'b0);                   // now finish the head
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'h11, "the older slot retires first");
      do_retire;
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'h22, "the younger slot (already complete) retires next");
      do_retire;
      `CHK(RESP_VALID === 1'b0, "both retired, queue empty");

    `TEST("the ROB reports full when every slot is live, then frees on retire")
      admit(8'hD0, 2'b00, s0);
      admit(8'hD1, 2'b00, s1);
      admit(8'hD2, 2'b00, s2);
      admit(8'hD3, 2'b00, s3);
      `CHK(rob_free === 1'b0, "rob_free low once all ROB_DEPTH slots are admitted");
      seal(s0, 1, 0);
      cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'hD0, "head slot ready");
      do_retire;
      `CHK(rob_free === 1'b1, "a slot frees up after the head retires");
      `CHK(ROB_IDX === s0,    "the freed slot is offered again (alloc_ptr wrapped back to it)");
      // drain the rest so the bench ends clean
      seal(s1, 1, 0); cmpl1(0, s1, 1'b0); do_retire;
      seal(s2, 1, 0); cmpl1(0, s2, 1'b0); do_retire;
      seal(s3, 1, 0); cmpl1(0, s3, 1'b0); do_retire;
      `CHK(RESP_VALID === 1'b0 && rob_free === 1'b1, "all slots retired, ROB empty and free");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_wrob_tb
