// rmc_cif_rrob_tb.sv
// Directed TB for the READ reorder buffer. The splitter admits with the whole descriptor EARLY
// (A_ID_VALID onto ROB_IDX = alloc_ptr): id + validated, total + per-channel counts, and the resp
// trim meta (len/size/addr_lo/base_ch). SEG_LAST (indexed by SEG_ROB_IDX, not the tail) later marks
// the split done and delivers the per-channel RD-SRAM head pointers. Completions are ONE per DRAM
// channel, may beat SEG_LAST, and count on the already-entered slot. An entry retires in order once
// sealed and every channel's outflow reached its per-channel target; validation fail or any
// downstream cmpl_err makes RESP SLVERR. Golden from the RTL and fv/cif/rmc_cif_rrob.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_rrob_tb;
  localparam int ROB_DEPTH = 4, MAX_PKTS = 8, AXI_IDW = 8, N_SLOTS = 16;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), CNT_W = $clog2(MAX_PKTS+1);
  localparam int SLOT_PTR_W = $clog2(N_SLOTS), REQ_META_W = AXI_IDW + 1;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [N_CH-1:0]                   cmpl_valid;
  logic [N_CH-1:0][ROB_IDX_W-1:0]    cmpl_rob_index;
  logic [N_CH-1:0]                   cmpl_err;
  logic [REQ_META_W-1:0]             AW_REQUEST;
  logic [CNT_W-1:0]                  ADMIT_NPKTS;
  logic [N_CH-1:0][CNT_W-1:0]        ADMIT_NPKTS_CH;
  logic [PAGE_LSB-1:0]               ADMIT_ADDR_LO;
  logic [7:0]                        ADMIT_LEN;
  logic [2:0]                        ADMIT_SIZE;
  logic [CH_W-1:0]                   ADMIT_BASE_CH;
  logic                              A_ID_VALID, A_ID_READY;
  logic [ROB_IDX_W-1:0]              ROB_IDX;
  logic                              SEG_LAST;
  logic [ROB_IDX_W-1:0]              SEG_ROB_IDX;
  logic [N_CH-1:0][SLOT_PTR_W-1:0]   SEG_HEAD_PTR;
  logic                              RESP_VALID, RESP_READY;
  logic [AXI_IDW-1:0]                RESP_ID;
  logic [1:0]                        RESP_RESP;
  logic [N_CH-1:0][SLOT_PTR_W-1:0]   RESP_HEAD_PTR;
  logic [N_CH-1:0][CNT_W-1:0]        RESP_NPKTS_CH;
  logic [CH_W-1:0]                   RESP_BASE_CH;
  logic [PAGE_LSB-1:0]               RESP_ADDR_LO;
  logic [7:0]                        RESP_LEN;
  logic [2:0]                        RESP_SIZE;

  rmc_cif_rrob #(.ROB_DEPTH(ROB_DEPTH), .MAX_PKTS(MAX_PKTS), .AXI_IDW(AXI_IDW), .N_SLOTS(N_SLOTS)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .mc_rrob_cmpl_valid(cmpl_valid), .mc_rrob_cmpl_rob_index(cmpl_rob_index), .mc_rrob_cmpl_err(cmpl_err),
    .rspl_rrob_admit_req(AW_REQUEST), .rspl_rrob_admit_npkts(ADMIT_NPKTS), .rspl_rrob_admit_npkts_ch(ADMIT_NPKTS_CH),
    .rspl_rrob_admit_addr_lo(ADMIT_ADDR_LO), .rspl_rrob_admit_len(ADMIT_LEN), .rspl_rrob_admit_size(ADMIT_SIZE),
    .rspl_rrob_admit_base_ch(ADMIT_BASE_CH), .rspl_rrob_admit_valid(A_ID_VALID),
    .rspl_rrob_seg_last(SEG_LAST), .rspl_rrob_seg_rob_idx(SEG_ROB_IDX), .rspl_rrob_seg_head_ptr(SEG_HEAD_PTR),
    .rrsp_rrob_ready(RESP_READY),
    // outputs
    .rrob_rspl_admit_ready(A_ID_READY), .rrob_rspl_rob_idx(ROB_IDX),
    .rrob_rrsp_valid(RESP_VALID), .rrob_rrsp_id(RESP_ID), .rrob_rrsp_resp(RESP_RESP),
    .rrob_rrsp_head_ptr(RESP_HEAD_PTR), .rrob_rspl_npkts_ch(RESP_NPKTS_CH), .rrob_rrsp_base_ch(RESP_BASE_CH),
    .rrob_rrsp_addr_lo(RESP_ADDR_LO), .rrob_rrsp_len(RESP_LEN), .rrob_rrsp_size(RESP_SIZE)
  );

  // admit a request; returns the slot it took
  task automatic admit(input logic [AXI_IDW-1:0] id, input logic ok, input int np,
                       input int n0, input int n1, input logic [7:0] len, input logic [2:0] size,
                       input logic [PAGE_LSB-1:0] alo, input logic [CH_W-1:0] bch,
                       output logic [ROB_IDX_W-1:0] slot);
    AW_REQUEST = {id, ok};
    ADMIT_NPKTS = CNT_W'(np); ADMIT_NPKTS_CH[0] = CNT_W'(n0); ADMIT_NPKTS_CH[1] = CNT_W'(n1);
    ADMIT_LEN = len; ADMIT_SIZE = size; ADMIT_ADDR_LO = alo; ADMIT_BASE_CH = bch;
    slot = ROB_IDX; A_ID_VALID = 1; step(1); A_ID_VALID = 0;
  endtask
  // mark a slot's split done + deliver per-channel head slots
  task automatic seg(input logic [ROB_IDX_W-1:0] idx, input int h0, input int h1);
    SEG_LAST = 1; SEG_ROB_IDX = idx; SEG_HEAD_PTR[0] = SLOT_PTR_W'(h0); SEG_HEAD_PTR[1] = SLOT_PTR_W'(h1);
    step(1); SEG_LAST = 0;
  endtask
  task automatic cmpl1(input int c, input logic [ROB_IDX_W-1:0] idx, input logic err);
    cmpl_valid = '0; cmpl_err = '0; cmpl_valid[c] = 1; cmpl_rob_index[c] = idx; cmpl_err[c] = err;
    step(1); cmpl_valid = '0; cmpl_err = '0;
  endtask
  task automatic cmpl_both(input logic [ROB_IDX_W-1:0] i0, input logic [ROB_IDX_W-1:0] i1,
                           input logic e0, input logic e1);
    cmpl_valid = '1; cmpl_rob_index[0] = i0; cmpl_rob_index[1] = i1; cmpl_err[0] = e0; cmpl_err[1] = e1;
    step(1); cmpl_valid = '0; cmpl_err = '0;
  endtask
  task automatic do_retire; RESP_READY = 1; step(1); RESP_READY = 0; endtask

  logic [ROB_IDX_W-1:0] s0, s1, s2, s3;

  initial begin
    cmpl_valid='0; cmpl_rob_index='0; cmpl_err='0; AW_REQUEST='0; ADMIT_NPKTS='0; ADMIT_NPKTS_CH='0;
    ADMIT_ADDR_LO='0; ADMIT_LEN='0; ADMIT_SIZE='0; ADMIT_BASE_CH='0; A_ID_VALID=0;
    SEG_LAST=0; SEG_ROB_IDX=0; SEG_HEAD_PTR='0; RESP_READY=0;
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("idle: a free slot is offered, no response")
      `CHK(A_ID_READY === 1'b1, "ready to admit while the ROB has a free slot");
      `CHK(ROB_IDX === '0,      "offered slot is alloc_ptr = 0 after reset");
      `CHK(RESP_VALID === 1'b0, "no retire while empty");

    `TEST("admit ships the counts + trim meta early; no retire before the split seals")
      admit(8'hA5, 1'b1, 2, 2, 0, 8'hD7, 3'd6, 12'h123, 1'b1, s0);
      `CHK(s0 === '0,          "first request took slot 0");
      `CHK(ROB_IDX === 2'd1,   "offer advanced to slot 1 after admit");
      `CHK(RESP_VALID === 1'b0, "admitted but un-sealed: no response yet");

    `TEST("completions may beat SEG_LAST (early target is valid at admit)")
      cmpl1(0, s0, 1'b0);
      cmpl1(0, s0, 1'b0);     // ch0 target (2) met before any seal
      `CHK(RESP_VALID === 1'b0, "both ch0 completions counted, but still not sealed -> no retire");
      seg(s0, 4, 0);          // mark split done, deliver head pointers
      `CHK(RESP_VALID === 1'b1, "retire the moment the split seals (channels already matched)");
      `CHK(RESP_ID === 8'hA5,  "response carries the admitted id");
      `CHK(RESP_RESP === 2'b00, "OKAY: validated and no downstream error");

    `TEST("retire delivers the resp meta: admit fields + sealed head pointers")
      `CHK(RESP_LEN === 8'hD7 && RESP_SIZE === 3'd6, "len/size from the admit meta");
      `CHK(RESP_ADDR_LO === 12'h123, "addr_lo from the admit meta");
      `CHK(RESP_BASE_CH === 1'b1,    "base_ch from the admit meta");
      `CHK(RESP_HEAD_PTR[0] === SLOT_PTR_W'(4) && RESP_HEAD_PTR[1] === SLOT_PTR_W'(0),
           "per-channel head slots from SEG_LAST");
      `CHK(RESP_NPKTS_CH[0] === CNT_W'(2) && RESP_NPKTS_CH[1] === CNT_W'(0),
           "per-channel run to free = the admitted per-channel counts");
      do_retire;
      `CHK(RESP_VALID === 1'b0 && A_ID_READY === 1'b1, "slot freed after accept");

    `TEST("both channels complete in the same cycle")
      admit(8'h66, 1'b1, 2, 1, 1, 8'h01, 3'd6, 12'h000, 1'b0, s0);
      seg(s0, 2, 3);
      cmpl_both(s0, s0, 1'b0, 1'b0);
      `CHK(RESP_VALID === 1'b1, "a slot needing one per channel retires on the shared completion cycle");
      `CHK(RESP_HEAD_PTR[0] === SLOT_PTR_W'(2) && RESP_HEAD_PTR[1] === SLOT_PTR_W'(3),
           "both channels' head slots pass through");
      do_retire;

    `TEST("validation fail: npkts 0, SLVERR, retires at once on its seal")
      admit(8'h0F, 1'b0, 0, 0, 0, 8'h00, 3'd6, 12'h000, 1'b0, s0);  // not validated
      `CHK(RESP_VALID === 1'b0, "unsealed zero-count entry waits for its seal");
      seg(s0, 0, 0);
      `CHK(RESP_VALID === 1'b1, "a zero-target sealed entry retires with no completions");
      `CHK(RESP_RESP === 2'b10, "a rejected request responds SLVERR");
      do_retire;

    `TEST("downstream completion error forces SLVERR over a validated request")
      admit(8'h70, 1'b1, 1, 1, 0, 8'h00, 3'd6, 12'h000, 1'b0, s0);
      seg(s0, 0, 0);
      cmpl1(0, s0, 1'b1);     // completion carries an error
      `CHK(RESP_VALID === 1'b1, "retires with its single completion");
      `CHK(RESP_RESP === 2'b10, "a channel error sticks SLVERR even though the request validated");
      do_retire;

    `TEST("SEG_LAST closes by SEG_ROB_IDX, not the tail; retire stays in program order")
      admit(8'h11, 1'b1, 1, 1, 0, 8'hAA, 3'd6, 12'h111, 1'b0, s0);
      admit(8'h22, 1'b1, 1, 1, 0, 8'hBB, 3'd6, 12'h222, 1'b1, s1);
      `CHK(s1 === ((s0 + 1) % ROB_DEPTH), "second request took the next slot");
      seg(s1, 5, 0);          // seal the YOUNGER slot first (out-of-tail-order seal)
      seg(s0, 7, 0);
      cmpl1(0, s1, 1'b0);     // complete the younger first
      `CHK(RESP_VALID === 1'b0, "the head (older) slot is still outstanding -> no retire");
      cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'h11, "older slot retires first, in program order");
      `CHK(RESP_LEN === 8'hAA && RESP_ADDR_LO === 12'h111, "its own admit meta comes back");
      do_retire;
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'h22, "younger slot retires next with its own meta");
      `CHK(RESP_LEN === 8'hBB && RESP_ADDR_LO === 12'h222, "meta tracks the entry, not the seal order");
      do_retire;
      `CHK(RESP_VALID === 1'b0, "both retired");

    `TEST("ROB reports full when every slot is live, frees on retire")
      admit(8'hD0, 1'b1, 1, 1, 0, 8'h00, 3'd6, 12'h000, 1'b0, s0);
      admit(8'hD1, 1'b1, 1, 1, 0, 8'h00, 3'd6, 12'h000, 1'b0, s1);
      admit(8'hD2, 1'b1, 1, 1, 0, 8'h00, 3'd6, 12'h000, 1'b0, s2);
      admit(8'hD3, 1'b1, 1, 1, 0, 8'h00, 3'd6, 12'h000, 1'b0, s3);
      `CHK(A_ID_READY === 1'b0, "A_ID_READY low once all ROB_DEPTH slots are admitted");
      seg(s0, 0, 0); cmpl1(0, s0, 1'b0);
      `CHK(RESP_VALID === 1'b1 && RESP_ID === 8'hD0, "head slot ready");
      do_retire;
      `CHK(A_ID_READY === 1'b1, "a slot frees after the head retires");
      `CHK(ROB_IDX === s0,      "the freed slot is offered again (alloc_ptr wrapped)");
      seg(s1, 0, 0); cmpl1(0, s1, 1'b0); do_retire;
      seg(s2, 0, 0); cmpl1(0, s2, 1'b0); do_retire;
      seg(s3, 0, 0); cmpl1(0, s3, 1'b0); do_retire;
      `CHK(RESP_VALID === 1'b0 && A_ID_READY === 1'b1, "all slots retired, ROB empty and free");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_rrob_tb
