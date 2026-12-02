// rmc_cif_w_burst_spltr_tb.sv
// Directed TB for the write burst splitter (sequencer + ROB master). The TB plays the ROB (offers a
// slot, rob_free), pkt_gen (ld_ready), and the accumulator (drain_done). A reference rmc_cif_addrmap
// decodes each walked line so the TB knows the expected channel/daddr. Golden from the RTL /
// fv/cif/rmc_cif_w_burst_spltr: capture ADMITs {id, resp} onto the offered slot; the walk emits one
// line descriptor per in-page line in address order, routed by the map, tagged with the slot; it
// SEALs at the last line with per-channel counts summing to the line span; a front error emits no
// packets and seals npkts=0 at drain_done.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_w_burst_spltr_tb;
  localparam int ROB_DEPTH = 32, MAX_PKTS = 64, AXI_AW = SYS_ADDR_W, AXI_IDW = 8;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), CNT_W = $clog2(MAX_PKTS+1);
  localparam int LINE_IDX = PAGE_LSB - PKT_OFF_W;   // in-page line index width

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic                   aw_request_valid, burst_splitter_ready;
  logic [AXI_IDW-1:0]     aw_id;
  logic [7:0]             aw_len;
  logic [2:0]             aw_size;
  logic [AXI_AW-1:0]      phy_adr;
  logic [1:0]             error;
  logic [DEC_W-1:0][MAP_SEL_W-1:0] addr_map;
  logic [ROB_IDX_W-1:0]   rob_idx_in;
  logic                   rob_free;
  logic                   admit_valid;
  logic [AXI_IDW-1:0]     admit_id;
  logic [1:0]             admit_resp;
  logic                   seg_last;
  logic [ROB_IDX_W-1:0]   seg_rob_idx;
  logic [N_CH-1:0][CNT_W-1:0] seg_npkts_ch;
  logic                   stage_en, skip;
  logic [PKT_OFF_W-1:0]   stage_len;
  logic [2:0]             stage_size;
  logic                   drain_done;
  logic                   ld_valid, ld_ready;
  logic [CH_W-1:0]        ld_ch;
  logic [DADDR_W-1:0]     ld_daddr;
  logic [ROB_IDX_W-1:0]   ld_rob_idx;

  rmc_cif_w_burst_spltr #(.ROB_DEPTH(ROB_DEPTH), .MAX_PKTS(MAX_PKTS), .AXI_AW(AXI_AW), .AXI_IDW(AXI_IDW)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .awbuf_wspl_valid(aw_request_valid), .awbuf_wspl_id(aw_id), .awbuf_wspl_len(aw_len), .awbuf_wspl_size(aw_size),
    .awbuf_wspl_addr(phy_adr), .awbuf_wspl_err(error), .csr_wspl_addr_map(addr_map),
    .wrob_wspl_rob_idx(rob_idx_in), .wrob_wspl_free(rob_free), .wacc_wspl_drain_done(drain_done), .wpkt_wspl_ld_ready(ld_ready),
    // outputs
    .wspl_awbuf_ready(burst_splitter_ready),
    .wspl_wrob_admit_valid(admit_valid), .wspl_wrob_admit_id(admit_id), .wspl_wrob_admit_resp(admit_resp),
    .wspl_wrob_seg_last(seg_last), .wspl_wrob_seg_rob_idx(seg_rob_idx), .wspl_wrob_seg_npkts_ch(seg_npkts_ch),
    .wspl_wacc_stage_en(stage_en), .wspl_wacc_skip(skip), .wspl_wacc_stage_len(stage_len), .wspl_wacc_stage_size(stage_size),
    .wspl_wpkt_ld_valid(ld_valid), .wspl_wpkt_ld_ch(ld_ch), .wspl_wpkt_ld_daddr(ld_daddr), .wspl_wpkt_ld_rob_idx(ld_rob_idx)
  );

  // reference decode for a line address
  logic [AXI_AW-1:0]  ref_line_addr;
  logic [DADDR_W-1:0] ref_daddr;
  logic [CH_W-1:0]    ref_ch;
  rmc_cif_addrmap #(.AXI_AW(AXI_AW), .DADDR_W(DADDR_W)) u_ref (
    // inputs
    .sys_addr(ref_line_addr), .addr_map(addr_map),
    // outputs
    .daddr(ref_daddr), .ch(ref_ch), .offset()
  );

  localparam logic [ROB_IDX_W-1:0] SLOT = 5'd7;
  int exp_cnt [0:N_CH-1];
  int l0, nlines;

  initial begin
    addr_map = default_addr_map();
    rst_n=0; aw_request_valid=0; aw_id=0; aw_len=0; aw_size=0; phy_adr=0; error=0;
    rob_idx_in=SLOT; rob_free=1; drain_done=0; ld_ready=0;
    step(3); rst_n=1; step(1);

    `TEST("idle readiness tracks rob_free")
      `CHK(burst_splitter_ready === 1'b1, "ready when idle and a ROB slot is free");
      rob_free = 0; #1;
      `CHK(burst_splitter_ready === 1'b0, "not ready when the ROB is full");
      rob_free = 1;

    `TEST("capture ADMITs the slot with id + verdict and starts the walk")
      phy_adr = 48'h0000_1000;     // page-aligned, line 0, offset 0
      aw_len = 8'd3; aw_size = 3'd6; error = 2'b00;   // 4 beats x 64 B = 4 lines
      aw_request_valid = 1; ld_ready = 1;
      #1;
      `CHK(admit_valid === 1'b1,   "admit pulses on capture");
      `CHK(admit_id === aw_id,     "admit carries the AXI id");
      `CHK(admit_resp === 2'b00,   "admit carries the validator verdict (ok)");
      step(1); aw_request_valid = 0; #1;
      // shape is driven from the registers latched at the capture edge, so it is valid now
      `CHK(stage_len === phy_adr[PKT_OFF_W-1:0], "stage_len = latched start byte offset");
      `CHK(stage_size === aw_size, "stage_size forwarded");

    `TEST("the walk emits one routed line per in-page line, tagged with the slot")
      l0 = 0; nlines = 4; exp_cnt[0] = 0; exp_cnt[1] = 0;
      for (int i = 0; i < nlines; i++) begin
        ref_line_addr = {phy_adr[AXI_AW-1:PAGE_LSB], LINE_IDX'(l0 + i), {PKT_OFF_W{1'b0}}}; #1;
        `CHK(ld_valid === 1'b1,          "a line descriptor is offered");
        `CHK(ld_rob_idx === SLOT,        "every line carries the request's ROB slot");
        `CHK(ld_ch === ref_ch,           "line routed to the map's channel");
        `CHK(ld_daddr === ref_daddr,     "line daddr matches the map decode");
        exp_cnt[ref_ch] = exp_cnt[ref_ch] + 1;
        if (i == nlines-1) begin
          `CHK(seg_last === 1'b1,                       "SEAL on the last consumed line");
          `CHK(seg_rob_idx === SLOT,                    "seal names the request's slot");
          `CHK(int'(seg_npkts_ch[0]) === exp_cnt[0],    "per-channel count ch0 matches the walk");
          `CHK(int'(seg_npkts_ch[1]) === exp_cnt[1],    "per-channel count ch1 matches the walk");
          `CHK(int'(seg_npkts_ch[0]) + int'(seg_npkts_ch[1]) === nlines, "counts sum to the line span");
        end else begin
          `CHK(burst_splitter_ready === 1'b0, "not ready to capture mid-walk");
        end
        step(1);
      end
      `CHK(burst_splitter_ready === 1'b1, "ready again after the request is fully split");

    `TEST("pkt_gen back-pressure holds the walk (ld_valid without ld_ready)")
      phy_adr = 48'h0000_2000; aw_len = 8'd1; aw_size = 3'd6; error = 2'b00;
      aw_request_valid = 1; ld_ready = 0;          // pkt_gen not ready
      #1; step(1); aw_request_valid = 0;            // capture
      #1;
      `CHK(ld_valid === 1'b1, "a line is offered");
      `CHK(seg_last === 1'b0, "no seal while the line cannot be consumed");
      ld_ready = 1;                                  // release
      step(2);
      `CHK(burst_splitter_ready === 1'b1, "walk completes once pkt_gen accepts");

    `TEST("front error: no packets, drain-only, seal with npkts all zero")
      phy_adr = 48'h0000_3000; aw_len = 8'd1; aw_size = 3'd6; error = 2'b10;  // SLVERR
      aw_request_valid = 1; ld_ready = 1;
      #1;
      `CHK(admit_resp === 2'b10, "admit carries the SLVERR verdict");
      step(1); aw_request_valid = 0;
      #1;
      `CHK(ld_valid === 1'b0, "a dropped request emits no line descriptors");
      `CHK(skip === 1'b1,     "accumulator told to drain (skip)");
      drain_done = 1; #1;
      `CHK(seg_last === 1'b1,              "seal fires at drain_done");
      `CHK(seg_npkts_ch[0] === '0 && seg_npkts_ch[1] === '0, "npkts all zero for a dropped request");
      step(1); drain_done = 0;
      `CHK(burst_splitter_ready === 1'b1, "released after the drop drains");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_w_burst_spltr_tb
