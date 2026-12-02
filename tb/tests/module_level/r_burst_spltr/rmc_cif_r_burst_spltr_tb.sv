// rmc_cif_r_burst_spltr_tb.sv
// Directed TB for the READ burst splitter (top + N_CH per-channel engines + per-channel frptr +
// shared address map). One validated AR is captured into S1, then at the commit the splitter
// ADMITs a descriptor (id, validated, total + per-channel line counts, base_ch, ch_mask) and
// enqueues one shared-queue entry. The N_CH engines walk that entry, each issuing its own lines
// (the lines routing to its channel, ascending), tagging every packet with the request's ROB slot
// and a ring RD-SRAM slot. When every channel has finished the oldest entry the head pops: seg_last
// with its rob_idx and per-channel first-slot (head) pointers. Golden from the RTL and
// fv/cif/rmc_cif_r_burst_spltr. Under the default map a line routes by its in-page index LSB
// (bit 6), so consecutive lines alternate channel; a reference rmc_cif_addrmap gives the daddr.
// Small ROB/QUEUE depth here so queue-full is reachable in a few requests.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_r_burst_spltr_tb;
  localparam int NCH = N_CH;
  localparam int ROB_DEPTH = 4, MAX_PKTS = 64, AXI_AW = SYS_ADDR_W, AXI_IDW = 8;
  localparam int N_SLOTS = 64, QUEUE_DEPTH = 4;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), CNT_W = $clog2(MAX_PKTS+1);
  localparam int SLOT_W = $clog2(N_SLOTS);
  localparam int DATA_BYTES = AXI_DW/8, SIZE_MAX = $clog2(DATA_BYTES), SIZE_W = $clog2(SIZE_MAX+1);
  localparam int LEN_W = AXI_LEN_W, NCH_LOG_W = $clog2(CH_W+1);

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [DEC_W-1:0][MAP_SEL_W-1:0] addr_map;
  logic [NCH_LOG_W-1:0]            cfg_n_ch_log2;
  logic                            ar_valid, ar_ready;
  logic [AXI_IDW-1:0]              ar_id;
  logic [AXI_AW-1:0]               ar_addr;
  logic [LEN_W-1:0]                ar_len;
  logic [SIZE_W-1:0]               ar_size;
  logic                            ar_validated;
  logic                            rob_free;
  logic [ROB_IDX_W-1:0]            rob_idx;
  logic                            admit_valid;
  logic [AXI_IDW-1:0]              admit_id;
  logic                            admit_validated;
  logic [CNT_W-1:0]                admit_npkts;
  logic [PAGE_LSB-1:0]             admit_addr_lo;
  logic [LEN_W-1:0]                admit_len;
  logic [SIZE_W-1:0]               admit_size;
  logic [CH_W-1:0]                 admit_base_ch;
  logic [NCH-1:0]                  admit_ch_mask;
  logic [NCH-1:0][CNT_W-1:0]       admit_npkts_ch;
  logic [NCH-1:0]                  pkt_valid, pkt_ready;
  logic [NCH-1:0][ROB_IDX_W-1:0]   pkt_rob_idx;
  logic [NCH-1:0][DADDR_W-1:0]     pkt_daddr;
  logic [NCH-1:0][SLOT_W-1:0]      pkt_dbuf_adr;
  logic [NCH-1:0]                  free_valid;
  logic [NCH-1:0][CNT_W-1:0]       free_burst;
  logic                            seg_last;
  logic [ROB_IDX_W-1:0]            seg_rob_idx;
  logic [NCH-1:0][SLOT_W-1:0]      seg_head_ptr;
  logic                            idle;

  rmc_cif_r_burst_spltr #(.ROB_DEPTH(ROB_DEPTH), .MAX_PKTS(MAX_PKTS), .AXI_AW(AXI_AW),
                          .AXI_IDW(AXI_IDW), .N_SLOTS(N_SLOTS), .QUEUE_DEPTH(QUEUE_DEPTH)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .csr_rspl_addr_map(addr_map), .csr_rspl_n_ch_log2(cfg_n_ch_log2),
    .axi_rspl_valid(ar_valid), .axi_rspl_id(ar_id), .axi_rspl_addr(ar_addr), .axi_rspl_len(ar_len), .axi_rspl_size(ar_size),
    .val_rspl_validated(ar_validated),
    .rrob_rspl_admit_ready(rob_free), .rrob_rspl_rob_idx(rob_idx),
    .mc_rspl_req_ready(pkt_ready), .rrsp_rspl_free_valid(free_valid), .rrob_rspl_free_burst(free_burst),
    // outputs
    .rspl_axi_ready(ar_ready),
    .rspl_rrob_admit_valid(admit_valid), .rspl_rrob_admit_id(admit_id), .rspl_rrob_admit_validated(admit_validated),
    .rspl_rrob_admit_npkts(admit_npkts), .rspl_rrob_admit_addr_lo(admit_addr_lo), .rspl_rrob_admit_len(admit_len),
    .rspl_rrob_admit_size(admit_size), .rspl_rrob_admit_base_ch(admit_base_ch), .rspl_rrob_admit_ch_mask(admit_ch_mask),
    .rspl_rrob_admit_npkts_ch(admit_npkts_ch),
    .rspl_mc_req_valid(pkt_valid), .rspl_mc_req_rob_idx(pkt_rob_idx), .rspl_mc_req_daddr(pkt_daddr), .rspl_mc_req_slot(pkt_dbuf_adr),
    .rspl_rrob_seg_last(seg_last), .rspl_rrob_seg_rob_idx(seg_rob_idx), .rspl_rrob_seg_head_ptr(seg_head_ptr), .rspl_idle(idle)
  );

  // reference decode: a line byte address -> daddr / channel
  logic [AXI_AW-1:0]  ref_addr;
  logic [DADDR_W-1:0] ref_daddr;
  logic [CH_W-1:0]    ref_ch;
  rmc_cif_addrmap #(.AXI_AW(AXI_AW), .DADDR_W(DADDR_W)) u_ref (
    // inputs
    .sys_addr(ref_addr), .addr_map(addr_map),
    // outputs
    .daddr(ref_daddr), .ch(ref_ch), .offset()
  );

  // byte address of in-page line index i for a request based at `base`
  function automatic logic [AXI_AW-1:0] line_byte(input logic [AXI_AW-1:0] base, input int i);
    logic [AXI_AW-1:0] pg;
    pg = base & ~((AXI_AW'(1) << PAGE_LSB) - AXI_AW'(1));     // page base
    return pg | (AXI_AW'(i) << PKT_OFF_W);
  endfunction

  // scoreboards for the watched request
  int  exp_n   [0:1];
  int  exp_line[0:1][0:63];
  int  rec_n   [0:1];
  logic [DADDR_W-1:0] rec_daddr[0:1][0:63];
  logic [SLOT_W-1:0]  rec_slot [0:1][0:63];
  logic [ROB_IDX_W-1:0] rec_rob[0:1];
  logic                 cap_seg;
  logic [ROB_IDX_W-1:0] cap_seg_rob;
  logic [NCH-1:0][SLOT_W-1:0] cap_seg_head;
  int  l0, llast, npkts;

  // present one AR and wait until S1 captures it (handles S1-busy stalls)
  task automatic ar_push(input logic [AXI_IDW-1:0] id, input logic [AXI_AW-1:0] addr,
                         input logic [LEN_W-1:0] len, input logic [SIZE_W-1:0] size,
                         input logic validated);
    ar_valid = 1; ar_id = id; ar_addr = addr; ar_len = len; ar_size = size; ar_validated = validated;
    forever begin @(posedge clk); if (ar_ready) break; #1; end   // ar_ready pre-edge -> captured
    #1; ar_valid = 0;                                            // now at the admit cycle
  endtask

  // precompute the reference split for a request (fills exp_* , l0/llast/npkts)
  task automatic ref_split(input logic [AXI_AW-1:0] addr, input int len, input int size);
    int a_al, n_bytes, last_byte, i, c;
    a_al     = (addr & 12'hFFF) & ~((1 << size) - 1);
    n_bytes  = (len + 1) << size;
    last_byte = a_al + n_bytes - 1;
    l0    = (addr >> PKT_OFF_W) & 6'h3F;
    llast = (last_byte >> PKT_OFF_W) & 6'h3F;
    npkts = llast - l0 + 1;
    for (c = 0; c < 2; c++) exp_n[c] = 0;
    for (i = l0; i <= llast; i++) begin
      c = i & 1;                                   // default map: channel = in-page line LSB (bit 6)
      exp_line[c][exp_n[c]] = i; exp_n[c] = exp_n[c] + 1;
    end
  endtask

  // collect every packet until the head pops; sample before advancing
  task automatic collect(input logic [AXI_AW-1:0] base);
    int guard, c;
    rec_n[0] = 0; rec_n[1] = 0; cap_seg = 0;
    for (guard = 0; guard < 400 && !cap_seg; guard++) begin
      for (c = 0; c < NCH; c++)
        if (pkt_valid[c] && pkt_ready[c]) begin
          rec_daddr[c][rec_n[c]] = pkt_daddr[c];
          rec_slot [c][rec_n[c]] = pkt_dbuf_adr[c];
          if (rec_n[c] == 0) rec_rob[c] = pkt_rob_idx[c];
          rec_n[c] = rec_n[c] + 1;
        end
      if (seg_last) begin cap_seg = 1; cap_seg_rob = seg_rob_idx; cap_seg_head = seg_head_ptr; end
      step(1);
    end
  endtask

  // full per-channel stream verification against the reference split
  task automatic check_stream(input logic [AXI_AW-1:0] base, input logic [ROB_IDX_W-1:0] rob,
                              input logic validated);
    int c, k, total;
    total = 0;
    for (c = 0; c < NCH; c++) begin
      `CHK(rec_n[c] === (validated ? exp_n[c] : 0), "channel issued exactly its share of lines");
      if (validated && exp_n[c] > 0)
        `CHK(rec_rob[c] === rob, "every packet carries the request's ROB slot");
      for (k = 0; k < rec_n[c]; k++) begin
        ref_addr = line_byte(base, exp_line[c][k]); #1;
        `CHK(rec_daddr[c][k] === ref_daddr, "packet daddr matches the map decode of its line");
        if (k == 0) `CHK(cap_seg_head[c] === rec_slot[c][0], "seg head_ptr = channel's first RD-SRAM slot");
        else        `CHK(rec_slot[c][k] === SLOT_W'(rec_slot[c][k-1] + 1'b1),
                         "RD-SRAM slots handed out in ascending ring order");
      end
      total = total + rec_n[c];
    end
    `CHK(cap_seg === 1'b1,        "the head entry pops (seg_last)");
    `CHK(cap_seg_rob === rob,     "seg_last names the request's ROB slot");
    `CHK(total === (validated ? npkts : 0), "per-channel counts sum to the total line span");
  endtask

  initial begin
    addr_map = default_addr_map();
    cfg_n_ch_log2 = NCH_LOG_W'(CH_W);
    ar_valid=0; ar_id=0; ar_addr=0; ar_len=0; ar_size=0; ar_validated=0;
    rob_free=1; rob_idx=0; pkt_ready='1; free_valid='0; free_burst='0;
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("idle before any request")
      `CHK(ar_ready === 1'b1, "ready to accept an AR when S1 is empty");
      `CHK(admit_valid === 1'b0, "no admit while idle");
      `CHK(idle === 1'b1, "idle: queue empty and engines quiescent");

    `TEST("single-line request: one packet on one channel, immediate seal")
      ref_split(48'h8000, 0, 6);                 // page-aligned, L0=0, 1 line
      rob_idx = 2'd1;
      ar_push(8'hA0, 48'h8000, 0, 6, 1'b1);
      `CHK(admit_valid === 1'b1,          "admit pulses at the commit");
      `CHK(admit_id === 8'hA0,            "admit carries the AXI id");
      `CHK(admit_validated === 1'b1,      "a validated request admits as valid");
      `CHK(int'(admit_npkts) === 1,       "one line total");
      `CHK(admit_addr_lo === 12'h000,     "addr_lo = ar_addr[11:0]");
      `CHK(admit_len === 0 && admit_size === 6, "len/size forwarded whole");
      `CHK(admit_base_ch === (l0 & 1),    "base_ch = channel of the first line");
      `CHK(admit_ch_mask === 2'b01,       "only channel 0 is used");
      `CHK(int'(admit_npkts_ch[0]) === 1 && int'(admit_npkts_ch[1]) === 0, "ch0 count 1, ch1 count 0");
      step(1);                            // enqueue edge
      collect(48'h8000);
      check_stream(48'h8000, 2'd1, 1'b1);
      step(2);
      `CHK(idle === 1'b1, "back to idle after the single-line request drains");

    `TEST("multi-line request spanning both channels, even split")
      ref_split(48'h8000, 3, 6);                 // 4 lines 0..3 -> ch0:{0,2}, ch1:{1,3}
      rob_idx = 2'd2;
      ar_push(8'hB1, 48'h8000, 3, 6, 1'b1);
      `CHK(int'(admit_npkts) === 4,        "four lines total");
      `CHK(admit_ch_mask === 2'b11,        "both channels are used");
      `CHK(int'(admit_npkts_ch[0]) === 2 && int'(admit_npkts_ch[1]) === 2, "popcount: 2 lines each channel");
      step(1);
      collect(48'h8000);
      check_stream(48'h8000, 2'd2, 1'b1);

    `TEST("unaligned first line + odd count -> skewed per-channel popcount")
      ref_split(48'h8040, 2, 6);                 // L0=1, lines 1,2,3 -> ch0:{2}, ch1:{1,3}
      rob_idx = 2'd3;
      ar_push(8'hC2, 48'h8040, 2, 6, 1'b1);
      `CHK(int'(admit_npkts) === 3,        "three lines total");
      `CHK(admit_base_ch === 1'b1,         "first line (index 1) routes to channel 1");
      `CHK(int'(admit_npkts_ch[0]) === 1 && int'(admit_npkts_ch[1]) === 2, "popcount: ch0 1, ch1 2");
      step(1);
      collect(48'h8040);
      check_stream(48'h8040, 2'd3, 1'b1);

    `TEST("narrow burst (ar_size < full line) still counts by lines touched")
      ref_split(48'h8000, 3, 5);                 // 4 beats x 32B = 128B -> lines 0,1
      rob_idx = 2'd0;
      ar_push(8'hD3, 48'h8000, 3, 5, 1'b1);
      `CHK(int'(admit_npkts) === 2,        "two 64B lines span the narrow burst");
      `CHK(admit_size === 5,               "the sub-line beat size is forwarded for resp slicing");
      `CHK(int'(admit_npkts_ch[0]) === 1 && int'(admit_npkts_ch[1]) === 1, "one line per channel");
      step(1);
      collect(48'h8000);
      check_stream(48'h8000, 2'd0, 1'b1);

    `TEST("invalid request: admit with npkts 0, no packets, immediate seal (SLVERR to come)")
      ref_split(48'h8000, 3, 6);
      rob_idx = 2'd1;
      ar_push(8'hE4, 48'h8000, 3, 6, 1'b0);      // not validated
      `CHK(admit_valid === 1'b1,       "a dropped request still admits onto its ROB slot");
      `CHK(admit_validated === 1'b0,   "admit flags it not validated -> SLVERR downstream");
      `CHK(int'(admit_npkts) === 0,    "no lines issued to DRAM");
      `CHK(admit_ch_mask === 2'b00,    "no channel used");
      step(1);
      collect(48'h8000);
      `CHK(rec_n[0] === 0 && rec_n[1] === 0, "a dropped request emits no packets");
      `CHK(cap_seg === 1'b1 && cap_seg_rob === 2'd1, "it still pops in order (preset done) with its slot");

    `TEST("queue fills: admit blocks when every shared-queue slot is live")
      pkt_ready = '0;                            // stall engines so entries never complete / pop
      for (int r = 0; r < QUEUE_DEPTH; r++) begin
        rob_idx = ROB_IDX_W'(r);
        ar_push(8'h20 + r[7:0], 48'h8000, 0, 6, 1'b1);   // 1-line each
        step(1);                                 // enqueue
      end
      // a further AR now sits in S1 but cannot commit: the ring is full
      ar_valid = 1; ar_id = 8'h2F; ar_addr = 48'h8000; ar_len = 0; ar_size = 6; ar_validated = 1;
      step(2);
      `CHK(admit_valid === 1'b0, "no admit while the shared queue is full");
      `CHK(ar_ready === 1'b0,    "AR back-pressured: S1 holds the waiting request");
      // drain: let the engines run; room opens and the waiting AR finally admits
      pkt_ready = '1;
      begin int g; for (g = 0; g < 400 && !admit_valid; g++) step(1); end
      `CHK(admit_valid === 1'b1, "the stalled AR admits once the queue drains a slot");
      ar_valid = 0;
      // flush everything back to idle
      begin int g; for (g = 0; g < 400 && !idle; g++) step(1); end
      `CHK(idle === 1'b1, "all queued requests split and popped, back to idle");

    `TEST("head pop is in program order across two requests")
      // queue BOTH requests first (engines stalled), then release and watch the two pops in order
      pkt_ready = '0;
      rob_idx = 2'd2;
      ar_push(8'h30, 48'h8000, 1, 6, 1'b1);      // request A, 2 lines
      step(1);                                   // enqueue A
      rob_idx = 2'd3;
      ar_push(8'h31, 48'h9000, 1, 6, 1'b1);      // request B right behind A
      step(1);                                   // enqueue B
      pkt_ready = '1;                            // release: both now drain, A before B
      begin int g; logic sawA; logic [ROB_IDX_W-1:0] robA;
        sawA = 0;
        for (g = 0; g < 400; g++) begin
          if (seg_last && !sawA) begin sawA = 1; robA = seg_rob_idx;
            `CHK(robA === 2'd2, "the first-admitted request (A) pops first"); end
          else if (seg_last && sawA) begin
            `CHK(seg_rob_idx === 2'd3, "the second request (B) pops after A, in order");
            step(1); break; end
          step(1);
        end
      end
      begin int g; for (g = 0; g < 400 && !idle; g++) step(1); end
      `CHK(idle === 1'b1, "both requests drained in order");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_r_burst_spltr_tb
