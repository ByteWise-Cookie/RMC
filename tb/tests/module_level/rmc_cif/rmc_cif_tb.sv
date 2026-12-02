// rmc_cif_tb.sv
// Integration SMOKE test for the CIF top (rmc_cif). Drives one AXI write burst (AW + W) and one
// read burst (AR) through the client AXI target and checks the B and R responses come back.
//
// The MC side is modelled trivially: the per-channel request FIFOs always accept (req_ready=1) and
// a completion is echoed one cycle after each accepted request packet, carrying the same rob_index
// (one completion per packet = exactly the per-channel target the ROBs count to). The RD-SRAM is a
// behavioural async memory pre-filled with a known pattern, so every read beat returns that word.
// This exercises the whole CIF datapath end to end (map -> split -> ROB admit/seal -> completion
// counting -> retire -> B / R). It is NOT exhaustive; the per-block TBs carry the detailed golden.
//
// iverilog cannot elaborate the read path (rmc_cif_r_burst_spltr:283 / rmc_cif_r_resp:241 packed-
// array variable-index part-selects), so rmc_cif is run under verilator and parked under iverilog.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_tb;
  localparam int AXI_IDW = 8, AXI_AW = 48, ROB_DEPTH = 32, N_WDB = 64, N_RDB = 64;
  localparam int SRAM_W = PKT_BYTES * 8, STRB_W = AXI_DW/8;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), RD_SLOT_W = $clog2(N_RDB), WD_SLOT_W = $clog2(N_WDB);
  localparam int DADDR_W = RANK_W + BG_W + BANK_PER_BG_W + ROW_W + COL_W;
  localparam logic [SRAM_W-1:0] PATTERN = {(SRAM_W/32){32'hA5A5_1234}};

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  // AXI target
  logic [AXI_IDW-1:0] awid;  logic [AXI_AW-1:0] awaddr; logic [7:0] awlen; logic [2:0] awsize;
  logic [1:0] awburst; logic awvalid, awready;
  logic [AXI_DW-1:0] wdata; logic [STRB_W-1:0] wstrb; logic wlast, wvalid, wready;
  logic [AXI_IDW-1:0] bid; logic [1:0] bresp; logic bvalid, bready;
  logic [AXI_IDW-1:0] arid; logic [AXI_AW-1:0] araddr; logic [7:0] arlen; logic [2:0] arsize;
  logic [1:0] arburst; logic arvalid, arready;
  logic [AXI_IDW-1:0] rid; logic [AXI_DW-1:0] rdata; logic [1:0] rresp; logic rlast, rvalid, rready;

  // MC-facing per-channel req/cmpl
  logic [N_CH-1:0]                async_mc_rd_req_valid, async_mc_rd_req_ready;
  logic [N_CH-1:0][ROB_IDX_W-1:0] async_mc_rd_req_rob_index;
  logic [N_CH-1:0][DADDR_W-1:0]   async_mc_rd_req_daddr;
  logic [N_CH-1:0][RD_SLOT_W-1:0] async_mc_rd_req_slot;
  logic [N_CH-1:0]                async_mc_wr_req_valid, async_mc_wr_req_ready;
  logic [N_CH-1:0][ROB_IDX_W-1:0] async_mc_wr_req_rob_index;
  logic [N_CH-1:0][DADDR_W-1:0]   async_mc_wr_req_daddr;
  logic [N_CH-1:0][WD_SLOT_W-1:0] async_mc_wr_req_slot;
  logic [N_CH-1:0]                async_mc_rd_cmpl_valid, async_mc_rd_cmpl_err;
  logic [N_CH-1:0][ROB_IDX_W-1:0] async_mc_rd_cmpl_rob_index;
  logic [N_CH-1:0]                async_mc_wr_cmpl_valid, async_mc_wr_cmpl_err;
  logic [N_CH-1:0][ROB_IDX_W-1:0] async_mc_wr_cmpl_rob_index;

  // SRAM client ports
  logic [N_CH-1:0]                wdb_we;  logic [N_CH-1:0][WD_SLOT_W-1:0] wdb_addr;
  logic [N_CH-1:0][SRAM_W-1:0]    wdb_din; logic [N_CH-1:0][STRB_W-1:0]    wdb_dstrb;
  logic [N_CH-1:0]                rdb_re;  logic [N_CH-1:0][RD_SLOT_W-1:0] rdb_addr;
  logic [N_CH-1:0][SRAM_W-1:0]    rdb_dout;

  rmc_cif #(.AXI_IDW(AXI_IDW), .AXI_AW(AXI_AW), .ROB_DEPTH(ROB_DEPTH), .N_WDB(N_WDB), .N_RDB(N_RDB)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst), .awvalid(awvalid),
    .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .bready(bready),
    .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst), .arvalid(arvalid),
    .rready(rready),
    .mc_cif_rd_req_ready(async_mc_rd_req_ready), .mc_cif_wr_req_ready(async_mc_wr_req_ready),
    .mc_cif_rd_cmpl_valid(async_mc_rd_cmpl_valid), .mc_cif_rd_cmpl_rob_index(async_mc_rd_cmpl_rob_index),
    .mc_cif_rd_cmpl_err(async_mc_rd_cmpl_err),
    .mc_cif_wr_cmpl_valid(async_mc_wr_cmpl_valid), .mc_cif_wr_cmpl_rob_index(async_mc_wr_cmpl_rob_index),
    .mc_cif_wr_cmpl_err(async_mc_wr_cmpl_err),
    .sram_cif_rdb_dout(rdb_dout),
    // outputs
    .awready(awready), .wready(wready), .bid(bid), .bresp(bresp), .bvalid(bvalid),
    .arready(arready), .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid),
    .cif_mc_rd_req_valid(async_mc_rd_req_valid), .cif_mc_rd_req_rob_index(async_mc_rd_req_rob_index),
    .cif_mc_rd_req_daddr(async_mc_rd_req_daddr), .cif_mc_rd_req_slot(async_mc_rd_req_slot),
    .cif_mc_wr_req_valid(async_mc_wr_req_valid), .cif_mc_wr_req_rob_index(async_mc_wr_req_rob_index),
    .cif_mc_wr_req_daddr(async_mc_wr_req_daddr), .cif_mc_wr_req_slot(async_mc_wr_req_slot),
    .cif_wdb_we(wdb_we), .cif_wdb_addr(wdb_addr), .cif_wdb_din(wdb_din), .cif_wdb_dstrb(wdb_dstrb),
    .cif_rdb_re(rdb_re), .cif_rdb_addr(rdb_addr)
  );

  // behavioural async RD-SRAM, pre-filled with PATTERN on every slot
  logic [SRAM_W-1:0] rd_mem [0:N_CH-1][0:N_RDB-1];
  genvar gc;
  generate for (gc = 0; gc < N_CH; gc++) assign rdb_dout[gc] = rd_mem[gc][rdb_addr[gc]]; endgenerate

  // trivial MC: always accept requests, echo one completion per accepted packet (same rob_index)
  assign async_mc_rd_req_ready = '1;
  assign async_mc_wr_req_ready = '1;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      async_mc_rd_cmpl_valid <= '0; async_mc_wr_cmpl_valid <= '0;
      async_mc_rd_cmpl_err   <= '0; async_mc_wr_cmpl_err   <= '0;
    end else begin
      for (int c = 0; c < N_CH; c++) begin
        async_mc_rd_cmpl_valid[c]     <= async_mc_rd_req_valid[c] & async_mc_rd_req_ready[c];
        async_mc_rd_cmpl_rob_index[c] <= async_mc_rd_req_rob_index[c];
        async_mc_wr_cmpl_valid[c]     <= async_mc_wr_req_valid[c] & async_mc_wr_req_ready[c];
        async_mc_wr_cmpl_rob_index[c] <= async_mc_wr_req_rob_index[c];
      end
      async_mc_rd_cmpl_err <= '0; async_mc_wr_cmpl_err <= '0;
    end
  end

  task automatic aw_beat(input logic [AXI_IDW-1:0] id, input logic [AXI_AW-1:0] addr,
                         input logic [7:0] len, input logic [2:0] size);
    awid=id; awaddr=addr; awlen=len; awsize=size; awburst=2'b01; awvalid=1;
    do begin @(posedge clk); #1; end while (!awready);
    awvalid=0;
  endtask
  task automatic w_beat(input logic [AXI_DW-1:0] d, input logic last);
    wdata=d; wstrb={STRB_W{1'b1}}; wlast=last; wvalid=1;
    do begin @(posedge clk); #1; end while (!wready);
    wvalid=0; wlast=0;
  endtask
  task automatic ar_beat(input logic [AXI_IDW-1:0] id, input logic [AXI_AW-1:0] addr,
                         input logic [7:0] len, input logic [2:0] size);
    arid=id; araddr=addr; arlen=len; arsize=size; arburst=2'b01; arvalid=1;
    do begin @(posedge clk); #1; end while (!arready);
    arvalid=0;
  endtask

  int i, s, g, nbeats;
  initial begin
    awvalid=0; wvalid=0; wlast=0; bready=1; arvalid=0; rready=1;
    awid=0; awaddr=0; awlen=0; awsize=0; awburst=0; wdata=0; wstrb=0;
    arid=0; araddr=0; arlen=0; arsize=0; arburst=0;
    for (i=0;i<N_CH;i++) for (s=0;s<N_RDB;s++) rd_mem[i][s] = PATTERN;
    rst_n=0; step(5); rst_n=1; step(2);

    `TEST("write burst: AW + W beats retire to a B response")
      aw_beat(8'h5A, 48'h0001_0000, 8'd3, 3'd6);   // 4-line INCR write, page-aligned
      for (i=0;i<4;i++) w_beat({(AXI_DW/32){32'h1100_0000}} | i, (i==3));
      for (g=0; g<2000 && !bvalid; g++) step(1);
      `CHK(bvalid === 1'b1,   "B response returns for the write burst");
      `CHK(bid === 8'h5A,     "B carries the write id");
      `CHK(bresp === 2'b00,   "B is OKAY (all write completions arrived clean)");
      bready=1; step(1);
      `CHK(bvalid === 1'b0,   "B deasserts after accept");

    `TEST("read burst: AR streams a full R response from RD-SRAM")
      ar_beat(8'h27, 48'h0002_0000, 8'd3, 3'd6);   // 4-line INCR read, page-aligned
      nbeats = 0;
      for (g=0; g<4000 && nbeats < 4; g++) begin
        if (rvalid && rready) begin
          `CHK(rid === 8'h27,    "R beat carries the read id");
          `CHK(rresp === 2'b00,  "R beat is OKAY");
          `CHK(rdata === PATTERN, "R beat returns the stored RD-SRAM word");
          `CHK(rlast === (nbeats == 3), "rlast only on the final beat");
          nbeats = nbeats + 1;
        end
        step(1);
      end
      `CHK(nbeats === 4, "read burst returned ar_len+1 beats");

    `TEST("a second write burst still completes (datapath is reusable)")
      aw_beat(8'h0C, 48'h0003_0000, 8'd1, 3'd6);   // 2-line write
      for (i=0;i<2;i++) w_beat({(AXI_DW/32){32'h2200_0000}} | i, (i==1));
      for (g=0; g<2000 && !bvalid; g++) step(1);
      `CHK(bvalid === 1'b1 && bid === 8'h0C && bresp === 2'b00, "second write burst returns its B");
      step(1);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_tb
