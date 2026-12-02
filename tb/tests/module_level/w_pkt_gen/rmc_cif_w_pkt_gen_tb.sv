// rmc_cif_w_pkt_gen_tb.sv
// Directed TB for the write packet generator (two-stage commit/issue). Golden from the RTL /
// fv/cif/rmc_cif_w_pkt_gen: stage-1 COMMIT fires when a line is staged, the channel SRAM has room,
// and the capture register is free - it pulses ld_ready/take/alloc[ch]/wr_en[ch] and samples
// write_in_ptr[ch] into the packet. stage-2 ISSUE drains the captured packet to the MC FIFO when
// its channel has room; a commit and an issue may land together. A full MC FIFO stalls the commit
// (no orphan slot) instead of dropping a packet.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_w_pkt_gen_tb;
  localparam int ROB_DEPTH = 32, N_SLOTS = 64;
  localparam int ROB_IDX_W = $clog2(ROB_DEPTH), SLOT_W = $clog2(N_SLOTS);

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic                         ld_valid, ld_ready;
  logic [CH_W-1:0]              ld_ch;
  logic [DADDR_W-1:0]           ld_daddr;
  logic [ROB_IDX_W-1:0]         ld_rob_idx;
  logic                         stage_valid, take;
  logic [N_CH-1:0][SLOT_W-1:0]  write_in_ptr;
  logic [N_CH-1:0]              sram_ready, alloc, wr_en;
  logic [N_CH-1:0]              req_fifo_ready, packet_valid;
  logic [ROB_IDX_W-1:0]         packet_rob_index;
  logic [DADDR_W-1:0]           packet_daddr;
  logic [SLOT_W-1:0]            packet_slot;

  rmc_cif_w_pkt_gen #(.ROB_DEPTH(ROB_DEPTH), .N_SLOTS(N_SLOTS)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .wspl_wpkt_ld_valid(ld_valid), .wspl_wpkt_ld_ch(ld_ch), .wspl_wpkt_ld_daddr(ld_daddr), .wspl_wpkt_ld_rob_idx(ld_rob_idx),
    .wacc_wpkt_stage_valid(stage_valid), .frp_wpkt_write_in_ptr(write_in_ptr), .frp_wpkt_sram_ready(sram_ready),
    .mc_wpkt_req_ready(req_fifo_ready),
    // outputs
    .wpkt_wspl_ld_ready(ld_ready), .wpkt_wacc_take(take), .wpkt_frp_alloc(alloc), .wpkt_sram_wr_en(wr_en),
    .wpkt_mc_req_valid(packet_valid), .wpkt_mc_req_rob_index(packet_rob_index),
    .wpkt_mc_req_daddr(packet_daddr), .wpkt_mc_req_slot(packet_slot)
  );

  localparam logic [DADDR_W-1:0] DA = DADDR_W'(34'h1_2345_6789);
  localparam logic [DADDR_W-1:0] DB = DADDR_W'(34'h0_AAAA_5555);

  initial begin
    rst_n=0; ld_valid=0; ld_ch=0; ld_daddr=0; ld_rob_idx=0; stage_valid=0;
    write_in_ptr[0]=6'd0; write_in_ptr[1]=6'd0; sram_ready='0; req_fifo_ready='0;
    step(3); rst_n=1; step(1);

    `TEST("reset: nothing captured, no issue")
      `CHK(packet_valid === '0, "no packet valid out of reset");
      `CHK(ld_ready === 1'b0,   "ld_ready low with no staged line");

    `TEST("commit on channel 0: strobes fire and the slot is sampled from write_in_ptr")
      stage_valid=1; sram_ready='1; req_fifo_ready='1;
      ld_valid=1; ld_ch=0; ld_daddr=DA; ld_rob_idx=5'd3; write_in_ptr[0]=6'd7;
      #1;
      `CHK(ld_ready === 1'b1,   "commit accepted: ld_ready high");
      `CHK(take === 1'b1,       "accumulator told to clear its line (take)");
      `CHK(alloc === 2'b01,     "alloc pulses on channel 0");
      `CHK(wr_en === 2'b01,     "WD-SRAM write-enable on channel 0");
      step(1); ld_valid=0;
      `CHK(packet_valid === 2'b01,       "stage 2 presents the packet on channel 0");
      `CHK(packet_rob_index === 5'd3,    "packet carries the rob index");
      `CHK(packet_daddr === DA,          "packet carries the daddr");
      `CHK(packet_slot === 6'd7,         "packet slot = write_in_ptr[0] sampled at commit");
      step(1);
      `CHK(packet_valid === '0, "packet drained to the MC FIFO (req_fifo_ready was high)");

    `TEST("commit on channel 1 routes alloc/wr_en/packet to that channel")
      stage_valid=1; sram_ready='1; req_fifo_ready='1;
      ld_valid=1; ld_ch=1; ld_daddr=DB; ld_rob_idx=5'd9; write_in_ptr[1]=6'd12;
      #1;
      `CHK(alloc === 2'b10 && wr_en === 2'b10, "channel 1 strobes");
      step(1); ld_valid=0;
      `CHK(packet_valid === 2'b10,    "packet valid on channel 1");
      `CHK(packet_slot === 6'd12,     "slot from write_in_ptr[1]");
      step(1);

    `TEST("sram-not-ready on the target channel blocks the commit")
      stage_valid=1; sram_ready=2'b10; req_fifo_ready='1;   // ch0 SRAM full
      ld_valid=1; ld_ch=0; ld_daddr=DA; ld_rob_idx=5'd1;
      #1;
      `CHK(ld_ready === 1'b0, "no commit while the channel SRAM has no room");
      `CHK(alloc === '0 && wr_en === '0, "no alloc / wr_en");
      ld_valid=0; step(1);

    `TEST("a full MC FIFO stalls the next commit (no orphan slot)")
      // first capture a packet, hold it (its channel's MC FIFO not ready)
      stage_valid=1; sram_ready='1; req_fifo_ready=2'b00;
      ld_valid=1; ld_ch=0; ld_daddr=DA; ld_rob_idx=5'd4; write_in_ptr[0]=6'd20;
      #1; `CHK(ld_ready === 1'b1, "first commit accepted");
      step(1);
      ld_rob_idx=5'd5;                                   // present a second line
      #1;
      `CHK(packet_valid === 2'b01, "the captured packet is held, waiting on the MC FIFO");
      `CHK(ld_ready === 1'b0,      "capture full + MC FIFO full -> second commit stalls");
      req_fifo_ready=2'b01; #1;
      `CHK(ld_ready === 1'b1, "commit resumes once the held packet can drain this cycle");
      ld_valid=0; step(1);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_w_pkt_gen_tb
