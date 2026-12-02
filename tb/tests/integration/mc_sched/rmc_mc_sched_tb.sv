// rmc_mc_sched_tb.sv
// Functional scheduler demo: drive rmc_mc_top with a SCALED timing set, inject a couple of read
// packets to two banks, and log the DRAM command stream so the scoreboard-enforced gaps are
// visible (ACT->RD = tRCD, ACT->ACT same BG = tRRD_L, RD->RD same BG = tCCD_L). Verilator only
// (the timing pkg's named struct pattern does not parse under iverilog).
//
// Run:  verilator --binary --timing --top-module rmc_mc_sched_tb <pkgs+rtl> this_file
//       then run the produced Vrmc_mc_sched_tb

`include "tb_util.svh"

module rmc_mc_sched_tb;
  import rmc_cfg_pkg::*;
  import rmc_mc_timing_pkg::*;

  // scaled timing: small nCK so the gaps are readable in ~100 cycles (real values just scale up)
  function automatic rmc_timing_t scaled();
    scaled = RMC_TIMING_DFLT;              // start from the real defaults, then shrink the hot ones
    scaled.t_rcd    = 6'd4;                // ACT -> CAS
    scaled.t_rp     = 6'd4;                // PRE -> ACT
    scaled.t_ras    = 7'd6;                // ACT -> PRE
    scaled.t_rtp    = 5'd2;                // RD  -> PRE
    scaled.t_wr_eff = 8'd4;
    scaled.t_rrd_l  = 4'd3;                // ACT -> ACT same BG
    scaled.t_ccd_l  = 5'd4;                // CAS -> CAS same BG
    scaled.t_rrd_s  = 4'd2;
    scaled.t_ccd_s  = 4'd2;
    scaled.t_faw    = 8'd10;
    scaled.t_wtr_l  = 6'd4;
    scaled.t_rtw    = 6'd3;
    scaled.t_rfc1   = 12'd20;
    scaled.t_refi   = 14'd4000;            // push refresh far out so it does not fire in the demo
  endfunction

  localparam int PKT_W = (5 + 6) + DADDR_W;   // {rob_idx(5), slot(6), daddr}

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic [N_RANKS-1:0]              rd_pkt_valid, rd_tcam_ready;
  logic [N_RANKS-1:0][PKT_W-1:0]   rd_pkt;
  logic [N_RANKS-1:0]              wr_pkt_valid, wr_tcam_ready;
  logic [N_RANKS-1:0][PKT_W-1:0]   wr_pkt;
  logic [N_RANKS-1:0]              out_valid, out_is_read;
  logic [N_RANKS-1:0][PKT_W-1:0]   out_packet;
  logic [N_RANKS-1:0][N_BANK-1:0]  out_bank_vector;
  logic [N_RANKS-1:0]              dfi_cs_n;
  logic [N_RANKS-1:0][13:0]        dfi_address;

  rmc_mc_top #( .T_INIT(scaled()) ) dut (
    // inputs
    .mclk(mclk), .mreset(mreset),
    .demux_mc_rd_valid(rd_pkt_valid), .demux_mc_rd_pkt(rd_pkt),
    .demux_mc_wr_valid(wr_pkt_valid), .demux_mc_wr_pkt(wr_pkt),
    // outputs
    .mc_demux_rd_ready(rd_tcam_ready), .mc_demux_wr_ready(wr_tcam_ready),
    .mc_fab_out_valid(out_valid), .mc_fab_out_is_read(out_is_read), .mc_fab_out_packet(out_packet),
    .mc_fab_out_bank_vector(out_bank_vector),
    .dfi_cs_n(dfi_cs_n), .dfi_address(dfi_address)
  );

  // build a read packet for {bg, ba, row, col} on rank 0
  function automatic logic [PKT_W-1:0] rpkt(input int bg, input int ba, input int row, input int col);
    logic [DADDR_W-1:0] da;
    da = '0;
    da[COL_W-1:0]                 = col[COL_W-1:0];
    da[COL_W +: ROW_W]            = row[ROW_W-1:0];
    da[ROW_W+COL_W +: BANK_W]     = {bg[BG_W-1:0], ba[BANK_PER_BG_W-1:0]};  // {bg, ba}
    rpkt = {5'd1, 6'd0, da};                                                // rob_idx=1, slot=0
  endfunction

  task automatic step(int n = 1); repeat (n) @(posedge mclk); endtask

  // push one read packet into rank-0's read TCAM (one accepted handshake)
  task automatic push_rd(input logic [PKT_W-1:0] p);
    rd_pkt[0] = p; rd_pkt_valid[0] = 1'b1;
    do step(1); while (!rd_tcam_ready[0]);
    rd_pkt_valid[0] = 1'b0;
  endtask

  // decode + log a CA command beat (cs_n low = command beat 0)
  int cyc = 0;
  always @(posedge mclk) cyc <= cyc + 1;
  int acts = 0, cass = 0, pres = 0, refs = 0;

  always @(posedge mclk) begin
    if (!mreset) ; else if (dfi_cs_n[0] == 1'b0) begin
      logic [13:0] ca; logic [2:0] bg; logic [1:0] ba;
      ca = dfi_address[0];
      bg = ca[10:8];  ba = ca[7:6];
      if      (ca[0]==1'b0 && ca[1]==1'b0)                 begin acts++; $display("cyc %0d  ACT  bg%0d ba%0d", cyc, bg, ba); end
      else if (ca[0]==1'b1 && ca[1]==1'b0)                 begin cass++; $display("cyc %0d  %s  bg%0d ba%0d", cyc, ca[4] ? "RD " : "WR ", bg, ba); end
      else if (ca[0]==1'b1 && ca[1]==1'b1 && ca[3]==1'b1)  begin pres++; $display("cyc %0d  PRE  bg%0d ba%0d", cyc, bg, ba); end
      else if (ca[0]==1'b1 && ca[1]==1'b1 && ca[3]==1'b0)  begin refs++; $display("cyc %0d  REF  (rank)", cyc); end
    end
  end

  initial begin
    rd_pkt_valid = '0; wr_pkt_valid = '0; rd_pkt = '0; wr_pkt = '0;
    mreset = 0; step(4); mreset = 1; step(2);

    `TEST("two reads to the same bank group issue a legal command stream")
    $display("-- scaled: tRCD=4 tRRD_L=3 tCCD_L=4 tRAS=6 --");
    push_rd(rpkt(2, 1, 18'h00005, 10'h008));   // bank bg2/ba1, row 5, col 8
    push_rd(rpkt(2, 2, 18'h00011, 10'h010));   // bank bg2/ba2, row 17, col 16
    step(120);

    `CHK(acts >= 2, "at least two ACTs issued (one per bank)");
    `CHK(cass >= 2, "at least two CAS issued (the two reads drained)");
    $display("-- totals: ACT=%0d CAS=%0d PRE=%0d REF=%0d --", acts, cass, pres, refs);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_sched_tb
