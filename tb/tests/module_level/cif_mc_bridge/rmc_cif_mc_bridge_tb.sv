// rmc_cif_mc_bridge_tb.sv
// Bridge alone: one agent per channel and direction plays both CIF (aclk) and MC (mclk).
// Unrelated clocks in several ratios, random and total backpressure, rank routing, SRAM contents,
// out-of-order completion, reset in the middle of traffic, WD read-data hold, completion FIFO
// overflow and a negative test of each assertion. Runs under Icarus and Verilator.
//
//   iverilog -g2012 -s rmc_cif_mc_bridge_tb -o tb.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/utils/rmc_async_fifo.sv rtl/utils/rmc_sram.sv rtl/utils/rmc_master_reset.sv \
//     rtl/rmc_cif_mc_bridge.sv tb/tests/module_level/cif_mc_bridge/rmc_cif_mc_bridge_tb.sv && vvp tb.vvp
// or: verilator --binary --timing -Wno-fatal -j 4 --top-module rmc_cif_mc_bridge_tb (same files)
//
// The "ASSERT FAIL" lines printed after "negative tests" are expected.

`timescale 1ns/1ns

module br_agent
  import rmc_cfg_pkg::*;
#(
  parameter bit IS_WR     = 1'b0,
  parameter int SEED      = 1,
  parameter int REQ_DEPTH = 8,
  localparam int PKT_W = 5 + 6 + DADDR_W
)(
  input  logic                          aclk,
  input  logic                          aresetn,
  input  logic                          mclk,
  input  logic                          mreset,
  // control from the test
  input  logic                          run,         // CIF starts new requests
  input  logic [1:0]                    mc_mode,     // 0 random ready, 1 stalled, 2 always ready
  input  logic                          manual,      // the test drives the pins, models are off
  // CIF side
  output logic                          req_valid,
  input  logic                          req_ready,
  output logic [4:0]                    req_rob,
  output logic [DADDR_W-1:0]            req_daddr,
  output logic [5:0]                    req_slot,
  input  logic                          cmpl_valid,
  input  logic [4:0]                    cmpl_rob,
  input  logic                          cmpl_err,
  output logic                          cif_acc,     // WD write or RD read
  output logic [5:0]                    cif_addr,
  output logic [511:0]                  cif_din,
  output logic [63:0]                   cif_strb,
  input  logic [511:0]                  cif_dout,
  // MC side
  input  logic [N_RANKS-1:0]            pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0] pkt,
  output logic [N_RANKS-1:0]            tcam_ready,
  output logic                          mc_cmpl_valid,
  output logic [4:0]                    mc_cmpl_rob,
  output logic                          mc_cmpl_err,
  output logic                          mc_acc,      // WD read or RD write
  output logic [5:0]                    mc_addr,
  output logic [511:0]                  mc_wdata,
  input  logic [511:0]                  mc_rdata,
  input  logic [63:0]                   mc_rstrb
);

  int errors = 0, n_req = 0, n_cmpl = 0, n_dlv = 0, in_fifo = 0, rng_a = SEED, rng_m = SEED + 77;
  int n_retired = 0, n_full_seen = 0, n_ooo = 0, n_same = 0;

  function automatic logic [511:0] pat(input int s);
    logic [511:0] p;
    for (int k = 0; k < 16; k++) p[32*k +: 32] = 32'(s * 32'h9E3779B1) ^ 32'(k * 32'h01010101);
    return p;
  endfunction
  function automatic logic [63:0] strb(input int s);
    return {2{32'(s * 32'h7F4A7C15)}};
  endfunction
  task automatic fail(input string msg);
    errors++;
    if (errors < 20) $display("FAIL %m @%0t: %s", $time, msg);
  endtask

  // ---- shared scoreboard ----
  logic [PKT_W-1:0] ex_pkt [256];  int ex_wr, ex_rd;           // requests, in order
  logic [5:0]       ex_cmpl [256]; int cq_wr, cq_rd;           // {rob, err}, in push order
  int               slot_seq [64];

  // ---- CIF model ----
  int  a_slot, a_occ, a_head_rob, a_tail_rob, a_nrob;
  int  g_head [32], g_n [32], g_done [32];
  int  a_left, a_rob;               // lines still to send in the open group
  int  seq;
  int  st;                          // 0 idle, 1 offering, 2 reading back
  int  rd_i;

  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      ex_wr = 0; cq_rd = 0;
      a_slot = 0; a_occ = 0; a_head_rob = 0; a_tail_rob = 0; a_nrob = 0;
      a_left = 0; st = 0; rd_i = 0;
    end else if (!manual) begin
      if (req_valid && !req_ready) n_full_seen++;
      if (req_valid && req_ready) begin
        ex_pkt[ex_wr % 256] = {req_rob, req_slot, req_daddr};
        ex_wr++; n_req++; in_fifo++;
        a_left--;
        st = 0;
      end
      if (cmpl_valid) begin
        n_cmpl++;
        if (cq_rd == cq_wr) fail("unexpected completion");
        else begin
          if ({cmpl_rob, cmpl_err} !== ex_cmpl[cq_rd % 256]) fail("completion mismatch");
          cq_rd++;
          g_done[cmpl_rob]++;
        end
      end
      if (st == 2) begin                    // read-back of the oldest, fully completed group
        if (cif_acc) begin
          if (cif_dout !== pat(slot_seq[cif_addr])) fail("RD-SRAM data");
          rd_i++;
        end
      end
    end
  end

  always @(negedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      req_valid = 0; cif_acc = 0;
    end else if (!manual) begin
      cif_acc = 0;
      // retire the oldest group once it is fully sent and fully completed
      if (a_nrob > 0 && st != 1 && !(a_left > 0 && a_nrob == 1) &&
          g_done[a_head_rob] == g_n[a_head_rob]) begin
        if (!IS_WR && rd_i < g_n[a_head_rob]) begin
          st = 2; cif_acc = 1; cif_addr = 6'((g_head[a_head_rob] + rd_i) % 64);
        end else begin
          a_occ -= g_n[a_head_rob]; a_nrob--; a_head_rob = (a_head_rob + 1) % 32;
          rd_i = 0; st = 0; n_retired++;
        end
      end
      // open a new group
      if (a_left == 0 && st != 2 && run && a_nrob < 32) begin
        a_left = 1 + ({$random(rng_a)} % (({$random(rng_a)} % 8 == 0) ? 64 : 6));
        a_rob = a_tail_rob;
        a_tail_rob = (a_tail_rob + 1) % 32;
        a_nrob++;
        g_head[a_rob] = a_slot; g_n[a_rob] = a_left; g_done[a_rob] = 0;
      end
      // offer the next line; the WD slot is written the cycle before the request is offered
      if (st == 0 && a_left > 0 && a_occ < 64 && ({$random(rng_a)} % 4 != 0)) begin
        seq++;
        slot_seq[a_slot] = seq;
        req_rob = 5'(a_rob); req_slot = 6'(a_slot);
        req_daddr = DADDR_W'({$random(rng_a)});
        if (IS_WR) begin
          cif_acc = 1; cif_addr = 6'(a_slot); cif_din = pat(seq); cif_strb = strb(seq);
        end
        a_slot = (a_slot + 1) % 64; a_occ++;
        st = 1;
      end else if (st == 1) begin
        req_valid = 1;
      end
      if (st != 1) req_valid = 0;
    end
  end

  // ---- MC model ----
  logic               pend [64];
  logic [4:0]         pend_rob [64];
  int                 pend_ord [64];
  int                 m_ord, m_st, m_sl, m_wait;
  logic               m_err;

  for (genvar r = 0; r < N_RANKS; r++) begin : g_chk
    always @(posedge mclk)
      if (mreset && !manual && pkt_valid[r]) begin
        if (pkt[r][DADDR_W-1 -: RANK_W] !== RANK_W'(r)) fail("packet on the wrong rank port");
        if ($countones(pkt_valid) != 1) fail("more than one rank valid");
        if (tcam_ready[r]) begin
          if (ex_rd == ex_wr) fail("packet that was never sent");
          else begin
            if (pkt[r] !== ex_pkt[ex_rd % 256]) fail("packet changed or out of order");
            ex_rd++; n_dlv++; in_fifo--;
            if (pend[pkt[r][DADDR_W +: 6]]) fail("slot delivered twice");
            pend[pkt[r][DADDR_W +: 6]]     = 1'b1;
            pend_rob[pkt[r][DADDR_W +: 6]] = pkt[r][PKT_W-1 -: 5];
            pend_ord[pkt[r][DADDR_W +: 6]] = m_ord++;
          end
        end
      end
  end

  task automatic complete;
    int older;
    older = 0;
    for (int i = 0; i < 64; i++) if (pend[i] && pend_ord[i] < pend_ord[m_sl]) older = 1;
    n_ooo += older;
    mc_cmpl_valid = 1; mc_cmpl_rob = pend_rob[m_sl]; mc_cmpl_err = m_err;
    ex_cmpl[cq_wr % 256] = {pend_rob[m_sl], m_err};
    cq_wr++;
    pend[m_sl] = 0;
  endtask

  always @(negedge mclk or negedge mreset) begin
    if (!mreset) begin
      tcam_ready = '0; mc_cmpl_valid = 0; mc_acc = 0;
      ex_rd = 0; cq_wr = 0; m_st = 0; m_ord = 0; in_fifo = 0;
      for (int i = 0; i < 64; i++) pend[i] = 0;
    end else if (!manual) begin
      mc_cmpl_valid = 0; mc_acc = 0;
      case (mc_mode)
        2'd0:    tcam_ready = N_RANKS'($random(rng_m));
        2'd1:    tcam_ready = '0;
        default: tcam_ready = '1;
      endcase
      case (m_st)
        0: begin                                  // pick any pending slot: out of order
             int start, found;
             start = {$random(rng_m)} % 64; found = -1;
             for (int i = 63; i >= 0; i--) if (pend[(start + i) % 64]) found = (start + i) % 64;
             if (found >= 0 && ({$random(rng_m)} % 3 != 0)) begin
               m_sl = found;
               m_err = ({$random(rng_m)} % 16 == 0);
               mc_acc = 1; mc_addr = 6'(m_sl);
               if (IS_WR) m_st = 1;
               else begin
                 mc_wdata = pat(slot_seq[m_sl]);
                 if ($random(rng_m) & 1) begin complete(); n_same++; end   // same cycle as the write
                 else m_st = 3;
               end
             end
           end
        1: begin                                  // WD read data is registered: valid now
             if (mc_rdata !== pat(slot_seq[m_sl])) fail("WD-SRAM data");
             if (mc_rstrb !== strb(slot_seq[m_sl])) fail("WD-SRAM strobes");
             m_wait = {$random(rng_m)} % 4;       // stands for the DFI write-data transfer
             m_st = 2;
           end
        2: begin
             if (mc_rdata !== pat(slot_seq[m_sl])) fail("WD read data not held");
             if (m_wait == 0) begin complete(); m_st = 0; end else m_wait--;
           end
        3: begin complete(); m_st = 0; end
        default: m_st = 0;
      endcase
    end
  end

endmodule : br_agent


module rmc_cif_mc_bridge_tb
  import rmc_cfg_pkg::*;
;
  localparam int REQ_DEPTH = 8;
  localparam int PKT_W = 5 + 6 + DADDR_W;
  localparam int N_AG = N_CH * 2;                 // agent index = channel*2 + is_write

  logic aclk = 0, mclk = 0, arst_n = 0, aresetn, mreset;
  int   ha = 5, hm = 7;
  logic aclk_en = 1;
  always begin #(ha); aclk = aclk_en ? ~aclk : 1'b0; end
  always begin #(hm); mclk = ~mclk; end

  rmc_master_reset u_rst (.arst_n(arst_n), .mclk(mclk), .aclk(aclk), .mreset(mreset),
                          .aresetn(aresetn));

  logic       run = 0, manual = 0;
  logic [1:0] mc_mode = 0;

  logic [N_CH-1:0]              rd_v, rd_r, wr_v, wr_r, rd_cv, rd_ce, wr_cv, wr_ce;
  logic [N_CH-1:0][4:0]         rd_rob, wr_rob, rd_crob, wr_crob;
  logic [N_CH-1:0][DADDR_W-1:0] rd_da, wr_da;
  logic [N_CH-1:0][5:0]         rd_sl, wr_sl, wdb_a, rdb_a, mwd_a, mrd_a;
  logic [N_CH-1:0]              wdb_we, rdb_re, mwd_re, mrd_we, mrd_cv, mrd_ce, mwr_cv, mwr_ce, ovf;
  logic [N_CH-1:0][4:0]         mrd_crob, mwr_crob;
  logic [N_CH-1:0][511:0]       wdb_d, rdb_q, mwd_q, mrd_d;
  logic [N_CH-1:0][63:0]        wdb_s, mwd_s;
  logic [N_CH-1:0][N_RANKS-1:0]            rdp_v, rdp_r, wrp_v, wrp_r;
  logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0] rdp, wrp;

  rmc_cif_mc_bridge #(.REQ_DEPTH(REQ_DEPTH)) u_dut (
    .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
    .async_mc_rd_req_valid(rd_v), .async_mc_rd_req_ready(rd_r),
    .async_mc_rd_req_rob_index(rd_rob), .async_mc_rd_req_daddr(rd_da), .async_mc_rd_req_slot(rd_sl),
    .async_mc_wr_req_valid(wr_v), .async_mc_wr_req_ready(wr_r),
    .async_mc_wr_req_rob_index(wr_rob), .async_mc_wr_req_daddr(wr_da), .async_mc_wr_req_slot(wr_sl),
    .async_mc_rd_cmpl_valid(rd_cv), .async_mc_rd_cmpl_rob_index(rd_crob),
    .async_mc_rd_cmpl_err(rd_ce),
    .async_mc_wr_cmpl_valid(wr_cv), .async_mc_wr_cmpl_rob_index(wr_crob),
    .async_mc_wr_cmpl_err(wr_ce),
    .wdb_we(wdb_we), .wdb_addr(wdb_a), .wdb_din(wdb_d), .wdb_dstrb(wdb_s),
    .rdb_re(rdb_re), .rdb_addr(rdb_a), .rdb_dout(rdb_q),
    .rd_pkt_valid(rdp_v), .rd_pkt(rdp), .rd_tcam_ready(rdp_r),
    .wr_pkt_valid(wrp_v), .wr_pkt(wrp), .wr_tcam_ready(wrp_r),
    .mc_wdb_re(mwd_re), .mc_wdb_raddr(mwd_a), .mc_wdb_rdata(mwd_q), .mc_wdb_rstrb(mwd_s),
    .mc_rdb_we(mrd_we), .mc_rdb_waddr(mrd_a), .mc_rdb_wdata(mrd_d),
    .mc_rd_cmpl_valid(mrd_cv), .mc_rd_cmpl_rob_index(mrd_crob), .mc_rd_cmpl_err(mrd_ce),
    .mc_wr_cmpl_valid(mwr_cv), .mc_wr_cmpl_rob_index(mwr_crob), .mc_wr_cmpl_err(mwr_ce),
    .cmpl_overflow(ovf)
  );

  int ag_err [N_AG], ag_req [N_AG], ag_cmpl [N_AG], ag_fifo [N_AG], ag_full [N_AG];
  int ag_ooo [N_AG], ag_same [N_AG], ag_ret [N_AG];

  for (genvar c = 0; c < N_CH; c++) begin : g_ch
    br_agent #(.IS_WR(1'b0), .SEED(11 + 100*c), .REQ_DEPTH(REQ_DEPTH)) u_rd (
      .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
      .run(run), .mc_mode(mc_mode), .manual(manual),
      .req_valid(rd_v[c]), .req_ready(rd_r[c]), .req_rob(rd_rob[c]), .req_daddr(rd_da[c]),
      .req_slot(rd_sl[c]), .cmpl_valid(rd_cv[c]), .cmpl_rob(rd_crob[c]), .cmpl_err(rd_ce[c]),
      .cif_acc(rdb_re[c]), .cif_addr(rdb_a[c]), .cif_din(), .cif_strb(), .cif_dout(rdb_q[c]),
      .pkt_valid(rdp_v[c]), .pkt(rdp[c]), .tcam_ready(rdp_r[c]),
      .mc_cmpl_valid(mrd_cv[c]), .mc_cmpl_rob(mrd_crob[c]), .mc_cmpl_err(mrd_ce[c]),
      .mc_acc(mrd_we[c]), .mc_addr(mrd_a[c]), .mc_wdata(mrd_d[c]), .mc_rdata('0), .mc_rstrb('0)
    );
    br_agent #(.IS_WR(1'b1), .SEED(53 + 100*c), .REQ_DEPTH(REQ_DEPTH)) u_wr (
      .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
      .run(run), .mc_mode(mc_mode), .manual(manual),
      .req_valid(wr_v[c]), .req_ready(wr_r[c]), .req_rob(wr_rob[c]), .req_daddr(wr_da[c]),
      .req_slot(wr_sl[c]), .cmpl_valid(wr_cv[c]), .cmpl_rob(wr_crob[c]), .cmpl_err(wr_ce[c]),
      .cif_acc(wdb_we[c]), .cif_addr(wdb_a[c]), .cif_din(wdb_d[c]), .cif_strb(wdb_s[c]),
      .cif_dout('0),
      .pkt_valid(wrp_v[c]), .pkt(wrp[c]), .tcam_ready(wrp_r[c]),
      .mc_cmpl_valid(mwr_cv[c]), .mc_cmpl_rob(mwr_crob[c]), .mc_cmpl_err(mwr_ce[c]),
      .mc_acc(mwd_re[c]), .mc_addr(mwd_a[c]), .mc_wdata(), .mc_rdata(mwd_q[c]), .mc_rstrb(mwd_s[c])
    );
    always @* begin
      ag_err[2*c]    = u_rd.errors;      ag_err[2*c+1]  = u_wr.errors;
      ag_req[2*c]    = u_rd.n_req;       ag_req[2*c+1]  = u_wr.n_req;
      ag_cmpl[2*c]   = u_rd.n_cmpl;      ag_cmpl[2*c+1] = u_wr.n_cmpl;
      ag_fifo[2*c]   = u_rd.in_fifo;     ag_fifo[2*c+1] = u_wr.in_fifo;
      ag_full[2*c]   = u_rd.n_full_seen; ag_full[2*c+1] = u_wr.n_full_seen;
      ag_ooo[2*c]    = u_rd.n_ooo;       ag_ooo[2*c+1]  = u_wr.n_ooo;
      ag_same[2*c]   = u_rd.n_same;      ag_same[2*c+1] = u_wr.n_same;
      ag_ret[2*c]    = u_rd.n_retired;   ag_ret[2*c+1]  = u_wr.n_retired;
    end
  end

  int errors = 0, n_full_checked = 0;
  task automatic check(input logic ok, input string msg);
    if (!ok) begin errors++; $display("FAIL @%0t: %s", $time, msg); end
  endtask

  function automatic int sva_total();
    int t;
    t = 0;
    for (int c = 0; c < N_CH; c++) t += u_dut.sim_chk_rd[c] + u_dut.sim_chk_wr[c];
    return t;
  endfunction

  task automatic do_reset(input int new_ha, input int new_hm);
    run = 0; arst_n = 0;
    #50;
    ha = new_ha; hm = new_hm;
    #100;
    check(rd_cv === '0 && wr_cv === '0 && rdp_v === '0 && wrp_v === '0 && ovf === '0,
          "outputs not quiet in reset");
    @(negedge mclk); arst_n = 1;
    wait (aresetn === 1'b1);
    repeat (6) @(posedge aclk);
    check(rd_cv === '0 && wr_cv === '0 && rdp_v === '0 && wrp_v === '0, "stale traffic after reset");
  endtask

  task automatic drain(input string what);
    run = 0; mc_mode = 2;
    #40000;
    for (int i = 0; i < N_AG; i++) begin
      check(ag_fifo[i] == 0, {what, ": request left in a FIFO"});
    end
    for (int c = 0; c < N_CH; c++)
      check(g_ch_occ(c) == 0, {what, ": slots not all retired"});
  endtask

  int occ_rd [N_CH], occ_wr [N_CH];
  for (genvar c = 0; c < N_CH; c++) begin : g_occ
    always @* begin occ_rd[c] = g_ch[c].u_rd.a_occ; occ_wr[c] = g_ch[c].u_wr.a_occ; end
  end
  function automatic int g_ch_occ(input int c);
    return occ_rd[c] + occ_wr[c];
  endfunction
  function automatic int ag_occ(input int i);
    return (i % 2 == 0) ? occ_rd[i/2] : occ_wr[i/2];
  endfunction

  // two different WD lines for the read-data hold test
  localparam logic [511:0] HOLD_D0 = {16{32'hA5A5_0F0F}}, HOLD_D1 = {16{32'h3C3C_55AA}};
  localparam logic [63:0]  HOLD_S0 = 64'h0123_4567_89AB_CDEF, HOLD_S1 = 64'hFEDC_BA98_7654_3210;

  // every channel's WD read data and strobes
  task automatic check_wd(input logic [511:0] d, input logic [63:0] s, input string what);
    check(mwd_q === {N_CH{d}}, {what, ": data"});
    check(mwd_s === {N_CH{s}}, {what, ": strobes"});
  endtask

  int sva_before, got_cmpl;
  logic ovf_phase = 0;
  logic [4:0] ovf_seen [128];
  logic [4:0] ovf_val;           // force is continuous: its source must hold still over the edge
  always @(posedge aclk)
    if (ovf_phase && wr_cv[0]) begin
      ovf_seen[got_cmpl] = wr_crob[0];
      got_cmpl++;
    end

  initial begin
    // ---- random traffic in three clock ratios, with total backpressure and reset in each ----
    for (int cfg = 0; cfg < 3; cfg++) begin
      case (cfg)
        0:       do_reset(5, 7);
        1:       do_reset(3, 13);     // aclk much faster
        default: do_reset(17, 4);     // aclk much slower
      endcase
      run = 1; mc_mode = 0;
      #60000;
      mc_mode = 1;                    // MC takes nothing: the request FIFOs must fill and hold
      #8000;
      for (int i = 0; i < N_AG; i++) begin          // full, unless the CIF ran out of slots first
        check(ag_fifo[i] == REQ_DEPTH || (ag_occ(i) == 64 && ag_fifo[i] < REQ_DEPTH),
              "stalled FIFO neither full nor limited by slots");
        if (ag_fifo[i] == REQ_DEPTH) begin
          check((i % 2 == 0 ? rd_r[i/2] : wr_r[i/2]) === 1'b0, "ready high with a full FIFO");
          n_full_checked++;
        end
      end
      mc_mode = 0;
      #40000;
      do_reset(ha, hm);               // reset with traffic in flight
      run = 1; mc_mode = 2;
      #30000;
      mc_mode = 0;
      #30000;
      drain("random traffic");
    end

    for (int i = 0; i < N_AG; i++) begin
      check(ag_err[i] == 0, "agent errors");
      check(ag_req[i] > 500 && ag_cmpl[i] > 500 && ag_ret[i] > 100, "too little traffic");
      check(ag_full[i] > 0, "backpressure never seen");
      check(ag_ooo[i] > 0, "no out-of-order completion");
    end
    check(n_full_checked >= 6, "full FIFO rarely exercised");
    $display("full-FIFO checks: %0d of %0d", n_full_checked, 3 * N_AG);
    check(ag_same[0] > 0, "read completion never in the SRAM-write cycle");
    check(sva_total() == 0, "assertion failed during legal traffic");
    $display("requests per agent: %0d %0d %0d %0d, completions: %0d %0d %0d %0d",
             ag_req[0], ag_req[1], ag_req[2], ag_req[3],
             ag_cmpl[0], ag_cmpl[1], ag_cmpl[2], ag_cmpl[3]);

    // ---- WD read data and strobes hold until the next mc_wdb_re, all channels ----
    do_reset(5, 7);
    manual = 1;
    force rd_v = '0; force wr_v = '0; force mrd_cv = '0; force mwr_cv = '0;
    force mwd_re = '0; force mrd_we = '0; force wdb_we = '0; force rdb_re = '0;
    force rdp_r = '0; force wrp_r = '1;
    sva_before = sva_total();
    // fill slots 0 and 1, then send a write request for each, so that the MC owns them
    @(negedge aclk); force wdb_a = '0;
    force wdb_d = {N_CH{HOLD_D0}}; force wdb_s = {N_CH{HOLD_S0}}; force wdb_we = '1;
    @(negedge aclk); force wdb_a = {N_CH{6'd1}};
    force wdb_d = {N_CH{HOLD_D1}}; force wdb_s = {N_CH{HOLD_S1}};
    @(negedge aclk); force wdb_we = '0;
    force wr_da = '0; force wr_sl = '0; force wr_rob = '0; force wr_v = '1;
    @(negedge aclk); force wr_sl = {N_CH{6'd1}}; force wr_rob = {N_CH{5'd1}};
    @(negedge aclk); force wr_v = '0;
    repeat (10) @(negedge mclk);
    @(negedge mclk); force mwd_a = '0; force mwd_re = '1;
    @(negedge mclk); force mwd_re = '0;
    check_wd(HOLD_D0, HOLD_S0, "WD read of slot 0");
    force mwd_a = {N_CH{6'd1}};                      // the address moves, no read enable
    repeat (4) begin
      @(negedge mclk);
      check_wd(HOLD_D0, HOLD_S0, "not held while the address changed");
    end
    force mwd_re = '1;
    @(negedge mclk); force mwd_re = '0;
    check_wd(HOLD_D1, HOLD_S1, "next WD read, slot 1");
    force mwd_a = '0;
    repeat (4) begin
      @(negedge mclk);
      check_wd(HOLD_D1, HOLD_S1, "second line not held");
    end
    check(sva_total() == sva_before, "assertion during the hold test");

    // ---- completion FIFO overflow (channel 0, write): aclk stopped, 65 completions ----
    $display("negative tests: ASSERT FAIL lines below are expected");
    do_reset(5, 7);
    manual = 1;
    force rd_v = '0; force wr_v = '0; force mrd_cv = '0; force mwr_cv = '0;
    force mwd_re = '0; force mrd_we = '0; force wdb_we = '0; force rdb_re = '0;
    force rdp_r = '0; force wrp_r = '0;
    repeat (4) @(posedge mclk);
    @(negedge aclk); aclk_en = 0;
    sva_before = sva_total();
    for (int i = 0; i < 65; i++) begin
      @(negedge mclk);
      if (i == 64) check(ovf === '0, "overflow flagged before the FIFO was exceeded");
      ovf_val = 5'(i % 31);
      force mwr_cv = N_CH'(1); force mwr_crob = (5*N_CH)'(ovf_val); force mwr_ce = '0;
    end
    @(negedge mclk); force mwr_cv = '0;
    repeat (2) @(posedge mclk);
    check(ovf === N_CH'(1), "overflow not reported on channel 0 only");
    got_cmpl = 0; ovf_phase = 1; aclk_en = 1;
    repeat (100) @(posedge aclk);
    ovf_phase = 0;
    check(got_cmpl == 64, "expected exactly the 64 stored completions");
    for (int i = 0; i < 64; i++) check(ovf_seen[i] == 5'(i % 31), "stored completion damaged");
    check(ovf === N_CH'(1), "overflow not sticky");
    // 65 spurious on the MC view, the 64 delivered ones on the CIF view, 1 overflow
    check(sva_total() - sva_before == 130, "completion accounting assertions");

    // ---- slot ownership assertions ----
    do_reset(5, 7);
    check(ovf === '0, "overflow not cleared by reset");
    sva_before = sva_total();
    @(negedge mclk); force mwd_re = N_CH'(1);            // MC reads a slot it does not own
    @(negedge mclk); force mwd_re = '0;
    check(sva_total() - sva_before == 1, "unowned MC access not caught");
    sva_before = sva_total();
    force wr_sl = '0; force wr_rob = '0; force wr_da = '0;
    @(negedge aclk); force wr_v = N_CH'(1);              // two requests carry the same slot
    @(negedge aclk);
    @(negedge aclk); force wr_v = '0;
    check(sva_total() - sva_before == 1, "slot reuse not caught on the CIF view");
    @(negedge aclk); force wdb_we = N_CH'(1); force wdb_a = '0;   // CIF rewrites a sent slot
    @(negedge aclk); force wdb_we = '0;
    check(sva_total() - sva_before == 2, "write to a handed-over slot not caught");
    repeat (4) @(negedge mclk);
    force wrp_r = '1;
    repeat (4) @(negedge mclk);
    check(sva_total() - sva_before == 3, "slot reuse not caught on the MC view");

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #3000000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_cif_mc_bridge_tb
