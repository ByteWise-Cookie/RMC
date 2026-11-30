// rmc_cif_bridge_sys_tb.sv
// Real rmc_cif + rmc_cif_mc_bridge + a behavioural MC with a DRAM model. AXI write / read loopback
// with out-of-order completion, byte strobes, narrow reads, error responses, concurrent reads and
// writes, unrelated clocks and reset in the middle of traffic. The real MC is NOT in this test.
// Runs on Verilator only: Icarus cannot elaborate rmc_cif (variable index into packed arrays).
//
// Build, from the repo root:
// $ verilator --binary --timing -Wno-fatal -j 4 --top-module rmc_cif_bridge_sys_tb \
//     rtl/rtl_pkg_config/rmc_cfg_pkg.sv rtl/cif/cif_utils/rmc_cif_*.sv rtl/cif/read_path/*.sv \
//     rtl/cif/write_path/*.sv rtl/cif/rmc_cif.sv rtl/utils/rmc_async_fifo.sv rtl/utils/rmc_sram.sv \
//     rtl/utils/rmc_master_reset.sv rtl/rmc_cif_mc_bridge.sv \
//     tb/tests/module_level/cif_mc_bridge/rmc_cif_bridge_sys_tb.sv

`timescale 1ns/1ns

// One channel of the stand-in MC. A line whose row has its MSB set answers with an error.
module sys_mc_stub
  import rmc_cfg_pkg::*;
#(
  localparam int PKT_W = 5 + 6 + DADDR_W
)(
  input  logic                          mclk,
  input  logic                          mreset,
  input  logic [N_RANKS-1:0]            rd_pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0] rd_pkt,
  output logic [N_RANKS-1:0]            rd_tcam_ready,
  input  logic [N_RANKS-1:0]            wr_pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0] wr_pkt,
  output logic [N_RANKS-1:0]            wr_tcam_ready,
  output logic                          wdb_re,
  output logic [5:0]                    wdb_raddr,
  input  logic [511:0]                  wdb_rdata,
  input  logic [63:0]                   wdb_rstrb,
  output logic                          rdb_we,
  output logic [5:0]                    rdb_waddr,
  output logic [511:0]                  rdb_wdata,
  output logic                          rd_cmpl_valid,
  output logic [4:0]                    rd_cmpl_rob,
  output logic                          rd_cmpl_err,
  output logic                          wr_cmpl_valid,
  output logic [4:0]                    wr_cmpl_rob,
  output logic                          wr_cmpl_err
);

  localparam int ROW_MSB = COL_W + ROW_W - 1;

  logic [511:0] mem [logic [DADDR_W-1:0]];

  // pending lines, indexed by slot
  logic               rp [64], wp [64];
  logic [PKT_W-1:0]   rq [64], wq [64];
  int                 rt [64], wt [64], ro [64], wo [64];   // delay left, arrival order
  int                 wstate [64];                          // 0 waiting for WD read, 2 DFI transfer
  logic [511:0]       wdata_q [64];
  logic [63:0]        wstrb_q [64];
  int                 fetch;                                // slot whose WD read is in flight, or -1
  int                 order;
  int                 n_rd = 0, n_wr = 0, n_ooo = 0, n_err = 0;

  function automatic int pick(input logic want_wr, input int need_state);
    int start, found;
    start = int'($urandom % 64);
    found = -1;
    for (int i = 0; i < 64; i++) begin
      int s;
      s = (start + i) % 64;
      if (found < 0) begin
        if (!want_wr && rp[s] && rt[s] == 0) found = s;
        if (want_wr && wp[s] && wstate[s] == need_state && (need_state == 0 || wt[s] == 0)) found = s;
      end
    end
    return found;
  endfunction

  // intake: ready is chosen on the falling edge, the handshake is taken on the rising edge
  always @(negedge mclk) begin
    rd_tcam_ready = N_RANKS'($urandom) | N_RANKS'($urandom);
    wr_tcam_ready = N_RANKS'($urandom) | N_RANKS'($urandom);
  end

  for (genvar r = 0; r < N_RANKS; r++) begin : g_in
    always @(posedge mclk)
      if (mreset) begin
        if (rd_pkt_valid[r] && rd_tcam_ready[r]) begin
          int s;
          s = int'(rd_pkt[r][DADDR_W +: 6]);
          rp[s] = 1; rq[s] = rd_pkt[r]; rt[s] = 1 + int'($urandom % 40); ro[s] = order++;
        end
        if (wr_pkt_valid[r] && wr_tcam_ready[r]) begin
          int s;
          s = int'(wr_pkt[r][DADDR_W +: 6]);
          wp[s] = 1; wq[s] = wr_pkt[r]; wstate[s] = 0; wo[s] = order++;
        end
      end
  end

  always @(negedge mclk or negedge mreset) begin
    if (!mreset) begin
      wdb_re = 0; rdb_we = 0; rd_cmpl_valid = 0; wr_cmpl_valid = 0;
      fetch = -1; order = 0;
      for (int i = 0; i < 64; i++) begin rp[i] = 0; wp[i] = 0; end
      mem.delete();
    end else begin
      int s;
      logic [DADDR_W-1:0] a;
      rdb_we = 0; rd_cmpl_valid = 0; wr_cmpl_valid = 0;
      for (int i = 0; i < 64; i++) begin
        if (rp[i] && rt[i] > 0) rt[i]--;
        if (wp[i] && wstate[i] == 2 && wt[i] > 0) wt[i]--;
      end

      // WD read: data arrives one cycle after the request
      if (wdb_re) begin
        wdata_q[fetch] = wdb_rdata; wstrb_q[fetch] = wdb_rstrb;
        wstate[fetch] = 2; wt[fetch] = 1 + int'($urandom % 30);
      end
      wdb_re = 0;
      s = pick(1'b1, 0);
      if (s >= 0 && ($urandom % 4 != 0)) begin
        wdb_re = 1; wdb_raddr = 6'(s); fetch = s; wstate[s] = 1;
      end

      // write: the "DFI transfer" ends, DRAM is updated, then the completion
      s = pick(1'b1, 2);
      if (s >= 0) begin
        a = wq[s][DADDR_W-1:0];
        for (int i = 0; i < 64; i++) if (wp[i] && wo[i] < wo[s]) begin n_ooo++; break; end
        if (!a[ROW_MSB]) begin
          logic [511:0] line;
          line = mem.exists(a) ? mem[a] : '0;
          for (int b = 0; b < 64; b++) if (wstrb_q[s][b]) line[8*b +: 8] = wdata_q[s][8*b +: 8];
          mem[a] = line;
        end else n_err++;
        wr_cmpl_valid = 1; wr_cmpl_rob = wq[s][PKT_W-1 -: 5]; wr_cmpl_err = a[ROW_MSB];
        wp[s] = 0; n_wr++;
      end

      // read: fill the RD slot, complete in the same cycle
      s = pick(1'b0, 0);
      if (s >= 0) begin
        a = rq[s][DADDR_W-1:0];
        for (int i = 0; i < 64; i++) if (rp[i] && ro[i] < ro[s]) begin n_ooo++; break; end
        rdb_we = 1; rdb_waddr = 6'(s);
        rdb_wdata = mem.exists(a) ? mem[a] : '0;
        rd_cmpl_valid = 1; rd_cmpl_rob = rq[s][PKT_W-1 -: 5]; rd_cmpl_err = a[ROW_MSB];
        if (a[ROW_MSB]) n_err++;
        rp[s] = 0; n_rd++;
      end
    end
  end

endmodule : sys_mc_stub


module rmc_cif_bridge_sys_tb
  import rmc_cfg_pkg::*;
;
  localparam int PKT_W = 5 + 6 + DADDR_W;

  logic aclk = 0, mclk = 0, arst_n = 0, aresetn, mreset;
  int   ha = 5, hm = 7;
  always begin #(ha); aclk = ~aclk; end
  always begin #(hm); mclk = ~mclk; end

  rmc_master_reset u_rst (.arst_n(arst_n), .mclk(mclk), .aclk(aclk), .mreset(mreset),
                          .aresetn(aresetn));

  // AXI
  logic [7:0]   awid, arid, bid, rid, awlen, arlen;
  logic [47:0]  awaddr, araddr;
  logic [2:0]   awsize, arsize;
  logic [1:0]   awburst = 2'b01, arburst = 2'b01, bresp, rresp;
  logic         awvalid = 0, awready, wvalid = 0, wready, wlast, bvalid, bready = 0;
  logic         arvalid = 0, arready, rvalid, rready = 0, rlast;
  logic [511:0] wdata, rdata;
  logic [63:0]  wstrb;

  // CIF <-> bridge
  logic [N_CH-1:0]              rd_v, rd_r, wr_v, wr_r, rd_cv, rd_ce, wr_cv, wr_ce, wdb_we, rdb_re;
  logic [N_CH-1:0][4:0]         rd_rob, wr_rob, rd_crob, wr_crob;
  logic [N_CH-1:0][DADDR_W-1:0] rd_da, wr_da;
  logic [N_CH-1:0][5:0]         rd_sl, wr_sl, wdb_a, rdb_a;
  logic [N_CH-1:0][511:0]       wdb_d, rdb_q;
  logic [N_CH-1:0][63:0]        wdb_s;
  // bridge <-> MC
  logic [N_CH-1:0][N_RANKS-1:0]            rdp_v, rdp_r, wrp_v, wrp_r;
  logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0] rdp, wrp;
  logic [N_CH-1:0]              mwd_re, mrd_we, mrd_cv, mrd_ce, mwr_cv, mwr_ce, ovf;
  logic [N_CH-1:0][5:0]         mwd_a, mrd_a;
  logic [N_CH-1:0][511:0]       mwd_q, mrd_d;
  logic [N_CH-1:0][63:0]        mwd_s;
  logic [N_CH-1:0][4:0]         mrd_crob, mwr_crob;

  rmc_cif u_cif (
    .aclk(aclk), .aresetn(aresetn),
    .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst),
    .awvalid(awvalid), .awready(awready),
    .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .wready(wready),
    .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),
    .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst),
    .arvalid(arvalid), .arready(arready),
    .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready),
    .async_mc_rd_req_valid(rd_v), .async_mc_rd_req_ready(rd_r),
    .async_mc_rd_req_rob_index(rd_rob), .async_mc_rd_req_daddr(rd_da), .async_mc_rd_req_slot(rd_sl),
    .async_mc_wr_req_valid(wr_v), .async_mc_wr_req_ready(wr_r),
    .async_mc_wr_req_rob_index(wr_rob), .async_mc_wr_req_daddr(wr_da), .async_mc_wr_req_slot(wr_sl),
    .async_mc_rd_cmpl_valid(rd_cv), .async_mc_rd_cmpl_rob_index(rd_crob),
    .async_mc_rd_cmpl_err(rd_ce),
    .async_mc_wr_cmpl_valid(wr_cv), .async_mc_wr_cmpl_rob_index(wr_crob),
    .async_mc_wr_cmpl_err(wr_ce),
    .wdb_we(wdb_we), .wdb_addr(wdb_a), .wdb_din(wdb_d), .wdb_dstrb(wdb_s),
    .rdb_re(rdb_re), .rdb_addr(rdb_a), .rdb_dout(rdb_q)
  );

  rmc_cif_mc_bridge u_dut (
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

  int st_rd [N_CH], st_wr [N_CH], st_ooo [N_CH], st_err [N_CH];
  for (genvar c = 0; c < N_CH; c++) begin : g_mc
    sys_mc_stub u_mc (
      .mclk(mclk), .mreset(mreset),
      .rd_pkt_valid(rdp_v[c]), .rd_pkt(rdp[c]), .rd_tcam_ready(rdp_r[c]),
      .wr_pkt_valid(wrp_v[c]), .wr_pkt(wrp[c]), .wr_tcam_ready(wrp_r[c]),
      .wdb_re(mwd_re[c]), .wdb_raddr(mwd_a[c]), .wdb_rdata(mwd_q[c]), .wdb_rstrb(mwd_s[c]),
      .rdb_we(mrd_we[c]), .rdb_waddr(mrd_a[c]), .rdb_wdata(mrd_d[c]),
      .rd_cmpl_valid(mrd_cv[c]), .rd_cmpl_rob(mrd_crob[c]), .rd_cmpl_err(mrd_ce[c]),
      .wr_cmpl_valid(mwr_cv[c]), .wr_cmpl_rob(mwr_crob[c]), .wr_cmpl_err(mwr_ce[c])
    );
    always @* begin
      st_rd[c] = u_mc.n_rd; st_wr[c] = u_mc.n_wr; st_ooo[c] = u_mc.n_ooo; st_err[c] = u_mc.n_err;
    end
  end

  // ------------------------------------------------------------------ reference and AXI master
  localparam int MAXB = 12;                   // requests per batch

  logic [511:0] ref_mem [logic [47:0]];       // by line address
  int errors = 0, n_wreq = 0, n_rreq = 0, n_beats = 0, n_narrow = 0, n_slverr = 0;

  typedef struct {
    logic [47:0] addr;                        // first beat
    int          len;                         // beats - 1
    int          size;
    int          kind;                        // 0 good, 1 MC error, 2 address out of range
    logic [7:0]  id;
  } req_t;

  req_t wb [MAXB], rb [MAXB];
  int   n_wb, n_rb;

  task automatic fail(input string msg);
    errors++;
    if (errors < 20) $display("FAIL @%0t: %s", $time, msg);
  endtask

  // each request of a batch gets its own 4 KB page, so concurrent requests never overlap
  function automatic logic [47:0] page_of(input int grp, input int i, input int kind);
    logic [47:0] p;
    p = 48'(($urandom % 4) * MAXB * 2 + grp * MAXB + i) << 12;
    if (kind == 1) p[34] = 1'b1;              // row MSB: the stub reports an error
    if (kind == 2) p[40] = 1'b1;              // beyond the mapped range
    return p;
  endfunction

  function automatic req_t make_req(input int grp, input int i);
    req_t q;
    int first, beats;
    q.kind = ($urandom % 12 == 0) ? 1 : ($urandom % 20 == 0) ? 2 : 0;
    q.size = 6;
    first = ($urandom % 5 == 0) ? 0 : int'($urandom % 64);
    beats = ($urandom % 5 == 0) ? (64 - first) : 1 + int'($urandom % (($urandom % 3 == 0) ? 32 : 6));
    if (beats > 64 - first) beats = 64 - first;
    q.len = beats - 1;
    q.addr = page_of(grp, i, q.kind) + 48'(first * 64);
    q.id = 8'($urandom);
    return q;
  endfunction

  task automatic send_aw;
    for (int i = 0; i < n_wb; i++) begin
      repeat (int'($urandom % 3)) @(negedge aclk);
      @(negedge aclk);
      awvalid = 1; awid = wb[i].id; awaddr = wb[i].addr; awlen = 8'(wb[i].len); awsize = 3'd6;
      do @(posedge aclk); while (!awready);
      @(negedge aclk); awvalid = 0;
      n_wreq++;
    end
  endtask

  task automatic send_w;
    for (int i = 0; i < n_wb; i++)
      for (int b = 0; b <= wb[i].len; b++) begin
        logic [511:0] d;
        logic [63:0]  s;
        logic [47:0]  a;
        for (int k = 0; k < 16; k++) d[32*k +: 32] = $urandom;
        s = ($urandom % 4 == 0) ? {$urandom, $urandom} : '1;
        a = wb[i].addr + 48'(b * 64);
        if (wb[i].kind == 0) begin
          logic [511:0] line;
          line = ref_mem.exists(a) ? ref_mem[a] : '0;
          for (int k = 0; k < 64; k++) if (s[k]) line[8*k +: 8] = d[8*k +: 8];
          ref_mem[a] = line;
        end
        repeat (($urandom % 6 == 0) ? 3 : 0) @(negedge aclk);
        @(negedge aclk);
        wvalid = 1; wdata = d; wstrb = s; wlast = (b == wb[i].len);
        do @(posedge aclk); while (!wready);
        @(negedge aclk); wvalid = 0;
      end
  endtask

  task automatic take_b;
    int i;
    i = 0;
    while (i < n_wb) begin
      @(negedge aclk); bready = ($urandom % 3 != 0);
      @(posedge aclk);
      if (bvalid && bready) begin
        if (bid !== wb[i].id) fail("B id / order");
        if (bresp !== (wb[i].kind == 0 ? 2'b00 : 2'b10)) fail("B response");
        if (wb[i].kind != 0) n_slverr++;
        i++;
      end
    end
    @(negedge aclk); bready = 0;
  endtask

  task automatic send_ar;
    for (int i = 0; i < n_rb; i++) begin
      repeat (int'($urandom % 3)) @(negedge aclk);
      @(negedge aclk);
      arvalid = 1; arid = rb[i].id; araddr = rb[i].addr; arlen = 8'(rb[i].len);
      arsize = 3'(rb[i].size);
      do @(posedge aclk); while (!arready);
      @(negedge aclk); arvalid = 0;
      n_rreq++;
    end
  endtask

  task automatic take_r;
    int i, b;
    i = 0; b = 0;
    while (i < n_rb) begin
      @(negedge aclk); rready = ($urandom % 4 != 0);
      @(posedge aclk);
      if (rvalid && rready) begin
        logic [47:0]  a;
        logic [511:0] exp;
        int           lane, bytes;
        bytes = 1 << rb[i].size;
        a = rb[i].addr + 48'(b * bytes);
        lane = int'(a[5:0]);
        a[5:0] = '0;
        exp = ref_mem.exists(a) ? ref_mem[a] : '0;
        if (rid !== rb[i].id) fail("R id / order");
        if (rresp !== (rb[i].kind == 0 ? 2'b00 : 2'b10)) fail("R response");
        if (rlast !== (b == rb[i].len)) fail("RLAST");
        if (rb[i].kind == 0)
          for (int k = lane; k < lane + bytes; k++)
            if (rdata[8*k +: 8] !== exp[8*k +: 8]) begin fail("read data"); break; end
        n_beats++;
        if (b == rb[i].len) begin
          if (rb[i].kind != 0) n_slverr++;
          if (rb[i].size != 6) n_narrow++;
          i++; b = 0;
        end else b++;
      end
    end
    @(negedge aclk); rready = 0;
  endtask

  // read a written request again: whole lines, a sub-range, or a narrow burst
  function automatic req_t read_back(input req_t w);
    req_t q;
    q = w;
    q.id = 8'($urandom);
    if (w.kind == 0 && $urandom % 4 == 0) begin
      int bytes, room;
      q.size = int'($urandom % 6);
      bytes = 1 << q.size;
      q.addr = w.addr + 48'((int'($urandom) & 32'h3F) / bytes * bytes);
      room = (64'(w.len + 1) * 64 - (64'(q.addr) - 64'(w.addr))) / bytes;
      q.len = int'($urandom % (room > 256 ? 256 : room));
    end
    return q;
  endfunction

  // writes to one page group while the previous group is read back
  task automatic rounds(input int n);
    int grp;
    grp = 0; n_rb = 0;
    for (int k = 0; k < n; k++) begin
      n_wb = 1 + int'($urandom % MAXB);
      for (int i = 0; i < n_wb; i++) wb[i] = make_req(grp, i);
      fork
        send_aw;
        send_w;
        take_b;
        send_ar;
        take_r;
      join
      n_rb = n_wb;                            // all B received: now read these back
      for (int i = 0; i < n_wb; i++) rb[i] = read_back(wb[i]);
      grp = 1 - grp;
    end
    n_wb = 0;
    fork
      send_ar;
      take_r;
    join
    n_rb = 0;
  endtask

  task automatic do_reset(input int new_ha, input int new_hm);
    arst_n = 0;
    awvalid = 0; wvalid = 0; arvalid = 0; bready = 0; rready = 0;
    #50;
    ha = new_ha; hm = new_hm;
    ref_mem.delete();                         // the stubs clear their DRAM in reset too
    #150;
    @(negedge mclk); arst_n = 1;
    wait (aresetn === 1'b1);
    repeat (6) @(posedge aclk);
    if (bvalid || rvalid || rd_v !== '0 || wr_v !== '0 || rdp_v !== '0 || wrp_v !== '0)
      fail("not quiet after reset");
  endtask

  function automatic int sva_total();
    int t;
    t = 0;
    for (int c = 0; c < N_CH; c++) t += u_dut.sim_chk_rd[c] + u_dut.sim_chk_wr[c];
    return t;
  endfunction

  int n_reset_hit = 0;

  initial begin
    for (int cfg = 0; cfg < 4; cfg++) begin
      case (cfg)
        0:       do_reset(5, 7);
        1:       do_reset(3, 13);             // aclk much faster than mclk
        2:       do_reset(17, 4);             // aclk much slower
        default: do_reset(5, 5);
      endcase
      rounds(60);

      // reset with reads and writes in flight, then carry on
      n_wb = MAXB; n_rb = MAXB;
      for (int i = 0; i < MAXB; i++) begin wb[i] = make_req(0, i); rb[i] = make_req(1, i); end
      fork
        begin
          fork
            send_aw;
            send_w;
            take_b;
            send_ar;
            take_r;
          join
        end
        #(200 + int'($urandom % 800));
      join_any
      if (u_cif.u_rrob.occ != 0 || u_cif.u_wrob.occ != 0) n_reset_hit++;
      disable fork;
      do_reset(ha, hm);
      rounds(20);

      // nothing left behind: every request retired and every slot freed
      repeat (50) @(posedge aclk);
      if (u_cif.u_rrob.occ != 0 || u_cif.u_wrob.occ != 0) fail("ROB not empty");
    end

    if (sva_total() != 0) fail("bridge assertion failed");
    if (ovf !== '0) fail("completion FIFO overflow");
    for (int c = 0; c < N_CH; c++) begin
      if (st_rd[c] < 500 || st_wr[c] < 500) fail("a channel saw too little traffic");
      if (st_ooo[c] < 100) fail("completions were not out of order");
      if (st_err[c] == 0) fail("no MC error injected");
      $display("channel %0d: %0d line reads, %0d line writes, %0d out-of-order completions",
               c, st_rd[c], st_wr[c], st_ooo[c]);
    end
    if (n_slverr == 0 || n_narrow == 0) fail("error or narrow case not exercised");
    if (n_reset_hit < 3) fail("reset rarely caught requests in flight");
    $display("AXI: %0d writes, %0d reads, %0d R beats checked, %0d narrow bursts, %0d SLVERR",
             n_wreq, n_rreq, n_beats, n_narrow, n_slverr);
    $display("resets with requests in flight: %0d of 4", n_reset_hit);

    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #20000000;
    $display("TEST FAILED: timeout (rrob %0d, wrob %0d)", u_cif.u_rrob.occ, u_cif.u_wrob.occ);
    $finish;
  end

endmodule : rmc_cif_bridge_sys_tb
