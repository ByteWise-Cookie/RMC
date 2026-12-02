// rmc_cif_r_resp_tb.sv
// Directed TB for the read-response assembler. It drains one retired request at a time out of the
// per-channel RD-SRAM into the AXI R channel, in ascending address order, for any legal ar_size.
// The TB plays the ROB (drives the retired descriptor: id, resp, per-channel head_ptr, base_ch,
// addr_lo, len, size) and a behavioural ASYNCHRONOUS RD-SRAM (combinational read of a per-channel
// memory the TB pre-fills). A closed-form predictor (mirroring fv/cif/rmc_cif_r_resp) says, per
// beat, which channel + slot its line sits in, so rdata is checked against the stored word. Under
// the default map a line routes by its in-page index LSB; AXI_DW == 64 B packet here (one beat per
// line at full size), so a narrow burst reuses the same slot across beats until the offset wraps.
// Covers: full-width stream, narrow burst (slot reuse + line crossing), rlast on the final beat,
// SLVERR passthrough, and R back-pressure holding a beat stable.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_r_resp_tb;
  localparam int AXI_IDW = 8, N_RDB = 64;
  localparam int SRAM_W = PKT_BYTES * 8;              // 64 B packet = SRAM/word width
  localparam int SLOT_W = $clog2(N_RDB);
  localparam int NCH_LOG_W = $clog2(CH_W+1);

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic [DEC_W-1:0][MAP_SEL_W-1:0] addr_map;
  logic [NCH_LOG_W-1:0]            cfg_n_ch_log2;
  logic                            resp_valid, resp_ready;
  logic [AXI_IDW-1:0]              resp_id;
  logic [1:0]                      resp_resp;
  logic [N_CH-1:0][SLOT_W-1:0]     resp_head_ptr;
  logic [CH_W-1:0]                 resp_base_ch;
  logic [PAGE_LSB-1:0]             resp_addr_lo;
  logic [7:0]                      resp_len;
  logic [2:0]                      resp_size;
  logic [N_CH-1:0]                 rdb_re;
  logic [N_CH-1:0][SLOT_W-1:0]     rdb_addr;
  logic [N_CH-1:0][SRAM_W-1:0]     rdb_dout;
  logic [AXI_IDW-1:0]              rid;
  logic [AXI_DW-1:0]               rdata;
  logic [1:0]                      rresp;
  logic                            rlast, rvalid, rready;

  rmc_cif_r_resp #(.AXI_IDW(AXI_IDW), .N_RDB(N_RDB)) dut (
    // inputs
    .aclk(clk), .aresetn(rst_n),
    .csr_rrsp_addr_map(addr_map), .csr_rrsp_n_ch_log2(cfg_n_ch_log2),
    .rrob_rrsp_valid(resp_valid), .rrob_rrsp_id(resp_id), .rrob_rrsp_resp(resp_resp),
    .rrob_rrsp_head_ptr(resp_head_ptr), .rrob_rrsp_base_ch(resp_base_ch), .rrob_rrsp_addr_lo(resp_addr_lo),
    .rrob_rrsp_len(resp_len), .rrob_rrsp_size(resp_size),
    .sram_rrsp_dout(rdb_dout), .rready(rready),
    // outputs
    .rrsp_rrob_ready(resp_ready),
    .rrsp_sram_re(rdb_re), .rrsp_sram_addr(rdb_addr),
    .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid)
  );

  // behavioural async RD-SRAM: per channel, combinational read of a TB-filled memory
  logic [SRAM_W-1:0] mem [0:N_CH-1][0:N_RDB-1];
  genvar gc;
  generate for (gc = 0; gc < N_CH; gc++) assign rdb_dout[gc] = mem[gc][rdb_addr[gc]]; endgenerate

  function automatic logic [SRAM_W-1:0] exp_word(input int c, input int s);
    return SRAM_W'((s << 8) | c);                     // unique, recognisable per (channel, slot)
  endfunction

  // closed-form predictor: per beat, channel + RD-SRAM slot of its line
  int exp_ch  [0:255];
  int exp_slot[0:255];
  task automatic predict(input logic [PAGE_LSB-1:0] alo, input int len, input int size,
                         input int h0, input int h1);
    int aligned, l0, b, a, ln, c, j, cnt, head;
    aligned = alo & ~((1 << size) - 1);
    l0 = (alo >> PKT_OFF_W) & 6'h3F;
    for (b = 0; b <= len; b++) begin
      a  = aligned + (b << size);
      ln = (a >> PKT_OFF_W) & 6'h3F;
      c  = ln & 1;                                     // default map: channel = line-index LSB
      cnt = 0;
      for (j = l0; j < ln; j++) if ((j & 1) == c) cnt = cnt + 1;
      head = (c == 0) ? h0 : h1;
      exp_ch[b] = c; exp_slot[b] = head + cnt;
    end
  endtask

  // drive a retired request and check its whole R stream (rready held high)
  task automatic run_req(input logic [AXI_IDW-1:0] id, input logic err,
                         input logic [PAGE_LSB-1:0] alo, input int len, input int size,
                         input logic [CH_W-1:0] bch, input int h0, input int h1);
    int r, guard;
    resp_id = id; resp_resp = err ? 2'b10 : 2'b00; resp_addr_lo = alo; resp_len = len[7:0];
    resp_size = size[2:0]; resp_base_ch = bch; resp_head_ptr[0] = h0; resp_head_ptr[1] = h1;
    resp_valid = 1; rready = 1;
    predict(alo, len, size, h0, h1);
    r = 0;
    for (guard = 0; guard < 8000 && r <= len; guard++) begin
      if (rvalid && rready) begin
        `CHK(rid === id,                         "every beat carries the request id");
        `CHK(rresp === (err ? 2'b10 : 2'b00),    "every beat carries the request's resp");
        `CHK(rlast === (r == len),               "rlast only on the final beat");
        if (err) `CHK(rdata === '0,              "an error burst drives zero data");
        else     `CHK(rdata === exp_word(exp_ch[r], exp_slot[r]),
                     "beat data = the stored word of its line's channel+slot");
        if (r == len) resp_valid = 0;            // drop before the DUT can re-latch
        r = r + 1;
      end
      step(1);
    end
    `CHK(r === len + 1, "streamed exactly ar_len+1 beats");
    step(2);
    `CHK(rvalid === 1'b0, "no further beats after the burst completes");
  endtask

  int i, s;
  initial begin
    addr_map = default_addr_map();
    cfg_n_ch_log2 = NCH_LOG_W'(CH_W);
    resp_valid=0; resp_id=0; resp_resp=0; resp_head_ptr='0; resp_base_ch=0; resp_addr_lo=0;
    resp_len=0; resp_size=0; rready=0;
    for (i = 0; i < N_CH; i++) for (s = 0; s < N_RDB; s++) mem[i][s] = exp_word(i, s);
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("idle before any retired request")
      `CHK(rvalid === 1'b0,   "no R beat while idle");
      `CHK(resp_ready === 1'b0, "resp_ready low when no final beat is handshaking");
      `CHK(rdb_re === '0,     "no SRAM read driven while idle");

    `TEST("single full-width beat: one line, rlast immediately")
      run_req(8'hA1, 1'b0, 12'h000, 0, 6, 1'b0, 3, 5);

    `TEST("full-width burst across both channels, distinct slot per line")
      // 4 lines 0..3 -> ch0:{0,2} slots {h0,h0+1}, ch1:{1,3} slots {h1,h1+1}
      run_req(8'hB2, 1'b0, 12'h000, 3, 6, 1'b0, 3, 5);

    `TEST("full-width burst starting mid-page (unaligned start line)")
      // addr_lo line index 2 -> first line routes to ch0
      run_req(8'hC3, 1'b0, 12'h080, 2, 6, 1'b0, 7, 9);

    `TEST("narrow burst: the slot is reused across beats, line crosses on offset wrap")
      // size=2 (4 B/beat): 16 beats per 64 B line. 32 beats -> line0 (ch0) then line1 (ch1).
      run_req(8'hD4, 1'b0, 12'h000, 31, 2, 1'b0, 2, 6);

    `TEST("narrow burst, unaligned start within a line")
      // start offset 8, size=2: still line 0 until the offset wraps past 64 B
      run_req(8'hE5, 1'b0, 12'h008, 19, 2, 1'b0, 4, 8);

    `TEST("SLVERR passthrough: all beats OKAY->SLVERR, zero data, correct rlast")
      run_req(8'hF6, 1'b1, 12'h000, 3, 6, 1'b0, 0, 0);

    `TEST("R back-pressure holds a beat stable until rready")
      resp_id = 8'h5A; resp_resp = 2'b00; resp_addr_lo = 12'h000; resp_len = 8'd3; resp_size = 3'd6;
      resp_base_ch = 1'b0; resp_head_ptr[0] = 3; resp_head_ptr[1] = 5; resp_valid = 1;
      predict(12'h000, 3, 6, 3, 5);
      rready = 0;
      begin int g; for (g = 0; g < 100 && !rvalid; g++) step(1); end  // wait for the first beat
      `CHK(rvalid === 1'b1, "the first beat appears even with rready low");
      `CHK(rdata === exp_word(exp_ch[0], exp_slot[0]), "first beat holds its data");
      begin logic [AXI_DW-1:0] held; logic [AXI_IDW-1:0] hid;
        held = rdata; hid = rid;
        step(3);
        `CHK(rvalid === 1'b1,        "rvalid stays asserted through the stall");
        `CHK(rdata === held,         "rdata is held stable across the stall");
        `CHK(rid === hid,            "rid is held stable across the stall");
        `CHK(resp_ready === 1'b0,    "no ROB pop while back-pressured");
      end
      // release and drain the rest
      rready = 1;
      begin int r, guard; r = 0;
        for (guard = 0; guard < 2000 && r <= 3; guard++) begin
          if (rvalid && rready) begin
            `CHK(rdata === exp_word(exp_ch[r], exp_slot[r]), "each released beat is the right word");
            `CHK(rlast === (r == 3), "rlast on the last released beat");
            if (r == 3) resp_valid = 0;
            r = r + 1;
          end
          step(1);
        end
        `CHK(r === 4, "all four beats drained after release");
      end

    `TEST("back-to-back: a new request streams right after the previous pops")
      run_req(8'h77, 1'b0, 12'h040, 1, 6, 1'b1, 10, 12);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_r_resp_tb
