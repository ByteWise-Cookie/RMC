// rmc_mc_rd_capture_tb.sv
// Unit test for rmc_mc_rd_capture + rmc_mrr_extract.
//
// DRAM model (JESD79-5 table 15, x8 devices on a 32-bit channel): each device returns its own
// register value; on every DQ, UI 0-7 carry the flag (0 on even DQs, 1 on odd) and UI 8-15 carry
// OP0-7, inverted on odd DQs. PHY model (DFI 5.2 4.10.4): 8 words, delivered in rolling word
// order, any contiguous number per cycle, after any delay.
//
// Run from the repo root (also with -Prmc_mc_rd_capture_tb.PHASES=1 or 2, .RDV_W=1):
//   iverilog -g2012 -s rmc_mc_rd_capture_tb -o /tmp/cap.vvp rtl/mc/rmc_mrr_extract.sv \
//     rtl/mc/rmc_mc_rd_capture.sv tb/tests/module_level/mrr/rmc_mc_rd_capture_tb.sv
//   vvp /tmp/cap.vvp

`timescale 1ns/1ps

module rmc_mc_rd_capture_tb #(
  parameter int PHASES = 4,
  parameter int RDV_W  = 4
);
  localparam int NR = 2, DQ_W = 32, T_W = 8, PH_W = (PHASES > 1) ? $clog2(PHASES) : 1;

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic                            ptr_clr = 0, start = 0, abort = 0, done;
  logic [0:0]                      start_rank = '0, mrr_rank;
  logic [PH_W-1:0]                 start_phase = '0;
  logic [T_W-1:0]                  t_rddata_en = '0, t_rddata_cs = '0, t_rddata_cs_len = '0;
  logic [4:0]                      cfg_lane = '0;
  logic                            cfg_ui_hi_first = 0;
  logic [PHASES-1:0]               dfi_rddata_en;
  logic [PHASES-1:0][NR-1:0]       dfi_rddata_cs;
  logic [PHASES-1:0][2*DQ_W-1:0]   dfi_rddata;
  logic [PHASES-1:0][RDV_W-1:0]    dfi_rddata_valid;
  logic                            mrr_data_valid, mrr_error, rd_unexpected;
  logic [7:0][2*DQ_W-1:0]          burst;       // captured words
  logic [7:0]                      mrr_data;

  rmc_mc_rd_capture #(.PHASES(PHASES), .N_RANKS(NR), .DQ_W(DQ_W), .RDV_W(RDV_W), .T_W(T_W)) dut (.*);

  // Icarus takes no variable index into the packed port arrays: drive shadows
  logic [2*DQ_W-1:0] d_u [PHASES];
  logic [RDV_W-1:0]  v_u [PHASES];
  for (genvar w = 0; w < PHASES; w++) begin : g_shadow
    always @* begin dfi_rddata[w] = d_u[w]; dfi_rddata_valid[w] = v_u[w]; end
  end

  int errors = 0, n_xfer = 0, n_split = 0, n_rot = 0, n_fmt = 0, n_stray = 0, n_abort = 0;
  int n_done = 0, n_valid = 0, n_err = 0;
  int phy_ptr = 0;                          // PHY's next data word

  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL t=%0t %s", $time, what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  always @(posedge mclk) if (mreset) begin
    if (done)           n_done++;
    if (mrr_data_valid) n_valid++;
    if (mrr_error)      n_err++;
  end

  // the burst as the DFI presents it: word w = UI 2w and 2w+1
  logic [2*DQ_W-1:0] tx_word [8];
  logic [7:0]        dev_val [4];

  task automatic make_burst(input logic hi_first, input int corrupt_lane, input int corrupt_ui);
    logic [DQ_W-1:0] ui [16];
    for (int d = 0; d < 4; d++) dev_val[d] = 8'($urandom);
    for (int dq = 0; dq < DQ_W; dq++) begin
      logic inv;
      inv = dq[0];
      for (int u = 0; u < 16; u++) ui[u][dq] = (u < 8) ? inv : (dev_val[dq/8][u-8] ^ inv);
    end
    if (corrupt_lane >= 0) ui[corrupt_ui][corrupt_lane] = ~ui[corrupt_ui][corrupt_lane];
    for (int w = 0; w < 8; w++)
      tx_word[w] = hi_first ? {ui[2*w], ui[2*w+1]} : {ui[2*w+1], ui[2*w]};
  endtask

  function automatic int slice_of(input int lane); return lane / (DQ_W / RDV_W); endfunction

  task automatic idle_bus();
    for (int w = 0; w < PHASES; w++) begin
      d_u[w] = {$urandom, $urandom};
      v_u[w] = RDV_W'($urandom);                       // other slices: must be ignored
      v_u[w][slice_of(cfg_lane)] = 0;
    end
  endtask

  // drive n words from the burst, starting at index first, in rolling order
  task automatic drive_words(input int first, input int n);
    idle_bus();
    for (int k = 0; k < n; k++) begin
      int w;
      w = (phy_ptr + k) % PHASES;
      d_u[w] = tx_word[(first + k) % 8];
      v_u[w][slice_of(cfg_lane)] = 1;
    end
    phy_ptr = (phy_ptr + n) % PHASES;
  endtask

  task automatic do_reset();
    mreset = 0; start = 0; abort = 0; ptr_clr = 0; idle_bus(); phy_ptr = 0;
    repeat (2) @(negedge mclk);
    expect_true(!done && !mrr_data_valid && dfi_rddata_en === '0 && dfi_rddata_cs === '1 && !rd_unexpected,
                "reset state");
    mreset = 1;
    @(negedge mclk);
  endtask

  // one full transaction; returns with the bus idle. kind: 0 good, 1 bad format, 2 abort
  task automatic transfer(input int kind, input int max_delay);
    int phase, ten, tcs, tlen, delay, got, cyc, en_cnt, cs_cnt, d0, v0, e0, bad_lane, last_cyc;
    logic [0:0] rank;
    logic       seen_done, stop;
    d0 = n_done; v0 = n_valid; e0 = n_err;
    phase = $urandom % PHASES; ten = $urandom % 25; tcs = $urandom % 25; tlen = $urandom % 20;
    delay = $urandom % (max_delay + 1);
    rank  = 1'($urandom);
    cfg_lane = 5'($urandom); cfg_ui_hi_first = 1'($urandom);
    bad_lane = (kind == 1) ? int'(cfg_lane) : -1;
    make_burst(cfg_ui_hi_first, bad_lane, 1 + $urandom % 7);
    t_rddata_en = T_W'(ten); t_rddata_cs = T_W'(tcs); t_rddata_cs_len = T_W'(tlen);
    if (phy_ptr != 0) n_rot++;

    got = 0; en_cnt = 0; cs_cnt = 0; seen_done = 0; stop = 0; last_cyc = -1;
    for (cyc = 0; cyc < 200 && !stop; cyc++) begin
      int n;
      start = (cyc == 0); start_rank = start ? rank : 1'($urandom);
      start_phase = start ? PH_W'(phase) : PH_W'($urandom);
      abort = (kind == 2) && (cyc >= delay + 2);          // a level, as the driver drives it
      n = 0;
      if (cyc >= delay && got < 8) begin                    // data keeps coming after an abort
        n = ($urandom % 3 == 0) ? 0 : 1 + $urandom % PHASES;
        if (n > 8 - got) n = 8 - got;
        if (kind == 2 && cyc < delay + 2 && got + n > 7) n = 7 - got;   // not complete before it
        if (n > 0 && n < PHASES) n_split++;
      end
      drive_words(got, n);
      got += n;
      if (got == 8 && last_cyc < 0) last_cyc = cyc;
      #1;
      for (int p = 0; p < PHASES; p++) begin
        int dc;
        logic want_en, want_cs;
        dc = cyc * PHASES + p;
        want_en = (dc >= phase + ten) && (dc < phase + ten + 8) && !(kind == 2 && cyc >= delay + 2);
        want_cs = (dc >= phase + tcs) && (dc < phase + tcs + tlen) && !(kind == 2 && cyc >= delay + 2);
        if (dfi_rddata_en[p] !== want_en) fail($sformatf("rddata_en at data clock %0d (t=%0d)", dc, ten));
        if (dfi_rddata_cs[p] !== (want_cs ? ~(NR'(1) << rank) : {NR{1'b1}}))
          fail($sformatf("rddata_cs at data clock %0d", dc));
      end
      if (done) begin
        if (seen_done) fail("done twice");
        seen_done = 1;
        if (cyc != last_cyc + 1) fail("done not right after the last word");
        if (mrr_rank !== rank) fail("rank");
        for (int w = 0; w < 8; w++) if (burst[w] !== tx_word[w]) fail($sformatf("captured word %0d", w));
        if (kind == 0 && !(mrr_data_valid && !mrr_error && mrr_data === dev_val[cfg_lane/8]))
          fail($sformatf("data %h expected %h (lane %0d hi_first %0d)", mrr_data, dev_val[cfg_lane/8],
                         cfg_lane, cfg_ui_hi_first));
        if (kind == 1 && !(mrr_error && !mrr_data_valid)) fail("format error not reported");
      end
      @(negedge mclk);
      // stop once the result and both windows are over
      if (cyc * PHASES > phase + ten + 8 && cyc * PHASES > phase + tcs + tlen &&
          (seen_done || (kind == 2 && cyc > delay + 8))) stop = 1;
    end
    start = 0; abort = 0; idle_bus();
    expect_true(seen_done == (kind != 2), "completion");
    @(negedge mclk);
    expect_true(n_done - d0 == (kind != 2) && n_valid - v0 == (kind == 0) && n_err - e0 == (kind == 1),
                "pulse counts");
    n_xfer++;
    if (kind == 1) n_fmt++;
    if (kind == 2) begin
      n_abort++;
      expect_true(rd_unexpected, "late data after abort not flagged");
      do_reset();
    end
  endtask

  initial begin
    do_reset();
    for (int i = 0; i < 600; i++) transfer(0, 40);
    expect_true(!rd_unexpected, "clean traffic flagged as unexpected");
    for (int i = 0; i < 40; i++) transfer(1, 10);
    for (int i = 0; i < 40; i++) transfer(2, 10);
    for (int i = 0; i < 100; i++) transfer(0, 5);
    expect_true(!rd_unexpected, "flag after format errors and aborts");

    // data nobody asked for: flagged, nothing delivered, and the pointer still follows it
    for (int i = 0; i < 20; i++) begin
      int v0;
      do_reset();
      v0 = n_valid;
      make_burst(0, -1, 0);
      drive_words(0, 1 + $urandom % PHASES); @(negedge mclk);
      idle_bus(); repeat (2) @(negedge mclk);
      expect_true(rd_unexpected && n_valid == v0, "stray data");
      transfer(0, 5);
      expect_true(rd_unexpected, "flag sticky");
      n_stray++;
    end

    // bursts starting on each rotated position: a stray part-transfer shifts the pointer, which a
    // full burst then leaves where it is
    for (int shift = 1; shift < PHASES; shift++) begin
      do_reset();
      make_burst(0, -1, 0);
      drive_words(0, shift); @(negedge mclk); idle_bus();
      repeat (2) @(negedge mclk);
      begin
        int v0;
        v0 = n_valid;
        for (int i = 0; i < 40; i++) transfer(0, 5);
        expect_true(n_valid == v0 + 40, "rotated bursts");
      end
    end

    // out of rolling order is flagged
    if (PHASES > 1) begin
      do_reset();
      idle_bus();
      v_u[1 % PHASES][slice_of(cfg_lane)] = 1;                // word 1 first: pointer expects 0
      @(negedge mclk); idle_bus(); @(negedge mclk);
      expect_true(rd_unexpected, "out-of-order word");
    end

    // more words than a burst (for example CRC, BL18) are flagged
    do_reset();
    t_rddata_en = 0; t_rddata_cs_len = 0; make_burst(0, -1, 0); cfg_ui_hi_first = 0;
    start = 1; start_phase = '0;
    begin
      int sent;
      sent = 0;
      while (sent < 9) begin
        int n;
        n = (9 - sent < PHASES) ? 9 - sent : PHASES;
        drive_words(sent, n); sent += n;
        @(negedge mclk); start = 0;
      end
    end
    idle_bus(); repeat (3) @(negedge mclk);
    expect_true(rd_unexpected, "ninth word");

    // ptr_clr returns the pointer to word 0
    for (int i = 0; i < 30; i++) begin
      do_reset();
      transfer(0, 3);
      make_burst(0, -1, 0);
      drive_words(0, 1); @(negedge mclk); idle_bus();
      ptr_clr = 1; @(negedge mclk); ptr_clr = 0; phy_ptr = 0;
      begin
        int v0;
        v0 = n_valid;
        transfer(0, 3);
        expect_true(n_valid == v0 + 1, "after ptr_clr");
      end
    end

    $display("PHASES=%0d RDV_W=%0d transfers=%0d split=%0d rotated=%0d fmt=%0d abort=%0d stray=%0d",
             PHASES, RDV_W, n_xfer, n_split, n_rot, n_fmt, n_abort, n_stray);
    if (n_xfer < 800 || n_fmt < 40 || n_abort < 40 || (PHASES > 1 && (n_split < 200 || n_rot < 40 * (PHASES - 1))))
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #3_000_000;
    $display("TEST FAILED: timeout xfer=%0d stray=%0d fmt=%0d abort=%0d done=%0d t=%0t", n_xfer, n_stray, n_fmt, n_abort, n_done, $time);
    $finish;
  end

endmodule : rmc_mc_rd_capture_tb
