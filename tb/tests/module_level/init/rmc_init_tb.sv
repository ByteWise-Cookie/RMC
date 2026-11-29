// rmc_init_tb.sv
// Self-checking test for rmc_init (with rmc_init_cmd). The checker reads only the DFI pins: it
// rebuilds the DRAM-clock stream from the phases, decodes NOP / MPC / MRW from CS_n and CA
// (JESD79-5 Table 241), compares them with its own expected list and measures every spacing.
// init_state is used only to time state durations and to aim the reset / PHY-loss injections.
//
// The timing sets here are test values. test_long() uses a 400 MHz mclk, DDR5-3200, 1:4 set.
//
// Run from the repo root (also with -Prmc_init_tb.PHASES=1 or 2):
//   iverilog -g2012 -s rmc_init_tb -o /tmp/init.vvp rtl/rtl_pkg_config/rmc_cfg_pkg.sv \
//     rtl/mc/rmc_init_cmd.sv rtl/mc/rmc_init.sv tb/tests/module_level/init/rmc_init_tb.sv
//   vvp /tmp/init.vvp

`timescale 1ns/1ps

module rmc_init_tb #(
  parameter int PHASES = 4
);
  localparam int N_CH = rmc_cfg_pkg::N_CH, NR = rmc_cfg_pkg::N_RANKS;
  localparam int TW = 24, MR_N = 16, MRC_W = $clog2(MR_N + 1);
  localparam int ST_IDLE = 0, ST_PHY = 1, ST_REL = 2, ST_CSL = 3, ST_RST = 4, ST_CSH = 5,
                 ST_NOP = 6, ST_XPR = 7, ST_ISS = 8, ST_WAIT = 9, ST_DONE = 10, ST_ERR = 11;
  localparam logic [13:0] DES = '1;

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic                    init_kick = 0;
  logic [TW-1:0]           t_phy_timeout, t_init1, t_init3, t_init4, t_xpr, t_mrd, t_dllk, t_zqcal, t_zqlat;
  logic [3:0]              dllk_code;
  logic [MRC_W-1:0]        mr_count;
  logic [MR_N-1:0][7:0]    mr_addr, mr_data;
  logic                    init_busy, init_done, init_error, err_cfg, err_phy_timeout, err_phy_lost;
  logic [3:0]              init_state;
  logic [N_CH-1:0]         dfi_init_start, dfi_init_complete = '0, dfi_2n_mode, dfi_dram_clk_disable;
  logic [N_CH-1:0][NR-1:0]              dfi_reset_n;
  logic [N_CH-1:0][PHASES-1:0][NR-1:0]  dfi_cs;
  logic [N_CH-1:0][PHASES-1:0][13:0]    dfi_address;
  logic [1:0]              dfi_cmd_freq_ratio, dfi_data_freq_ratio;

  rmc_init #( .PHASES(PHASES), .N_CH(N_CH), .N_RANKS(NR), .TMR_W(TW), .MR_N(MR_N) ) dut (.*);

  // channel 0 per phase, as unpacked arrays for the checker
  wire [NR-1:0] cs_p [PHASES];
  wire [13:0]   ca_p [PHASES];
  for (genvar p = 0; p < PHASES; p++) begin : g_p
    assign cs_p[p] = dfi_cs[0][p];
    assign ca_p[p] = dfi_address[0][p];
  end

  // ------------------------------------------------------------------ PHY model
  // complete rises dly[c] cycles after init_start is first seen, and stays up
  int   dly [N_CH];          // < 0: never
  int   seen[N_CH];
  logic [N_CH-1:0] drop = '0;
  for (genvar c = 0; c < N_CH; c++) begin : g_phy
    always @(posedge mclk or negedge mreset) begin
      if (!mreset) begin seen[c] <= -1; dfi_init_complete[c] <= 0; end
      else begin
        if (seen[c] >= 0)           seen[c] <= seen[c] + 1;
        else if (dfi_init_start[c]) seen[c] <= 0;
        dfi_init_complete[c] <= !drop[c] && dly[c] >= 0 && (dfi_init_start[c] || seen[c] >= 0) &&
                                (seen[c] + 1 >= dly[c]);
      end
    end
  end

  // ------------------------------------------------------------------ scoreboard
  int errors = 0, n_runs = 0, n_cmds = 0, n_nops = 0, n_resets = 0, n_lost = 0, n_to = 0, n_cfg = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 15) $display("FAIL t=%0t state=%0d %s", $time, init_state, what);
  endtask
  task automatic expect_true(input logic ok, input string what);
    if (ok !== 1'b1) fail(what);
  endtask

  // expected configuration commands
  localparam int EXP_N = (4 + MR_N) * NR;
  logic       x_mrw [EXP_N];
  int         x_rank[EXP_N], x_wait[EXP_N];
  logic [7:0] x_mra [EXP_N], x_op [EXP_N];
  int   exp_n, got_n;

  function automatic int imax(input int a, input int b); return (a > b) ? a : b; endfunction

  task automatic build_expected();
    exp_n = 0;
    for (int s = 0; s < 4 + int'(mr_count); s++)
      for (int r = 0; r < NR; r++) begin
        x_mrw[exp_n] = (s >= 4); x_rank[exp_n] = r; x_mra[exp_n] = '0; x_wait[exp_n] = int'(t_mrd);
        case (s)
          0: x_op[exp_n] = 8'h80 | 8'(dllk_code);
          1: begin x_op[exp_n] = 8'h02; x_wait[exp_n] = imax(int'(t_dllk),  int'(t_mrd)); end
          2: begin x_op[exp_n] = 8'h05; x_wait[exp_n] = imax(int'(t_zqcal), int'(t_mrd)); end
          3: begin x_op[exp_n] = 8'h04; x_wait[exp_n] = imax(int'(t_zqlat), int'(t_mrd)); end
          default: begin x_mra[exp_n] = mr_addr[s-4]; x_op[exp_n] = mr_data[s-4]; end
        endcase
        exp_n++;
      end
  endtask

  // pin-level history of one sequence
  longint cyc, ck;
  longint cyc_cs_low, cyc_rst_up, cyc_cs_up, cyc_first_nop, cyc_done;
  longint ck_last_cmd_end, ck_nop_last, ck_nop_prev;
  int     nop_count, span_n;
  logic [NR-1:0] span_cs [16];
  logic [13:0]   span_ca [16];
  longint        span_start;
  logic          handshaken, prev_reset_n, done_seen, both_high_seen;
  int            st_len, st_prev;

  task automatic mon_reset();
    cyc = 0; ck = 0; got_n = 0; nop_count = 0; span_n = 0;
    cyc_cs_low = -1; cyc_rst_up = -1; cyc_cs_up = -1; cyc_first_nop = -1; cyc_done = -1;
    ck_last_cmd_end = -1; ck_nop_last = -1; ck_nop_prev = -1;
    handshaken = 0; prev_reset_n = 0; done_seen = 0; both_high_seen = 0; st_len = 0; st_prev = ST_IDLE;
  endtask

  task automatic decode_span();
    logic mrw; logic [7:0] mra, op; logic [NR-1:0] sel; longint gap; int need;
    if (got_n >= exp_n) begin fail("command beyond the expected list"); return; end
    mrw = x_mrw[got_n]; mra = x_mra[got_n]; op = x_op[got_n];
    sel = ~(NR'(1) << x_rank[got_n]);
    if (!mrw) begin
      if (span_n != 12) fail($sformatf("MPC length %0d CK", span_n));
      for (int i = 0; i < 12 && i < span_n; i++) begin
        if (span_ca[i] !== {1'b1, op, 5'b01111}) fail($sformatf("MPC CA at CK %0d: %h, op %h", i, span_ca[i], op));
        if (span_cs[i] !== ((i >= 4 && i < 8) ? sel : {NR{1'b1}})) fail($sformatf("MPC CS_n at CK %0d", i));
      end
    end else begin
      if (span_n != 4) fail($sformatf("MRW length %0d CK", span_n));
      else begin
        if (span_ca[0] !== {1'b1, mra, 5'b00101} || span_ca[1] !== span_ca[0]) fail("MRW word 1");
        if (span_ca[2] !== {3'b111, 1'b0, 2'b11, op} || span_ca[3] !== span_ca[2]) fail("MRW word 2");
        if (span_cs[0] !== sel) fail("MRW CS_n first CK");
        for (int i = 1; i < 4; i++) if (span_cs[i] !== {NR{1'b1}}) fail("MRW CS_n low after first CK");
      end
    end
    // spacing from the previous command (or from the NOP burst) in deselect clocks
    if (got_n == 0) begin
      gap = span_start - ck_nop_last - 1; need = int'(t_xpr) * PHASES;
      if (nop_count != 3) fail($sformatf("%0d NOPs before the first command", nop_count));
    end else begin
      gap = span_start - ck_last_cmd_end - 1; need = x_wait[got_n-1] * PHASES;
    end
    if (gap < need) fail($sformatf("command %0d after %0d CK, needs %0d", got_n, gap, need));
    if (gap > need + 2*PHASES) fail($sformatf("command %0d late: %0d CK, needs %0d", got_n, gap, need));
    ck_last_cmd_end = span_start + span_n - 1;
    got_n++; n_cmds++;
  endtask

  // mreset is tested at the sampling instant, so a reset applied on this edge is not judged
  always @(negedge mclk) begin : mon
    logic all_cs_low, any_cs_low;
    #1;
    if (mreset !== 1'b1) disable mon;
    cyc++;
    // channels identical; fixed pins
    for (int c = 0; c < N_CH; c++)
      if (dfi_cs[c] !== dfi_cs[0] || dfi_address[c] !== dfi_address[0] || dfi_reset_n[c] !== dfi_reset_n[0])
        fail("channels differ");
    if (dfi_init_start != '0 && dfi_init_start != '1) fail("init_start differs between channels");
    if (dfi_2n_mode != {N_CH{dfi_2n_mode[0]}}) fail("2n_mode differs between channels");
    if (dfi_dram_clk_disable !== '0) fail("DRAM clock disabled");
    if (dfi_cmd_freq_ratio !== (PHASES == 4 ? 2'b10 : PHASES == 2 ? 2'b01 : 2'b00) ||
        dfi_data_freq_ratio !== dfi_cmd_freq_ratio) fail("frequency ratio");
    if (dfi_reset_n[0] !== {NR{dfi_reset_n[0][0]}}) fail("ranks' reset_n differ");

    if (dfi_init_start[0] && &dfi_init_complete) both_high_seen = 1;

    all_cs_low = 1; any_cs_low = 0;
    for (int p = 0; p < PHASES; p++) begin
      if (cs_p[p] !== '0) all_cs_low = 0;
      if (cs_p[p] !== '1) any_cs_low = 1;
    end

    // nothing at all until the PHY handshake has finished
    if (!handshaken && (any_cs_low || dfi_reset_n[0] !== '0)) begin
      if (!both_high_seen)  fail("DRAM touched before start and complete were high together");
      if (dfi_init_start[0]) fail("DRAM touched while init_start still high");
      handshaken = 1;
    end
    if (!handshaken) begin
      for (int p = 0; p < PHASES; p++) if (ca_p[p] !== DES) fail("CA not deselect before handshake");
      if (!both_high_seen && dfi_2n_mode !== '0) fail("2n_mode before init_complete");
    end

    // reset release and the two CS_n-low windows
    if (all_cs_low && cyc_cs_low < 0) cyc_cs_low = cyc;
    if (dfi_reset_n[0][0] && !prev_reset_n) begin
      cyc_rst_up = cyc;
      if (!all_cs_low || cyc_cs_low < 0) fail("RESET_n released without CS_n low");
      else if (cyc - cyc_cs_low != t_init1) fail($sformatf("CS_n low %0d cycles before reset release", cyc - cyc_cs_low));
    end
    if (cyc_rst_up >= 0 && cyc_cs_up < 0 && !all_cs_low) begin
      cyc_cs_up = cyc;
      if (cyc - cyc_rst_up != t_init3 && init_state != ST_ERR)
        fail($sformatf("CS_n low %0d cycles after reset release", cyc - cyc_rst_up));
    end
    if (!dfi_reset_n[0][0] && prev_reset_n && init_state != ST_ERR) fail("RESET_n re-asserted");
    prev_reset_n = dfi_reset_n[0][0];

    // DRAM-clock stream
    for (int p = 0; p < PHASES; p++) begin
      if (cyc_cs_up >= 0) begin
        if (ca_p[p] !== DES) begin
          if (span_n == 0) span_start = ck;
          if (span_n < 16) begin span_cs[span_n] = cs_p[p]; span_ca[span_n] = ca_p[p]; end
          span_n++;
        end else begin
          // a command cut short by an abort (ERROR: DRAM already back in reset) is not judged
          if (span_n != 0) begin if (init_state != ST_ERR) decode_span(); span_n = 0; end
          if (cs_p[p] !== '1) begin                         // NOP: CS_n low with CA all ones
            if (cs_p[p] !== '0) fail("NOP not on all ranks");
            if (got_n != 0) fail("NOP after the first command");
            if (nop_count != 0 && ck - ck_nop_last != 2) fail("NOPs not 2N spaced");
            if (nop_count == 0) begin
              cyc_first_nop = cyc;
              if (cyc - cyc_cs_up != t_init4) fail($sformatf("CS_n high %0d cycles before NOP", cyc - cyc_cs_up));
            end
            ck_nop_last = ck; nop_count++; n_nops++;
          end
        end
      end
      ck++;
    end

    // release
    if (init_done && !done_seen) begin
      done_seen = 1; cyc_done = cyc;
      if (got_n != exp_n) fail($sformatf("init_done after %0d of %0d commands", got_n, exp_n));
      else if (ck - PHASES - ck_last_cmd_end - 1 < x_wait[exp_n-1] * PHASES)
        fail("init_done before the last wait");
      if (init_error) fail("done and error together");
    end
    if (done_seen && !init_done) fail("init_done dropped");
    if (done_seen && any_cs_low) fail("CS_n activity after init_done");
    if (init_done && init_busy) fail("busy while done");

    // timed states last exactly their programmed value
    if (int'(init_state) == st_prev) st_len++;
    else begin
      if (init_state != ST_ERR) begin
        case (st_prev)
          ST_CSL:  if (st_len != t_init1) fail($sformatf("CS_LOW lasted %0d", st_len));
          ST_RST:  if (st_len != t_init3) fail($sformatf("RST_REL lasted %0d", st_len));
          ST_CSH:  if (st_len != t_init4) fail($sformatf("CS_HIGH lasted %0d", st_len));
          ST_XPR:  if (st_len != t_xpr)   fail($sformatf("XPR lasted %0d", st_len));
          ST_WAIT: if (got_n > 0 && st_len != x_wait[got_n-1] && st_len != x_wait[got_n])
                     fail($sformatf("CFG_WAIT lasted %0d", st_len));
          default: ;
        endcase
      end
      st_prev = int'(init_state); st_len = 1;
    end
  end

  // ------------------------------------------------------------------ helpers
  task automatic tick(input int n = 1); repeat (n) @(negedge mclk); endtask

  task automatic set_timing(input int to, i1, i3, i4, xpr, mrd, dllk, zqc, zql);
    t_phy_timeout = TW'(to); t_init1 = TW'(i1); t_init3 = TW'(i3); t_init4 = TW'(i4);
    t_xpr = TW'(xpr); t_mrd = TW'(mrd); t_dllk = TW'(dllk); t_zqcal = TW'(zqc); t_zqlat = TW'(zql);
  endtask

  task automatic set_table(input int n);
    mr_count = MRC_W'(n);
    for (int i = 0; i < MR_N; i++) begin mr_addr[i] = 8'($urandom); mr_data[i] = 8'($urandom); end
  endtask

  task automatic defaults();
    set_timing(200, 20, 30, 7, 9, 3, 11, 13, 5);
    set_table(3);
    dllk_code = 4'h0;
    for (int c = 0; c < N_CH; c++) dly[c] = 3;
    drop = '0;
  endtask

  task automatic check_idle_pins(input string what);
    expect_true(dfi_reset_n === '0 && dfi_cs === '1 && dfi_address === '1, {what, ": DRAM pins"});
    expect_true(dfi_init_start === '0 && dfi_2n_mode === '0, {what, ": handshake pins"});
    expect_true(!init_done && !init_busy && !init_error, {what, ": status"});
    expect_true(!err_cfg && !err_phy_timeout && !err_phy_lost && init_state == ST_IDLE, {what, ": flags"});
  endtask

  task automatic do_reset();
    mreset = 0; init_kick = 0; drop = '0;
    tick(2);
    check_idle_pins("in reset");
    mon_reset();
    mreset = 1;
    tick(3);
    check_idle_pins("after reset, no kick");
  endtask

  task automatic kick();
    build_expected();
    init_kick = 1; tick(1); init_kick = 0;
  endtask

  task automatic wait_end(input int limit);
    int g = 0;
    while (!init_done && !init_error && g < limit) begin tick(1); g++; end
    expect_true(g < limit, "sequence never finished");
  endtask

  task automatic run_ok(input int limit, input string what);
    do_reset();
    kick();
    wait_end(limit);
    tick(20);
    expect_true(init_done && !init_error && init_state == ST_DONE, {what, ": did not complete"});
    expect_true(got_n == exp_n && nop_count == 3, {what, ": commands missing"});
    expect_true(!err_cfg && !err_phy_timeout && !err_phy_lost, {what, ": error flag set"});
    expect_true(dfi_reset_n === '1 && dfi_2n_mode === '1 && dfi_cs === '1, {what, ": final pins"});
    n_runs++;
  endtask

  // failed and safely blocked: stays so whatever the PHY or software does next
  task automatic check_blocked(input string what);
    expect_true(init_error && !init_done && !init_busy && init_state == ST_ERR, {what, ": not in error"});
    for (int i = 0; i < 40; i++) begin
      if (i == 10) begin for (int c = 0; c < N_CH; c++) dly[c] = 0; drop = '0; end  // PHY recovers
      init_kick = (i % 7 == 0);
      tick(1);
      if (!(init_error && !init_done && dfi_reset_n === '0 && dfi_cs === '1 && dfi_address === '1))
        begin fail({what, ": left the safe state"}); break; end
    end
    init_kick = 0;
  endtask

  task automatic wait_state(input int s, input int limit);
    int g = 0;
    while (int'(init_state) != s && g < limit) begin tick(1); g++; end
    expect_true(int'(init_state) == s, $sformatf("state %0d never reached", s));
  endtask

  // ------------------------------------------------------------------ tests
  initial begin
    mon_reset();
    defaults();

    // 1. nominal, then kick again while busy and after done: no effect
    defaults(); run_ok(2000, "nominal");
    init_kick = 1; tick(5); init_kick = 0; tick(20);
    expect_true(init_done && init_state == ST_DONE, "kick after done");
    do_reset(); kick(); wait_state(ST_XPR, 500);
    init_kick = 1; tick(3); init_kick = 0;
    wait_end(2000);
    expect_true(init_done, "kick while busy");

    // 2. PHY delays, channels skewed both ways
    for (int c = 0; c < N_CH; c++) begin
      defaults(); for (int k = 0; k < N_CH; k++) dly[k] = (k == c) ? 90 : 1;
      run_ok(3000, "skewed channel");
    end
    defaults(); for (int c = 0; c < N_CH; c++) dly[c] = 0;   run_ok(3000, "immediate PHY");
    defaults(); for (int c = 0; c < N_CH; c++) dly[c] = 150; run_ok(3000, "slow PHY");

    // 3. mode-register table sizes
    defaults(); set_table(0);    run_ok(2000, "empty table");
    defaults(); set_table(1);    run_ok(2000, "one entry");
    defaults(); set_table(MR_N); run_ok(3000, "full table");
    defaults(); dllk_code = 4'h8; run_ok(2000, "dllk code");

    // 4. smallest legal timing values, and each wait dominated by t_mrd
    defaults(); set_timing(50, 1, 1, 1, 1, 1, 1, 1, 1); run_ok(2000, "all ones");
    defaults(); set_timing(50, 2, 2, 2, 2, 25, 2, 2, 2); run_ok(2000, "t_mrd floor");

    // 5. random configurations
    for (int i = 0; i < 60; i++) begin
      set_timing(300, 1 + $urandom % 50, 1 + $urandom % 50, 1 + $urandom % 20, 1 + $urandom % 20,
                 1 + $urandom % 12, 1 + $urandom % 40, 1 + $urandom % 40, 1 + $urandom % 20);
      set_table($urandom % (MR_N + 1));
      dllk_code = 4'($urandom);
      for (int c = 0; c < N_CH; c++) dly[c] = $urandom % 40;
      run_ok(8000, "random");
    end

    // 6. missing completion: both channels, then one channel only. Exact timeout duration
    for (int which = -1; which < N_CH; which++) begin
      int len;
      len = 0;
      defaults(); t_phy_timeout = TW'(40);
      for (int c = 0; c < N_CH; c++) dly[c] = (which < 0 || c == which) ? -1 : 2;
      do_reset(); kick();
      while (init_state == ST_PHY && len < 200) begin len++; tick(1); end
      expect_true(len == 40, $sformatf("PHY_START lasted %0d, timeout 40", len));
      tick(2);
      expect_true(err_phy_timeout && !err_cfg && !err_phy_lost, "timeout flags");
      expect_true(dfi_init_start === '1, "init_start not withdrawn");
      check_blocked("timeout");
      expect_true(err_phy_timeout, "timeout flag not sticky");
      n_to++;
    end

    // 7. timeout boundary: success up to one delay, error from the next on, nothing in between
    begin
      int first_fail;
      first_fail = -1;
      for (int d = 30; d <= 45; d++) begin
        defaults(); t_phy_timeout = TW'(40);
        for (int c = 0; c < N_CH; c++) dly[c] = d;
        do_reset(); kick(); wait_end(2000);
        if (init_error) begin if (first_fail < 0) first_fail = d; expect_true(err_phy_timeout, "boundary flag"); end
        else expect_true(init_done && first_fail < 0, "success after a failing delay");
      end
      expect_true(first_fail >= 36 && first_fail <= 41, $sformatf("timeout boundary at delay %0d", first_fail));
    end

    // 8. configuration errors: nothing happens at all
    for (int z = 0; z < 10; z++) begin
      defaults();
      case (z)
        0: t_phy_timeout = 0; 1: t_init1 = 0; 2: t_init3 = 0; 3: t_init4 = 0; 4: t_xpr = 0;
        5: t_mrd = 0; 6: t_dllk = 0; 7: t_zqcal = 0; 8: t_zqlat = 0; 9: mr_count = MRC_W'(MR_N + 1);
      endcase
      do_reset(); init_kick = 1; tick(1); init_kick = 0; tick(3);
      expect_true(err_cfg && init_error && dfi_init_start === '0, $sformatf("cfg error %0d", z));
      check_blocked("cfg");
      n_cfg++;
    end

    // 9. init_complete lost in every phase of the sequence
    begin
      int phases[8];
      phases[0] = ST_REL; phases[1] = ST_CSL; phases[2] = ST_RST; phases[3] = ST_CSH;
      phases[4] = ST_NOP; phases[5] = ST_XPR; phases[6] = ST_ISS; phases[7] = ST_WAIT;
      for (int i = 0; i < 8; i++) for (int c = 0; c < N_CH; c++) begin
        defaults(); do_reset(); kick();
        wait_state(phases[i], 2000);
        drop[c] = 1; tick(3);
        expect_true(err_phy_lost && !err_phy_timeout && init_error, $sformatf("lost in state %0d", phases[i]));
        tick(2);
        check_blocked("lost");
        n_lost++;
      end
    end
    // after DONE: flag only
    defaults(); run_ok(2000, "lost after done");
    drop[N_CH-1] = 1; tick(10);
    expect_true(err_phy_lost && init_done && !init_error && init_state == ST_DONE, "post-done loss");
    drop = '0; tick(5);
    expect_true(err_phy_lost && init_done, "lost flag sticky");

    // 10. controller reset in every state, asynchronously, then a clean run
    for (int s = ST_PHY; s <= ST_DONE; s++) begin
      defaults(); do_reset(); kick();
      wait_state(s, 3000);
      @(posedge mclk); #2 mreset = 0; #1;
      check_idle_pins($sformatf("reset in state %0d", s));
      n_resets++;
      tick(2); mon_reset(); mreset = 1; tick(3);
      kick(); wait_end(3000);
      expect_true(init_done, $sformatf("run after reset in state %0d", s));
    end
    defaults(); for (int c = 0; c < N_CH; c++) dly[c] = -1; t_phy_timeout = TW'(20);
    do_reset(); kick(); wait_state(ST_ERR, 200);
    @(posedge mclk); #2 mreset = 0; #1;
    check_idle_pins("reset in error"); n_resets++;

    // 11. long waits: 400 MHz mclk, DDR5-3200, 1:4 set (tINIT3 = 4 ms = 1,600,000 cycles)
    test_long();

    $display("PHASES=%0d N_CH=%0d N_RANKS=%0d runs=%0d commands=%0d nops=%0d resets=%0d lost=%0d timeouts=%0d cfg=%0d",
             PHASES, N_CH, NR, n_runs, n_cmds, n_nops, n_resets, n_lost, n_to, n_cfg);
    if (n_runs < 70 || n_cmds < 1000 || n_resets < 11 || n_lost < 16 || n_to < 3 || n_cfg < 10)
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  task automatic test_long();
    longint t0;
    defaults();
    set_timing(24'hFFFFFF, 80000, 1600000, 800, 118, 6, 256, 400, 12);
    set_table(1); mr_addr[0] = 8'd0; mr_data[0] = 8'h08;
    for (int c = 0; c < N_CH; c++) dly[c] = 100000;
    do_reset(); t0 = $time;
    kick();
    wait_end(2_000_000);
    tick(5);
    expect_true(init_done && got_n == exp_n, "long run");
    expect_true(($time - t0) / 10 > 1_780_000, "long waits not taken");
    n_runs++;
  endtask

  initial begin
    #80_000_000;
    $display("TEST FAILED: global timeout");
    $finish;
  end

endmodule : rmc_init_tb
