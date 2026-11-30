// rmc_mc_rank_timing_tb.sv
// Exact-eligibility test for rmc_mc_rank_timing.
//
// Reference model: no counters. It remembers WHEN each kind of command was last granted to every
// {rank, bank group}, and the last four ACTs of each rank, in unbounded time. A command is
// eligible exactly if, for every remembered earlier command, now - then >= the table distance
// (and now - 4th-last ACT >= tFAW). All 3 x N_RANKS x N_BG outputs are compared every cycle, so
// blocking too long fails as well as blocking too little.
//
// Run from the repo root (also with -Prmc_mc_rank_timing_tb.N_RANKS=1 or 4):
//   iverilog -g2012 -s rmc_mc_rank_timing_tb -o /tmp/rt.vvp rtl/mc/rmc_cmd_pkg.sv \
//     rtl/mc/rmc_mc_rank_timing.sv tb/tests/module_level/rank_timing/rmc_mc_rank_timing_tb.sv
//   vvp /tmp/rt.vvp

`timescale 1ns/1ps

module rmc_mc_rank_timing_tb
  import rmc_cmd_pkg::*;
#(
  parameter int N_RANKS = 2,
  parameter int N_BG    = 8
);
  localparam int T_W = 8;
  localparam int RANK_W = (N_RANKS > 1) ? $clog2(N_RANKS) : 1, BG_W = (N_BG > 1) ? $clog2(N_BG) : 1;
  localparam int K_ACT = 0, K_RD = 1, K_WR = 2;
  localparam int NV = 13;                      // timing values, in port order

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic                     grant_valid = 0;
  cmd_kind_e                grant_kind = CMD_NONE;
  logic [RANK_W-1:0]        grant_rank = '0;
  logic [BG_W-1:0]          grant_bg = '0;
  logic [T_W-1:0]           t_rrd_s, t_rrd_l, t_faw, t_ccd_s, t_ccd_l, t_ccd_l_wr, t_rtw, t_wtr_s,
                            t_wtr_l, t_cs_rr, t_cs_ww, t_cs_rw, t_cs_wr;
  logic [N_RANKS-1:0][N_BG-1:0] act_ok, rd_ok, wr_ok;

  rmc_mc_rank_timing #(.N_RANKS(N_RANKS), .N_BG(N_BG), .T_W(T_W)) dut (.*);

  // ------------------------------------------------------------------ reference
  longint now = 0;
  longint last_t [3][N_RANKS][N_BG];           // -1: never
  longint faw_t  [N_RANKS][4];                 // [0] = most recent ACT
  int     val [NV];
  localparam int V_RRD_S = 0, V_RRD_L = 1, V_FAW = 2, V_CCD_S = 3, V_CCD_L = 4, V_CCD_L_WR = 5,
                 V_RTW = 6, V_WTR_S = 7, V_WTR_L = 8, V_CS_RR = 9, V_CS_WW = 10, V_CS_RW = 11,
                 V_CS_WR = 12;

  // the rule table: distance from (k1, r1, g1) to (k2, r2, g2); -1 = no rule
  function automatic int gap_of(input int k1, input int r1, input int g1,
                                input int k2, input int r2, input int g2);
    int d;
    d = -1;
    if (k1 == K_ACT && k2 == K_ACT) begin
      if (r1 == r2) d = val[(g1 == g2) ? V_RRD_L : V_RRD_S];
    end else if (k1 != K_ACT && k2 != K_ACT) begin              // ACT <-> CAS: per bank only
      if (r1 != r2) begin
        if (k1 == K_RD) d = val[(k2 == K_RD) ? V_CS_RR : V_CS_RW];
        else            d = val[(k2 == K_WR) ? V_CS_WW : V_CS_WR];
      end else if (k1 == K_RD) begin
        if (k2 == K_RD) d = val[(g1 == g2) ? V_CCD_L : V_CCD_S];
        else            d = val[V_RTW];
      end else begin
        if (k2 == K_WR) d = val[(g1 == g2) ? V_CCD_L_WR : V_CCD_S];
        else            d = val[(g1 == g2) ? V_WTR_L : V_WTR_S];
      end
    end
    gap_of = d;
  endfunction

  // no early return out of the loops: Icarus crashes on it
  function automatic logic ref_ok(input int k, input int r, input int g);
    logic ok;
    int   d;
    ok = 1;
    for (int k1 = 0; k1 < 3; k1++)
      for (int r1 = 0; r1 < N_RANKS; r1++)
        for (int g1 = 0; g1 < N_BG; g1++) begin
          d = gap_of(k1, r1, g1, k, r, g);
          if (d >= 0 && last_t[k1][r1][g1] >= 0 && now - last_t[k1][r1][g1] < d) ok = 0;
        end
    if (k == K_ACT && faw_t[r][3] >= 0 && now - faw_t[r][3] < val[V_FAW]) ok = 0;
    ref_ok = ok;
  endfunction

  task automatic ref_clear();
    for (int k = 0; k < 3; k++)
      for (int r = 0; r < N_RANKS; r++)
        for (int g = 0; g < N_BG; g++) last_t[k][r][g] = -1;
    for (int r = 0; r < N_RANKS; r++) for (int i = 0; i < 4; i++) faw_t[r][i] = -1;
  endtask

  // outputs as unpacked arrays for the checker
  wire [N_BG-1:0] o_act [N_RANKS], o_rd [N_RANKS], o_wr [N_RANKS];
  for (genvar r = 0; r < N_RANKS; r++) begin : g_o
    assign o_act[r] = act_ok[r]; assign o_rd[r] = rd_ok[r]; assign o_wr[r] = wr_ok[r];
  end

  int errors = 0, checks = 0, n_grant [3], n_blocked [3], n_b2b = 0, n_violating = 0, n_faw_bind = 0;
  int n_multi = 0, n_resets_active = 0, n_ignored = 0, n_edges = 0;
  logic prev_grant = 0;

  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL cyc=%0d %s", now, what);
  endtask

  task automatic compare();
    for (int r = 0; r < N_RANKS; r++)
      for (int g = 0; g < N_BG; g++) begin
        logic ea, er, ew;
        ea = ref_ok(K_ACT, r, g); er = ref_ok(K_RD, r, g); ew = ref_ok(K_WR, r, g);
        if (o_act[r][g] !== ea) fail($sformatf("act_ok[%0d][%0d]=%b expected %b", r, g, o_act[r][g], ea));
        if (o_rd[r][g]  !== er) fail($sformatf("rd_ok[%0d][%0d]=%b expected %b", r, g, o_rd[r][g], er));
        if (o_wr[r][g]  !== ew) fail($sformatf("wr_ok[%0d][%0d]=%b expected %b", r, g, o_wr[r][g], ew));
        n_blocked[0] += !ea; n_blocked[1] += !er; n_blocked[2] += !ew;
        checks += 3;
      end
  endtask

  // One cycle: drive a grant (or none), check the outputs of this cycle, then record the grant.
  // k: 0..2 = ACT/RD/WR; 3 = none; 4 = some other kind (must be ignored)
  task automatic step(input int k, input int r, input int g);
    grant_valid = (k != 3);
    grant_kind = CMD_ACT;                       // k == 3: kind without valid
    if (k == K_RD) grant_kind = CMD_RD;
    if (k == K_WR) grant_kind = CMD_WR;
    if (k == 4) begin                           // another kind: must be ignored
      if (r % 2)      grant_kind = CMD_PRE;
      else if (g % 2) grant_kind = CMD_MRW;
      else            grant_kind = CMD_REF;
    end
    grant_rank  = RANK_W'(r);
    grant_bg    = BG_W'(g);
    #4;
    compare();
    if (k < 3) begin
      n_grant[k]++;
      if (prev_grant) n_b2b++;
      if (!ref_ok(k, r, g)) n_violating++;
    end
    prev_grant = (k < 3);
    @(posedge mclk);
    if (k < 3 && r < N_RANKS) begin
      last_t[k][r][g] = now;
      if (k == K_ACT) begin
        for (int i = 3; i > 0; i--) faw_t[r][i] = faw_t[r][i-1];
        faw_t[r][0] = now;
      end
    end
    if (k == 4) n_ignored++;
    now++;
    @(negedge mclk);
  endtask

  task automatic idle(input int n); repeat (n) step(3, 0, 0); endtask

  task automatic set_vals();
    t_rrd_s = T_W'(val[V_RRD_S]); t_rrd_l = T_W'(val[V_RRD_L]); t_faw = T_W'(val[V_FAW]);
    t_ccd_s = T_W'(val[V_CCD_S]); t_ccd_l = T_W'(val[V_CCD_L]); t_ccd_l_wr = T_W'(val[V_CCD_L_WR]);
    t_rtw = T_W'(val[V_RTW]); t_wtr_s = T_W'(val[V_WTR_S]); t_wtr_l = T_W'(val[V_WTR_L]);
    t_cs_rr = T_W'(val[V_CS_RR]); t_cs_ww = T_W'(val[V_CS_WW]); t_cs_rw = T_W'(val[V_CS_RW]);
    t_cs_wr = T_W'(val[V_CS_WR]);
  endtask

  // asynchronous reset, then everything must be eligible at once
  task automatic do_reset();
    grant_valid = 0;
    #($urandom % 3) mreset = 0;
    ref_clear(); prev_grant = 0;
    #1 compare();
    @(negedge mclk);
    compare();
    mreset = 1;
    @(negedge mclk);
  endtask

  // all values different, so that using a wrong one is visible
  task automatic distinct_vals();
    val[V_RRD_S] = 3;  val[V_RRD_L] = 5;  val[V_FAW] = 41;  val[V_CCD_S] = 7;  val[V_CCD_L] = 11;
    val[V_CCD_L_WR] = 13; val[V_RTW] = 17; val[V_WTR_S] = 19; val[V_WTR_L] = 23;
    val[V_CS_RR] = 29; val[V_CS_WW] = 31; val[V_CS_RW] = 37; val[V_CS_WR] = 43;
    set_vals();
  endtask

  // after one grant, every output must become eligible in exactly cycle N + distance
  int seen [3][N_RANKS][N_BG];
  task automatic edges(input int k1, input int r1, input int g1);
    longint t0;
    do_reset();
    for (int k = 0; k < 3; k++) for (int r = 0; r < N_RANKS; r++) for (int g = 0; g < N_BG; g++) seen[k][r][g] = -1;
    t0 = now;
    step(k1, r1, g1);
    // outputs depend on registers only: at the falling edge they are those of cycle t0 + c
    for (int c = 1; c <= 50; c++) begin
      for (int r = 0; r < N_RANKS; r++) for (int g = 0; g < N_BG; g++) begin
        if (seen[0][r][g] < 0 && o_act[r][g]) seen[0][r][g] = c;
        if (seen[1][r][g] < 0 && o_rd[r][g])  seen[1][r][g] = c;
        if (seen[2][r][g] < 0 && o_wr[r][g])  seen[2][r][g] = c;
      end
      step(3, 0, 0);
    end
    for (int k = 0; k < 3; k++) for (int r = 0; r < N_RANKS; r++) for (int g = 0; g < N_BG; g++) begin
      int d, want;
      d = gap_of(k1, r1, g1, k, r, g);
      want = (d <= 1) ? 1 : d;
      if (seen[k][r][g] != want)
        fail($sformatf("after kind %0d r%0d g%0d: kind %0d r%0d g%0d eligible after %0d, expected %0d",
                       k1, r1, g1, k, r, g, seen[k][r][g], want));
      n_edges++;
    end
  endtask

  // grant any eligible command with probability pct, else idle
  task automatic legal_step(input int pct, input int kinds);
    int k, r, g, tries;
    logic found;
    found = 0;
    if ($urandom % 100 < pct)
      for (tries = 0; tries < 12 && !found; tries++) begin
        k = (kinds >= 0) ? kinds : $urandom % 3;
        r = $urandom % N_RANKS; g = $urandom % N_BG;
        found = ref_ok(k, r, g);
      end
    if (found) step(k, r, g);
    else if ($urandom % 8 == 0) step(4, $urandom % N_RANKS, $urandom % N_BG);
    else step(3, 0, 0);
  endtask

  int i, j, c, t_first;
  longint t_act [5];

  initial begin
    for (i = 0; i < 3; i++) begin n_grant[i] = 0; n_blocked[i] = 0; end
    for (i = 0; i < NV; i++) val[i] = 0;
    set_vals();
    ref_clear();
    repeat (3) @(negedge mclk);
    mreset = 1; @(negedge mclk);

    // 1. every rule at its exact boundary, from every position
    distinct_vals();
    for (i = 0; i < 3; i++)
      for (j = 0; j < N_RANKS; j++)
        for (c = 0; c < N_BG; c++) edges(i, j, c);

    // 2. tFAW: four ACTs as early as tRRD allows, the fifth exactly t_faw after the first
    do_reset();
    for (i = 0; i < 5; i++) begin
      for (c = 0; c < 100 && !o_act[0][(i % N_BG)]; c++) step(3, 0, 0);
      t_act[i] = now; step(K_ACT, 0, i % N_BG);
    end
    if (t_act[4] - t_act[0] != val[V_FAW]) fail($sformatf("fifth ACT %0d after the first", t_act[4] - t_act[0]));
    else n_faw_bind++;
    // ...and the sixth exactly t_faw after the second
    for (c = 0; c < 100 && !o_act[0][5 % N_BG]; c++) step(3, 0, 0);
    if (now - t_act[1] != val[V_FAW]) fail("sixth ACT");
    // other ranks are not limited by this rank's window
    if (N_RANKS > 1 && o_act[1] !== '1) fail("tFAW leaked to another rank");

    // 3. simultaneous constraints: several rules on the same target, the latest wins, and a
    //    shorter later rule does not shorten a longer one
    do_reset(); step(K_WR, 0, 0); idle(1); step(K_RD, 0, 1 % N_BG); step(K_WR, N_RANKS-1, 0); idle(60);
    do_reset(); step(K_RD, 0, 0); step(K_WR, N_RANKS-1, N_BG-1); step(K_RD, 0, N_BG-1);
    step(K_ACT, 0, 0); step(K_ACT, 0, 0); idle(60);
    n_multi += 2;

    // 4. all zero and all one: nothing ever blocks beyond the next cycle, grant every cycle
    for (j = 0; j <= 1; j++) begin
      do_reset();
      for (i = 0; i < NV; i++) val[i] = j;
      set_vals();
      for (c = 0; c < 400; c++) begin
        step($urandom % 3, $urandom % N_RANKS, $urandom % N_BG);
        if (act_ok !== '1 || rd_ok !== '1 || wr_ok !== '1) begin fail($sformatf("value %0d blocked", j)); break; end
      end
    end

    // 5. the largest value
    do_reset();
    for (i = 0; i < NV; i++) val[i] = 255;
    set_vals();
    step(K_WR, 0, 0); step(K_ACT, 0, 0); idle(300);

    // 6. random values: back-to-back eligible grants
    for (j = 0; j < 150; j++) begin
      do_reset();
      for (i = 0; i < NV; i++) val[i] = (j % 3 == 0) ? $urandom % 3 : $urandom % 20;
      val[V_FAW] = (j % 2) ? $urandom % 64 : $urandom % 24;
      set_vals();
      for (c = 0; c < 400; c++) legal_step((j % 2) ? 100 : 60, (j % 5 == 4) ? K_ACT : -1);
    end

    // 7. grants that ignore eligibility are still recorded
    for (j = 0; j < 40; j++) begin
      do_reset();
      for (i = 0; i < NV; i++) val[i] = $urandom % 12;
      val[V_FAW] = $urandom % 40;
      set_vals();
      for (c = 0; c < 300; c++) step($urandom % 5, $urandom % N_RANKS, $urandom % N_BG);
    end

    // 8. a rank that does not exist is ignored
    if ((1 << RANK_W) > N_RANKS) begin
      do_reset(); distinct_vals();
      for (i = 0; i < 3; i++) step(i, N_RANKS, 0);
      if (act_ok !== '1 || rd_ok !== '1 || wr_ok !== '1) fail("non-existent rank counted");
    end

    // 9. long idle after activity
    do_reset(); distinct_vals();
    for (c = 0; c < 200; c++) legal_step(100, -1);
    idle(300);
    grant_valid = 0;
    for (c = 0; c < 200000; c++) @(negedge mclk);
    now += 200000;
    compare();
    if (act_ok !== '1 || rd_ok !== '1 || wr_ok !== '1) fail("blocked after long idle");
    for (c = 0; c < 200; c++) legal_step(100, -1);

    // 10. reset while constraints are active
    for (j = 0; j < 200; j++) begin
      do_reset(); distinct_vals();
      for (c = 0; c < 1 + $urandom % 30; c++) legal_step(100, -1);
      for (c = 0; c < 4; c++) step(K_ACT, 0, c % N_BG);
      grant_valid = 0; #1;
      if (act_ok[0] === '0 && val[V_FAW] > 4) n_resets_active++;   // reset inside live windows
      do_reset();
      if (act_ok !== '1 || rd_ok !== '1 || wr_ok !== '1) fail("not eligible after reset");
      // and the four activate windows really are empty
      for (c = 0; c < 4; c++) step(K_ACT, 0, c % N_BG);
    end

    $display("N_RANKS=%0d N_BG=%0d checks=%0d act=%0d rd=%0d wr=%0d back_to_back=%0d not_eligible_grants=%0d",
             N_RANKS, N_BG, checks, n_grant[0], n_grant[1], n_grant[2], n_b2b, n_violating);
    $display("blocked act=%0d rd=%0d wr=%0d edges=%0d resets_in_window=%0d ignored=%0d",
             n_blocked[0], n_blocked[1], n_blocked[2], n_edges, n_resets_active, n_ignored);
    if (n_grant[0] < 3000 || n_grant[1] < 3000 || n_grant[2] < 3000 || n_b2b < 3000 ||
        n_violating < 1000 || n_blocked[0] == 0 || n_blocked[1] == 0 || n_blocked[2] == 0 ||
        n_resets_active < 150 || n_faw_bind == 0 || n_ignored < 100)
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #20_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_mc_rank_timing_tb
