// ---------------------------------------------------------------------------
// tb_ddr5_timing.sv — the core timing matrix, checked from both sides.
//
// Every parameter here gets two tests: one command placed exactly on the
// boundary, which must be clean, and one placed a single clock early, which
// must be reported. A checker that reads the wrong timestamp usually still
// passes the negative test on its own, so the pair matters.
//
// Spacings are expressed as the gap between the reference cycles of two
// commands, taken from the timing package rather than written out, so the
// bench follows the bin it is elaborated against.
// ---------------------------------------------------------------------------
`timescale 1ps/1fs

module tb_ddr5_timing;
  import ddr5_pkg::*;
  import ddr5_timing_pkg::*;

  localparam int  DQ_BITS  = 16;
  localparam int  BGW      = 2;
  localparam int  BAW      = 2;
  localparam int  ROW_BITS = 17;
  localparam int  COL_BITS = 10;
  localparam real TCK_PS   = 416.7;

  // Resolved at time zero rather than at elaboration: get_timing() calls a
  // function with output arguments, which is not constant-foldable.
  ddr5_timing_t T;

  logic                  CK_t, CK_c, CS_n, RESET_n;
  logic [CA_BITS-1:0]    CA;
  wire  [DQ_BITS-1:0]    DQ;
  wire                   DQS_t, DQS_c;
  logic [DQ_BITS/8-1:0]  DM_n;
  wire                   ALERT_n;

  // TB-side write datapath. Command scheduling in this bench is cycle exact,
  // so the burst driver is forked rather than run inline: the main thread
  // keeps counting CA slots while DQS and DQ play out WL cycles later.
  logic               tb_dq_en;
  logic [DQ_BITS-1:0] tb_dq;
  logic               tb_dqs_en, tb_dqs;
  assign DQ    = tb_dq_en  ? tb_dq  : {DQ_BITS{1'bz}};
  assign DQS_t = tb_dqs_en ? tb_dqs : 1'bz;
  assign DQS_c = tb_dqs_en ? ~tb_dqs : 1'bz;

  int fails, base;

  // RFM off: this bench issues long ACT streams and the RAA ceiling is not
  // what is under test here (tb_ddr5_refresh covers it).
  ddr5_device #(
    .DQ_BITS(DQ_BITS), .BG_BITS(BGW), .BA_BITS(BAW),
    .ROW_BITS(ROW_BITS), .COL_BITS(COL_BITS),
    .SPEED_BIN(BIN_DDR5_4800B), .DENSITY(DEN_32G),
    .CHECK(1'b1), .VERBOSE(1'b0), .DEV_NAME("U_DRAM"),
    .INIT_FAST(1'b1), .RFM_REQUIRED(1'b0)
  ) dut (
    .CK_t(CK_t), .CK_c(CK_c), .CS_n(CS_n), .CA(CA), .RESET_n(RESET_n),
    .DQ(DQ), .DQS_t(DQS_t), .DQS_c(DQS_c), .DM_n(DM_n), .ALERT_n(ALERT_n)
  );

  initial begin CK_t = 1'b0; forever #(TCK_PS/2.0) CK_t = ~CK_t; end
  assign CK_c = ~CK_t;

  // ---- CA drive -----------------------------------------------------------
  task automatic ca_cycle(input logic cs, input logic [CA_BITS-1:0] v);
    @(negedge CK_t); CS_n = cs; CA = v;
  endtask
  task automatic idle(input int n);
    for (int i = 0; i < n; i++) ca_cycle(1'b1, '0);
  endtask

  // A one-cycle command owns one CA slot; a two-cycle command owns two, the
  // second with CS_n high (Table 241 NOTE 11). Both are referenced to their
  // first cycle, so gap1/gap2 turn a wanted reference-to-reference spacing
  // into the idle count that produces it.
  task automatic c1(input logic [CA_BITS-1:0] v);
    ca_cycle(1'b0, v);
  endtask
  task automatic c2(input logic [CA_BITS-1:0] a, input logic [CA_BITS-1:0] b);
    ca_cycle(1'b0, a); ca_cycle(1'b1, b);
  endtask
  task automatic gap1(input int want); idle(want - 1); endtask
  task automatic gap2(input int want); idle(want - 2); endtask

  // ---- commands -----------------------------------------------------------
  task automatic act(input int bg, input int ba, input int row);
    c2(enc_act1(bg, ba, row, BGW, BAW), enc_act2(row, ROW_BITS));
  endtask
  task automatic rd(input int bg, input int ba, input int col, input bit ap);
    c2(enc_cas1(1'b1, bg, ba, 1'b1, BGW, BAW), enc_cas2(1'b1, col, ap));
  endtask
  // CA5 = BL*: H asks for the default BL16, L for whatever MR0 names.
  task automatic rd_bl(input int bg, input int ba, input int col,
                       input bit ap, input bit bl16);
    c2(enc_cas1(1'b1, bg, ba, bl16, BGW, BAW), enc_cas2(1'b1, col, ap));
  endtask
  // A write drives its own data. The burst runs inline rather than in a
  // parallel process so that placement is a matter of counting CA slots and
  // nothing else: the command is sampled on the posedge after its CA cycle,
  // the DRAM opens its capture window WL later, and the 2 tCK preamble sits
  // immediately in front of that. Returning WL + 9 slots after the command
  // cycle, which is what gapw() below accounts for.
  localparam int WR_SLOTS = 8;        // slots consumed past WL by the burst

  task automatic wr(input int bg, input int ba, input int col, input bit ap);
    ca_cycle(1'b0, enc_cas1(1'b0, bg, ba, 1'b1, BGW, BAW));
    ca_cycle(1'b1, enc_cas2(1'b0, col, ap));
    for (int i = 0; i < T.WL - 3; i++) ca_cycle(1'b1, '0);
    tb_dqs    = 1'b0;
    tb_dqs_en = 1'b1;                 // preamble: two posedges, no edges
    #(TCK_PS*2.5);                    // beat 0 where the window opens
    tb_dq_en  = 1'b1;
    for (int b = 0; b < 16; b++) begin
      tb_dq = DQ_BITS'(16'hA500 + b);
      #(TCK_PS/4.0);
      tb_dqs = ~tb_dqs;               // strobe at the centre of the beat
      #(TCK_PS/4.0);
    end
    tb_dq_en  = 1'b0;
    tb_dqs_en = 1'b0;
  endtask

  // Gap from a WR's command cycle to the next command's.
  task automatic gapw(input int want); idle(want - T.WL - WR_SLOTS); endtask
  task automatic pre_pb(input int bg, input int ba);
    c1(enc_pre_pb(bg, ba, BGW, BAW));
  endtask
  task automatic pre_ab(); c1(enc_pre_ab()); endtask
  task automatic ref_ab(); c1(enc_ref_ab()); endtask
  task automatic mpc(input logic [7:0] op); c1(enc_mpc(op)); endtask
  task automatic mrw(input logic [MRA_BITS-1:0] mra, input logic [OP_BITS-1:0] op);
    c2(enc_mrw1(mra), enc_mrw2(op));
    idle(T.tMRW);
  endtask

  // REFsb shares the REF encoding with CA9 high and CA10 high (Table 241).
  function automatic logic [CA_BITS-1:0] enc_ref_sb(input int ba);
    logic [CA_BITS-1:0] c;
    c     = '0;
    c[0]  = 1'b1;  c[1] = 1'b1;
    c[2]  = 1'b0;  c[3] = 1'b0;  c[4] = 1'b1;   // sel = REF/RFM
    c[9]  = 1'b1;                               // CA9  = H : refresh
    c[10] = 1'b1;                               // CA10 = H : same bank
    for (int i = 0; i < BAW; i++) c[6+i] = ba[i];
    return c;
  endfunction
  task automatic ref_sb(input int ba); c1(enc_ref_sb(ba)); endtask

  task automatic device_reset();
    RESET_n = 1'b0; idle(8); RESET_n = 1'b1; idle(2);
  endtask

  task automatic dram_init();
    idle(70);
    // The part powers up in 2N mode (Table 352); this bench frames its
    // two-cycle commands back to back, so move it to 1N first.
    mpc(MPC_SET_1N);
    idle(8);
    mpc(8'b1000_0000);        // MR13 tDLLK / tCCD_L
    idle(8);
    mpc(MPC_DLL_RESET);
    idle(8);
    mpc(MPC_ZQCAL_START);
    idle(2500);               // tZQCAL
    mpc(MPC_ZQCAL_LATCH);
    idle(80);                 // tZQLAT
  endtask

  // ---- scoreboard ---------------------------------------------------------
  // The last command of a test is driven on a negedge and sampled on the
  // posedge after it, so let the DRAM see it before reading the score.
  task automatic settle(); idle(4); endtask

  task automatic expect_errors(input string what, input int n_min);
    int got;
    settle();
    got = dut.error_count() - base;
    if (got >= n_min) $display("PASS: %s -- caught %0d error(s)", what, got);
    else begin
      $display("FAIL: %s -- expected at least %0d, got %0d", what, n_min, got);
      fails++;
    end
    base = dut.error_count();
  endtask

  task automatic chk_pass(input string what, input bit ok);
    if (ok) $display("PASS: %s", what);
    else begin $display("FAIL: %s", what); fails++; end
  endtask

  task automatic expect_clean(input string what);
    int got;
    settle();
    got = dut.error_count() - base;
    if (got == 0) $display("PASS: %s -- clean", what);
    else begin
      $display("FAIL: %s -- %0d unexpected error(s)", what, got);
      fails++;
    end
    base = dut.error_count();
  endtask

  // Park every bank closed and let the longest window drain, so each test
  // starts from the same place.
  task automatic quiesce();
    pre_ab();
    idle(T.tRFC1 + T.tWR + 16);
    base = dut.error_count();
  endtask

  initial begin
    T = get_timing(BIN_DDR5_4800B, DEN_32G);
    fails = 0; CS_n = 1'b1; CA = '0; DM_n = '1; RESET_n = 1'b0;
    tb_dq_en = 1'b0; tb_dqs_en = 1'b0; tb_dqs = 1'b0; tb_dq = '0;
    repeat (10) @(posedge CK_t);
    device_reset();
    dram_init();
    // Program MR0 for this bin. Without it the device stays on its power-on
    // RL of 22 / WL of 20, and every write burst would be placed against the
    // wrong latency.
    mrw(8'd0, {1'b0, rl_to_mr0(T.RL), BL_BL16});
    idle(50);

    // =====================================================================
    // tRCD -- ACT to CAS, same bank
    // =====================================================================
    quiesce();
    act(0, 0, 17'h100); gap2(T.tRCD - 1); rd(0, 0, 0, 1'b0);
    expect_errors("tRCD one clock short", 1);
    quiesce();
    act(0, 0, 17'h100); gap2(T.tRCD);     rd(0, 0, 0, 1'b0);
    expect_clean("tRCD exactly met");

    // =====================================================================
    // tRAS -- ACT to PRE, same bank
    // =====================================================================
    quiesce();
    act(0, 0, 17'h101); gap2(T.tRAS - 1); pre_pb(0, 0);
    expect_errors("tRAS one clock short", 1);
    quiesce();
    act(0, 0, 17'h101); gap2(T.tRAS);     pre_pb(0, 0);
    expect_clean("tRAS exactly met");

    // =====================================================================
    // tRP -- PRE to ACT, same bank
    // =====================================================================
    quiesce();
    act(0, 0, 17'h102); gap2(T.tRAS); pre_pb(0, 0); gap1(T.tRP - 1);
    act(0, 0, 17'h103);
    expect_errors("tRP one clock short", 1);
    quiesce();
    act(0, 0, 17'h102); gap2(T.tRAS); pre_pb(0, 0); gap1(T.tRP);
    act(0, 0, 17'h103);
    expect_clean("tRP exactly met");

    // =====================================================================
    // tRC -- ACT to ACT, same bank. In this bin tRAS + tRP == tRC exactly, so
    // tRC cannot be violated without violating tRP first; the positive test is
    // what has value here.
    // =====================================================================
    quiesce();
    act(0, 0, 17'h104); gap2(T.tRAS); pre_pb(0, 0); gap1(T.tRP);
    act(0, 0, 17'h105);
    expect_clean("tRC met at tRAS + tRP");

    // =====================================================================
    // tRTP -- RD to PRE, same bank
    // =====================================================================
    quiesce();
    act(0, 0, 17'h106); gap2(T.tRAS); rd(0, 0, 0, 1'b0); gap2(T.tRTP - 1);
    pre_pb(0, 0);
    expect_errors("tRTP one clock short", 1);
    quiesce();
    act(0, 0, 17'h106); gap2(T.tRAS); rd(0, 0, 0, 1'b0); gap2(T.tRTP);
    pre_pb(0, 0);
    expect_clean("tRTP exactly met");

    // =====================================================================
    // tWR -- end of the write data burst to PRE, same bank
    // =====================================================================
    quiesce();
    act(0, 0, 17'h107); gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWR - 1); pre_pb(0, 0);
    expect_errors("tWR one clock short", 1);
    quiesce();
    act(0, 0, 17'h107); gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWR); pre_pb(0, 0);
    expect_clean("tWR exactly met");

    // tWR is a per-bank recovery. A later write to a different bank must not
    // hold off this bank's precharge.
    // A later write to another bank must not hold off this bank's precharge.
    // bank (0,0) is written first and precharged once its own tWR has run;
    // the bank (1,0) burst still has recovery outstanding at that point, so a
    // bus-wide tWR timestamp reports the legal precharge as a violation.
    quiesce();
    act(0, 0, 17'h108); gap2(T.tRRD_S);
    act(1, 0, 17'h109); gap2(T.tRCD - T.tRRD_S);
    wr(0, 0, 0, 1'b0);  gapw(T.WL + T.BL/2 + 4);
    wr(1, 0, 0, 1'b0);  gapw(T.tWR - 4);
    pre_pb(0, 0);
    expect_clean("tWR is tracked per bank, not per bus");

    // =====================================================================
    // tRRD_S / tRRD_L -- ACT to ACT across and within a bank group
    // =====================================================================
    quiesce();
    act(0, 0, 17'h10A); gap2(T.tRRD_L - 1); act(0, 1, 17'h10B);
    expect_errors("tRRD_L one clock short", 1);
    quiesce();
    act(0, 0, 17'h10A); gap2(T.tRRD_L);     act(0, 1, 17'h10B);
    expect_clean("tRRD_L exactly met");

    quiesce();
    act(0, 0, 17'h10C); gap2(T.tRRD_S - 1); act(1, 0, 17'h10D);
    expect_errors("tRRD_S one clock short", 1);
    quiesce();
    act(0, 0, 17'h10C); gap2(T.tRRD_S);     act(1, 0, 17'h10D);
    expect_clean("tRRD_S exactly met");

    // =====================================================================
    // tFAW -- a fifth ACT inside the rolling window
    // =====================================================================
    quiesce();
    act(0, 0, 17'h110); gap2(T.tRRD_S);
    act(1, 0, 17'h111); gap2(T.tRRD_S);
    act(2, 0, 17'h112); gap2(T.tRRD_S);
    act(3, 0, 17'h113); gap2(T.tFAW - 3*T.tRRD_S - 1);
    act(0, 1, 17'h114);
    expect_errors("5th ACT one clock inside tFAW", 1);
    quiesce();
    act(0, 0, 17'h110); gap2(T.tRRD_S);
    act(1, 0, 17'h111); gap2(T.tRRD_S);
    act(2, 0, 17'h112); gap2(T.tRRD_S);
    act(3, 0, 17'h113); gap2(T.tFAW - 3*T.tRRD_S);
    act(0, 1, 17'h114);
    expect_clean("5th ACT exactly on the tFAW boundary");

    // =====================================================================
    // tCCD_S / tCCD_L -- RD to RD across and within a bank group
    // =====================================================================
    quiesce();
    act(0, 0, 17'h120); gap2(T.tRCD); rd(0, 0, 0, 1'b0);
    gap2(T.tCCD_L - 1); rd(0, 0, 16, 1'b0);
    expect_errors("tCCD_L one clock short", 1);
    quiesce();
    act(0, 0, 17'h120); gap2(T.tRCD); rd(0, 0, 0, 1'b0);
    gap2(T.tCCD_L);     rd(0, 0, 16, 1'b0);
    expect_clean("tCCD_L exactly met");

    quiesce();
    act(0, 0, 17'h121); gap2(T.tRRD_S); act(1, 0, 17'h122);
    gap2(T.tRCD);       rd(0, 0, 0, 1'b0);
    gap2(T.tCCD_S - 1); rd(1, 0, 0, 1'b0);
    expect_errors("tCCD_S one clock short", 1);
    quiesce();
    act(0, 0, 17'h121); gap2(T.tRRD_S); act(1, 0, 17'h122);
    gap2(T.tRCD);       rd(0, 0, 0, 1'b0);
    gap2(T.tCCD_S);     rd(1, 0, 0, 1'b0);
    expect_clean("tCCD_S exactly met");

    // =====================================================================
    // tWTR_S / tWTR_L -- write data end to RD
    // =====================================================================
    quiesce();
    act(0, 0, 17'h130); gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWTR_L - 1); rd(0, 0, 16, 1'b0);
    expect_errors("tWTR_L one clock short", 1);
    quiesce();
    act(0, 0, 17'h130); gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWTR_L);     rd(0, 0, 16, 1'b0);
    expect_clean("tWTR_L exactly met");

    quiesce();
    act(0, 0, 17'h131); gap2(T.tRRD_S); act(1, 0, 17'h132);
    gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWTR_S - 1); rd(1, 0, 0, 1'b0);
    expect_errors("tWTR_S one clock short", 1);
    quiesce();
    act(0, 0, 17'h131); gap2(T.tRRD_S); act(1, 0, 17'h132);
    gap2(T.tRCD); wr(0, 0, 0, 1'b0);
    gapw(T.WL + T.BL/2 + T.tWTR_S);     rd(1, 0, 0, 1'b0);
    expect_clean("tWTR_S exactly met");

    // =====================================================================
    // tRTW -- read to write bus turnaround
    // =====================================================================
    quiesce();
    act(0, 0, 17'h140); gap2(T.tRCD); rd(0, 0, 0, 1'b0);
    gap2(T.tRTW - 1); wr(0, 0, 16, 1'b0);
    expect_errors("tRTW one clock short", 1);
    quiesce();
    act(0, 0, 17'h140); gap2(T.tRCD); rd(0, 0, 0, 1'b0);
    gap2(T.tRTW);     wr(0, 0, 16, 1'b0);
    expect_clean("tRTW exactly met");

    // =====================================================================
    // tPPD -- precharge to precharge
    // =====================================================================
    quiesce();
    act(0, 0, 17'h150); gap2(T.tRRD_S); act(1, 0, 17'h151);
    gap2(T.tRAS); pre_pb(0, 0); gap1(T.tPPD - 1); pre_pb(1, 0);
    expect_errors("tPPD one clock short", 1);
    quiesce();
    act(0, 0, 17'h150); gap2(T.tRRD_S); act(1, 0, 17'h151);
    gap2(T.tRAS); pre_pb(0, 0); gap1(T.tPPD); pre_pb(1, 0);
    expect_clean("tPPD exactly met");

    // =====================================================================
    // tRFC1 -- REFab to ACT, and tRFCsb -- REFsb to REFsb on the same bank
    // =====================================================================
    quiesce();
    ref_ab(); gap1(T.tRFC1 - 1); act(0, 0, 17'h160);
    expect_errors("tRFC1 one clock short", 1);
    quiesce();
    ref_ab(); gap1(T.tRFC1); act(0, 0, 17'h160);
    expect_clean("tRFC1 exactly met");

    quiesce();
    ref_sb(0); gap1(T.tRFCsb - 1); ref_sb(0);
    expect_errors("tRFCsb one clock short", 1);
    quiesce();
    ref_sb(0); gap1(T.tRFCsb); ref_sb(0);
    expect_clean("tRFCsb exactly met");

    // =====================================================================
    // RAS lockout on auto-precharge (4.3). The internal precharge an RDA
    // schedules waits for tRAS, not just for tRTP, so the bank is not
    // reusable until tRAS + tRP after the ACT even though RD + tRTP lands
    // earlier. A model that only tracks tRTP reads this sequence as legal.
    // =====================================================================
    // An ACT cannot show this on its own: tRC equals tRAS + tRP in this bin,
    // so it masks the difference. A REFab does show it, since REFab requires
    // every bank idle and the bank is still closing until tRAS expires.
    quiesce();
    act(0, 0, 17'h170); gap2(T.tRCD); rd(0, 0, 0, 1'b1);   // RDA
    gap2(T.tRAS - T.tRCD - 2); ref_ab();
    expect_errors("REFab while the RDA precharge is still held off by tRAS", 1);
    quiesce();
    act(0, 0, 17'h170); gap2(T.tRCD); rd(0, 0, 0, 1'b1);
    gap2(T.tRAS - T.tRCD + 2); ref_ab();
    expect_clean("REFab once the RDA precharge has completed");
    quiesce();
    act(0, 0, 17'h171); gap2(T.tRCD); rd(0, 0, 0, 1'b1);
    gap2(T.tRAS - T.tRCD + T.tRP); act(0, 0, 17'h172);
    expect_clean("RDA reopened at tRAS + tRP");

    // WRA closes on tWR from the end of the burst, which in this bin lands
    // well past tRAS.
    quiesce();
    act(0, 0, 17'h172); gap2(T.tRCD); wr(0, 0, 0, 1'b1);   // WRA
    gapw(T.WL + T.BL/2 + T.tWR + T.tRP - 1); act(0, 0, 17'h173);
    expect_errors("WRA reopened one clock inside tWR + tRP", 1);
    quiesce();
    act(0, 0, 17'h172); gap2(T.tRCD); wr(0, 0, 0, 1'b1);
    gapw(T.WL + T.BL/2 + T.tWR + T.tRP); act(0, 0, 17'h173);
    expect_clean("WRA reopened exactly at tWR + tRP");

    // =====================================================================
    // Burst length comes from MR0 (Table 26); CA5 only has a say in the two
    // on-the-fly modes (Table 241 NOTE 15).
    // =====================================================================
    quiesce();
    act(0, 0, 17'h180); gap2(T.tRCD);
    rd_bl(0, 0, 0, 1'b0, 1'b0);              // CA5 = L, MR0 still fixed BL16
    idle(2);
    chk_pass("fixed BL16 ignores CA5 = L", dut.rd_pend.nbeats == 16);
    expect_clean("fixed BL16 read is otherwise legal");

    quiesce();
    mrw(8'd0, {1'b0, rl_to_mr0(T.RL), BL_BC8_OTF});
    act(0, 0, 17'h181); gap2(T.tRCD);
    rd_bl(0, 0, 0, 1'b0, 1'b0);              // CA5 = L in BC8 OTF: BC8
    idle(2);
    chk_pass("BC8 OTF with CA5 = L runs 8 beats", dut.rd_pend.nbeats == 8);
    quiesce();
    act(0, 0, 17'h182); gap2(T.tRCD);
    rd_bl(0, 0, 0, 1'b0, 1'b1);              // CA5 = H: default BL16
    idle(2);
    chk_pass("BC8 OTF with CA5 = H runs 16 beats", dut.rd_pend.nbeats == 16);
    expect_clean("BC8 OTF reads are otherwise legal");

    // BL32 is x4 only and is not modelled; the MRW that selects it says so.
    quiesce();
    mrw(8'd0, {1'b0, rl_to_mr0(T.RL), BL_BL32});
    expect_errors("MR0 programmed for BL32 on a x16 device", 1);
    quiesce();
    act(0, 0, 17'h183); gap2(T.tRCD);
    rd_bl(0, 0, 0, 1'b0, 1'b0);
    idle(2);
    chk_pass("an unsupported BL32 falls back to 16 beats",
             dut.rd_pend.nbeats == 16);
    mrw(8'd0, {1'b0, rl_to_mr0(T.RL), BL_BL16});

    $display("=== tb_ddr5_timing: %0d failures ===", fails);
    if (fails == 0) $display("=== TIMING TEST PASSED ===");
    else            $display("=== TIMING TEST FAILED ===");
    $finish;
  end

  initial begin
    #400_000_000;
    $display("TIMEOUT");
    $finish;
  end

endmodule
