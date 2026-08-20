// ---------------------------------------------------------------------------
// ddr5_device.sv — behavioral DDR5 SDRAM device model (JESD79-5)
//
// Stage 1 scope: CA decode (Table 241), per-bank state machine, the full
// core timing-check matrix, mode registers, sparse storage, and the DQ/DQS
// read and write datapath. Refresh management, on-die ECC, power states and
// training arrive in later stages; the hooks they attach to are marked TODO.
//
// Timing philosophy: every check is an integer compare on a free-running CK
// counter. JEDEC's max(nCK, ns) floors are resolved once in ddr5_timing_pkg,
// so nothing here depends on simulator time resolution.
// ---------------------------------------------------------------------------
`timescale 1ps/1ps

module ddr5_device
  import ddr5_pkg::*;
  import ddr5_timing_pkg::*;
#(
  parameter int DQ_BITS   = 16,        // x4 / x8 / x16
  parameter int BG_BITS   = 2,         // 2 for x16, 3 for x4/x8
  parameter int BA_BITS   = 2,
  parameter int ROW_BITS  = 17,        // R0~R16 at 32 Gb
  parameter int COL_BITS  = 10,        // C0~C9 for x16, C0~C10 for x4
  parameter speed_bin_e SPEED_BIN = BIN_DDR5_4800B,
  parameter density_e   DENSITY   = DEN_32G,
  parameter bit         CHECK     = 1'b1,   // enable protocol/timing checks
  parameter bit         VERBOSE   = 1'b0,   // log every decoded command
  parameter string      DEV_NAME  = "DDR5",
  // Initialisation takes milliseconds of real time (tINIT3 alone is 4 ms).
  // INIT_FAST collapses the untimed waiting to something a simulation can
  // sit through, while still enforcing the ordering rules that matter.
  parameter bit         INIT_FAST = 1'b1,
  // Refresh-management personality. These are read-only, vendor-specific mode
  // register fields (JESD79-5 4.41), so they are parameters here and are
  // published through MR58 / MR59 for the controller to read with MRR.
  parameter bit         RFM_REQUIRED = 1'b1,
  parameter logic [3:0] RAAIMT_CODE  = 4'b1001,   // 72 normal / 36 FGR
  parameter logic [2:0] RAAMMT_CODE  = 3'b100,    // 4x RAAIMT
  parameter logic [1:0] RAADEC_CODE  = 2'b00      // REF decrements by RAAIMT
)(
  input  wire                      CK_t,
  input  wire                      CK_c,
  input  wire                      CS_n,
  input  wire [CA_BITS-1:0]        CA,
  input  wire                      RESET_n,
  inout  wire [DQ_BITS-1:0]        DQ,
  inout  wire                      DQS_t,
  inout  wire                      DQS_c,
  input  wire [(DQ_BITS/8)-1:0]    DM_n,
  output wire                      ALERT_n
);

  localparam int N_BG     = 1 << BG_BITS;
  localparam int N_BA     = 1 << BA_BITS;
  localparam int N_BANKS  = N_BG * N_BA;
  localparam int N_COL    = 1 << COL_BITS;
  localparam int MAX_BL   = 16;

  ddr5_timing_t T;
  initial T = get_timing(SPEED_BIN, DENSITY);

  // =========================================================================
  // Cycle counter — the time base for every check
  // =========================================================================
  longint unsigned ck_cnt;

  // Command-reference cycle. For a 2-cycle command JEDEC measures every
  // spacing from the FIRST CA cycle, but the model only has the full operand
  // set on the second, so execution reads cur_ck rather than ck_cnt.
  longint unsigned cur_ck;

  // =========================================================================
  // Storage — sparse, one entry per addressable column word
  // =========================================================================
  logic [DQ_BITS-1:0] mem [longint unsigned];

  function automatic longint unsigned mem_key(input int bank,
                                              input int row,
                                              input int col);
    return (longint'(bank) << (ROW_BITS + COL_BITS))
         | (longint'(row)  <<  COL_BITS)
         |  longint'(col);
  endfunction

  // =========================================================================
  // Mode registers
  // =========================================================================
  logic [OP_BITS-1:0] mr [N_MR];

  // Live views of the MR bits the core actually consumes
  int  cfg_RL, cfg_WL, cfg_BL;
  bit  cfg_2n_mode;
  bit  cfg_fgr_mode;          // MR4 OP[4]: 0 = tRFC1, 1 = tRFC2

  function automatic void refresh_mr_views();
    cfg_RL       = mr0_to_rl(mr[MR0][6:2]);
    cfg_WL       = cfg_RL - 2;                       // Table 26 NOTE 2
    case (mr[MR0][1:0])
      BL_BL16:     cfg_BL = 16;
      BL_BC8_OTF:  cfg_BL = 8;                       // OTF resolved per-command
      BL_BL32:     cfg_BL = 32;
      default:     cfg_BL = 16;
    endcase
    cfg_2n_mode  = mr[MR2][1];
    cfg_fgr_mode = mr[MR4][4];
    // RAAIMT and RAAMMT both halve/double with the refresh mode, so they have
    // to be re-derived whenever MR4 OP[4] moves.
    cfg_raaimt   = raaimt_of(mr[MR58][4:1], cfg_fgr_mode);
    cfg_raammt   = raammt_mult_of(mr[MR58][7:5], cfg_fgr_mode) * cfg_raaimt;
    cfg_raadec   = raadec_of(mr[MR59][7:6], cfg_raaimt);
  endfunction

  // =========================================================================
  // Bank state
  // =========================================================================
  bank_state_e     bank_st  [N_BANKS];
  int              open_row [N_BANKS];
  dev_state_e      dev_st;

  // Timestamps, all in CK counts. `NEVER` keeps first-command checks quiet.
  localparam longint unsigned NEVER = 64'h8000_0000_0000_0000;

  longint unsigned t_act    [N_BANKS];  // last ACT to this bank
  longint unsigned t_pre    [N_BANKS];  // last PRE of this bank
  longint unsigned t_rd     [N_BANKS];  // last RD  to this bank
  longint unsigned t_wr     [N_BANKS];  // last WR  to this bank
  longint unsigned t_ref_sb [N_BANKS];  // last REFsb/RFMsb on this bank

  longint unsigned t_act_bg [N_BG];     // last ACT in this bank group
  longint unsigned t_rd_bg  [N_BG];     // last RD  in this bank group
  longint unsigned t_wr_bg  [N_BG];     // last WR  in this bank group

  longint unsigned t_act_any, t_pre_any, t_rd_any, t_wr_any;
  longint unsigned t_wr_dend;           // end of the last write data burst
  longint unsigned t_rd_dend;           // end of the last read data burst
  longint unsigned t_ref_ab;            // last REFab / RFMab
  longint unsigned t_mrw, t_mrr;

  // tFAW: rolling window of the last 4 ACT times
  longint unsigned faw_q [4];
  int              faw_ptr;

  int  err_count;
  int  cmd_count;

  // ---- refresh management (JESD79-5 4.41) ----
  int              raa [N_BANKS];      // rolling accumulated ACT, per bank
  int              cfg_raaimt;
  int              cfg_raammt;
  int              cfg_raadec;
  bit              refi_flagged;       // tREFI already reported this interval

  // ---- initialisation ----
  longint unsigned t_reset_exit;       // ck_cnt when RESET_n went high
  longint unsigned t_cfg_ok;           // first cycle a config command is legal
  bit              init_mr13;          // MPC tDLLK/tCCD_L seen
  bit              init_dll_reset;     // MPC DLL RESET seen
  bit              init_zq_start;
  bit              init_zq_latch;

  // ---- ZQ calibration windows ----
  longint unsigned t_zq_start;         // ZQCal Start issued
  longint unsigned t_zq_latch;         // ZQCal Latch issued
  bit              zq_busy;            // inside tZQCAL
  bit              zq_latching;        // inside tZQLAT, CA must stay deselect

  // ---- power states ----
  longint unsigned t_pde, t_sre;
  longint unsigned t_pd_exit, t_sr_exit;

  // =========================================================================
  // Reporting
  // =========================================================================
  function automatic void viol(input string what, input string detail);
    if (!CHECK) return;
    err_count++;
    $display("%0t [%s] TIMING VIOLATION %s: %s (ck=%0d)",
             $time, DEV_NAME, what, detail, cur_ck);
  endfunction

  function automatic void prot(input string detail);
    if (!CHECK) return;
    err_count++;
    $display("%0t [%s] PROTOCOL ERROR: %s (ck=%0d)",
             $time, DEV_NAME, detail, cur_ck);
  endfunction

  // Check that `now - last >= req`, skipping the check if `last` is NEVER.
  function automatic void chk(input string name,
                              input longint unsigned last,
                              input int req,
                              input string ctx);
    if (!CHECK) return;
    if (last == NEVER) return;
    if ((cur_ck - last) < longint'(req))
      viol(name, $sformatf("%s: need %0d nCK, saw %0d", ctx, req,
                           int'(cur_ck - last)));
  endfunction

  // =========================================================================
  // Command capture — CA is SDR, sampled on the rising edge of CK_t
  // =========================================================================
  typedef struct {
    ddr5_cmd_e         cmd;
    int                bg, ba, bank;
    int                row, col;
    logic [3:0]        cstart;      // {C3,C2,C1,C0} for burst ordering
    bit                ap;          // auto precharge
    logic [MRA_BITS-1:0] mra;
    logic [OP_BITS-1:0]  op;
    int                bl;
  } decoded_t;

  // A cleared decode record. Cannot use '{default:0} because the enum field
  // would take an out-of-range implicit value.
  function automatic decoded_t d_clear();
    decoded_t z;
    z.cmd = CMD_DES; z.bg = 0; z.ba = 0; z.bank = 0;
    z.row = 0; z.col = 0; z.cstart = '0; z.ap = 1'b0;
    z.mra = '0; z.op = '0; z.bl = 16;
    return z;
  endfunction

  bit                    wait2;          // second cycle of a 2-cycle command
  ddr5_cmd_e             c1_cmd;
  logic [CA_BITS-1:0]    c1_ca;
  longint unsigned       c1_ck;

  // =========================================================================
  // Read / write burst scheduling
  // =========================================================================
  typedef struct {
    bit                 valid;
    longint unsigned    launch_ck;   // CK count at which beat 0 appears on DQ
    int                 nbeats;
    int                 bank, row;
    logic [3:0]         cstart;
    int                 col_base;
  } burst_t;

  burst_t rd_pend, wr_pend;

  bit                     rd_driving;
  int                     rd_beat;
  int                     rd_nbeats;
  logic [DQ_BITS-1:0]     rd_data [MAX_BL];
  logic [DQ_BITS-1:0]     dq_out;
  bit                     dqs_out;

  // Write capture is strobed by DQS, not CK: DDR5 write DQS is centre-aligned
  // to DQ, so sampling on DQS edges is both what the part does and the only
  // race-free way to hand data from a PHY model driving DQ on CK edges.
  bit                     wr_open;       // capture window, owned by the CK block
  longint unsigned        wr_close_ck;
  int                     wr_beat;       // owned by the DQS block

  assign DQ    = rd_driving ? dq_out  : {DQ_BITS{1'bz}};
  assign DQS_t = rd_driving ? dqs_out : 1'bz;
  assign DQS_c = rd_driving ? ~dqs_out : 1'bz;
  assign ALERT_n = 1'b1;   // TODO stage 2: CA parity / CRC / ECS error assert

  // =========================================================================
  // Reset / init
  // =========================================================================
  task automatic do_reset();
    int i;
    ck_cnt   = 0;
    dev_st   = DS_RESET;
    wait2    = 1'b0;
    err_count = 0;
    cmd_count = 0;
    rd_driving = 1'b0;  wr_open = 1'b0;  wr_was_open = 1'b0;
    wr_close_ck = 0;  wr_beat = 0;
    rd_pend.valid = 1'b0; wr_pend.valid = 1'b0;
    faw_ptr = 0;
    for (i = 0; i < 4; i++) faw_q[i] = NEVER;
    for (i = 0; i < N_MR; i++) mr[i] = '0;
    // Power-on defaults: BL16, RL 22 (MR0 = 0), normal refresh.
    for (i = 0; i < N_BANKS; i++) begin
      bank_st[i]  = BS_IDLE;
      open_row[i] = -1;
      t_act[i] = NEVER; t_pre[i] = NEVER; t_rd[i] = NEVER;
      t_wr[i]  = NEVER; t_ref_sb[i] = NEVER;
    end
    for (i = 0; i < N_BG; i++) begin
      t_act_bg[i] = NEVER; t_rd_bg[i] = NEVER; t_wr_bg[i] = NEVER;
    end
    t_act_any = NEVER; t_pre_any = NEVER; t_rd_any = NEVER; t_wr_any = NEVER;
    t_wr_dend = NEVER; t_rd_dend = NEVER; t_ref_ab = NEVER;
    t_mrw = NEVER; t_mrr = NEVER;
    // MR58 / MR59 are read only and describe this part's refresh-management
    // personality. Publish them so an MRR returns what the parameters say.
    mr[MR58] = {RAAMMT_CODE, RAAIMT_CODE, RFM_REQUIRED};
    mr[MR59] = {RAADEC_CODE, 6'b0};
    refresh_mr_views();

    for (i = 0; i < N_BANKS; i++) raa[i] = 0;
    refi_flagged   = 1'b0;
    t_reset_exit   = NEVER;
    t_cfg_ok       = NEVER;
    init_mr13      = 1'b0;
    init_dll_reset = 1'b0;
    init_zq_start  = 1'b0;
    init_zq_latch  = 1'b0;
    t_zq_start     = NEVER;
    t_zq_latch     = NEVER;
    zq_busy        = 1'b0;
    zq_latching    = 1'b0;
    t_pde          = NEVER;
    t_sre          = NEVER;
    t_pd_exit      = NEVER;
    t_sr_exit      = NEVER;
    dev_st         = DS_RESET;
  endtask

  initial begin do_reset(); cur_ck = 0; dqs_out = 1'b0; end

  always @(negedge RESET_n) do_reset();

  // =========================================================================
  // Bank helpers
  // =========================================================================
  function automatic int bank_of(input int bg, input int ba);
    return bg * N_BA + ba;
  endfunction

  task automatic open_bank(input int bank, input int row);
    bank_st[bank]  = BS_ACTIVE;
    open_row[bank] = row;
  endtask

  task automatic close_bank(input int bank);
    bank_st[bank]  = BS_IDLE;
    open_row[bank] = -1;
  endtask

  // =========================================================================
  // Timing checks per command class
  // =========================================================================
  task automatic check_act(input int bank, input int bg);
    int i, n_in_window;
    chk("tRC",   t_act[bank], T.tRC,   $sformatf("ACT->ACT bank %0d", bank));
    chk("tRP",   t_pre[bank], T.tRP,   $sformatf("PRE->ACT bank %0d", bank));
    chk("tRRD_L", t_act_bg[bg], T.tRRD_L, $sformatf("ACT->ACT BG %0d", bg));
    chk("tRRD_S", t_act_any,    T.tRRD_S, "ACT->ACT any BG");
    chk("tRFC1", t_ref_ab, cfg_fgr_mode ? T.tRFC2 : T.tRFC1, "REFab->ACT");
    chk("tRFCsb", t_ref_sb[bank], T.tRFCsb, $sformatf("REFsb->ACT bank %0d", bank));

    // tFAW: no more than 4 ACT inside a rolling tFAW window
    if (CHECK) begin
      n_in_window = 0;
      for (i = 0; i < 4; i++)
        if (faw_q[i] != NEVER && (cur_ck - faw_q[i]) < longint'(T.tFAW))
          n_in_window++;
      if (n_in_window >= 4)
        viol("tFAW", $sformatf("5th ACT inside %0d nCK window", T.tFAW));
    end

    if (bank_st[bank] != BS_IDLE)
      prot($sformatf("ACT to bank %0d which is not precharged (state %s)",
                     bank, bank_st[bank].name()));
  endtask

  task automatic check_cas(input int bank, input int bg, input bit is_wr);
    chk("tRCD", t_act[bank], T.tRCD, $sformatf("ACT->CAS bank %0d", bank));

    if (is_wr) begin
      chk("tCCD_L_WR", t_wr_bg[bg], T.tCCD_L_WR, $sformatf("WR->WR BG %0d", bg));
      chk("tCCD_S",    t_wr_any,    T.tCCD_S,    "WR->WR any BG");
      // Read-to-write turnaround is a bus-direction constraint, not per bank.
      chk("tRTW",      t_rd_any,    T.tRTW,      "RD->WR bus turnaround");
    end
    else begin
      chk("tCCD_L", t_rd_bg[bg], T.tCCD_L, $sformatf("RD->RD BG %0d", bg));
      chk("tCCD_S", t_rd_any,    T.tCCD_S, "RD->RD any BG");
      // Write-to-read is measured from the END of the write data burst.
      if (t_wr_dend != NEVER) begin
        if (t_wr_bg[bg] != NEVER && t_wr_bg[bg] >= t_wr_dend - longint'(cfg_WL + T.BL/2))
          chk("tWTR_L", t_wr_dend, T.tWTR_L, $sformatf("WR->RD BG %0d", bg));
        else
          chk("tWTR_S", t_wr_dend, T.tWTR_S, "WR->RD any BG");
      end
    end

    if (bank_st[bank] != BS_ACTIVE)
      prot($sformatf("%s to bank %0d with no open row (state %s)",
                     is_wr ? "WR" : "RD", bank, bank_st[bank].name()));
  endtask

  task automatic check_pre(input int bank);
    chk("tRAS", t_act[bank], T.tRAS, $sformatf("ACT->PRE bank %0d", bank));
    chk("tRTP", t_rd[bank],  T.tRTP, $sformatf("RD->PRE bank %0d", bank));
    chk("tPPD", t_pre_any,   T.tPPD, "PRE->PRE");
    // tWR runs from the end of the write data burst, not from the WR command.
    if (t_wr[bank] != NEVER && t_wr_dend != NEVER && t_wr_dend >= t_wr[bank])
      chk("tWR", t_wr_dend, T.tWR, $sformatf("write recovery bank %0d", bank));
  endtask

  task automatic check_ref_all();
    int i;
    chk(cfg_fgr_mode ? "tRFC2" : "tRFC1", t_ref_ab,
        cfg_fgr_mode ? T.tRFC2 : T.tRFC1, "REF/RFM -> REFab");
    for (i = 0; i < N_BANKS; i++)
      if (bank_st[i] != BS_IDLE)
        prot($sformatf("REFab with bank %0d not precharged", i));
  endtask

  // =========================================================================
  // Initialisation (JESD79-5 3.3.1)
  //
  // The model does not police the analogue part of the ramp; it enforces what
  // a controller can actually get wrong: how long it must wait before the
  // first configuration command, which commands are legal while configuring,
  // and the mandatory MPC ordering
  //     MR13 (tDLLK/tCCD_L) -> DLL RESET -> ZQCal Start -> ZQCal Latch
  // before any training mode is entered.
  // =========================================================================
  function automatic int init_wait_ck();
    // tINIT3 + tINIT4 + tINIT5 + tXPR. INIT_FAST keeps the ordering rules but
    // shortens the untimed waiting so a testbench can reach normal operation.
    if (INIT_FAST) return 64;
    return T.tINIT3 + T.tINIT4 + T.tINIT5 + T.tXPR;
  endfunction

  function automatic bit is_config_cmd(input ddr5_cmd_e c);
    case (c)
      CMD_MRW, CMD_MRR, CMD_MPC, CMD_VREFCA, CMD_VREFCS,
      CMD_NOP, CMD_DES: return 1'b1;
      default:          return 1'b0;
    endcase
  endfunction

  // Gate every command on the device state it arrives in. Returns 0 if the
  // command must not be executed.
  function automatic bit check_cmd_legal(input ddr5_cmd_e c);
    // The CA bus must hold deselect for the whole of tZQLAT so the DRAM can
    // update its CA ODT calibration (4.23.1). Anything arriving with CS_n low
    // inside that window breaks it, NOP included.
    if (zq_latching) begin
      prot($sformatf("%s issued during tZQLAT: CA must stay deselect",
                     cmd_name(c)));
      return 1'b0;
    end

    case (dev_st)
      DS_RESET: begin
        prot($sformatf("%s issued before RESET_n de-asserted", cmd_name(c)));
        return 1'b0;
      end

      DS_INIT: begin
        if (!is_config_cmd(c)) begin
          prot($sformatf("%s is not legal during init: only MRR/MRW/MPC/VrefCA are allowed before training completes", cmd_name(c)));
          return 1'b0;
        end
        if (t_cfg_ok != NEVER && ck_cnt < t_cfg_ok) begin
          prot($sformatf("%s issued %0d nCK after reset exit, init/tXPR window needs %0d", cmd_name(c), int'(ck_cnt - t_reset_exit), init_wait_ck()));
          return 1'b0;
        end
        return 1'b1;
      end

      DS_POWER_DOWN: begin
        if (c != CMD_PDX) begin
          prot($sformatf("%s issued in power-down; only PDX exits",
                         cmd_name(c)));
          return 1'b0;
        end
        return 1'b1;
      end

      DS_SELF_REFRESH: begin
        // Self-refresh exit is any CS_n assertion; everything else in that
        // state would be a command the DRAM cannot see.
        return 1'b1;
      end

      default: return 1'b1;
    endcase
  endfunction

  // =========================================================================
  // Refresh management -- RAA counters (JESD79-5 4.41)
  //
  // Each ACT adds one to the target bank's rolling accumulated ACT count. REF
  // takes RAADEC off it, RFM takes RAAIMT off it, both flooring at zero. Once
  // a bank reaches RAAMMT no further ACT to it is allowed until a REF or RFM
  // brings it back down -- that last rule is the one a scheduler breaks.
  // =========================================================================
  task automatic raa_decrement(input int bank, input int amount);
    raa[bank] = (raa[bank] > amount) ? (raa[bank] - amount) : 0;
  endtask

  task automatic raa_decrement_all(input int amount);
    for (int i = 0; i < N_BANKS; i++) raa_decrement(i, amount);
  endtask

  task automatic raa_decrement_sb(input int ba, input int amount);
    for (int i = 0; i < N_BG; i++) raa_decrement(bank_of(i, ba), amount);
  endtask

  function automatic bit cfg_rfm_required();
    return mr[MR58][0];
  endfunction

  function automatic bit raa_blocks_act(input int bank);
    if (!cfg_rfm_required()) return 1'b0;
    if (cfg_raammt <= 0)     return 1'b0;
    return (raa[bank] >= cfg_raammt);
  endfunction

  // =========================================================================
  // tREFI. The interval between two REFab may be stretched to 5 x tREFI1 in
  // normal mode, 9 x tREFI2 in FGR (4.13.3). Beyond that, retention is not
  // guaranteed, so the model reports once per missed interval rather than
  // every cycle.
  // =========================================================================
  function automatic int refi_limit();
    return (cfg_fgr_mode ? 9 : 5) * (cfg_fgr_mode ? T.tREFI/2 : T.tREFI);
  endfunction

  task automatic check_refi();
    if (!CHECK) return;
    if (dev_st != DS_NORMAL) return;      // the clock may legitimately be idle
    if (t_ref_ab == NEVER)   return;
    if (refi_flagged)        return;
    if ((ck_cnt - t_ref_ab) > longint'(refi_limit())) begin
      refi_flagged = 1'b1;
      err_count++;
      $display("%0t [%s] TIMING VIOLATION tREFI: %0d nCK since last REFab, limit %0d (%0d x tREFI)", $time, DEV_NAME, int'(ck_cnt - t_ref_ab), refi_limit(), cfg_fgr_mode ? 9 : 5);
    end
  endtask

  // A command that follows a power-down or self-refresh exit has to clear
  // tXP / tXS first. chk() skips whichever exit has not happened.
  task automatic check_exit_windows(input ddr5_cmd_e c);
    if (c == CMD_PDX || c == CMD_NOP || c == CMD_DES) return;
    chk("tXP", t_pd_exit, T.tXP, "power-down exit -> command");
    chk("tXS", t_sr_exit, T.tXS, "self-refresh exit -> command");
  endtask

  // =========================================================================
  // Command execution
  // =========================================================================
  task automatic do_act(input decoded_t d);
    check_act(d.bank, d.bg);
    if (d.row >= (1 << ROW_BITS))
      prot($sformatf("ACT row %0d exceeds R0~R%0d", d.row, ROW_BITS-1));
    if (raa_blocks_act(d.bank))
      prot($sformatf("ACT to bank %0d with RAA=%0d at RAAMMT=%0d: a REF or RFM must run first", d.bank, raa[d.bank], cfg_raammt));
    raa[d.bank] = raa[d.bank] + 1;
    open_bank(d.bank, d.row);
    t_act[d.bank]  = cur_ck;
    t_act_bg[d.bg] = cur_ck;
    t_act_any      = cur_ck;
    faw_q[faw_ptr] = cur_ck;
    faw_ptr        = (faw_ptr + 1) % 4;
  endtask

  task automatic do_read(input decoded_t d);
    int beat, off, col, row;
    longint unsigned k;
    check_cas(d.bank, d.bg, 1'b0);
    row = open_row[d.bank];
    if (d.col >= N_COL)
      prot($sformatf("RD column %0d exceeds C0~C%0d", d.col, COL_BITS-1));
    // Pre-fetch the burst now; the DQ pins present it RL cycles later.
    for (beat = 0; beat < d.bl; beat++) begin
      off = burst_offset_rd(beat, d.cstart, d.bl);
      col = {d.col[COL_BITS-1:4], off[3:0]};
      k   = mem_key(d.bank, row, col);
      rd_data[beat] = mem.exists(k) ? mem[k] : {DQ_BITS{1'bx}};
    end
    rd_pend.valid     = 1'b1;
    rd_pend.launch_ck = cur_ck + longint'(cfg_RL);
    rd_pend.nbeats    = d.bl;
    t_rd[d.bank]  = cur_ck;
    t_rd_bg[d.bg] = cur_ck;
    t_rd_any      = cur_ck;
    t_rd_dend     = cur_ck + longint'(cfg_RL) + longint'(d.bl/2);
    if (d.ap) begin
      // RDA: internal precharge starts tRTP after the read.
      bank_st[d.bank] = BS_PRECHARGING;
      t_pre[d.bank]   = cur_ck + longint'(T.tRTP);
      t_pre_any       = t_pre[d.bank];
    end
  endtask

  task automatic do_write(input decoded_t d);
    check_cas(d.bank, d.bg, 1'b1);
    if (d.col >= N_COL)
      prot($sformatf("WR column %0d exceeds C0~C%0d", d.col, COL_BITS-1));
    wr_pend.valid     = 1'b1;
    wr_pend.launch_ck = cur_ck + longint'(cfg_WL);
    wr_pend.nbeats    = d.bl;
    wr_pend.bank      = d.bank;
    wr_pend.row       = open_row[d.bank];
    wr_pend.cstart    = d.cstart;
    wr_pend.col_base  = d.col;
    t_wr[d.bank]  = cur_ck;
    t_wr_bg[d.bg] = cur_ck;
    t_wr_any      = cur_ck;
    t_wr_dend     = cur_ck + longint'(cfg_WL) + longint'(d.bl/2);
    if (d.ap) begin
      bank_st[d.bank] = BS_PRECHARGING;
      t_pre[d.bank]   = t_wr_dend + longint'(T.tWR);
      t_pre_any       = t_pre[d.bank];
    end
  endtask

  task automatic do_precharge(input decoded_t d, input ddr5_cmd_e which);
    int i, b;
    case (which)
      CMD_PREpb: begin
        check_pre(d.bank);
        close_bank(d.bank);
        t_pre[d.bank] = cur_ck;
      end
      CMD_PREab: begin
        for (i = 0; i < N_BANKS; i++) if (bank_st[i] != BS_IDLE) begin
          check_pre(i);
          close_bank(i);
          t_pre[i] = cur_ck;
        end
      end
      CMD_PREsb: begin
        // Same bank address in every bank group.
        for (i = 0; i < N_BG; i++) begin
          b = bank_of(i, d.ba);
          if (bank_st[b] != BS_IDLE) begin
            check_pre(b);
            close_bank(b);
            t_pre[b] = cur_ck;
          end
        end
      end
      default: ;
    endcase
    t_pre_any = cur_ck;
  endtask

  task automatic do_refresh(input decoded_t d, input ddr5_cmd_e which);
    int i, b, trfc;
    trfc = cfg_fgr_mode ? T.tRFC2 : T.tRFC1;
    case (which)
      CMD_REFab: begin
        check_ref_all();
        raa_decrement_all(cfg_raadec);
        t_ref_ab     = cur_ck;
        refi_flagged = 1'b0;
      end

      CMD_RFMab: begin
        // A part that does not require refresh management ignores RFM (4.41).
        if (!cfg_rfm_required()) return;
        chk("tRFM1", t_ref_ab, cfg_fgr_mode ? T.tRFM2 : T.tRFM1,
            "REF/RFM -> RFMab");
        for (i = 0; i < N_BANKS; i++)
          if (bank_st[i] != BS_IDLE)
            prot($sformatf("RFMab with bank %0d not precharged", i));
        raa_decrement_all(cfg_raaimt);
        t_ref_ab = cur_ck;
      end

      CMD_REFsb: begin
        for (i = 0; i < N_BG; i++) begin
          b = bank_of(i, d.ba);
          if (bank_st[b] != BS_IDLE)
            prot($sformatf("REFsb with bank %0d not precharged", b));
          chk("tRFCsb", t_ref_sb[b], T.tRFCsb,
              $sformatf("REFsb -> REFsb bank %0d", b));
          t_ref_sb[b] = cur_ck;
        end
        raa_decrement_sb(d.ba, cfg_raadec);
      end

      CMD_RFMsb: begin
        if (!cfg_rfm_required()) return;
        for (i = 0; i < N_BG; i++) begin
          b = bank_of(i, d.ba);
          if (bank_st[b] != BS_IDLE)
            prot($sformatf("RFMsb with bank %0d not precharged", b));
          chk("tRFMsb", t_ref_sb[b], T.tRFMsb,
              $sformatf("REF/RFM -> RFMsb bank %0d", b));
          t_ref_sb[b] = cur_ck;
        end
        raa_decrement_sb(d.ba, cfg_raaimt);
      end

      default: ;
    endcase
  endtask

  task automatic do_mrw(input decoded_t d);
    chk("tMRW", t_mrw, T.tMRW, "MRW->MRW");
    chk("tMRD", t_mrr, T.tMRD, "MRR->MRW");
    mr[int'(d.mra)] = d.op;
    refresh_mr_views();
    t_mrw = cur_ck;
    if (VERBOSE) $display("%0t [%s] MRW MR%0d <= 0x%02h", $time, DEV_NAME,
                          int'(d.mra), d.op);
  endtask

  task automatic do_mrr(input decoded_t d);
    int i;
    chk("tMRR", t_mrr, T.tMRR, "MRR->MRR");
    // MRR returns the register value on DQ, RL cycles later, replicated over
    // the burst (JESD79-5 4.5). Model it as a normal read burst.
    for (i = 0; i < MAX_BL; i++)
      rd_data[i] = {{(DQ_BITS-OP_BITS){1'b0}}, mr[int'(d.mra)]};
    rd_pend.valid     = 1'b1;
    rd_pend.launch_ck = cur_ck + longint'(cfg_RL);
    rd_pend.nbeats    = 16;
    t_mrr     = cur_ck;
    t_rd_any  = cur_ck;
    t_rd_dend = cur_ck + longint'(cfg_RL) + 8;
  endtask

  task automatic do_mpc(input decoded_t d);
    mpc_field_e f;
    f = mpc_class(d.op);

    if (f == MPCF_TDLLK_TCCDL) begin
      // MPC "Configure tDLLK/tCCD_L" writes MR13's shadow; it takes effect on
      // the next DLL RESET or SRE with CA9 low (Table 290 NOTE 11).
      mr[MR13]  = {4'b0, d.op[3:0]};
      init_mr13 = 1'b1;
      return;
    end

    if (f == MPCF_RESERVED) begin
      prot($sformatf("MPC reserved opcode 0x%02h", d.op));
      return;
    end

    if (f != MPCF_EXACT) return;   // RTT / PDA fields: stage 3

    case (d.op)
      MPC_SET_2N:      mr[MR2][1] = 1'b1;
      MPC_SET_1N:      mr[MR2][1] = 1'b0;

      MPC_DLL_RESET: begin
        if (dev_st == DS_INIT && !init_mr13)
          prot("DLL RESET before the MPC that sets MR13 tDLLK/tCCD_L (3.3.1 step 7)");
        init_dll_reset = 1'b1;
      end

      MPC_ZQCAL_START: begin
        if (dev_st == DS_INIT && !init_dll_reset)
          prot("ZQCal Start before MPC DLL RESET (3.3.1 step 7)");
        if (zq_busy)
          prot("ZQCal Start while tZQCAL is still running (4.23.1)");
        zq_busy       = 1'b1;
        t_zq_start    = cur_ck;
        init_zq_start = 1'b1;
      end

      MPC_ZQCAL_LATCH: begin
        if (!init_zq_start)
          prot("ZQCal Latch with no preceding ZQCal Start");
        else if (zq_busy)
          chk("tZQCAL", t_zq_start, T.tZQCAL, "ZQCal Start -> ZQCal Latch");
        zq_latching   = 1'b1;
        t_zq_latch    = cur_ck;
        init_zq_latch = 1'b1;
      end

      MPC_ENTER_CA_TRAIN, MPC_ENTER_CS_TRAIN: begin
        if (!init_zq_latch)
          prot($sformatf("%s entered before ZQCal completed (3.3.1 step 7)",
                         d.op == MPC_ENTER_CA_TRAIN ? "CA training"
                                                    : "CS training"));
        dev_st = (d.op == MPC_ENTER_CA_TRAIN) ? DS_CA_TRAINING
                                              : DS_CS_TRAINING;
      end

      MPC_EXIT_CS_TRAIN: dev_st = DS_INIT;

      default: ;   // TODO stage 4: PDA enumerate/select, Vref apply, DFE taps
    endcase
    refresh_mr_views();
  endtask

  // =========================================================================
  // CA bus sampling
  // =========================================================================
  decoded_t d;

  always @(CK_t) begin
    ddr5_cmd_e c;
    int        off, col;
    longint unsigned k;

    if (CK_t && RESET_n) begin
      ck_cnt = ck_cnt + 1;

      // ---- reset exit opens the configuration phase ----
      if (dev_st == DS_RESET) begin
        dev_st       = DS_INIT;
        t_reset_exit = ck_cnt;
        t_cfg_ok     = ck_cnt + longint'(init_wait_ck());
      end

      // ---- ZQ calibration windows close ----
      if (zq_busy && (ck_cnt - t_zq_start) >= longint'(T.tZQCAL))
        zq_busy = 1'b0;
      if (zq_latching && (ck_cnt - t_zq_latch) >= longint'(T.tZQLAT)) begin
        zq_latching = 1'b0;
        // Calibration completing is what releases the part from configuration
        // into normal operation (3.3.1 step 9).
        if (dev_st == DS_INIT && init_zq_latch) begin
          dev_st = DS_NORMAL;
          if (VERBOSE)
            $display("%0t [%s] initialisation complete", $time, DEV_NAME);
        end
      end

      check_refi();

      if (wait2) begin
        cur_ck = c1_ck;      // spacing is measured from the first CA cycle
        // ---- second cycle of a 2-cycle command ----
        wait2 = 1'b0;
        d = d_clear();
        d.cmd = c1_cmd;
        d.bl  = 16;

        // NOTE 11: a 2-cycle command with no ODT control is abandoned if CS_n
        // is low again on the second cycle.
        if (!CS_n && (c1_cmd == CMD_ACT || c1_cmd == CMD_MRW ||
                      c1_cmd == CMD_WRP)) begin
          prot($sformatf("%s aborted: CS_n low on 2nd cycle",
                         cmd_name(c1_cmd)));
        end
        else begin
          case (c1_cmd)
            CMD_ACT: begin
              d.bg   = int'(c1_ca[8 +: BG_BITS]);
              d.ba   = int'(c1_ca[6 +: BA_BITS]);
              d.bank = bank_of(d.bg, d.ba);
              // R0~R3 on cycle 1 CA[5:2], R4~R17 on cycle 2 CA[13:0]
              d.row  = int'({CA[ROW_BITS-5:0], c1_ca[5:2]});
              do_act(d);
            end
            CMD_WR, CMD_WRP: begin
              d.bg   = int'(c1_ca[8 +: BG_BITS]);
              d.ba   = int'(c1_ca[6 +: BA_BITS]);
              d.bank = bank_of(d.bg, d.ba);
              // C3~C10 on cycle 2 CA[8:1]; C2~C0 are not transferred for WR.
              d.col  = int'({CA[8:1], 3'b000});
              d.cstart = 4'b0000;
              d.ap   = (CA[10] == 1'b0);          // CA10 = AP (L = auto-pre)
              d.bl   = (c1_ca[5] == 1'b0) ? 8 : 16;  // CA5 BL* on cycle 1
              d.cmd  = d.ap ? CMD_WRA : CMD_WR;
              do_write(d);
            end
            CMD_RD: begin
              d.bg   = int'(c1_ca[8 +: BG_BITS]);
              d.ba   = int'(c1_ca[6 +: BA_BITS]);
              d.bank = bank_of(d.bg, d.ba);
              // C2~C10 on cycle 2 CA[8:0]
              d.col    = int'({CA[8:0], 2'b00});
              d.cstart = {CA[1], CA[0], 2'b00};   // {C3,C2,x,x}
              d.ap     = (CA[10] == 1'b0);
              d.bl     = (c1_ca[5] == 1'b0) ? 8 : 16;
              d.cmd    = d.ap ? CMD_RDA : CMD_RD;
              do_read(d);
            end
            CMD_MRW: begin
              d.mra = c1_ca[5 +: MRA_BITS];
              d.op  = CA[0 +: OP_BITS];
              if (CA[10] == 1'b0) do_mrw(d);      // CW=L: execute (NOTE 13)
            end
            CMD_MRR: begin
              d.mra = c1_ca[5 +: MRA_BITS];
              do_mrr(d);
            end
            default: ;
          endcase
          cmd_count++;
          if (VERBOSE)
            $display("%0t [%s] ck=%0d %s bank=%0d row=%0d col=%0d bl=%0d ap=%0b",
                     $time, DEV_NAME, ck_cnt, cmd_name(d.cmd), d.bank, d.row,
                     d.col, d.bl, d.ap);
        end
      end
      else if (!CS_n) begin
        // ---- first (or only) cycle ----
        cur_ck = ck_cnt;
        c = decode_cmd1(CA);
        if (c == CMD_NOP && dev_st == DS_POWER_DOWN) c = CMD_PDX;

        // Self-refresh exit is signalled by asserting CS_n, not by a command
        // encoding: the assertion itself wakes the part and is consumed by it.
        if (dev_st == DS_SELF_REFRESH) begin
          chk("tCKSRE", t_sre, T.tCKSRE, "SRE -> self-refresh exit");
          t_sr_exit = ck_cnt;
          dev_st    = DS_NORMAL;
          if (VERBOSE)
            $display("%0t [%s] self-refresh exit", $time, DEV_NAME);
        end
        else if (!check_cmd_legal(c)) begin
          // rejected: nothing executes, and a two-cycle command does not arm
        end
        else begin
        check_exit_windows(c);
        if (is_two_cycle(c)) begin
          c1_cmd = c;
          c1_ca  = CA;
          c1_ck  = ck_cnt;
          wait2  = 1'b1;
        end
        else begin
          d = d_clear();
          d.cmd = c;
          d.bl  = 16;
          d.bg  = int'(CA[8 +: BG_BITS]);
          d.ba  = int'(CA[6 +: BA_BITS]);
          d.bank = bank_of(d.bg, d.ba);
          d.op  = CA[5 +: OP_BITS];

          case (c)
            CMD_PREab, CMD_PREsb, CMD_PREpb: do_precharge(d, c);
            CMD_REFab, CMD_REFsb,
            CMD_RFMab, CMD_RFMsb:            do_refresh(d, c);
            CMD_MPC:                         do_mpc(d);
            CMD_SRE, CMD_SREF: begin
              // Self refresh needs every bank precharged; the DRAM refuses to
              // hold an open row across it.
              for (int i = 0; i < N_BANKS; i++)
                if (bank_st[i] != BS_IDLE)
                  prot($sformatf("SRE with bank %0d not precharged", i));
              chk("tRFC1", t_ref_ab, cfg_fgr_mode ? T.tRFC2 : T.tRFC1,
                  "REFab -> SRE");
              t_sre  = cur_ck;
              dev_st = DS_SELF_REFRESH;
            end
            CMD_PDE: begin
              t_pde  = cur_ck;
              dev_st = DS_POWER_DOWN;
            end
            CMD_PDX: begin
              chk("tCPDED", t_pde, T.tCPDED, "PDE -> PDX");
              t_pd_exit = cur_ck;
              dev_st    = DS_NORMAL;
            end
            CMD_VREFCA, CMD_VREFCS: ;        // TODO stage 3: Vref shadow regs
            CMD_NOP, CMD_DES: ;
            CMD_RFU: prot($sformatf("RFU command encoding CA=0x%04h", CA));
            default: ;
          endcase

          if (c != CMD_NOP && c != CMD_DES) begin
            cmd_count++;
            if (VERBOSE)
              $display("%0t [%s] ck=%0d %s bank=%0d", $time, DEV_NAME,
                       ck_cnt, cmd_name(c), d.bank);
          end
        end
        end
      end

      // ---- retire pending precharges whose tRP window has opened ----
      for (int i = 0; i < N_BANKS; i++)
        if (bank_st[i] == BS_PRECHARGING && ck_cnt >= t_pre[i])
          close_bank(i);

      // ---- launch bursts whose RL / WL has elapsed ----
      if (rd_pend.valid && ck_cnt == rd_pend.launch_ck) begin
        rd_driving    = 1'b1;
        rd_beat       = 0;
        rd_nbeats     = rd_pend.nbeats;
        rd_pend.valid = 1'b0;
      end
      if (wr_pend.valid && ck_cnt == wr_pend.launch_ck) begin
        wr_open     = 1'b1;
        // Hold the window a little past the burst so a late DQS edge still
        // lands; the beat counter, not the window, terminates the capture.
        wr_close_ck = ck_cnt + longint'(wr_pend.nbeats/2) + 2;
      end
      if (wr_open && ck_cnt >= wr_close_ck) begin
        wr_open       = 1'b0;
        wr_pend.valid = 1'b0;
      end
    end  // rising edge, out of reset

    // -----------------------------------------------------------------------
    // DQ / DQS datapath — one beat per CK edge, two beats per tCK.
    // Reads drive DQS edge-aligned with the data, as DDR5 does. Writes are
    // captured on DQS in the block below.
    // TODO stage 4: enforce read/write preamble and postamble length
    // (tRPRE / tWPRE, MR8) rather than just tolerating the lead.
    // -----------------------------------------------------------------------
    if (RESET_n) begin
      if (rd_driving) begin
        if (rd_beat < rd_nbeats) begin
          dq_out  = rd_data[rd_beat];
          dqs_out = ~dqs_out;
          rd_beat = rd_beat + 1;
        end
        else rd_driving = 1'b0;
      end
    end
  end

  // =========================================================================
  // Write data capture — one beat per DQS edge while the window is open.
  // Any DQS edges before the window (the write preamble, tWPRE) are ignored
  // by construction, because the window opens exactly at WL.
  // =========================================================================
  bit wr_was_open;

  always @(posedge DQS_t or negedge DQS_t) begin
    int off, col;
    longint unsigned k;
    if (wr_open && RESET_n) begin
      if (!wr_was_open) begin
        wr_beat     = 0;
        wr_was_open = 1'b1;
      end
      if (wr_beat < wr_pend.nbeats) begin
        if (DM_n === {(DQ_BITS/8){1'b1}}) begin   // DM_n low masks the beat
          off = burst_offset_wr(wr_beat, wr_pend.cstart, wr_pend.nbeats);
          col = {wr_pend.col_base[COL_BITS-1:4], off[3:0]};
          k   = mem_key(wr_pend.bank, wr_pend.row, col);
          mem[k] = DQ;
        end
        wr_beat = wr_beat + 1;
      end
    end
    else wr_was_open = 1'b0;
  end

  // =========================================================================
  // Backdoor access for testbenches
  // =========================================================================
  task automatic backdoor_write(input int bank, input int row, input int col,
                                input logic [DQ_BITS-1:0] data);
    mem[mem_key(bank, row, col)] = data;
  endtask

  function automatic logic [DQ_BITS-1:0] backdoor_read(input int bank,
                                                       input int row,
                                                       input int col);
    longint unsigned k;
    k = mem_key(bank, row, col);
    return mem.exists(k) ? mem[k] : {DQ_BITS{1'bx}};
  endfunction

  function automatic int error_count();
    return err_count;
  endfunction

endmodule
