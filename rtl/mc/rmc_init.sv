// rmc_init.sv
// DDR5 initialization sequencer, v1. See docs/init_v1_contract.md.
//
// SCOPE: functional RTL / simulation bring-up of unbuffered DDR5 DIMMs. There is NO TRAINING (CS,
// CA, write levelling, read), so this is not sufficient to run real DRAM at speed. No RDIMM/RCD,
// no MRR, no frequency change, no stable-power re-init.
//
// The controller owns DRAM initialization. The PHY initialises only itself, then raises
// dfi_init_complete, meaning "ready to pass the controller's DRAM initialization through". It must
// not issue DRAM commands or train the DRAM.
//
// One instance serves all channels (a DIMM shares RESET_n): outputs are identical per channel and
// every channel's dfi_init_complete is required.
//
//   IDLE -> PHY_START -> PHY_REL -> CS_LOW -> RST_REL -> CS_HIGH -> NOP -> XPR
//        -> { CFG_ISSUE -> CFG_WAIT } per step, per rank -> DONE
//   steps: MPC tCCD_L/tDLLK, MPC DLL RESET, MPC ZQCal Start, MPC ZQCal Latch, MRW x mr_count
//
// ERRORS (-> ERROR, left only by mreset; init_done never rises; DRAM held in reset, CS_n high):
//   err_cfg         a timing value is 0 or mr_count > MR_N when init_kick arrives
//   err_phy_timeout dfi_init_complete (all channels) not seen within t_phy_timeout. dfi_init_start
//                   is left asserted: the request is not withdrawn, and nothing is ever sent
//   err_phy_lost    dfi_init_complete fell during the sequence. After DONE the same event only
//                   sets the flag (frequency change is not supported)
//
// CONFIGURATION is by input, with nothing built in. All values must be stable from init_kick until
// init_done or init_error.
//   t_*  : mclk cycles. A timed state lasts exactly that many cycles, so a command is followed by at
//          least that many deselect cycles. The wait after every configuration command is at
//          least t_mrd. Convert DRAM-clock limits with ceil(nCK / PHASES). They depend on the
//          mclk frequency and speed grade; too small a value violates DRAM timing silently.
//   dllk_code : MR13 tCCD_L/tDLLK code for the speed grade (JESD79-5 Table 53)
//   mr_addr/mr_data[0..mr_count-1] : mode registers written in index order, each to every rank
//
// SCHEDULER: init_done is the only release. It is 0 from reset until the sequence has completed;
// the scheduler (and the DFI mux) must not drive anything while it is 0.
//
// 2N command timing throughout (DRAM power-on default; no switch to 1N). MR2:OP[4] is left at 0, so
// later MPC commands must also use the multi-cycle form.
//
// All DFI outputs and init_done are registered together, one cycle behind the state, so the
// spacing between them is preserved. The DFI clock is assumed to be mclk.

module rmc_init #(
  parameter int PHASES  = 4,                   // DFI command phases per mclk: 1, 2 or 4
  parameter int N_CH    = 2,
  parameter int N_RANKS = 2,
  parameter int TMR_W   = 24,                  // timer and timing-value width
  parameter int MR_N    = 16,                  // mode-register table depth

  localparam int MRC_W  = $clog2(MR_N + 1)
)(
  input  logic                    mclk,
  input  logic                    mreset,      // async, active-low controller reset

  input  logic                    init_kick,   // pulse; accepted only in IDLE

  // timing, mclk cycles
  input  logic [TMR_W-1:0]        t_phy_timeout,
  input  logic [TMR_W-1:0]        t_init1,     // CS_n low with RESET_n low   (tINIT1, tINIT2)
  input  logic [TMR_W-1:0]        t_init3,     // CS_n low after RESET_n high (tINIT3)
  input  logic [TMR_W-1:0]        t_init4,     // CS_n high before the NOPs   (tINIT4, tCKSRX)
  input  logic [TMR_W-1:0]        t_xpr,
  input  logic [TMR_W-1:0]        t_mrd,       // also tMPC_Delay
  input  logic [TMR_W-1:0]        t_dllk,
  input  logic [TMR_W-1:0]        t_zqcal,
  input  logic [TMR_W-1:0]        t_zqlat,

  // DRAM configuration
  input  logic [3:0]              dllk_code,
  input  logic [MRC_W-1:0]        mr_count,
  input  logic [MR_N-1:0][7:0]    mr_addr,
  input  logic [MR_N-1:0][7:0]    mr_data,

  // status
  output logic                    init_busy,
  output logic                    init_done,   // scheduler release
  output logic                    init_error,  // failed; blocked until mreset
  output logic                    err_cfg,
  output logic                    err_phy_timeout,
  output logic                    err_phy_lost,
  output logic [3:0]              init_state,

  // DFI, per channel (command signals vectored per phase)
  output logic [N_CH-1:0]                              dfi_init_start,
  input  logic [N_CH-1:0]                              dfi_init_complete,
  output logic [N_CH-1:0][N_RANKS-1:0]                 dfi_reset_n,
  output logic [N_CH-1:0][PHASES-1:0][N_RANKS-1:0]     dfi_cs,        // active low
  output logic [N_CH-1:0][PHASES-1:0][13:0]            dfi_address,
  output logic [N_CH-1:0]                              dfi_2n_mode,
  output logic [N_CH-1:0]                              dfi_dram_clk_disable,
  output logic [1:0]                                   dfi_cmd_freq_ratio,
  output logic [1:0]                                   dfi_data_freq_ratio
);

  if (PHASES != 1 && PHASES != 2 && PHASES != 4) begin : g_phase_check
    $error("rmc_init: PHASES must be 1, 2 or 4");
  end
  if (N_RANKS < 1 || N_CH < 1 || MR_N < 1) begin : g_count_check
    $error("rmc_init: N_RANKS, N_CH and MR_N must be at least 1");
  end

  localparam int RK_W = (N_RANKS > 1) ? $clog2(N_RANKS) : 1;

  // init_state values (also seen by software)
  typedef enum logic [3:0] {
    S_IDLE      = 4'd0,  S_PHY_START = 4'd1,  S_PHY_REL = 4'd2,  S_CS_LOW    = 4'd3,
    S_RST_REL   = 4'd4,  S_CS_HIGH   = 4'd5,  S_NOP     = 4'd6,  S_XPR       = 4'd7,
    S_CFG_ISSUE = 4'd8,  S_CFG_WAIT  = 4'd9,  S_DONE    = 4'd10, S_ERROR     = 4'd11
  } state_e;

  localparam logic [7:0] MPC_DLL_RESET = 8'h02, MPC_ZQ_LATCH = 8'h04, MPC_ZQ_START = 8'h05,
                         MPC_DLLK_BASE = 8'h80;
  localparam logic [1:0] K_NOP = 2'd0, K_MPC = 2'd1, K_MRW = 2'd2;

  // configuration steps: 0..3 are the MPCs, 4+i is mode-register table entry i
  localparam int STEP_W = $clog2(MR_N + 4 + 1);

  state_e             state, nstate;
  logic [TMR_W-1:0]   tmr;                      // cycles already spent in this state
  logic [STEP_W-1:0]  step;
  logic [RK_W-1:0]    rank;

  // ---------------------------------------------------------------- configuration check
  wire cfg_ok = (t_phy_timeout != '0) && (t_init1 != '0) && (t_init3 != '0) && (t_init4 != '0) &&
                (t_xpr != '0) && (t_mrd != '0) && (t_dllk != '0) && (t_zqcal != '0) &&
                (t_zqlat != '0) && (32'(mr_count) <= MR_N);

  // ---------------------------------------------------------------- per-step command and wait
  logic [1:0]        step_kind;
  logic [7:0]        step_mra, step_op;
  logic [TMR_W-1:0]  step_time;
  wire  [STEP_W-1:0] mr_idx = step - STEP_W'(4);

  always_comb begin
    step_kind = K_MPC;
    step_mra  = '0;
    step_op   = '0;
    step_time = t_mrd;
    case (step)
      STEP_W'(0): step_op = MPC_DLLK_BASE | 8'(dllk_code);
      STEP_W'(1): begin step_op = MPC_DLL_RESET; step_time = t_dllk;  end
      STEP_W'(2): begin step_op = MPC_ZQ_START;  step_time = t_zqcal; end
      STEP_W'(3): begin step_op = MPC_ZQ_LATCH;  step_time = t_zqlat; end
      default: begin
        step_kind = K_MRW;
        for (int i = 0; i < MR_N; i++)
          if (32'(mr_idx) == i) begin step_mra = mr_addr[i]; step_op = mr_data[i]; end
      end
    endcase
  end

  wire [TMR_W-1:0] step_wait = (step_time > t_mrd) ? step_time : t_mrd;

  wire last_rank = (32'(rank) == N_RANKS - 1);
  wire last_step = (32'(step) == 3 + 32'(mr_count));

  // ---------------------------------------------------------------- command generator
  wire                            issuing = (state == S_NOP) || (state == S_CFG_ISSUE);
  wire [N_RANKS-1:0]              rank_sel = (state == S_NOP) ? '1 : (N_RANKS'(1) << rank);
  wire [PHASES-1:0][N_RANKS-1:0]  cmd_cs_n;
  wire [PHASES-1:0][13:0]         cmd_ca;
  wire                            cmd_last;

  rmc_init_cmd #( .PHASES(PHASES), .N_RANKS(N_RANKS) ) u_cmd (
    .mclk(mclk), .mreset(mreset),
    .go(issuing),
    .kind((state == S_NOP) ? K_NOP : step_kind),
    .rank_sel(rank_sel),
    .mra(step_mra), .op(step_op),
    .cs_n(cmd_cs_n), .ca(cmd_ca), .last(cmd_last)
  );

  // ---------------------------------------------------------------- sequencing
  // "this timed state ends with this cycle"; >= so that no value can be stepped over
  function automatic logic expired(input logic [TMR_W-1:0] t);
    expired = (tmr >= t - 1'b1);
  endfunction

  wire phy_ready = &dfi_init_complete;
  wire in_sequence = (state >= S_PHY_REL) && (state <= S_CFG_WAIT);
  // both start and complete must have been high together for a DFI clock
  wire handshake = phy_ready && (&dfi_init_start);

  always_comb begin
    nstate = state;
    case (state)
      S_IDLE:      if (init_kick) begin
                     if (cfg_ok) nstate = S_PHY_START;
                     else        nstate = S_ERROR;
                   end
      S_PHY_START: if (handshake)                  nstate = S_PHY_REL;
                   else if (expired(t_phy_timeout)) nstate = S_ERROR;
      S_PHY_REL:   nstate = S_CS_LOW;           // init_start is down before anything is driven
      S_CS_LOW:    if (expired(t_init1)) nstate = S_RST_REL;
      S_RST_REL:   if (expired(t_init3)) nstate = S_CS_HIGH;
      S_CS_HIGH:   if (expired(t_init4)) nstate = S_NOP;
      S_NOP:       if (cmd_last)         nstate = S_XPR;
      S_XPR:       if (expired(t_xpr))   nstate = S_CFG_ISSUE;
      S_CFG_ISSUE: if (cmd_last)         nstate = S_CFG_WAIT;
      S_CFG_WAIT:  if (expired(step_wait)) begin
                     if (last_rank && last_step) nstate = S_DONE;
                     else                        nstate = S_CFG_ISSUE;
                   end
      S_DONE, S_ERROR: ;
      default:     nstate = S_ERROR;
    endcase
    if (in_sequence && !phy_ready) nstate = S_ERROR;
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      state           <= S_IDLE;
      tmr             <= '0;
      step            <= '0;
      rank            <= '0;
      err_cfg         <= 1'b0;
      err_phy_timeout <= 1'b0;
      err_phy_lost    <= 1'b0;
    end else begin
      state <= nstate;
      if (nstate != state)   tmr <= '0;
      else if (tmr != '1)    tmr <= tmr + 1'b1;

      if (state == S_CFG_WAIT && nstate == S_CFG_ISSUE) begin
        if (last_rank) begin rank <= '0; step <= step + 1'b1; end
        else           rank <= rank + 1'b1;
      end

      if (state == S_IDLE && init_kick && !cfg_ok)                    err_cfg         <= 1'b1;
      if (state == S_PHY_START && nstate == S_ERROR)                  err_phy_timeout <= 1'b1;
      if ((in_sequence || state == S_DONE) && !phy_ready)             err_phy_lost    <= 1'b1;
    end
  end

  assign init_state = state;
  assign init_error = (state == S_ERROR);
  assign init_busy  = (state != S_IDLE) && (state != S_ERROR) && !init_done;

  // ---------------------------------------------------------------- registered DFI outputs
  logic                            start_q, reset_n_q, mode2n_q, done_q;
  logic [PHASES-1:0][N_RANKS-1:0]  cs_q;
  logic [PHASES-1:0][13:0]         ca_q;

  wire cs_low  = (state == S_CS_LOW) || (state == S_RST_REL);
  wire rst_off = (state >= S_RST_REL) && (state <= S_DONE);

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      start_q   <= 1'b0;
      reset_n_q <= 1'b0;
      mode2n_q  <= 1'b0;
      done_q    <= 1'b0;
      cs_q      <= '1;
      ca_q      <= '1;
    end else begin
      start_q   <= (state == S_PHY_START) || (state == S_ERROR && err_phy_timeout);
      reset_n_q <= rst_off;
      // dfi_2n_mode keeps its default until dfi_init_complete (DFI 5.2 4.1), then stays set
      if (state == S_PHY_REL) mode2n_q <= 1'b1;
      done_q    <= (state == S_DONE);
      cs_q      <= cs_low ? '0 : cmd_cs_n;
      ca_q      <= cmd_ca;
    end
  end

  assign init_done            = done_q;
  assign dfi_init_start       = {N_CH{start_q}};
  assign dfi_reset_n          = {(N_CH * N_RANKS){reset_n_q}};
  assign dfi_cs               = {N_CH{cs_q}};
  assign dfi_address          = {N_CH{ca_q}};
  assign dfi_2n_mode          = {N_CH{mode2n_q}};
  assign dfi_dram_clk_disable = '0;
  assign dfi_cmd_freq_ratio   = (PHASES == 4) ? 2'b10 : (PHASES == 2) ? 2'b01 : 2'b00;
  assign dfi_data_freq_ratio  = dfi_cmd_freq_ratio;

endmodule : rmc_init
