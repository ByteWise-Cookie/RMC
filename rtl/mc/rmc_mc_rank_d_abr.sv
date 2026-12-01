// rmc_mc_rank_d_abr.sv
// Cross-rank command arbiter + bundle packer ("manages all ranks"). Each rank's scheduler offers
// its per-class candidates (one ACT, one CAS, up to two PRE, a refresh req). Per class a
// round-robin picks one winner rank; then a gear-driven packer fills the bundle for the shared DFI
// CA bus: slot 0 is the top-priority command, slot 1 is a co-issued command (only when the gear
// gives enough phase-slots and it can legally share the bundle). The two slots map to the phaser's
// CMD_0_PACKET / CMD_1_PACKET; each carries its len (phase width). Grants feed back per class so
// only the chosen rank(s) advance.
//
// All packing policy comes from rmc_cmd_pkg (per-command attributes, gear->phase-slots, the admit
// predicate), so this logic is DDR-generation agnostic. Maintenance/refresh is a flagged TODO.

module rmc_mc_rank_d_abr
  import rmc_cfg_pkg::*;
  import rmc_cmd_pkg::*;
(
  input  logic                            mclk,
  input  logic                            mreset,

  // gear config (00 = 1:1, 01 = 1:2, 10 = 1:4) -> phase-slots per bundle
  input  logic [1:0]                      gear_cfg,

  // per-rank ACT candidate
  input  logic [N_RANKS-1:0]              act_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  act_bank,       // {bg, ba}
  input  logic [N_RANKS-1:0][ROW_W-1:0]   act_row,

  // per-rank CAS candidate
  input  logic [N_RANKS-1:0]              cas_valid,
  input  logic [N_RANKS-1:0]              cas_is_wr,      // 1 = write, 0 = read
  input  logic [N_RANKS-1:0][BANK_W-1:0]  cas_bank,
  input  logic [N_RANKS-1:0][COL_W-1:0]   cas_col,

  // per-rank PRE candidates (pick-2 gives two lanes per rank)
  input  logic [N_RANKS-1:0]              pre0_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  pre0_bank,
  input  logic [N_RANKS-1:0]              pre1_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  pre1_bank,

  // per-rank maintenance (refresh) request
  input  logic [N_RANKS-1:0]              maint_req,

  // from the DFI phaser/encoders: CA bus occupied (prior 2-cycle command still on it)
  input  logic                            ca_busy,
  input  logic                            dfi_accept,

  // bundle slot 0 (always the top pick) -> CMD_0_PACKET
  output logic                            vld0,
  output logic [1:0]                      len0,           // phase width (1 or 2)
  output cmd_e                            kind0,
  output logic [RANK_W-1:0]               rank0,
  output logic [BANK_W-1:0]               bank0,
  output logic [ROW_W-1:0]                row0,
  output logic [COL_W-1:0]                col0,

  // bundle slot 1 (co-issued, 1:4 only) -> CMD_1_PACKET
  output logic                            vld1,
  output logic [1:0]                      len1,
  output cmd_e                            kind1,
  output logic [RANK_W-1:0]               rank1,
  output logic [BANK_W-1:0]               bank1,
  output logic [ROW_W-1:0]                row1,
  output logic [COL_W-1:0]                col1,

  // grant feedback to the ranks: one-hot across ranks per class
  output logic [N_RANKS-1:0]              grant_act,
  output logic [N_RANKS-1:0]              grant_cas,
  output logic [N_RANKS-1:0]              grant_pre,
  output logic [N_RANKS-1:0]              grant_maint
);

  // per-class round-robin across ranks: one winner rank per class. grant_taken is qualified to the
  // class that actually issues this cycle (iss_* below), so aging only advances on a served path.
  logic              cas_any, act_any, pre_any;
  logic [RANK_W-1:0] cas_rank, act_rank, pre_rank;
  logic              iss_cas, iss_act, iss_pre, accept;

  wire [N_RANKS-1:0] pre_valid = pre0_valid | pre1_valid;

  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_cas_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(cas_valid), .prio('0), .grant_taken(iss_cas & accept),
    // outputs
    .grant_valid(cas_any), .grant_oh(), .grant_idx(cas_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_act_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(act_valid), .prio('0), .grant_taken(iss_act & accept),
    // outputs
    .grant_valid(act_any), .grant_oh(), .grant_idx(act_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_pre_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(pre_valid), .prio('0), .grant_taken(iss_pre & accept),
    // outputs
    .grant_valid(pre_any), .grant_oh(), .grant_idx(pre_rank)
  );

  wire dq_free = 1'b1;   // TODO: cross-rank shared-DQ occupancy tracker

  // candidate pool in priority order: 0 = CAS, 1 = ACT, 2 = PRE. (maint is the true top priority
  // but is TODO - it would be index -1 here and, being rank_exclusive, would issue solo.)
  localparam int NCAND = 3;
  logic                   cvld [NCAND];
  cmd_e                   cknd [NCAND];
  logic [RANK_W-1:0]      crnk [NCAND];
  logic [BANK_W-1:0]      cbnk [NCAND];
  logic [ROW_W-1:0]       crow [NCAND];
  logic [COL_W-1:0]       ccol [NCAND];
  cmd_attr_t              catt [NCAND];

  always_comb begin
    // CAS
    cvld[0] = cas_any & dq_free;
    cknd[0] = cas_is_wr[cas_rank] ? CMD_WR : CMD_RD;
    crnk[0] = cas_rank;  cbnk[0] = cas_bank[cas_rank];  crow[0] = '0;  ccol[0] = cas_col[cas_rank];
    // ACT
    cvld[1] = act_any;
    cknd[1] = CMD_ACT;
    crnk[1] = act_rank;  cbnk[1] = act_bank[act_rank];  crow[1] = act_row[act_rank];  ccol[1] = '0;
    // PRE (prefer lane 0)
    cvld[2] = pre_any;
    cknd[2] = CMD_PRE;
    crnk[2] = pre_rank;  cbnk[2] = pre0_valid[pre_rank] ? pre0_bank[pre_rank] : pre1_bank[pre_rank];
    crow[2] = '0;  ccol[2] = '0;
    for (int i = 0; i < NCAND; i++) catt[i] = cmd_attr(DDR_GEN, cknd[i]);
  end

  // the packer: slot 0 = first valid candidate; slot 1 = next valid candidate that co-issues
  int  c0, c1, budget, slots_left;
  always_comb begin
    vld0 = 1'b0; len0 = 2'd1; kind0 = CMD_NOP; rank0 = '0; bank0 = '0; row0 = '0; col0 = '0;
    vld1 = 1'b0; len1 = 2'd1; kind1 = CMD_NOP; rank1 = '0; bank1 = '0; row1 = '0; col1 = '0;
    grant_act = '0;  grant_cas = '0;  grant_pre = '0;  grant_maint = '0;
    iss_cas = 1'b0;  iss_act = 1'b0;  iss_pre = 1'b0;
    accept = 1'b0;   budget = 0;      slots_left = 0;

    // slot 0: highest-priority valid candidate (it always issues; a 2-phase command simply straddles
    // the next bundle at low gear - the phaser/encoder carries that via len)
    c0 = NCAND;
    for (int i = 0; i < NCAND; i++) if (c0 == NCAND && cvld[i]) c0 = i;

    // slot 1: the next valid, co-issuable candidate that fits the remaining phase budget and is not
    // the same {rank,bank} as slot 0. Only possible when slot 0 is itself co-issuable and not solo.
    c1 = NCAND;
    if (c0 != NCAND && catt[c0].coissue && !catt[c0].rank_excl) begin
      budget     = phase_slots(gear_cfg);
      slots_left = budget - int'(catt[c0].phases);
      for (int i = c0 + 1; i < NCAND; i++)
        if (c1 == NCAND && cvld[i]
            && catt[i].coissue
            && cmd_admit(catt[i], slots_left, 1'b0, catt[c0].uses_dq)
            && ({crnk[i], cbnk[i]} != {crnk[c0], cbnk[c0]}))
          c1 = i;
    end

    if (c0 != NCAND) begin
      vld0 = 1'b1;  len0 = catt[c0].phases;  kind0 = cknd[c0];
      rank0 = crnk[c0];  bank0 = cbnk[c0];  row0 = crow[c0];  col0 = ccol[c0];
    end
    if (c1 != NCAND) begin
      vld1 = 1'b1;  len1 = catt[c1].phases;  kind1 = cknd[c1];
      rank1 = crnk[c1];  bank1 = cbnk[c1];  row1 = crow[c1];  col1 = ccol[c1];
    end

    // the bundle is taken when the CA bus is free; both slots commit together
    accept = vld0 & ~ca_busy;

    if (accept) begin
      for (int s = 0; s < 2; s++) begin
        automatic int ci = (s == 0) ? c0 : c1;
        if (ci == 0) begin grant_cas[crnk[0]] = 1'b1;  iss_cas = 1'b1; end
        if (ci == 1) begin grant_act[crnk[1]] = 1'b1;  iss_act = 1'b1; end
        if (ci == 2) begin grant_pre[crnk[2]] = 1'b1;  iss_pre = 1'b1; end
      end
    end
  end

  // TODO(maint): fold the per-rank refresh request in above CAS as a rank-exclusive (solo) slot-0
  // candidate, driving grant_maint and gating co-issue. dq_free also stubbed (cross-rank DQ tracker).

endmodule : rmc_mc_rank_d_abr
