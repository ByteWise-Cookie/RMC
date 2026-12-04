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
  input  logic [1:0]                      csr_dabr_gear_cfg,

  // per-rank ACT candidate
  input  logic [N_RANKS-1:0]              rank_dabr_act_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  rank_dabr_act_bank,       // {bg, ba}
  input  logic [N_RANKS-1:0][ROW_W-1:0]   rank_dabr_act_row,

  // per-rank CAS candidate
  input  logic [N_RANKS-1:0]              rank_dabr_cas_valid,
  input  logic [N_RANKS-1:0]              rank_dabr_cas_is_wr,      // 1 = write, 0 = read
  input  logic [N_RANKS-1:0][BANK_W-1:0]  rank_dabr_cas_bank,
  input  logic [N_RANKS-1:0][COL_W-1:0]   rank_dabr_cas_col,

  // per-rank PRE candidates (pick-2 gives two lanes per rank)
  input  logic [N_RANKS-1:0]              rank_dabr_pre0_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  rank_dabr_pre0_bank,
  input  logic [N_RANKS-1:0]              rank_dabr_pre1_valid,
  input  logic [N_RANKS-1:0][BANK_W-1:0]  rank_dabr_pre1_bank,

  // per-rank maintenance (refresh) request
  input  logic [N_RANKS-1:0]              rank_dabr_maint_req,

  // from the DFI phaser/encoders: CA bus occupied (prior 2-cycle command still on it)
  input  logic                            dfi_dabr_ca_busy,
  input  logic                            dfi_dabr_accept,

  // bundle slot 0 (always the top pick) -> CMD_0_PACKET
  output logic                            dabr_phsr_vld0,
  output logic [1:0]                      dabr_phsr_len0,           // phase width (1 or 2)
  output cmd_e                            dabr_phsr_kind0,
  output logic [RANK_W-1:0]               dabr_phsr_rank0,
  output logic [BANK_W-1:0]               dabr_phsr_bank0,
  output logic [ROW_W-1:0]                dabr_phsr_row0,
  output logic [COL_W-1:0]                dabr_phsr_col0,

  // bundle slot 1 (co-issued, 1:4 only) -> CMD_1_PACKET
  output logic                            dabr_phsr_vld1,
  output logic [1:0]                      dabr_phsr_len1,
  output cmd_e                            dabr_phsr_kind1,
  output logic [RANK_W-1:0]               dabr_phsr_rank1,
  output logic [BANK_W-1:0]               dabr_phsr_bank1,
  output logic [ROW_W-1:0]                dabr_phsr_row1,
  output logic [COL_W-1:0]                dabr_phsr_col1,

  // grant feedback to the ranks: one-hot across ranks per class
  output logic [N_RANKS-1:0]              dabr_rank_grant_act,
  output logic [N_RANKS-1:0]              dabr_rank_grant_cas,
  output logic [N_RANKS-1:0]              dabr_rank_grant_pre,
  output logic [N_RANKS-1:0]              dabr_rank_grant_maint
);

  // per-class round-robin across ranks: one winner rank per class. grant_taken is qualified to the
  // class that actually issues this cycle (iss_* below), so aging only advances on a served path.
  logic              cas_any, act_any, pre_any, maint_any;
  logic [RANK_W-1:0] cas_rank, act_rank, pre_rank, maint_rank;
  logic              iss_cas, iss_act, iss_pre, iss_maint, accept;

  wire [N_RANKS-1:0] pre_valid = rank_dabr_pre0_valid | rank_dabr_pre1_valid;

  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS) ) u_cas_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(rank_dabr_cas_valid), .prio('0), .grant_taken(iss_cas & accept),
    // outputs
    .grant_valid(cas_any), .grant_oh(), .grant_idx(cas_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS) ) u_act_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(rank_dabr_act_valid), .prio('0), .grant_taken(iss_act & accept),
    // outputs
    .grant_valid(act_any), .grant_oh(), .grant_idx(act_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS) ) u_pre_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(pre_valid), .prio('0), .grant_taken(iss_pre & accept),
    // outputs
    .grant_valid(pre_any), .grant_oh(), .grant_idx(pre_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS) ) u_maint_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(rank_dabr_maint_req), .prio('0), .grant_taken(iss_maint & accept),
    // outputs
    .grant_valid(maint_any), .grant_oh(), .grant_idx(maint_rank)
  );

  wire dq_free = 1'b1;   // TODO: cross-rank shared-DQ occupancy tracker

  // candidate pool in priority order: 0 = maint (REFab, rank-exclusive -> solo), 1 = CAS, 2 = ACT,
  // 3 = PRE. The rank-exclusive attribute on REFab makes the packer issue it alone (no co-issue).
  localparam int NCAND = 4;
  logic                   cvld [NCAND];
  cmd_e                   cknd [NCAND];
  logic [RANK_W-1:0]      crnk [NCAND];
  logic [BANK_W-1:0]      cbnk [NCAND];
  logic [ROW_W-1:0]       crow [NCAND];
  logic [COL_W-1:0]       ccol [NCAND];
  cmd_attr_t              catt [NCAND];

  always_comb begin
    // maint (all-bank refresh, rank-exclusive -> issues solo, top priority)
    cvld[0] = maint_any;
    cknd[0] = CMD_REFAB;
    crnk[0] = maint_rank;  cbnk[0] = '0;  crow[0] = '0;  ccol[0] = '0;
    // CAS
    cvld[1] = cas_any & dq_free;
    cknd[1] = rank_dabr_cas_is_wr[cas_rank] ? CMD_WR : CMD_RD;
    crnk[1] = cas_rank;  cbnk[1] = rank_dabr_cas_bank[cas_rank];  crow[1] = '0;  ccol[1] = rank_dabr_cas_col[cas_rank];
    // ACT
    cvld[2] = act_any;
    cknd[2] = CMD_ACT;
    crnk[2] = act_rank;  cbnk[2] = rank_dabr_act_bank[act_rank];  crow[2] = rank_dabr_act_row[act_rank];  ccol[2] = '0;
    // PRE (prefer lane 0)
    cvld[3] = pre_any;
    cknd[3] = CMD_PRE;
    crnk[3] = pre_rank;  cbnk[3] = rank_dabr_pre0_valid[pre_rank] ? rank_dabr_pre0_bank[pre_rank] : rank_dabr_pre1_bank[pre_rank];
    crow[3] = '0;  ccol[3] = '0;
    for (int i = 0; i < NCAND; i++) catt[i] = cmd_attr(DDR_GEN, cknd[i]);
  end

  // the packer: slot 0 = first valid candidate; slot 1 = next valid candidate that co-issues
  int  c0, c1, budget, slots_left;
  always_comb begin
    dabr_phsr_vld0 = 1'b0; dabr_phsr_len0 = 2'd1; dabr_phsr_kind0 = CMD_NOP; dabr_phsr_rank0 = '0; dabr_phsr_bank0 = '0; dabr_phsr_row0 = '0; dabr_phsr_col0 = '0;
    dabr_phsr_vld1 = 1'b0; dabr_phsr_len1 = 2'd1; dabr_phsr_kind1 = CMD_NOP; dabr_phsr_rank1 = '0; dabr_phsr_bank1 = '0; dabr_phsr_row1 = '0; dabr_phsr_col1 = '0;
    dabr_rank_grant_act = '0;  dabr_rank_grant_cas = '0;  dabr_rank_grant_pre = '0;  dabr_rank_grant_maint = '0;
    iss_cas = 1'b0;  iss_act = 1'b0;  iss_pre = 1'b0;  iss_maint = 1'b0;
    accept = 1'b0;   budget = 0;      slots_left = 0;

    // slot 0: highest-priority valid candidate (it always issues; a 2-phase command simply straddles
    // the next bundle at low gear - the phaser/encoder carries that via len)
    c0 = NCAND;
    for (int i = 0; i < NCAND; i++) if (c0 == NCAND && cvld[i]) c0 = i;

    // slot 1: the next valid, co-issuable candidate that fits the remaining phase budget and is not
    // the same {rank,bank} as slot 0. Only possible when slot 0 is itself co-issuable and not solo.
    c1 = NCAND;
    if (c0 != NCAND && catt[c0].coissue && !catt[c0].rank_excl) begin
      budget     = phase_slots(csr_dabr_gear_cfg);
      slots_left = budget - int'(catt[c0].phases);
      for (int i = c0 + 1; i < NCAND; i++)
        if (c1 == NCAND && cvld[i]
            && catt[i].coissue
            && cmd_admit(catt[i], slots_left, 1'b0, catt[c0].uses_dq)
            && ({crnk[i], cbnk[i]} != {crnk[c0], cbnk[c0]}))
          c1 = i;
    end

    if (c0 != NCAND) begin
      dabr_phsr_vld0 = 1'b1;  dabr_phsr_len0 = catt[c0].phases;  dabr_phsr_kind0 = cknd[c0];
      dabr_phsr_rank0 = crnk[c0];  dabr_phsr_bank0 = cbnk[c0];  dabr_phsr_row0 = crow[c0];  dabr_phsr_col0 = ccol[c0];
    end
    if (c1 != NCAND) begin
      dabr_phsr_vld1 = 1'b1;  dabr_phsr_len1 = catt[c1].phases;  dabr_phsr_kind1 = cknd[c1];
      dabr_phsr_rank1 = crnk[c1];  dabr_phsr_bank1 = cbnk[c1];  dabr_phsr_row1 = crow[c1];  dabr_phsr_col1 = ccol[c1];
    end

    // the bundle is taken when the CA bus is free; both slots commit together
    accept = dabr_phsr_vld0 & ~dfi_dabr_ca_busy;

    if (accept) begin
      for (int s = 0; s < 2; s++) begin
        automatic int ci = (s == 0) ? c0 : c1;
        if (ci == 0) begin dabr_rank_grant_maint[crnk[0]] = 1'b1;  iss_maint = 1'b1; end
        if (ci == 1) begin dabr_rank_grant_cas[crnk[1]]   = 1'b1;  iss_cas   = 1'b1; end
        if (ci == 2) begin dabr_rank_grant_act[crnk[2]]   = 1'b1;  iss_act   = 1'b1; end
        if (ci == 3) begin dabr_rank_grant_pre[crnk[3]]   = 1'b1;  iss_pre   = 1'b1; end
      end
    end
  end

  // DATAPATH NOTE: the winning CAS's sptr (WD/RD-SRAM slot) and idx (rob_index) do NOT ride the arb.
  // Unlike row/col/bank (which the DFI CA encoder needs, so they are muxed stage-by-stage into the
  // bundle), sptr/idx have no DFI consumer - they are side-fetched at the commit by the final winner
  // this arb already exposes: {dabr_phsr_rank0, dabr_phsr_bank0} + accept. In mc_top:
  //   sptr -> mc_fab_slot = bank_sptr[rank0][bank0]   (data path, to the fabric)
  //   idx  -> mc_resp     = bank_idx [rank0][bank0]   (response path, parked until planned)
  // Same select as the final CAS grant, one flat (N_RANKS*N_BANK):1 mux each. chan is derived from
  // the addr map (pending the per-channel question). gear >= 2: slot 1 may also be CAS -> second fetch.

  // TODO(maint): fold the per-rank refresh request in above CAS as a rank-exclusive (solo) slot-0
  // candidate, driving dabr_rank_grant_maint and gating co-issue. dq_free also stubbed (cross-rank DQ tracker).

endmodule : rmc_mc_rank_d_abr
