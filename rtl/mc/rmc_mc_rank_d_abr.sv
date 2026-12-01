// rmc_mc_rank_d_abr.sv
// Cross-rank command arbiter ("manages all ranks"). Each rank's scheduler offers its per-class
// command candidates (one ACT, one CAS, up to two PRE, a refresh request); this bar picks the one
// command that drives the single shared DFI CA bus each cycle, and grants it back so only the
// chosen rank+class advances. One command per cycle (gear-1).
//
// SKELETON: ports only, no logic yet. Intended priority (to build): maint > CAS (DQ free) > ACT >
// PRE, with a round-robin across ranks inside a class. Sits above the per-rank schedulers and
// replaces their individual DFI drive - they feed candidates here, this block owns the one DFI.

module rmc_mc_rank_d_abr
  import rmc_cfg_pkg::*;
#(
  localparam int KIND_W = 3                       // ACT/RD/WR/PRE/REF/NOP (matches rmc_mc_dfi_ca)
)(
  input  logic                            mclk,
  input  logic                            mreset,

  // per-rank ACT candidate (from each rank's scheduler)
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

  // per-rank maintenance (all-bank refresh) request
  input  logic [N_RANKS-1:0]              maint_req,

  // from the DFI encoder: CA bus occupied (2nd beat of a 2-cycle command) / command taken
  input  logic                            ca_busy,
  input  logic                            dfi_accept,

  // the one command selected for the shared DFI CA bus this cycle
  output logic                            cmd_valid,
  output logic [RANK_W-1:0]               cmd_rank,       // which rank -> dfi_cs select
  output logic [KIND_W-1:0]               cmd_kind,       // ACT/RD/WR/PRE/REF
  output logic [BANK_W-1:0]               cmd_bank,       // {bg, ba}
  output logic [ROW_W-1:0]                cmd_row,        // ACT
  output logic [COL_W-1:0]                cmd_col,        // RD/WR

  // grant feedback to the ranks: one-hot across ranks per class, so only the winner advances
  output logic [N_RANKS-1:0]              grant_act,
  output logic [N_RANKS-1:0]              grant_cas,
  output logic [N_RANKS-1:0]              grant_pre,
  output logic [N_RANKS-1:0]              grant_maint
);

  localparam logic [KIND_W-1:0] KIND_ACT = 3'd1, KIND_RD = 3'd2, KIND_WR = 3'd3, KIND_PRE = 3'd4;

  // class selects (driven below; fed back to the per-class rank arbiters so aging only advances on
  // the path actually issued)
  logic sel_cas, sel_act, sel_pre;
  logic accept;

  // per-class round-robin across ranks: one winner rank per class. Same aging-WRR as everywhere
  // else, width = N_RANKS. grant_taken is qualified to the class that actually issues this cycle.
  logic                cas_any, act_any, pre_any;
  logic [RANK_W-1:0]   cas_rank, act_rank, pre_rank;

  wire [N_RANKS-1:0] pre_valid = pre0_valid | pre1_valid;   // a rank offers a PRE on either lane

  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_cas_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(cas_valid), .prio('0), .grant_taken(sel_cas & accept),
    // outputs
    .grant_valid(cas_any), .grant_oh(), .grant_idx(cas_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_act_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(act_valid), .prio('0), .grant_taken(sel_act & accept),
    // outputs
    .grant_valid(act_any), .grant_oh(), .grant_idx(act_rank)
  );
  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_RANKS), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_pre_rr (
    // inputs
    .mclk(mclk), .mreset(mreset), .ready_vector(pre_valid), .prio('0), .grant_taken(sel_pre & accept),
    // outputs
    .grant_valid(pre_any), .grant_oh(), .grant_idx(pre_rank)
  );

  // cross-class priority. maint (refresh) is the true top priority but is NOT handled here yet.
  // TODO(maint): fold the per-rank refresh request in above CAS - the refresh command encoding and
  // the cross-rank refresh coordination still live in the per-rank maint engine; until that moves
  // here, sel is tied off and grant_maint stays 0.
  wire sel_maint = 1'b0;                                  // TODO(maint)
  wire dq_free   = 1'b1;                                  // TODO: cross-rank shared-DQ occupancy

  assign sel_cas = ~sel_maint & cas_any & dq_free;
  assign sel_act = ~sel_maint & ~sel_cas & act_any;
  assign sel_pre = ~sel_maint & ~sel_cas & ~sel_act & pre_any;

  assign cmd_valid = sel_cas | sel_act | sel_pre;         // sel_maint added with the maint TODO
  assign accept    = cmd_valid & ~ca_busy;                // 2-cycle CA throttle; one issue per beat

  // payload mux from the winning class + its rank winner
  wire [RANK_W-1:0] pr = pre_rank;
  assign cmd_rank = sel_cas ? cas_rank : sel_act ? act_rank : pr;
  assign cmd_kind = sel_cas ? (cas_is_wr[cas_rank] ? KIND_WR : KIND_RD)
                  : sel_act ? KIND_ACT
                  :           KIND_PRE;
  assign cmd_bank = sel_cas ? cas_bank[cas_rank]
                  : sel_act ? act_bank[act_rank]
                  :           (pre0_valid[pr] ? pre0_bank[pr] : pre1_bank[pr]); // prefer lane 0
  assign cmd_row  = act_row[act_rank];                   // meaningful only for ACT
  assign cmd_col  = cas_col[cas_rank];                   // meaningful only for CAS

  // grant one-hots back to the ranks, gated by accept so nothing advances mid 2-cycle command
  always_comb begin
    grant_act   = '0;
    grant_cas   = '0;
    grant_pre   = '0;
    grant_maint = '0;                                    // TODO(maint)
    if (accept) begin
      if (sel_cas) grant_cas[cas_rank] = 1'b1;
      if (sel_act) grant_act[act_rank] = 1'b1;
      if (sel_pre) grant_pre[pre_rank] = 1'b1;
    end
  end

endmodule : rmc_mc_rank_d_abr
