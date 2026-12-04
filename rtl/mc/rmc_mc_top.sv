// rmc_mc_top.sv
//
// MC core top. For every rank it stands up the RAW/WAR packet scheduler: a read and a write
// rmc_mc_packet_tcam wired as complements, plus an rmc_mc_wlre to pick the direction. Same-line
// read/write accesses come out in order; issue is out-of-order, bank-ready, round-robin per rank.
//
// Per rank the two halves are cross-wired: read queries write (q<->s) and vice versa, and each
// half's issued rd_ptr/packet_valid drives the other's compl_rd_ptr/compl_rd_fire so a stalled
// entry clears when the entry it waits on issues. The WLRE shares one mode bit across the pair.
//
// Ranks are independent (own banks, own pair), so this is a plain genvar loop over N_RANKS.
//
// Per rank it also instances the per-bank cells (rmc_bank + rmc_mc_bank_sb scoreboard) and a
// bank-group-aware command arbitration. The banks are grouped: N_BANK = N_BG bank-groups x
// N_BANK_PER_BG banks. Each bank raises act_rdy/cas_rdy/pre_rdy, collected as [bank-group][lane].
//
//   ACT, CAS : L1 weighted RR per bank-group over its N_BANK_PER_BG banks -> one winner / group,
//              then an L2 WRR across the N_BG group winners -> one bank / rank. L2 carries the
//              group's winning lane beside the select, so the winner is the full bank { bg, lane }.
//              The bank ready inputs are already masked by the three-level can_* timing gate below.
//   PRE      : a pick-2 over all N_BANK banks (not weighted) -> two precharge winners / rank.
//
// Grouping ACT/CAS this way keeps same-bank-group spacing (tCCD_L / tRRD_L) and cross-group rotation
// (hide ACTs, spread CAS) visible to the picker instead of a flat N_BANK scan.
//
// The three class winners feed an L3 cross-class CA-mux (maint > CAS[dq free] > ACT > PRE) that
// picks the one command per rank per cycle; a grant decode drives the picked class's per-bank grant
// one-hot, which feeds back as each arb's grant_taken (so WRR aging advances only on a served path).
//
// A three-level timing gate (per-bank bank_sb < bank-group bg_sb < rank rank_sb) ANDs its legality
// into each bank's can_act/can_cas, so the ready outputs already honour all DDR spacing; the CAS
// turnaround is direction-matched off the bank's head op. The scoreboard t_* come from the per-rank
// rmc_mc_timing_csr shadow (placeholder defaults; PHY post-training update stubbed).
//
// A per-rank rmc_mc_maint engine drives periodic all-bank refresh: it blocks new ACTs, waits for
// every bank to drain to idle, then wins the L3 as top priority and runs tRFC.
//
// The L3 winner is encoded by a per-rank rmc_mc_dfi_ca into a DDR5 gear-1 CA command (dfi_cs_n +
// dfi_address). ACT/RD/WR are 2-cycle on the CA bus, so the encoder's accept/ca_busy throttles the
// issue rate: accept is the real grant feeding the decode and the arb/scoreboard aging.
//
// TODO (not here yet): the DQ-bus occupancy source still stubbed in the CA-mux (dq_free = 1), the
// PHY update interface into the timing shadow, the data-path fabric (out_idx/out_sptr, read/write
// data buses), and the rank demux + async req/compl FIFO boundary upstream.

import rmc_cfg_pkg::*;
import rmc_mc_timing_pkg::*;
import rmc_cmd_pkg::*;

module rmc_mc_top #(
  parameter int DEPTH     = PKTS_PER_RANK,   // scheduler entries per direction, per rank
  parameter int ROB_IDX_W = CFG_ROB_IDX_W,   // CIF rob_index tag width (= clog2 CFG_ROB_DEPTH)
  parameter int SLOT_W    = CFG_SLOT_W,       // WD/RD-SRAM slot width (= clog2 LINE_BUDGET)
  parameter int QUANTUM   = 8,               // WLRE back-to-back issues before a forced yield
  parameter rmc_timing_t T_INIT = RMC_TIMING_DFLT, // scoreboard timing at reset (sim: scaled set)

  // derived
  localparam int ADDR_W = DADDR_W,
  localparam int META_W = ROB_IDX_W + SLOT_W,
  localparam int PKT_W  = META_W + ADDR_W,
  localparam int PTR_W  = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int GC_W   = 20,                // global cycle counter width (spec block #20)
  localparam int TIMER_W = 11,               // CSR timing-value width
  localparam int CA_W   = 14                 // DDR5 DFI CA bus width (CA[13:0])
)(
  input  logic                 mclk,
  input  logic                 mreset,

  // per-rank read intake (from the rank demux)
  input  logic [N_RANKS-1:0]              demux_mc_rd_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0]   demux_mc_rd_pkt,
  output logic [N_RANKS-1:0]              mc_demux_rd_ready,

  // per-rank write intake (from the rank demux)
  input  logic [N_RANKS-1:0]              demux_mc_wr_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0]   demux_mc_wr_pkt,
  output logic [N_RANKS-1:0]              mc_demux_wr_ready,

  // per-rank muxed issue (active direction)
  output logic [N_RANKS-1:0]              mc_fab_out_valid,
  output logic [N_RANKS-1:0]              mc_fab_out_is_read,
  output logic [N_RANKS-1:0][PKT_W-1:0]   mc_fab_out_packet,
  output logic [N_RANKS-1:0][N_BANK-1:0]  mc_fab_out_bank_vector,

  // per-rank DFI gear-1 command/address to the PHY (one CA command phase per cycle). The CA bus is
  // per rank here (ranks are independent); a shared-bus cross-rank merge belongs to the rank-
  // crossing layer, not built yet.
  output logic [N_RANKS-1:0]              dfi_cs_n,
  output logic [N_RANKS-1:0][CA_W-1:0]    dfi_address
);

  // bank admit (one-hot per issued packet) and bank readiness, both per {rank,bank}. The TCAM
  // issues into a bank via bank_valid; the bank's admit_ready is its can_drain back to the TCAM.
  logic [N_RANKS-1:0][N_BANK-1:0] bank_valid;
  logic [N_RANKS-1:0][N_BANK-1:0] bank_ready_vector;

  // per-{rank,bank} CAS tags, collected flat for a commit-time winner-select mux (NOT carried
  // through the arb; see rmc_mc_rank_d_abr DATAPATH NOTE). sptr -> fabric, idx -> resp (parked).
  logic [N_RANKS-1:0][N_BANK-1:0][SLOT_W-1:0]    bank_sptr;
  logic [N_RANKS-1:0][N_BANK-1:0][ROB_IDX_W-1:0] bank_idx;

  // CAS commit to the data fabric (driven below, once the shared-DFI winner is known)
  logic              fab_cas_valid, fab_cas_is_read;
  logic [SLOT_W-1:0] fab_cas_slot;

  // free-running global cycle counter (spec block #20): the shared time base every per-bank
  // scoreboard compares its absolute deadlines against. Read-only to the banks.
  logic [GC_W-1:0] gc;
  always_ff @(posedge mclk or negedge mreset)
    if (!mreset) gc <= '0;
    else         gc <= gc + GC_W'(1);

  // MC timing shadow: one rmc_timing_t per rank, read by the scoreboards below. Loaded with
  // placeholder defaults; the PHY/firmware post-training update port is stubbed off for now.
  localparam int RFC_W = 12;
  rmc_timing_t [N_RANKS-1:0] tmg;
  rmc_mc_timing_csr #( .NR(N_RANKS), .T_INIT(T_INIT) ) u_timing_csr (
    // inputs
    .clk(mclk), .rst_n(mreset),
    .phy_csr_upd_valid(1'b0), .phy_csr_upd_rank('0), .phy_csr_upd_sel('0), .phy_csr_upd_data('0),

    // outputs
    .csr_mc_timing(tmg)
  );

  // ---- cross-rank command arbiter (rank_d_abr) interface ----
  // Each rank exposes its per-class winner as a candidate; rank_d_abr arbitrates across ranks,
  // packs the bundle (gear-driven), and grants back one-hot-across-ranks per class. The grant tells
  // a rank its exposed winner was issued this cycle; the rank re-applies it to its own winner bank.
  logic [N_RANKS-1:0]              rank_act_valid, rank_cas_valid, rank_cas_is_wr;
  logic [N_RANKS-1:0]              rank_pre0_valid, rank_pre1_valid, rank_maint_req;
  logic [N_RANKS-1:0][BANK_W-1:0]  rank_act_bank, rank_cas_bank, rank_pre0_bank, rank_pre1_bank;
  logic [N_RANKS-1:0][ROW_W-1:0]   rank_act_row;
  logic [N_RANKS-1:0][COL_W-1:0]   rank_cas_col;
  logic [N_RANKS-1:0]              dabr_rank_grant_act, dabr_rank_grant_cas,
                                   dabr_rank_grant_pre, dabr_rank_grant_maint;

  // shared DFI command bundle (slot 0; slot 1 is 1:4 co-issue, not consumed at gear-1)
  logic             dabr_phsr_vld0;
  cmd_e             dabr_phsr_kind0;
  logic [RANK_W-1:0] dabr_phsr_rank0;
  logic [BANK_W-1:0] dabr_phsr_bank0;
  logic [ROW_W-1:0]  dabr_phsr_row0;
  logic [COL_W-1:0]  dabr_phsr_col0;
  logic              shared_ca_busy, shared_accept, shared_cs_n;
  logic [CA_W-1:0]   shared_ca_addr;

  genvar g;
  generate
    for (g = 0; g < N_RANKS; g++) begin : g_rank
      // issue + readiness from each half
      logic r_valid, w_valid;
      logic r_has_ready, w_has_ready;

      // WLRE: shared direction selector (1 = read drives, 0 = write drives)
      logic mode;
      rmc_mc_wlre #( .QUANTUM(QUANTUM) ) u_wlre (
        // inputs
        .mclk(mclk), .mreset(mreset),
        .rtcam_wlre_has_ready(r_has_ready), .wtcam_wlre_has_ready(w_has_ready),
        .rtcam_wlre_issued(r_valid),        .wtcam_wlre_issued(w_valid),

        // outputs
        .wlre_tcam_mode(mode)
      );

      // nets between the two halves (r_ = read side out, w_ = write side out)
      logic [PTR_W-1:0]  r_rd_ptr, w_rd_ptr;
      logic [ADDR_W-1:0] r_q_search, w_q_search;
      logic              r_q_valid,  w_q_valid;
      logic              r_s_hit,    w_s_hit;
      logic [PTR_W-1:0]  r_s_hit_ptr, w_s_hit_ptr;
      logic              r_s_hit_staging, w_s_hit_staging;
      logic [PKT_W-1:0]  r_packet, w_packet;
      logic [N_BANK-1:0] r_bank,   w_bank;

      // read half: queries the write CAM, answers the write side's query
      rmc_mc_packet_tcam #(
        .DIR_IS_READ(1'b1), .DEPTH(DEPTH), .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W)
      ) u_read (
        // inputs
        .mclk(mclk), .mreset(mreset),
        .pkt_valid(demux_mc_rd_valid[g]), .pkt(demux_mc_rd_pkt[g]),
        .wlre_mode(mode), .bank_ready_vector(bank_ready_vector[g]),
        .compl_rd_ptr(w_rd_ptr), .compl_rd_fire(w_valid),
        .q_hit(w_s_hit), .q_hit_ptr(w_s_hit_ptr), .q_hit_staging(w_s_hit_staging), // write side's answer
        .s_search(w_q_search), .s_valid(w_q_valid),                                // write side's query in

        // outputs
        .tcam_ready(mc_demux_rd_ready[g]),
        .packet(r_packet), .packet_valid(r_valid), .bank_valid_vector(r_bank), .has_ready(r_has_ready),
        .rd_ptr(r_rd_ptr),
        .q_search(r_q_search), .q_valid(r_q_valid),                                // our query to the write side
        .s_hit(r_s_hit), .s_hit_ptr(r_s_hit_ptr), .s_hit_staging(r_s_hit_staging)  // our answer back
      );

      // write half: queries the read CAM, answers the read side's query
      rmc_mc_packet_tcam #(
        .DIR_IS_READ(1'b0), .DEPTH(DEPTH), .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W)
      ) u_write (
        // inputs
        .mclk(mclk), .mreset(mreset),
        .pkt_valid(demux_mc_wr_valid[g]), .pkt(demux_mc_wr_pkt[g]),
        .wlre_mode(mode), .bank_ready_vector(bank_ready_vector[g]),
        .compl_rd_ptr(r_rd_ptr), .compl_rd_fire(r_valid),
        .q_hit(r_s_hit), .q_hit_ptr(r_s_hit_ptr), .q_hit_staging(r_s_hit_staging), // read side's answer
        .s_search(r_q_search), .s_valid(r_q_valid),                                // read side's query in

        // outputs
        .tcam_ready(mc_demux_wr_ready[g]),
        .packet(w_packet), .packet_valid(w_valid), .bank_valid_vector(w_bank), .has_ready(w_has_ready),
        .rd_ptr(w_rd_ptr),
        .q_search(w_q_search), .q_valid(w_q_valid),                                // our query to the read side
        .s_hit(w_s_hit), .s_hit_ptr(w_s_hit_ptr), .s_hit_staging(w_s_hit_staging)  // our answer back
      );

      // only the active half can fire, so mux it onto this rank's issue port
      assign mc_fab_out_valid[g]       = r_valid | w_valid;
      assign mc_fab_out_is_read[g]     = r_valid;
      assign mc_fab_out_packet[g]      = r_valid ? r_packet : w_packet;
      assign mc_fab_out_bank_vector[g] = r_valid ? r_bank   : w_bank;

      // the issue one-hot is the per-bank admit valid for this rank
      assign bank_valid[g] = mc_fab_out_bank_vector[g];

      // per-bank cells: the issued packet admits into its target bank; the bank's admit_ready is
      // its can_drain back to the TCAM. Packet = {rob_idx, slot, daddr}; daddr = {.., row, col}.
      // per-bank command grants (one-hot into the N_BANK banks). Driven by the L3 decode below from
      // the cross-class winner; the select tree (L1/L2/pick-2) sits between here and that decode.
      logic [N_BANK-1:0] grant_act, grant_cas, grant_pre, grant_maint;

      // rank-scope can_* gate: the BG + rank scoreboards' legality, ANDed into each bank's can_act/
      // can_cas below so the per-bank ready outputs already reflect all three timing levels (no
      // separate mask on the arb inputs). Scoreboards + the collected CAS direction are instanced
      // after the arb (their grant events / cas_bank come from the L3 decode).
      logic [N_BG-1:0]   can_act_bg, can_cas_bg;
      logic              can_act_rank, can_cas_rank, can_rd_rank, can_wr_rank;
      logic [N_BANK-1:0] bank_out_op;                  // per-bank head CAS direction (0=rd, 1=wr)
      logic [N_BANK-1:0][ROW_W-1:0] bank_out_row;      // per-bank ACT row payload
      logic [N_BANK-1:0][COL_W-1:0] bank_out_col;      // per-bank CAS column payload
      logic [N_BANK-1:0] bank_idle;                    // per-bank precharged/idle (for refresh)
      logic              maint_pending, maint_done;    // rank refresh engine -> banks
      logic              maint_req;                     // rank refresh engine -> L3 priority

      // per-bank command readiness, collected as [bank-group][lane] for the two-level arb
      logic [N_BG-1:0][N_BANK_PER_BG-1:0] act_rdy, cas_rdy, pre_rdy;

      for (genvar b = 0; b < N_BANK; b++) begin : g_bank
        // per-bank timing scoreboard: absolute deadlines vs gc -> can_act/can_cas/can_pre
        logic sb_can_act, sb_can_cas, sb_can_pre;
        rmc_mc_bank_sb #( .GC_W(GC_W), .TIMER_W(TIMER_W) ) u_sb (
          // inputs
          .mclk(mclk), .mreset(mreset),
          .gc(gc),
          .t_rcd(TIMER_W'(tmg[g].t_rcd)), .t_rp(TIMER_W'(tmg[g].t_rp)), .t_ras(TIMER_W'(tmg[g].t_ras)),
          .t_rtp(TIMER_W'(tmg[g].t_rtp)), .t_wr(TIMER_W'(tmg[g].t_wr_eff)),
          .arb_sb_grant_act(grant_act[b]), .arb_sb_grant_cas(grant_cas[b]), .arb_sb_grant_pre(grant_pre[b]),
          .arb_sb_cas_is_write(~mc_fab_out_is_read[g]),

          // outputs
          .sb_bank_can_act(sb_can_act), .sb_bank_can_cas(sb_can_cas), .sb_bank_can_pre(sb_can_pre)
        );

        rmc_bank #( .IDX_W(ROB_IDX_W), .SPTR_W(SLOT_W) ) u_bank (
          // inputs
          .clk          (mclk),
          .rst_n        (mreset),
          .tcam_bank_valid (bank_valid[g][b]),
          .tcam_bank_idx   (mc_fab_out_packet[g][PKT_W-1 -: ROB_IDX_W]), // CIF rob_index
          .tcam_bank_row   (mc_fab_out_packet[g][ROW_W+COL_W-1 : COL_W]),
          .tcam_bank_col   (mc_fab_out_packet[g][COL_W-1 : 0]),
          .tcam_bank_op    (~mc_fab_out_is_read[g]),                     // rmc_bank: 0 = read, 1 = write
          .tcam_bank_sptr  (mc_fab_out_packet[g][ADDR_W +: SLOT_W]),     // WD/RD-SRAM slot
          // fold the three timing levels: per-bank (bank_sb) & bank-group & rank. A CAS also needs
          // the direction-matched turnaround (read -> can_rd_rank/tWTR, write -> can_wr_rank/tRTW).
          // A pending refresh blocks new ACTs so the banks can drain to idle.
          .sb_bank_can_act (sb_can_act & can_act_bg[b / N_BANK_PER_BG] & can_act_rank & ~maint_pending),
          .sb_bank_can_cas (sb_can_cas & can_cas_bg[b / N_BANK_PER_BG] & can_cas_rank
                                    & (bank_out_op[b] ? can_wr_rank : can_rd_rank)),
          .sb_bank_can_pre (sb_can_pre),
          .arb_bank_grant_act  (grant_act[b]),
          .arb_bank_grant_cas  (grant_cas[b]),
          .arb_bank_grant_pre  (grant_pre[b]),
          .arb_bank_grant_maint(grant_maint[b]),
          .maint_bank_pending  (maint_pending),
          .maint_bank_done     (maint_done),

          // outputs
          .bank_tcam_ready(bank_ready_vector[g][b]),            // row-independent (staged): no issue<->ready loop
          .bank_arb_act_rdy (act_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG]),
          .bank_arb_cas_rdy (cas_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG]),
          .bank_arb_pre_rdy (pre_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG]),
          .bank_arb_op  (bank_out_op[b]),
          .bank_arb_row (bank_out_row[b]),
          .bank_arb_col (bank_out_col[b]),
          .bank_maint_idle  (bank_idle[b]),
          .bank_arb_idx  (bank_idx [g][b]),   // rob_index -> resp mux (parked)
          .bank_arb_sptr (bank_sptr[g][b])    // WD/RD-SRAM slot -> fabric commit mux
        );
      end

      // command arbitration, per rank
      // ACT/CAS: two-level weighted RR - inside each bank-group over its N_BANK_PER_BG banks, then
      // across the N_BG group-winners -> one ACT and one CAS winner / rank. (aging-WRR mode: prio
      // unused; grant_taken is the DFI accept from the L3 CA-mux, qualified to the served path.)
      logic [N_BG-1:0]                    act_grp_win, cas_grp_win;
      logic [N_BG-1:0][BANK_PER_BG_W-1:0] act_grp_idx, cas_grp_idx;
      logic                               act_win, cas_win;
      logic [BG_W-1:0]                    act_bg_sel, cas_bg_sel;
      logic [BANK_W-1:0]                  act_bank, cas_bank;   // winner bank, carried beside L2 select
      // The per-class winners are exposed as rank_* candidates to the top-level rank_d_abr; the
      // cross-class pick, DFI encode and issue grant now happen once, across ranks, below the loop.

      for (genvar bg = 0; bg < N_BG; bg++) begin : g_grp_arb
        rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BANK_PER_BG) ) u_act (
          // inputs
          .mclk(mclk), .mreset(mreset), .ready_vector(act_rdy[bg]), .prio('0),
          .grant_taken(dabr_rank_grant_act[g] & (act_bg_sel == BG_W'(bg))),
          // outputs
          .grant_valid(act_grp_win[bg]), .grant_oh(), .grant_idx(act_grp_idx[bg]) );
        rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BANK_PER_BG) ) u_cas (
          // inputs
          .mclk(mclk), .mreset(mreset), .ready_vector(cas_rdy[bg]), .prio('0),
          .grant_taken(dabr_rank_grant_cas[g] & (cas_bg_sel == BG_W'(bg))),
          // outputs
          .grant_valid(cas_grp_win[bg]), .grant_oh(), .grant_idx(cas_grp_idx[bg]) );
      end

      // L1 done. Per bank-group, act_grp_win[bg]/act_grp_idx[bg] (and cas_*) name that group's
      // winning bank lane.
      //
      // L2 cross-group select: a WRR over the N_BG group winners picks one bank-group (bg_sel).
      // The group arb already resolved the winning lane inside each group, so the L2 output carries
      // that lane beside the group select - the winner bank is the full index { bg_sel, lane } =
      // bg_sel*N_BANK_PER_BG + lane, which matches the b/N_BANK_PER_BG : b%N_BANK_PER_BG split the
      // banks were collected on, so downstream has the whole bank without a second lookup.
      //
      // The rank-scope can_* gate (BG + rank scoreboards) is already folded into each bank's
      // can_act/can_cas up in the g_bank loop, so act_rdy/cas_rdy honour it before L1 - L2 is final.
      rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BG) ) u_act_l2 (
        // inputs
        .mclk(mclk), .mreset(mreset), .ready_vector(act_grp_win), .prio('0), .grant_taken(dabr_rank_grant_act[g]),
        // outputs
        .grant_valid(act_win), .grant_oh(), .grant_idx(act_bg_sel) );
      rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BG) ) u_cas_l2 (
        // inputs
        .mclk(mclk), .mreset(mreset), .ready_vector(cas_grp_win), .prio('0), .grant_taken(dabr_rank_grant_cas[g]),
        // outputs
        .grant_valid(cas_win), .grant_oh(), .grant_idx(cas_bg_sel) );

      assign act_bank = { act_bg_sel, act_grp_idx[act_bg_sel] };
      assign cas_bank = { cas_bg_sel, cas_grp_idx[cas_bg_sel] };

      // PRE: a pick-2 over all the rank's banks (not weighted, not bank-group tiered) -> two
      // precharge winners / rank. pre_rdy is [bank-group][lane] = N_BANK bits, flattened here.
      logic [N_BANK-1:0] pre_rdy_flat;
      assign pre_rdy_flat = pre_rdy;
      logic [N_BANK-1:0] pre0_oh, pre1_oh;
      logic              pre0_win, pre1_win;
      logic [BANK_W-1:0] pre0_idx, pre1_idx;
      rmc_mc_pick2 #( .WIDTH(N_BANK) ) u_pre_pick2 (
        // inputs
        .ready_vector(pre_rdy_flat),

        // outputs
        .g0_valid(pre0_win), .g0_oh(pre0_oh), .g0_idx(pre0_idx),
        .g1_valid(pre1_win), .g1_oh(pre1_oh), .g1_idx(pre1_idx)
      );

      // Expose this rank's per-class winner as a candidate to the top-level rank_d_abr. The cross-
      // class pick (maint > CAS > ACT > PRE), the DQ-bus gate and the DFI encode all happen once,
      // across ranks, below the loop. pre uses pick-2's lane 0 (pre1 is held for the next bundle).
      assign rank_act_valid[g]  = act_win;
      assign rank_act_bank[g]   = act_bank;
      assign rank_act_row[g]    = bank_out_row[act_bank];
      assign rank_cas_valid[g]  = cas_win;
      assign rank_cas_is_wr[g]  = bank_out_op[cas_bank];
      assign rank_cas_bank[g]   = cas_bank;
      assign rank_cas_col[g]    = bank_out_col[cas_bank];
      assign rank_pre0_valid[g] = pre0_win;
      assign rank_pre0_bank[g]  = pre0_idx;
      assign rank_pre1_valid[g] = pre1_win;
      assign rank_pre1_bank[g]  = pre1_idx;
      assign rank_maint_req[g]  = maint_req;

      // Apply rank_d_abr's grant back to this rank's banks. A grant means this rank's exposed winner
      // was issued this cycle; re-apply it to that winner bank (the same bank rank_d_abr used, since
      // its candidate came from these winners). Maint is all-bank refresh -> grant every bank.
      always_comb begin
        grant_act   = '0;
        grant_cas   = '0;
        grant_pre   = '0;
        grant_maint = '0;
        if (dabr_rank_grant_act[g])   grant_act[act_bank] = 1'b1;
        if (dabr_rank_grant_cas[g])   grant_cas[cas_bank] = 1'b1;
        if (dabr_rank_grant_pre[g])   grant_pre           = pre0_oh;
        if (dabr_rank_grant_maint[g]) grant_maint         = '1;
      end

      // BG + rank timing scoreboards, feeding the can_* gate above
      // Grant events: per bank-group, any ACT/CAS grant to one of its banks; per rank, any ACT, the
      // granted CAS split by direction (via the winner bank's head op), and a refresh (maint grant).
      for (genvar bg = 0; bg < N_BG; bg++) begin : g_bg_sb
        rmc_mc_bg_sb #( .GC_W(GC_W), .TIMER_W(TIMER_W) ) u_bg_sb (
          // inputs
          .mclk(mclk), .mreset(mreset), .gc(gc),
          .t_rrd_l(TIMER_W'(tmg[g].t_rrd_l)), .t_ccd_l(TIMER_W'(tmg[g].t_ccd_l)),
          .arb_bgsb_grant_act(|grant_act[bg*N_BANK_PER_BG +: N_BANK_PER_BG]),
          .arb_bgsb_grant_cas(|grant_cas[bg*N_BANK_PER_BG +: N_BANK_PER_BG]),

          // outputs
          .bgsb_bank_can_act(can_act_bg[bg]), .bgsb_bank_can_cas(can_cas_bg[bg])
        );
      end

      wire grant_cas_any = |grant_cas;
      rmc_mc_rank_sb #( .GC_W(GC_W), .TIMER_W(TIMER_W), .RFC_W(RFC_W) ) u_rank_sb (
        // inputs
        .mclk(mclk), .mreset(mreset), .gc(gc),
        .t_rrd_s(TIMER_W'(tmg[g].t_rrd_s)), .t_ccd_s(TIMER_W'(tmg[g].t_ccd_s)),
        .t_faw(TIMER_W'(tmg[g].t_faw)), .t_wtr(TIMER_W'(tmg[g].t_wtr_l)),
        .t_rtw(TIMER_W'(tmg[g].t_rtw)), .t_rfc(RFC_W'(tmg[g].t_rfc1)),
        .arb_rsb_grant_act(|grant_act),
        .arb_rsb_grant_rd (grant_cas_any & ~bank_out_op[cas_bank]),
        .arb_rsb_grant_wr (grant_cas_any &  bank_out_op[cas_bank]),
        .arb_rsb_grant_ref(|grant_maint),

        // outputs
        .rsb_bank_can_act(can_act_rank), .rsb_bank_can_cas(can_cas_rank),
        .rsb_bank_can_rd (can_rd_rank),  .rsb_bank_can_wr (can_wr_rank)
      );

      // maintenance engine: periodic all-bank refresh
      // Drives maint_pending/maint_done to the banks and maint_req into the L3 priority. sel_maint
      // is the grant consume (refresh is top priority, so a request is served the cycle it drains).
      rmc_mc_maint #( .GC_W(GC_W), .REFI_W(14), .RFC_W(RFC_W) ) u_maint (
        // inputs
        .clk(mclk), .rst_n(mreset), .gc(gc),
        .t_refi(tmg[g].t_refi), .t_rfc(RFC_W'(tmg[g].t_rfc1)),
        .bank_maint_all_idle(&bank_idle),
        .arb_maint_granted(dabr_rank_grant_maint[g]),

        // outputs
        .maint_arb_req(maint_req), .maint_bank_pending(maint_pending), .maint_bank_done(maint_done)
      );

    end
  endgenerate




  // ===== data SRAMs, staged at mc_top =====
  // One mc_top is one channel, so there is a single WD-SRAM and a single RD-SRAM here.
  // WD-SRAM holds write lines (CIF writes, fabric reads); RD-SRAM holds read lines
  // (fabric writes, CIF drains). One 64 B line per slot.
  localparam int LINE_W = PKT_BYTES * 8;   // 512 b
  localparam int N_SLOT = 1 << SLOT_W;     // slots

  // MACRO-REPLACE SWAP POINT (the only spot). Behavioural rmc_sram now; to tape out,
  // redefine RMC_DATA_SRAM to a foundry 1W/1R macro wrapper with the SAME ports
  // (clk, we/waddr/wdata, re/raddr/rdata) and RD_LAT=1. The real macro is dual-clock
  // (wr = aclk, rd = dfi); this behavioural stand-in is single-clock and holds only
  // until the rank-demux / async-FIFO aclk boundary is wired. Nothing else changes.
`ifndef RMC_DATA_SRAM
 `define RMC_DATA_SRAM rmc_sram
`endif

  logic              cif_wds_we,    fab_wds_re;
  logic [SLOT_W-1:0] cif_wds_waddr, fab_wds_raddr;
  logic [LINE_W-1:0] cif_wds_wdata, wds_fab_rdata;

  logic              fab_rds_we,    cif_rds_re;
  logic [SLOT_W-1:0] fab_rds_waddr, cif_rds_raddr;
  logic [LINE_W-1:0] fab_rds_wdata, rds_cif_rdata;

  // write-data line store: CIF writes, fabric reads at slot
  `RMC_DATA_SRAM #( .WIDTH(LINE_W), .DEPTH(N_SLOT), .RD_LAT(1), .COLLIDE("READ_FIRST") )
  u_wd_sram (
    .clk   (mclk),
    .we    (cif_wds_we),   .waddr (cif_wds_waddr), .wdata (cif_wds_wdata),
    .re    (fab_wds_re),   .raddr (fab_wds_raddr), .rdata (wds_fab_rdata)
  );

  // read-data line store: fabric writes the returned line, CIF drains
  `RMC_DATA_SRAM #( .WIDTH(LINE_W), .DEPTH(N_SLOT), .RD_LAT(1), .COLLIDE("READ_FIRST") )
  u_rd_sram (
    .clk   (mclk),
    .we    (fab_rds_we),   .waddr (fab_rds_waddr), .wdata (fab_rds_wdata),
    .re    (cif_rds_re),   .raddr (cif_rds_raddr), .rdata (rds_cif_rdata)
  );

  // data fabric: wired to the staged SRAM ports. The cas-commit {rob_idx,slot}
  // tag path, the dfi data bus and the completion channel are tied off until the
  // L3->fabric tag path and the dfi adapter land.
  rmc_mc_data_fabric u_fabric (
    .dfi_clk   (mclk),                 // G=1 stand-in; real dfi_clk comes from the PHY
    .dfi_rst_n (mreset),

    // WD-SRAM read port (fabric reads the write line)
    .fab_wds_re    (fab_wds_re),
    .fab_wds_raddr (fab_wds_raddr),
    .wds_fab_rdata (wds_fab_rdata),

    // RD-SRAM write port (fabric writes the returned line)
    .fab_rds_we    (fab_rds_we),
    .fab_rds_waddr (fab_rds_waddr),
    .fab_rds_wdata (fab_rds_wdata),

    // cas-commit: slot side-muxed from the final CAS winner (driven below). rob_idx/chan parked:
    // rob_idx is the resp path (not planned); chan pends the per-channel question.
    .mc_fab_cas_valid (fab_cas_valid),
    .mc_fab_is_read   (fab_cas_is_read),
    .mc_fab_rob_idx   ('0),
    .mc_fab_slot      (fab_cas_slot),
    .csr_fab_t_wrlat  ('0), .csr_fab_t_rdlat ('0),   // TODO: from timing CSR / PHY

    // dfi data bus: inputs tied, outputs open (adapter/dfi_if not wired yet)
    .dfi_fab_rddata ('0), .dfi_fab_rddata_valid ('0), .dfi_fab_rddata_cs ('0),
    .fab_dfi_wrdata_en (), .fab_dfi_wrdata (), .fab_dfi_wrdata_mask (), .fab_dfi_wrdata_cs (),
    .fab_dfi_rddata_en (),

    // completion channel: open (compl FIFO -> CIF ROBs not wired yet)
    .fab_cmpl_valid (), .fab_cmpl_is_read (), .fab_cmpl_rob_idx (), .fab_cmpl_status ()
  );

  // ===== cross-rank command arbiter + shared gear-1 DFI =====
  // One command bundle per cycle across all ranks (shared CA bus). rank_d_abr arbitrates the per-
  // rank class candidates, folds refresh (rank-exclusive, solo) and packs the bundle; at gear-1
  // only slot 0 issues. The winner rank's CS_n is asserted; the CA address is broadcast to all.
  rmc_mc_rank_d_abr u_rank_abr (
    // inputs
    .mclk(mclk), .mreset(mreset),
    .csr_dabr_gear_cfg(2'b00),                 // gear-1 (1:1); TODO: from PHY/CSR gear register
    .rank_dabr_act_valid (rank_act_valid),  .rank_dabr_act_bank(rank_act_bank),   .rank_dabr_act_row(rank_act_row),
    .rank_dabr_cas_valid (rank_cas_valid),  .rank_dabr_cas_is_wr(rank_cas_is_wr),
    .rank_dabr_cas_bank  (rank_cas_bank),   .rank_dabr_cas_col(rank_cas_col),
    .rank_dabr_pre0_valid(rank_pre0_valid), .rank_dabr_pre0_bank(rank_pre0_bank),
    .rank_dabr_pre1_valid(rank_pre1_valid), .rank_dabr_pre1_bank(rank_pre1_bank),
    .rank_dabr_maint_req (rank_maint_req),
    .dfi_dabr_ca_busy(shared_ca_busy), .dfi_dabr_accept(shared_accept),

    // outputs
    .dabr_phsr_vld0(dabr_phsr_vld0), .dabr_phsr_len0(), .dabr_phsr_kind0(dabr_phsr_kind0),
    .dabr_phsr_rank0(dabr_phsr_rank0), .dabr_phsr_bank0(dabr_phsr_bank0),
    .dabr_phsr_row0(dabr_phsr_row0), .dabr_phsr_col0(dabr_phsr_col0),
    .dabr_phsr_vld1(), .dabr_phsr_len1(), .dabr_phsr_kind1(), .dabr_phsr_rank1(),
    .dabr_phsr_bank1(), .dabr_phsr_row1(), .dabr_phsr_col1(),
    .dabr_rank_grant_act(dabr_rank_grant_act), .dabr_rank_grant_cas(dabr_rank_grant_cas),
    .dabr_rank_grant_pre(dabr_rank_grant_pre), .dabr_rank_grant_maint(dabr_rank_grant_maint)
  );

  // map the packed command (cmd_e) to the DFI encoder's KIND
  localparam logic [2:0] KIND_NOP=3'd0, KIND_ACT=3'd1, KIND_RD=3'd2,
                         KIND_WR=3'd3, KIND_PRE=3'd4, KIND_REF=3'd5;
  logic [2:0] shared_kind;
  always_comb begin
    unique case (dabr_phsr_kind0)
      CMD_ACT:                       shared_kind = KIND_ACT;
      CMD_RD:                        shared_kind = KIND_RD;
      CMD_WR:                        shared_kind = KIND_WR;
      CMD_PRE, CMD_PREAB, CMD_PRESB: shared_kind = KIND_PRE;
      CMD_REFAB, CMD_REFSB:          shared_kind = KIND_REF;
      default:                       shared_kind = KIND_NOP;
    endcase
  end

  // CAS commit to the data fabric: fetch the winning bank's slot by the final arb's winner
  // {rank0,bank0}, qualified by the shared DFI accept and a CAS kind. One (N_RANKS*N_BANK):1 mux.
  // sptr is side-selected here, never carried through the arb (the DFI CA encode never needs it).
  wire cas_kind_commit   = (shared_kind == KIND_RD) | (shared_kind == KIND_WR);
  assign fab_cas_valid   = shared_accept & cas_kind_commit;
  assign fab_cas_is_read = (shared_kind == KIND_RD);
  assign fab_cas_slot    = bank_sptr[dabr_phsr_rank0][dabr_phsr_bank0];

  rmc_mc_dfi_ca #( .CA_W(CA_W), .ROW_W(ROW_W), .COL_W(11), .BG_W(BG_W), .BA_W(BANK_PER_BG_W) ) u_dfi (
    // inputs
    .clk(mclk), .rst_n(mreset),
    .arb_dfi_cmd_valid(dabr_phsr_vld0), .arb_dfi_cmd_kind(shared_kind),
    .arb_dfi_bg(dabr_phsr_bank0[BANK_W-1 : BANK_PER_BG_W]), .arb_dfi_ba(dabr_phsr_bank0[BANK_PER_BG_W-1:0]),
    .arb_dfi_row(dabr_phsr_row0), .arb_dfi_col(11'(dabr_phsr_col0)),

    // outputs
    .dfi_cs_n(shared_cs_n), .dfi_address(shared_ca_addr),
    .dfi_arb_ca_busy(shared_ca_busy), .dfi_arb_accept(shared_accept)
  );

  // shared CA bus: address broadcast to every rank, CS_n asserted only on the winner rank
  always_comb begin
    for (int r = 0; r < N_RANKS; r++) begin
      dfi_address[r] = shared_ca_addr;
      dfi_cs_n[r]    = (RANK_W'(r) == dabr_phsr_rank0) ? shared_cs_n : 1'b1;
    end
  end

endmodule : rmc_mc_top
