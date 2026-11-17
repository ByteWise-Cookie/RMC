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
// bank-group-aware command arbitration tree. The banks are grouped: N_BANK = N_BG bank-groups x
// N_BANK_PER_BG banks. Each bank raises act_rdy/cas_rdy/pre_rdy; those are collected as
// [bank-group][lane] and arbitrated in two levels, one tree per command class (act, cas, pre):
//
//   L1  per bank-group : weighted RR over the group's N_BANK_PER_BG banks -> one winner / group
//   L2  across groups  : weighted RR over the N_BG group-winners          -> the rank's winner
//
// Grouping this way keeps same-bank-group spacing (tCCD_L / tRRD_L) and cross-group rotation (hide
// ACTs, spread CAS) visible to the picker instead of a flat N_BANK scan.
//
// TODO (not here yet): decode the arb winners { bg_sel, grp_idx[bg_sel] } back into the per-bank
// grant one-hots + route the DFI consume as grant_taken, the CSR timing values, the rank demux +
// async req/compl FIFO boundary upstream, and the DFI command fabric on the issue side.

import rmc_cfg_pkg::*;

module rmc_mc_top #(
  parameter int DEPTH     = PKTS_PER_RANK,   // scheduler entries per direction, per rank
  parameter int ROB_IDX_W = 5,               // CIF rob_index tag width
  parameter int SLOT_W    = 6,               // WD/RD-SRAM slot width
  parameter int QUANTUM   = 8,               // WLRE back-to-back issues before a forced yield

  // derived
  localparam int ADDR_W = DADDR_W,
  localparam int META_W = ROB_IDX_W + SLOT_W,
  localparam int PKT_W  = META_W + ADDR_W,
  localparam int PTR_W  = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int GC_W   = 20,                // global cycle counter width (spec block #20)
  localparam int TIMER_W = 11                // CSR timing-value width
)(
  input  logic                 mclk,
  input  logic                 mreset,

  // per-rank read intake (from the rank demux)
  input  logic [N_RANKS-1:0]              rd_pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0]   rd_pkt,
  output logic [N_RANKS-1:0]              rd_tcam_ready,

  // per-rank write intake (from the rank demux)
  input  logic [N_RANKS-1:0]              wr_pkt_valid,
  input  logic [N_RANKS-1:0][PKT_W-1:0]   wr_pkt,
  output logic [N_RANKS-1:0]              wr_tcam_ready,

  // per-rank muxed issue (active direction)
  output logic [N_RANKS-1:0]              out_valid,
  output logic [N_RANKS-1:0]              out_is_read,
  output logic [N_RANKS-1:0][PKT_W-1:0]   out_packet,
  output logic [N_RANKS-1:0][N_BANK-1:0]  out_bank_vector
);

  // bank admit (one-hot per issued packet) and bank readiness, both per {rank,bank}. The TCAM
  // issues into a bank via bank_valid; the bank's admit_ready is its can_drain back to the TCAM.
  logic [N_RANKS-1:0][N_BANK-1:0] bank_valid;
  logic [N_RANKS-1:0][N_BANK-1:0] bank_ready_vector;

  // free-running global cycle counter (spec block #20): the shared time base every per-bank
  // scoreboard compares its absolute deadlines against. Read-only to the banks.
  logic [GC_W-1:0] gc;
  always_ff @(posedge mclk or negedge mreset)
    if (!mreset) gc <= '0;
    else         gc <= gc + GC_W'(1);

  genvar g;
  generate
    for (g = 0; g < N_RANKS; g++) begin : g_rank
      // issue + readiness from each half
      logic r_valid, w_valid;
      logic r_has_ready, w_has_ready;

      // WLRE: shared direction selector (1 = read drives, 0 = write drives)
      logic mode;
      rmc_mc_wlre #( .QUANTUM(QUANTUM) ) u_wlre (
        .mclk(mclk), .mreset(mreset),
        .rd_has_ready(r_has_ready), .wr_has_ready(w_has_ready),
        .rd_issued(r_valid),        .wr_issued(w_valid),
        .mode(mode)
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
        .mclk(mclk), .mreset(mreset),
        .pkt_valid(rd_pkt_valid[g]), .pkt(rd_pkt[g]), .tcam_ready(rd_tcam_ready[g]),
        .wlre_mode(mode), .bank_ready_vector(bank_ready_vector[g]),
        .packet(r_packet), .packet_valid(r_valid), .bank_valid_vector(r_bank), .has_ready(r_has_ready),
        .rd_ptr(r_rd_ptr), .compl_rd_ptr(w_rd_ptr), .compl_rd_fire(w_valid),
        // query out to the write side
        .q_search(r_q_search), .q_valid(r_q_valid),
        .q_hit(w_s_hit), .q_hit_ptr(w_s_hit_ptr), .q_hit_staging(w_s_hit_staging),
        // answer back to the write side's query
        .s_search(w_q_search), .s_valid(w_q_valid),
        .s_hit(r_s_hit), .s_hit_ptr(r_s_hit_ptr), .s_hit_staging(r_s_hit_staging)
      );

      // write half: queries the read CAM, answers the read side's query
      rmc_mc_packet_tcam #(
        .DIR_IS_READ(1'b0), .DEPTH(DEPTH), .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W)
      ) u_write (
        .mclk(mclk), .mreset(mreset),
        .pkt_valid(wr_pkt_valid[g]), .pkt(wr_pkt[g]), .tcam_ready(wr_tcam_ready[g]),
        .wlre_mode(mode), .bank_ready_vector(bank_ready_vector[g]),
        .packet(w_packet), .packet_valid(w_valid), .bank_valid_vector(w_bank), .has_ready(w_has_ready),
        .rd_ptr(w_rd_ptr), .compl_rd_ptr(r_rd_ptr), .compl_rd_fire(r_valid),
        // query out to the read side
        .q_search(w_q_search), .q_valid(w_q_valid),
        .q_hit(r_s_hit), .q_hit_ptr(r_s_hit_ptr), .q_hit_staging(r_s_hit_staging),
        // answer back to the read side's query
        .s_search(r_q_search), .s_valid(r_q_valid),
        .s_hit(w_s_hit), .s_hit_ptr(w_s_hit_ptr), .s_hit_staging(w_s_hit_staging)
      );

      // only the active half can fire, so mux it onto this rank's issue port
      assign out_valid[g]       = r_valid | w_valid;
      assign out_is_read[g]     = r_valid;
      assign out_packet[g]      = r_valid ? r_packet : w_packet;
      assign out_bank_vector[g] = r_valid ? r_bank   : w_bank;

      // the issue one-hot is the per-bank admit valid for this rank
      assign bank_valid[g] = out_bank_vector[g];

      // per-bank cells: the issued packet admits into its target bank; the bank's admit_ready is
      // its can_drain back to the TCAM. Packet = {rob_idx, slot, daddr}; daddr = {.., row, col}.
      // per-bank command grants (one-hot into the N_BANK banks). TODO: decode from the arb winners.
      logic [N_BANK-1:0] grant_act, grant_cas, grant_pre, grant_maint;
      assign grant_act   = '0;
      assign grant_cas   = '0;
      assign grant_pre   = '0;
      assign grant_maint = '0;

      // per-bank command readiness, collected as [bank-group][lane] for the two-level arb
      logic [N_BG-1:0][N_BANK_PER_BG-1:0] act_rdy, cas_rdy, pre_rdy;

      for (genvar b = 0; b < N_BANK; b++) begin : g_bank
        // per-bank timing scoreboard: absolute deadlines vs gc -> can_act/can_cas/can_pre
        logic sb_can_act, sb_can_cas, sb_can_pre;
        rmc_mc_bank_sb #( .GC_W(GC_W), .TIMER_W(TIMER_W) ) u_sb (
          .mclk(mclk), .mreset(mreset),
          .gc(gc),
          // TODO: timing values from the CSR shadow; zero until wired (deadlines = gc, always legal)
          .t_rcd('0), .t_rp('0), .t_ras('0), .t_rtp('0), .t_wr('0),
          .grant_act(grant_act[b]), .grant_cas(grant_cas[b]), .grant_pre(grant_pre[b]),
          .cas_is_write(~out_is_read[g]),
          .can_act(sb_can_act), .can_cas(sb_can_cas), .can_pre(sb_can_pre)
        );

        rmc_bank #( .SPTR_W(SLOT_W) ) u_bank (
          .clk          (mclk),
          .rst_n        (mreset),
          .admit_valid  (bank_valid[g][b]),
          .admit_rdy_any(bank_ready_vector[g][b]),           // row-independent: no issue<->ready loop
          .admit_row    (out_packet[g][ROW_W+COL_W-1 : COL_W]),
          .admit_col    (out_packet[g][COL_W-1 : 0]),
          .admit_op     (~out_is_read[g]),                     // rmc_bank: 0 = read, 1 = write
          .admit_sptr   (out_packet[g][ADDR_W +: SLOT_W]),     // WD/RD-SRAM slot
          .can_act      (sb_can_act),
          .can_cas      (sb_can_cas),
          .can_pre      (sb_can_pre),
          .grant_act    (grant_act[b]),
          .grant_cas    (grant_cas[b]),
          .grant_pre    (grant_pre[b]),
          .grant_maint  (grant_maint[b]),
          .act_rdy (act_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG]),
          .cas_rdy (cas_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG]),
          .pre_rdy (pre_rdy[b / N_BANK_PER_BG][b % N_BANK_PER_BG])
          // TODO: maintenance (maint_pending/maint_done) and the issued ACT/CAS/PRE payload
          // (out_*) -> DFI command fabric.
        );
      end

      // --- two-level command arbitration (per rank) ---
      // L1: inside each bank-group, a weighted RR over its N_BANK_PER_BG banks -> one winner per
      //     group per class (act, cas, pre). L2: a weighted RR over the N_BG group-winners -> the
      //     rank's one winner per class. (aging-WRR mode: prio unused; grant_taken is the DFI
      //     consume pulse - tied off until the command fabric lands, so the aging holds for now.)
      logic [N_BG-1:0]                    act_grp_win, cas_grp_win, pre_grp_win;
      logic [N_BG-1:0][BANK_PER_BG_W-1:0] act_grp_idx, cas_grp_idx, pre_grp_idx;

      for (genvar bg = 0; bg < N_BG; bg++) begin : g_grp_arb
        rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BANK_PER_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_act (
          .mclk(mclk), .mreset(mreset), .ready_vector(act_rdy[bg]), .prio('0), .grant_taken(1'b0),
          .grant_valid(act_grp_win[bg]), .grant_oh(), .grant_idx(act_grp_idx[bg]) );
        rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BANK_PER_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_cas (
          .mclk(mclk), .mreset(mreset), .ready_vector(cas_rdy[bg]), .prio('0), .grant_taken(1'b0),
          .grant_valid(cas_grp_win[bg]), .grant_oh(), .grant_idx(cas_grp_idx[bg]) );
        rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BANK_PER_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_pre (
          .mclk(mclk), .mreset(mreset), .ready_vector(pre_rdy[bg]), .prio('0), .grant_taken(1'b0),
          .grant_valid(pre_grp_win[bg]), .grant_oh(), .grant_idx(pre_grp_idx[bg]) );
      end

      // L2: across bank-groups -> the rank's winning group per class
      logic            act_win, cas_win, pre_win;
      logic [BG_W-1:0] act_bg_sel, cas_bg_sel, pre_bg_sel;
      rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_act_top (
        .mclk(mclk), .mreset(mreset), .ready_vector(act_grp_win), .prio('0), .grant_taken(1'b0),
        .grant_valid(act_win), .grant_oh(), .grant_idx(act_bg_sel) );
      rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_cas_top (
        .mclk(mclk), .mreset(mreset), .ready_vector(cas_grp_win), .prio('0), .grant_taken(1'b0),
        .grant_valid(cas_win), .grant_oh(), .grant_idx(cas_bg_sel) );
      rmc_mc_wrr_arb #( .INPUT_WIDTH(N_BG), .WEIGHT_WIDTH(2), .PRIO_WIDTH(1), .PRIORITY_EN(1'b0) ) u_pre_top (
        .mclk(mclk), .mreset(mreset), .ready_vector(pre_grp_win), .prio('0), .grant_taken(1'b0),
        .grant_valid(pre_win), .grant_oh(), .grant_idx(pre_bg_sel) );

      // TODO: winning bank = { *_bg_sel, *_grp_idx[*_bg_sel] } -> drive grant_act/cas/pre one-hot
      // into the N_BANK banks, and route the DFI consume pulse back as grant_taken to both levels.


    end
  endgenerate




endmodule : rmc_mc_top
