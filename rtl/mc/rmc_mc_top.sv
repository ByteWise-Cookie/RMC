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
// Mode-register writes: rmc_mc_mrw_driver closes the target rank (close_req -> every bank's
// maint_pending), waits for rank_idle and for rmc_mc_dq_drain, then presents the MRW.
// Refresh / RFM use the same per-bank maint_pending through ref_req; a bank in refresh is not IDLE,
// so an MR write waits for it, and gate_mr keeps a refresh from starting during an MR write.
//
// One instance per channel. init_done comes from the single rmc_init (see rmc_mc_subsys): until it
// is high no bank is granted ACT, CAS, PRE or maintenance and no MR write is accepted. Requests may
// still queue in the schedulers and banks.
//
// TODO (not here yet): rank demux feeding the per-rank intake, the async req/compl FIFO boundary,
// the command arbiter (grants are tied off), the refresh/RFM engine behind ref_req/ref_done, and
// the DFI command fabric on the issue side.

import rmc_cfg_pkg::*;

module rmc_mc_top #(
  parameter int DEPTH     = PKTS_PER_RANK,   // scheduler entries per direction, per rank
  parameter int ROB_IDX_W = 5,               // CIF rob_index tag width
  parameter int SLOT_W    = 6,               // WD/RD-SRAM slot width
  parameter int QUANTUM   = 8,               // WLRE back-to-back issues before a forced yield
  parameter int MR_ADDR_W = 6,               // mode-register address width
  parameter int MR_DATA_W = 8,               // mode-register data width

  // derived
  localparam int ADDR_W = DADDR_W,
  localparam int META_W = ROB_IDX_W + SLOT_W,
  localparam int PKT_W  = META_W + ADDR_W,
  localparam int PTR_W  = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int GC_W   = 20,                // global cycle counter width (spec block #20)
  localparam int TIMER_W = 11,               // CSR timing-value width
  localparam int TMRD_W  = 14                // T_MRD width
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
  output logic [N_RANKS-1:0][N_BANK-1:0]  out_bank_vector,

  // DQ occupancy bounds per CAS, in mclk cycles (see rmc_mc_dq_drain; must be upper bounds)
  input  logic [TIMER_W-1:0]              t_rd_dq,
  input  logic [TIMER_W-1:0]              t_wr_dq,

  // refresh / RFM engine (not built): per-bank request (held until done) and done pulse
  input  logic [N_RANKS-1:0][N_BANK-1:0]  ref_req,
  input  logic [N_RANKS-1:0][N_BANK-1:0]  ref_done,

  // DRAM initialization complete (rmc_init): releases the scheduler grants
  input  logic                            init_done,

  // runtime mode-register write (to rmc_csr, Power Mgmt; see rmc_mc_mrw_driver)
  input  logic [TMRD_W-1:0]               t_mrd,
  input  logic                            mr_wr_req,
  output logic                            mr_wr_ready,
  input  logic [MR_ADDR_W-1:0]            mr_wr_addr,
  input  logic [MR_DATA_W-1:0]            mr_wr_data,
  input  logic [RANK_W-1:0]               mr_wr_rank,
  input  logic                            mr_wr_require_idle,
  output logic                            mr_wr_busy,
  output logic                            mr_wr_done,
  output logic                            mr_wr_error,
  input  logic [N_RANKS-1:0]              gate_pwr,
  output logic [N_RANKS-1:0]              gate_mr,
  output logic                            mr_issue_pending,   // command channel not yet agreed
  output logic [RANK_W-1:0]               mr_issue_rank,
  output logic [MR_ADDR_W-1:0]            mr_issue_addr,
  output logic [MR_DATA_W-1:0]            mr_issue_data,
  input  logic                            mr_sched_ack,

  // drain status
  output logic [N_RANKS-1:0]              rank_idle,
  output logic                            dq_drained
);

  // bank admit (one-hot per issued packet) and bank readiness, both per {rank,bank}. The TCAM
  // issues into a bank via bank_valid; the bank's admit_ready is its can_drain back to the TCAM.
  logic [N_RANKS-1:0][N_BANK-1:0] bank_valid;
  logic [N_RANKS-1:0][N_BANK-1:0] bank_ready_vector;

  // real per-bank DRAM state and CAS events, for the maintenance drain
  logic [N_RANKS-1:0][N_BANK-1:0] bank_idle;
  logic [N_RANKS-1:0][N_BANK-1:0] rd_cas, wr_cas;
  logic [N_RANKS-1:0]             mr_close_req;
  logic                           cas_hold;

  // free-running global cycle counter (spec block #20): the shared time base every per-bank
  // scoreboard compares its absolute deadlines against. Read-only to the banks.
  logic [GC_W-1:0] gc;
  always_ff @(posedge mclk or negedge mreset)
    if (!mreset) gc <= '0;
    else         gc <= gc + GC_W'(1);

  rmc_mc_mrw_driver #(
    .MR_ADDR_W(MR_ADDR_W), .MR_DATA_W(MR_DATA_W), .GC_W(GC_W), .TMRD_W(TMRD_W)
  ) u_mrw (
    .mclk(mclk), .mreset(mreset),
    .init_done(init_done), .gc(gc), .t_mrd(t_mrd),
    .mr_wr_req(mr_wr_req), .mr_wr_ready(mr_wr_ready),
    .mr_wr_addr(mr_wr_addr), .mr_wr_data(mr_wr_data), .mr_wr_rank(mr_wr_rank),
    .mr_wr_require_idle(mr_wr_require_idle),
    .mr_wr_busy(mr_wr_busy), .mr_wr_done(mr_wr_done), .mr_wr_error(mr_wr_error),
    .gate_pwr(gate_pwr), .rank_idle(rank_idle), .dq_drained(dq_drained),
    .gate_mr(gate_mr), .close_req(mr_close_req), .cas_hold(cas_hold),
    .issue_pending(mr_issue_pending), .req_rank(mr_issue_rank),
    .req_mr_addr(mr_issue_addr), .req_mr_data(mr_issue_data),
    .sched_ack(mr_sched_ack)
  );

  rmc_mc_dq_drain #( .N_SRC(N_RANKS*N_BANK), .TIMER_W(TIMER_W) ) u_dq_drain (
    .mclk(mclk), .mreset(mreset),
    .rd_cas(rd_cas), .wr_cas(wr_cas),
    .t_rd_dq(t_rd_dq), .t_wr_dq(t_wr_dq),
    .dq_drained(dq_drained)
  );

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

      assign rank_idle[g] = &bank_idle[g];

      // only the active half can fire, so mux it onto this rank's issue port
      assign out_valid[g]       = r_valid | w_valid;
      assign out_is_read[g]     = r_valid;
      assign out_packet[g]      = r_valid ? r_packet : w_packet;
      assign out_bank_vector[g] = r_valid ? r_bank   : w_bank;

      // the issue one-hot is the per-bank admit valid for this rank
      assign bank_valid[g] = out_bank_vector[g];

      // per-bank cells: the issued packet admits into its target bank; the bank's admit_ready is
      // its can_drain back to the TCAM. Packet = {rob_idx, slot, daddr}; daddr = {.., row, col}.
      for (genvar b = 0; b < N_BANK; b++) begin : g_bank
        // per-bank command grants. TODO: driven by the command arb; tied off until it exists, so
        // the FSM and the scoreboard see the same (idle) events and stay consistent.
        wire arb_grant_act, arb_grant_cas, arb_grant_pre, arb_grant_maint;
        assign arb_grant_act   = 1'b0;
        assign arb_grant_cas   = 1'b0;
        assign arb_grant_pre   = 1'b0;
        assign arb_grant_maint = 1'b0;

        logic grant_act, grant_cas, grant_pre, grant_maint;
        // nothing reaches the DRAM before initialization has completed
        assign grant_act   = arb_grant_act & init_done;
        assign grant_cas   = arb_grant_cas & init_done;
        assign grant_pre   = arb_grant_pre & init_done;
        // refresh may enter only for its own request, never while an MR write owns the rank
        // (a bank closed for an MR write is IDLE with maint_pending and must stay IDLE)
        assign grant_maint = arb_grant_maint & ref_req[g][b] & ~gate_mr[g] & init_done;

        logic bank_out_op;                                   // op of the CAS being granted
        assign rd_cas[g][b] = grant_cas & ~bank_out_op;
        assign wr_cas[g][b] = grant_cas &  bank_out_op;

        // per-bank timing scoreboard: absolute deadlines vs gc -> can_act/can_cas/can_pre
        logic sb_can_act, sb_can_cas, sb_can_pre;
        rmc_mc_bank_sb #( .GC_W(GC_W), .TIMER_W(TIMER_W) ) u_sb (
          .mclk(mclk), .mreset(mreset),
          .gc(gc),
          // TODO: timing values from the CSR shadow; zero until wired (deadlines = gc, always legal)
          .t_rcd('0), .t_rp('0), .t_ras('0), .t_rtp('0), .t_wr('0),
          .grant_act(grant_act), .grant_cas(grant_cas), .grant_pre(grant_pre),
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
          .grant_act    (grant_act),
          .grant_cas    (grant_cas),
          .grant_pre    (grant_pre),
          .grant_maint  (grant_maint),
          // close the page and hold off ACT for an MR write or a refresh / RFM
          .maint_pending(mr_close_req[g] | ref_req[g][b]),
          .maint_done   (ref_done[g][b]),
          .bank_idle    (bank_idle[g][b]),
          .cas_hold     (cas_hold),
          .out_op       (bank_out_op)
          // TODO: the rest of the issued ACT/CAS/PRE payload (out_*) -> DFI command fabric.
        );
      end
    end
  endgenerate

endmodule : rmc_mc_top
