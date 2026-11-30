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
// Mode-register reads: the same driver and issue boundary (mr_issue_is_read), with
// rmc_mc_rd_capture on the DFI read-data pins. The result leaves on mrr_*, not through the CIF.
// An MRR's data occupies DQ, so its issue is counted in the DQ drain like a read CAS.
//
// MR polling: rmc_mc_mr_poll is a second requester of the same MRR path. Software (mrr_req,
// mr_wr_req) has priority: the poller's request is offered only while neither is waiting. Whoever
// was accepted owns the transaction, so mrr_busy / mrr_data_valid / mrr_error report software
// reads only and poll results appear on poll_*. A poll in progress delays a software request by
// that one transaction.
//
// COMMAND PATH (v1: ACT, PRE, MRW, MRR). One command per mclk for the channel:
//
//   cycle N    selection = commit. An MR command pending at the MR driver goes first (mr_take);
//              otherwise rmc_mc_wrr_arb picks among eligible banks and that bank is granted in the
//              same cycle (rmc_bank advances on the grant). The rank-timing tracker records the
//              selected command in this cycle.
//   cycle N+1  the command is on dfi_cs / dfi_address (encoder -> packer register). Nothing can
//              stall or cancel it. mr_on_pins is the MR driver's sched_ack.
//
// A bank is eligible when its own state and scoreboard allow it (act_rdy / pre_rdy), and for ACT
// the rank / bank-group tracker (act_ok) and cfg_act_enable; always init_done and not gate_mr.
// The two timing sources stay separate and are ANDed here.
//
// cfg_act_enable has no default. TIE IT LOW until normal column commands exist: rmc_bank only
// precharges after the queued accesses have been issued, so an opened page could never close, and
// an MR write or read to that rank would wait for ever. PRE is not affected by it.
//
// NOT HERE: READ / WRITE issue and data, REF (arb_grant_cas / arb_grant_maint are tied off; they
// are also the hooks testbenches force to stand in for the missing logic), so ref_req must be 0 in
// a real system. Also normal READ data capture and completion, rank demux feeding the per-rank
// intake, the async req/compl FIFO boundary.

import rmc_cfg_pkg::*;

module rmc_mc_top #(
  parameter int DEPTH     = PKTS_PER_RANK,   // scheduler entries per direction, per rank
  parameter int ROB_IDX_W = 5,               // CIF rob_index tag width
  parameter int SLOT_W    = 6,               // WD/RD-SRAM slot width
  parameter int QUANTUM   = 8,               // WLRE back-to-back issues before a forced yield
  parameter int MR_ADDR_W = 8,               // mode-register address width
  parameter int MR_DATA_W = 8,               // mode-register data width
  parameter int PHASES    = 4,               // DFI phases / data words per mclk
  parameter int RDV_W     = DQ_W / 8,        // dfi_rddata_valid bits per word (PHY)
  parameter int N_DEV     = DQ_W / 4,        // MR-poll result slots (x4 devices on the channel)

  // derived
  localparam int ADDR_W = DADDR_W,
  localparam int META_W = ROB_IDX_W + SLOT_W,
  localparam int PKT_W  = META_W + ADDR_W,
  localparam int PTR_W  = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int GC_W   = 20,                // global cycle counter width (spec block #20)
  localparam int TIMER_W = 11,               // CSR timing-value width
  localparam int TMRD_W  = 14,               // T_MRD width
  localparam int RDT_W   = 8,                // read-data timing input width
  localparam int LANE_W  = $clog2(DQ_W),
  localparam int RKT_W   = 8                 // rank / bank-group timing value width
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
  output logic                            mr_issue_pending,   // the MR command boundary (observation)
  output logic [RANK_W-1:0]               mr_issue_rank,
  output logic [MR_ADDR_W-1:0]            mr_issue_addr,
  output logic [MR_DATA_W-1:0]            mr_issue_data,
  output logic                            mr_issue_is_read,   // the pending command is an MRR

  // runtime mode-register read (no software interface yet)
  input  logic                            mrr_req,
  output logic                            mrr_ready,
  input  logic [MR_ADDR_W-1:0]            mrr_req_addr,
  input  logic [RANK_W-1:0]               mrr_req_rank,
  output logic                            mrr_busy,
  output logic                            mrr_data_valid,     // pulse
  output logic [7:0]                      mrr_data,
  output logic [RANK_W-1:0]               mrr_rank,
  output logic                            mrr_error,          // pulse: burst format wrong
  output logic                            mr_fatal,           // sticky: data never arrived
  output logic                            rd_unexpected,      // sticky: unasked-for read data

  // MRR configuration (see rmc_mc_mrw_driver, rmc_mc_rd_capture, rmc_mrr_extract)
  input  logic [TMRD_W-1:0]               t_mrr,
  input  logic [GC_W-1:0]                 t_mrr_timeout,
  input  logic [RDT_W-1:0]                t_rddata_en,
  input  logic [RDT_W-1:0]                t_rddata_cs,
  input  logic [RDT_W-1:0]                t_rddata_cs_len,
  input  logic [LANE_W-1:0]               cfg_mrr_lane,
  input  logic                            cfg_ui_hi_first,

  // periodic mode-register polling (see rmc_mc_mr_poll)
  input  logic [GC_W-1:0]                 poll_interval,      // cycles, 0 = off (CSR)
  input  logic [7:0]                      cfg_poll_mr_addr,
  input  logic [N_RANKS-1:0]              cfg_poll_rank_en,
  input  logic [N_DEV-1:0]                cfg_poll_dev_en,
  input  logic [N_DEV-1:0][LANE_W-1:0]    cfg_poll_lane,
  output logic                            poll_busy,
  output logic                            poll_halted,
  output logic [N_RANKS-1:0][N_DEV-1:0][7:0] poll_data,
  output logic [N_RANKS-1:0][N_DEV-1:0]   poll_valid,
  output logic [N_RANKS-1:0][N_DEV-1:0]   poll_err,
  output logic [N_RANKS-1:0][7:0]         poll_mr_addr,
  output logic                            poll_update,
  output logic [RANK_W-1:0]               poll_update_rank,

  // DFI read data (this channel)
  input  logic                            dfi_init_start,     // resets the read word pointer
  output logic [PHASES-1:0]               dfi_rddata_en,
  output logic [PHASES-1:0][N_RANKS-1:0]  dfi_rddata_cs,
  input  logic [PHASES-1:0][2*DQ_W-1:0]   dfi_rddata,
  input  logic [PHASES-1:0][RDV_W-1:0]    dfi_rddata_valid,

  // drain status
  output logic [N_RANKS-1:0]              rank_idle,
  output logic                            dq_drained,

  // command issue. See header: cfg_act_enable stays low until column commands exist
  input  logic                            cfg_act_enable,
  output logic [PHASES-1:0][N_RANKS-1:0]  dfi_cs,             // active low
  output logic [PHASES-1:0][13:0]         dfi_address,

  // per-bank timing, mclk cycles between grants (rmc_mc_bank_sb)
  input  logic [TIMER_W-1:0]              t_rcd,
  input  logic [TIMER_W-1:0]              t_rp,
  input  logic [TIMER_W-1:0]              t_ras,
  input  logic [TIMER_W-1:0]              t_rtp,
  input  logic [TIMER_W-1:0]              t_wr,

  // rank / bank-group timing, mclk cycles between grants (rmc_mc_rank_timing)
  input  logic [RKT_W-1:0]                t_rrd_s,
  input  logic [RKT_W-1:0]                t_rrd_l,
  input  logic [RKT_W-1:0]                t_faw,
  input  logic [RKT_W-1:0]                t_ccd_s,
  input  logic [RKT_W-1:0]                t_ccd_l,
  input  logic [RKT_W-1:0]                t_ccd_l_wr,
  input  logic [RKT_W-1:0]                t_rtw,
  input  logic [RKT_W-1:0]                t_wtr_s,
  input  logic [RKT_W-1:0]                t_wtr_l,
  input  logic [RKT_W-1:0]                t_cs_rr,
  input  logic [RKT_W-1:0]                t_cs_ww,
  input  logic [RKT_W-1:0]                t_cs_rw,
  input  logic [RKT_W-1:0]                t_cs_wr
);

  // ------------------------------------------------------------------ command selection signals
  localparam int N_TOT = N_RANKS * N_BANK;             // arbiter inputs: index = rank*N_BANK+bank
  localparam int SEL_W = (N_TOT > 1) ? $clog2(N_TOT) : 1;

  logic [N_TOT-1:0]                 want_act, want_pre, ready_vector, arb_oh;
  wire  [ROW_W-1:0]                 bank_row [N_TOT];  // row each bank would open
  logic                             arb_valid, mr_take, bank_take, mr_on_pins;
  logic [SEL_W-1:0]                 arb_idx;
  logic [N_RANKS-1:0][N_BG-1:0]     act_ok;

  // bank admit (one-hot per issued packet) and bank readiness, both per {rank,bank}. The TCAM
  // issues into a bank via bank_valid; the bank's admit_ready is its can_drain back to the TCAM.
  logic [N_RANKS-1:0][N_BANK-1:0] bank_valid;
  logic [N_RANKS-1:0][N_BANK-1:0] bank_ready_vector;

  // real per-bank DRAM state and CAS events, for the maintenance drain
  logic [N_RANKS-1:0][N_BANK-1:0] bank_idle;
  logic [N_RANKS-1:0][N_BANK-1:0] rd_cas, wr_cas;
  logic [N_RANKS-1:0]             mr_close_req;
  logic                           cas_hold;
  logic                           rd_start, rd_done, rd_abort;
  logic [7:0][2*DQ_W-1:0]         rd_burst;

  // MRR requesters: software and the poller
  logic                  poll_req, drv_mrr_ready, drv_mrr_busy, owner_poll;
  logic                  cap_data_valid, cap_error;
  logic [7:0]            poll_req_addr;
  logic [RANK_W-1:0]     poll_req_rank;

  wire sw_waiting = mrr_req | mr_wr_req;
  wire poll_offer = poll_req & ~sw_waiting;
  wire drv_mrr_req = mrr_req | poll_offer;
  wire [MR_ADDR_W-1:0] drv_mrr_addr = mrr_req ? mrr_req_addr : MR_ADDR_W'(poll_req_addr);
  wire [RANK_W-1:0]    drv_mrr_rank = mrr_req ? mrr_req_rank : poll_req_rank;
  wire poll_ready = drv_mrr_ready & ~sw_waiting;

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset)                           owner_poll <= 1'b0;
    else if (drv_mrr_req & drv_mrr_ready)  owner_poll <= ~mrr_req;   // who was accepted
    else if (mr_wr_req & mr_wr_ready)      owner_poll <= 1'b0;
  end

  assign mrr_ready      = drv_mrr_ready;
  assign mrr_busy       = drv_mrr_busy & ~owner_poll;
  assign mrr_data_valid = cap_data_valid & ~owner_poll;
  assign mrr_error      = cap_error & ~owner_poll;

  rmc_mc_mr_poll #(
    .N_RANKS(N_RANKS), .N_DEV(N_DEV), .DQ_W(DQ_W), .INTERVAL_W(GC_W)
  ) u_poll (
    .mclk(mclk), .mreset(mreset), .init_done(init_done),
    .interval(poll_interval), .cfg_mr_addr(cfg_poll_mr_addr), .cfg_rank_en(cfg_poll_rank_en),
    .cfg_dev_en(cfg_poll_dev_en), .cfg_lane(cfg_poll_lane), .cfg_ui_hi_first(cfg_ui_hi_first),
    .gate_pwr(gate_pwr),
    .req(poll_req), .ready(poll_ready), .req_addr(poll_req_addr), .req_rank(poll_req_rank),
    .done(rd_done & owner_poll), .burst(rd_burst), .fatal(mr_fatal),
    .poll_busy(poll_busy), .poll_halted(poll_halted), .poll_data(poll_data),
    .poll_valid(poll_valid), .poll_err(poll_err), .poll_mr_addr(poll_mr_addr),
    .poll_update(poll_update), .poll_update_rank(poll_update_rank)
  );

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
    .t_mrr(t_mrr), .t_mrr_timeout(t_mrr_timeout),
    .mrr_req(drv_mrr_req), .mrr_ready(drv_mrr_ready), .mrr_req_addr(drv_mrr_addr),
    .mrr_req_rank(drv_mrr_rank), .mrr_busy(drv_mrr_busy), .mr_fatal(mr_fatal),
    .rd_start(rd_start), .rd_done(rd_done), .rd_abort(rd_abort),
    .req_is_read(mr_issue_is_read),
    .mr_wr_busy(mr_wr_busy), .mr_wr_done(mr_wr_done), .mr_wr_error(mr_wr_error),
    .gate_pwr(gate_pwr), .rank_idle(rank_idle), .dq_drained(dq_drained),
    .gate_mr(gate_mr), .close_req(mr_close_req), .cas_hold(cas_hold),
    .issue_pending(mr_issue_pending), .req_rank(mr_issue_rank),
    .req_mr_addr(mr_issue_addr), .req_mr_data(mr_issue_data),
    .sched_ack(mr_on_pins)
  );

  rmc_mc_rd_capture #(
    .PHASES(PHASES), .N_RANKS(N_RANKS), .DQ_W(DQ_W), .RDV_W(RDV_W), .T_W(RDT_W)
  ) u_rd_capture (
    .mclk(mclk), .mreset(mreset), .ptr_clr(dfi_init_start),
    .start(rd_start), .start_rank(mr_issue_rank), .start_phase('0),                       // commands start in phase 0
    .abort(rd_abort), .done(rd_done), .burst(rd_burst),
    .t_rddata_en(t_rddata_en), .t_rddata_cs(t_rddata_cs), .t_rddata_cs_len(t_rddata_cs_len),
    .cfg_lane(cfg_mrr_lane), .cfg_ui_hi_first(cfg_ui_hi_first),
    .dfi_rddata_en(dfi_rddata_en), .dfi_rddata_cs(dfi_rddata_cs),
    .dfi_rddata(dfi_rddata), .dfi_rddata_valid(dfi_rddata_valid),
    .mrr_data_valid(cap_data_valid), .mrr_data(mrr_data), .mrr_rank(mrr_rank),
    .mrr_error(cap_error), .rd_unexpected(rd_unexpected)
  );

  // one extra source: an MRR burst occupies DQ like a read CAS
  rmc_mc_dq_drain #( .N_SRC(N_RANKS*N_BANK + 1), .TIMER_W(TIMER_W) ) u_dq_drain (
    .mclk(mclk), .mreset(mreset),
    .rd_cas({rd_start, rd_cas}), .wr_cas({1'b0, wr_cas}),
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
      // The bank carries {rob_idx, slot} as its payload, so a CAS can be completed.
      for (genvar b = 0; b < N_BANK; b++) begin : g_bank
        // eligibility and grants. CAS and maintenance are not issued yet (tied off)
        localparam int IDX = g * N_BANK + b;
        logic              bank_act_rdy, bank_pre_rdy;
        logic [ROW_W-1:0]  bank_out_row;

        assign want_act[IDX]     = bank_act_rdy & act_ok[g][b / N_BANK_PER_BG] & cfg_act_enable;
        assign want_pre[IDX]     = bank_pre_rdy;
        assign ready_vector[IDX] = (want_act[IDX] | want_pre[IDX]) & init_done & ~gate_mr[g];
        assign bank_row[IDX]     = bank_out_row;

        wire arb_grant_act, arb_grant_cas, arb_grant_pre, arb_grant_maint;
        assign arb_grant_act   = arb_oh[IDX] & want_act[IDX] & bank_take;
        assign arb_grant_cas   = 1'b0;
        assign arb_grant_pre   = arb_oh[IDX] & want_pre[IDX] & bank_take;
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
          .t_rcd(t_rcd), .t_rp(t_rp), .t_ras(t_ras), .t_rtp(t_rtp), .t_wr(t_wr),
          .grant_act(grant_act), .grant_cas(grant_cas), .grant_pre(grant_pre),
          .cas_is_write(bank_out_op),                       // op of the CAS this bank is granted
          .can_act(sb_can_act), .can_cas(sb_can_cas), .can_pre(sb_can_pre)
        );

        rmc_bank #( .SPTR_W(META_W) ) u_bank (
          .clk          (mclk),
          .rst_n        (mreset),
          .admit_valid  (bank_valid[g][b]),
          .admit_rdy_any(bank_ready_vector[g][b]),           // row-independent: no issue<->ready loop
          .admit_row    (out_packet[g][ROW_W+COL_W-1 : COL_W]),
          .admit_col    (out_packet[g][COL_W-1 : 0]),
          .admit_op     (~out_is_read[g]),                     // rmc_bank: 0 = read, 1 = write
          .admit_sptr   (out_packet[g][ADDR_W +: META_W]),     // {rob_idx, WD/RD-SRAM slot}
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
          .out_op       (bank_out_op),
          .act_rdy      (bank_act_rdy),
          .pre_rdy      (bank_pre_rdy),
          .out_row      (bank_out_row)
          // not connected until column commands exist: cas_rdy, out_col, out_sptr
        );
      end
    end
  endgenerate

  // ------------------------------------------------------------------ selection (cycle N)
  // An MR command goes first. It is taken once: while it is in the packer's register the driver
  // still shows it pending, until the edge on which it sees sched_ack.
  assign mr_take   = mr_issue_pending & ~mr_on_pins;
  assign bank_take = arb_valid & ~mr_take;

  rmc_mc_wrr_arb #( .INPUT_WIDTH(N_TOT) ) u_arb (
    .mclk(mclk), .mreset(mreset),
    .ready_vector(ready_vector), .prio('0), .grant_taken(bank_take),
    .grant_valid(arb_valid), .grant_oh(arb_oh), .grant_idx(arb_idx)
  );

  // the one command of this cycle
  wire                          sel_valid = mr_take | bank_take;
  wire [31:0]                   win_bank  = 32'(arb_idx) % N_BANK;
  rmc_cmd_pkg::cmd_kind_e       sel_kind;
  logic [RANK_W-1:0]            sel_rank;
  logic [2:0]                   sel_bg;
  logic [1:0]                   sel_ba;

  always_comb begin
    if (mr_take) begin
      if (mr_issue_is_read) sel_kind = rmc_cmd_pkg::CMD_MRR;
      else                  sel_kind = rmc_cmd_pkg::CMD_MRW;
      sel_rank = mr_issue_rank;
      sel_bg   = '0;
      sel_ba   = '0;
    end else begin
      if (want_act[arb_idx]) sel_kind = rmc_cmd_pkg::CMD_ACT;
      else                   sel_kind = rmc_cmd_pkg::CMD_PRE;
      sel_rank = RANK_W'(32'(arb_idx) / N_BANK);
      sel_bg   = 3'(win_bank / N_BANK_PER_BG);          // bank index = {bg, bank in group}
      sel_ba   = 2'(win_bank % N_BANK_PER_BG);
    end
  end

  // records the committed command itself, so the next cycle's eligibility already includes it
  rmc_mc_rank_timing #( .N_RANKS(N_RANKS), .N_BG(N_BG), .T_W(RKT_W) ) u_rank_timing (
    .mclk(mclk), .mreset(mreset),
    .grant_valid(sel_valid), .grant_kind(sel_kind), .grant_rank(sel_rank),
    .grant_bg(BG_W'(sel_bg)),
    .t_rrd_s(t_rrd_s), .t_rrd_l(t_rrd_l), .t_faw(t_faw), .t_ccd_s(t_ccd_s), .t_ccd_l(t_ccd_l),
    .t_ccd_l_wr(t_ccd_l_wr), .t_rtw(t_rtw), .t_wtr_s(t_wtr_s), .t_wtr_l(t_wtr_l),
    .t_cs_rr(t_cs_rr), .t_cs_ww(t_cs_ww), .t_cs_rw(t_cs_rw), .t_cs_wr(t_cs_wr),
    .act_ok(act_ok), .rd_ok(), .wr_ok()
  );

  // ------------------------------------------------------------------ encode, pack (-> cycle N+1)
  logic              enc_valid, enc_two_cycle;
  logic [RANK_W-1:0] enc_rank;
  logic [13:0]       enc_ca0, enc_ca1;

  rmc_ddr5_cmd_enc #( .RANK_W(RANK_W), .ROW_W(ROW_W), .COL_W(COL_W) ) u_enc (
    .cmd_valid(sel_valid), .cmd_kind(sel_kind), .cmd_rank(sel_rank), .cmd_bg(sel_bg), .cmd_ba(sel_ba),
    .cmd_row(bank_row[arb_idx]), .cmd_col('0), .cmd_wr_partial(1'b0),   // no column commands yet
    .cmd_mra(8'(mr_issue_addr)), .cmd_mr_data(8'(mr_issue_data)),
    .enc_valid(enc_valid), .enc_unsupported(), .enc_two_cycle(enc_two_cycle),
    .enc_rank(enc_rank), .enc_ca0(enc_ca0), .enc_ca1(enc_ca1)
  );

  rmc_dfi_cmd_pack #( .PHASES(PHASES), .N_RANKS(N_RANKS) ) u_pack (
    .mclk(mclk), .mreset(mreset),
    .in_valid(enc_valid), .in_two_word(enc_two_cycle), .in_rank(enc_rank),
    .in_ca0(enc_ca0), .in_ca1(enc_ca1),
    .dfi_cs(dfi_cs), .dfi_address(dfi_address), .out_valid(), .out_phase()
  );

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) mr_on_pins <= 1'b0;
    else         mr_on_pins <= mr_take;
  end

endmodule : rmc_mc_top
