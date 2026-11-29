// rmc_mc_subsys.sv
// Memory-controller subsystem: one APB CSR block, one DRAM initialization sequencer for all
// channels, and one MC core (rmc_mc_top) per channel.
//
// INIT wiring: CSR INIT_KICK -> rmc_init; rmc_init status -> CSR INIT_STATUS; rmc_init.init_done
// -> every core, where it gates all command grants.
//
// DFI COMMAND PINS: per channel, a two-input mux selected by init_done: rmc_init's CS / CA until
// initialization has completed, the channel core's afterwards. init_done is a one-way flop, both
// sides drive deselect when it rises, and a core cannot select a command before it. reset_n,
// init_start, 2n_mode and the clock / ratio pins stay with rmc_init. PHASES must be 4.
//
// COMMANDS FROM THE CORES (v1): ACT, PRE, MRW, MRR. See rmc_mc_top, in particular cfg_act_enable.
//
// NOT HERE (integration still needed):
//   - READ / WRITE and REF issue, write data, normal read data
//   - the source of the timing values and mode-register table (ports; no registers yet)
//   - the CSR's runtime MR-write request has no channel select, so it is brought out (csr_mr_*)
//     and not connected to any core's mr_* ports
//
// CLOCK: the APB clock is ASSUMED to be mclk (rmc_csr has no clock crossing). DFI clock = mclk.
// mreset comes from rmc_master_reset.

import rmc_cfg_pkg::*;

module rmc_mc_subsys #(
  parameter int PHASES    = 4,                 // DFI command phases per mclk
  parameter int ROB_IDX_W = 5,
  parameter int SLOT_W    = 6,
  parameter int MR_ADDR_W = 8,
  parameter int MR_DATA_W = 8,
  parameter int TMR_W     = 24,                // INIT timing-value width
  parameter int MR_N      = 16,                // INIT mode-register table depth
  parameter int APB_AW    = 13,
  parameter int RDV_W     = DQ_W / 8,          // dfi_rddata_valid bits per data word (PHY)
  parameter int N_DEV     = DQ_W / 4,          // MR-poll result slots per channel

  // derived
  localparam int PKT_W    = ROB_IDX_W + SLOT_W + DADDR_W,
  localparam int MRC_W    = $clog2(MR_N + 1),
  localparam int TIMER_W  = 11,                // must match rmc_mc_top
  localparam int TMRD_W   = 14,                // must match rmc_mc_top
  localparam int GC_W     = 20,                // must match rmc_mc_top
  localparam int RDT_W    = 8,                 // must match rmc_mc_top
  localparam int TIMER_RK = 8,                 // rank timing value width, must match rmc_mc_top
  localparam int LANE_W   = $clog2(DQ_W)
)(
  input  logic                    mclk,
  input  logic                    mreset,      // async, active-low

  // APB target (pclk = mclk)
  input  logic                    presetn,
  input  logic                    psel,
  input  logic                    penable,
  input  logic                    pwrite,
  input  logic [APB_AW-1:0]       paddr,
  input  logic [31:0]             pwdata,
  output logic [31:0]             prdata,
  output logic                    pready,
  output logic                    pslverr,

  // INIT configuration (see rmc_init)
  input  logic [TMR_W-1:0]        t_phy_timeout,
  input  logic [TMR_W-1:0]        t_init1,
  input  logic [TMR_W-1:0]        t_init3,
  input  logic [TMR_W-1:0]        t_init4,
  input  logic [TMR_W-1:0]        t_xpr,
  input  logic [TMR_W-1:0]        t_init_mrd,
  input  logic [TMR_W-1:0]        t_dllk,
  input  logic [TMR_W-1:0]        t_zqcal,
  input  logic [TMR_W-1:0]        t_zqlat,
  input  logic [3:0]              dllk_code,
  input  logic [MRC_W-1:0]        mr_count,
  input  logic [MR_N-1:0][7:0]    mr_addr,
  input  logic [MR_N-1:0][7:0]    mr_data,

  output logic                    init_done,
  output logic                    init_error,

  // DFI initialization / command pins, per channel (dfi_cs / dfi_address: INIT, then the core)
  output logic [N_CH-1:0]                              dfi_init_start,
  input  logic [N_CH-1:0]                              dfi_init_complete,
  output logic [N_CH-1:0][N_RANKS-1:0]                 dfi_reset_n,
  output logic [N_CH-1:0][PHASES-1:0][N_RANKS-1:0]     dfi_cs,
  output logic [N_CH-1:0][PHASES-1:0][13:0]            dfi_address,
  output logic [N_CH-1:0]                              dfi_2n_mode,
  output logic [N_CH-1:0]                              dfi_dram_clk_disable,
  output logic [1:0]                                   dfi_cmd_freq_ratio,
  output logic [1:0]                                   dfi_data_freq_ratio,

  // CSR runtime MR-write request: not routed to a channel (see header)
  output logic                    csr_mr_wr_req,
  input  logic                    csr_mr_wr_ready,
  output logic [MR_ADDR_W-1:0]    csr_mr_wr_addr,
  output logic [MR_DATA_W-1:0]    csr_mr_wr_data,
  output logic [RANK_W-1:0]       csr_mr_wr_rank,
  output logic                    csr_mr_wr_require_idle,
  input  logic                    csr_mr_wr_busy,
  input  logic                    csr_mr_wr_done,
  input  logic                    csr_mr_wr_error,

  // ---- per channel: the ports of rmc_mc_top, see there ----
  input  logic [N_CH-1:0][N_RANKS-1:0]              rd_pkt_valid,
  input  logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0]   rd_pkt,
  output logic [N_CH-1:0][N_RANKS-1:0]              rd_tcam_ready,
  input  logic [N_CH-1:0][N_RANKS-1:0]              wr_pkt_valid,
  input  logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0]   wr_pkt,
  output logic [N_CH-1:0][N_RANKS-1:0]              wr_tcam_ready,
  output logic [N_CH-1:0][N_RANKS-1:0]              out_valid,
  output logic [N_CH-1:0][N_RANKS-1:0]              out_is_read,
  output logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0]   out_packet,
  output logic [N_CH-1:0][N_RANKS-1:0][N_BANK-1:0]  out_bank_vector,
  input  logic [TIMER_W-1:0]                        t_rd_dq,
  input  logic [TIMER_W-1:0]                        t_wr_dq,
  input  logic [N_CH-1:0][N_RANKS-1:0][N_BANK-1:0]  ref_req,
  input  logic [N_CH-1:0][N_RANKS-1:0][N_BANK-1:0]  ref_done,
  input  logic [TMRD_W-1:0]                         t_mrd,
  input  logic [N_CH-1:0]                           mr_wr_req,
  output logic [N_CH-1:0]                           mr_wr_ready,
  input  logic [N_CH-1:0][MR_ADDR_W-1:0]            mr_wr_addr,
  input  logic [N_CH-1:0][MR_DATA_W-1:0]            mr_wr_data,
  input  logic [N_CH-1:0][RANK_W-1:0]               mr_wr_rank,
  input  logic [N_CH-1:0]                           mr_wr_require_idle,
  output logic [N_CH-1:0]                           mr_wr_busy,
  output logic [N_CH-1:0]                           mr_wr_done,
  output logic [N_CH-1:0]                           mr_wr_error,
  input  logic [N_CH-1:0][N_RANKS-1:0]              gate_pwr,
  output logic [N_CH-1:0][N_RANKS-1:0]              gate_mr,
  output logic [N_CH-1:0]                           mr_issue_pending,
  output logic [N_CH-1:0][RANK_W-1:0]               mr_issue_rank,
  output logic [N_CH-1:0][MR_ADDR_W-1:0]            mr_issue_addr,
  output logic [N_CH-1:0][MR_DATA_W-1:0]            mr_issue_data,
  output logic [N_CH-1:0][N_RANKS-1:0]              rank_idle,
  output logic [N_CH-1:0]                           dq_drained,
  output logic [N_CH-1:0]                           mr_issue_is_read,
  input  logic [N_CH-1:0]                           mrr_req,
  output logic [N_CH-1:0]                           mrr_ready,
  input  logic [N_CH-1:0][MR_ADDR_W-1:0]            mrr_req_addr,
  input  logic [N_CH-1:0][RANK_W-1:0]               mrr_req_rank,
  output logic [N_CH-1:0]                           mrr_busy,
  output logic [N_CH-1:0]                           mrr_data_valid,
  output logic [N_CH-1:0][7:0]                      mrr_data,
  output logic [N_CH-1:0][RANK_W-1:0]               mrr_rank,
  output logic [N_CH-1:0]                           mrr_error,
  output logic [N_CH-1:0]                           mr_fatal,
  output logic [N_CH-1:0]                           rd_unexpected,
  input  logic [TMRD_W-1:0]                         t_mrr,
  input  logic [GC_W-1:0]                           t_mrr_timeout,
  input  logic [RDT_W-1:0]                          t_rddata_en,
  input  logic [RDT_W-1:0]                          t_rddata_cs,
  input  logic [RDT_W-1:0]                          t_rddata_cs_len,
  input  logic [N_CH-1:0][LANE_W-1:0]               cfg_mrr_lane,
  input  logic                                      cfg_ui_hi_first,

  // DFI read data, per channel
  output logic [N_CH-1:0][PHASES-1:0]               dfi_rddata_en,
  output logic [N_CH-1:0][PHASES-1:0][N_RANKS-1:0]  dfi_rddata_cs,
  input  logic [N_CH-1:0][PHASES-1:0][2*DQ_W-1:0]   dfi_rddata,
  input  logic [N_CH-1:0][PHASES-1:0][RDV_W-1:0]    dfi_rddata_valid,

  // MR polling; the interval comes from the CSR (MRR_POLL_INTERVAL) and is shared by channels
  input  logic [7:0]                                cfg_poll_mr_addr,
  input  logic [N_RANKS-1:0]                        cfg_poll_rank_en,
  input  logic [N_DEV-1:0]                          cfg_poll_dev_en,
  input  logic [N_CH-1:0][N_DEV-1:0][LANE_W-1:0]    cfg_poll_lane,
  output logic [N_CH-1:0]                           poll_busy,
  output logic [N_CH-1:0]                           poll_halted,
  output logic [N_CH-1:0][N_RANKS-1:0][N_DEV-1:0][7:0] poll_data,
  output logic [N_CH-1:0][N_RANKS-1:0][N_DEV-1:0]   poll_valid,
  output logic [N_CH-1:0][N_RANKS-1:0][N_DEV-1:0]   poll_err,
  output logic [N_CH-1:0][N_RANKS-1:0][7:0]         poll_mr_addr,
  output logic [N_CH-1:0]                           poll_update,
  output logic [N_CH-1:0][RANK_W-1:0]               poll_update_rank,

  // command issue and timing, shared by the channels (see rmc_mc_top)
  input  logic                                      cfg_act_enable,
  input  logic [TIMER_W-1:0]                        t_rcd,
  input  logic [TIMER_W-1:0]                        t_rp,
  input  logic [TIMER_W-1:0]                        t_ras,
  input  logic [TIMER_W-1:0]                        t_rtp,
  input  logic [TIMER_W-1:0]                        t_wr,
  input  logic [TIMER_RK-1:0]                       t_rrd_s,
  input  logic [TIMER_RK-1:0]                       t_rrd_l,
  input  logic [TIMER_RK-1:0]                       t_faw,
  input  logic [TIMER_RK-1:0]                       t_ccd_s,
  input  logic [TIMER_RK-1:0]                       t_ccd_l,
  input  logic [TIMER_RK-1:0]                       t_ccd_l_wr,
  input  logic [TIMER_RK-1:0]                       t_rtw,
  input  logic [TIMER_RK-1:0]                       t_wtr_s,
  input  logic [TIMER_RK-1:0]                       t_wtr_l,
  input  logic [TIMER_RK-1:0]                       t_cs_rr,
  input  logic [TIMER_RK-1:0]                       t_cs_ww,
  input  logic [TIMER_RK-1:0]                       t_cs_rw,
  input  logic [TIMER_RK-1:0]                       t_cs_wr
);

  logic       init_kick, init_busy, err_cfg, err_phy_timeout, err_phy_lost;
  logic [3:0] init_state;
  logic [GC_W-1:0] poll_interval;

  logic [N_CH-1:0][PHASES-1:0][N_RANKS-1:0] init_cs,   core_cs;
  logic [N_CH-1:0][PHASES-1:0][13:0]        init_addr, core_addr;

  rmc_csr #( .APB_AW(APB_AW), .MR_ADDR_W(MR_ADDR_W), .MR_DATA_W(MR_DATA_W) ) u_csr (
    .pclk(mclk), .presetn(presetn), .mreset(mreset),
    .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr), .pwdata(pwdata),
    .prdata(prdata), .pready(pready), .pslverr(pslverr),
    .init_kick(init_kick),
    .init_busy(init_busy), .init_done(init_done), .init_error(init_error),
    .init_err_phy_timeout(err_phy_timeout), .init_err_phy_lost(err_phy_lost),
    .init_err_cfg(err_cfg), .init_state(init_state),
    .mrr_poll_interval(poll_interval),
    .mr_wr_req(csr_mr_wr_req), .mr_wr_ready(csr_mr_wr_ready), .mr_wr_addr(csr_mr_wr_addr),
    .mr_wr_data(csr_mr_wr_data), .mr_wr_rank(csr_mr_wr_rank),
    .mr_wr_require_idle(csr_mr_wr_require_idle),
    .mr_wr_busy(csr_mr_wr_busy), .mr_wr_done(csr_mr_wr_done), .mr_wr_error(csr_mr_wr_error)
  );

  rmc_init #(
    .PHASES(PHASES), .N_CH(N_CH), .N_RANKS(N_RANKS), .TMR_W(TMR_W), .MR_N(MR_N)
  ) u_init (
    .mclk(mclk), .mreset(mreset), .init_kick(init_kick),
    .t_phy_timeout(t_phy_timeout), .t_init1(t_init1), .t_init3(t_init3), .t_init4(t_init4),
    .t_xpr(t_xpr), .t_mrd(t_init_mrd), .t_dllk(t_dllk), .t_zqcal(t_zqcal), .t_zqlat(t_zqlat),
    .dllk_code(dllk_code), .mr_count(mr_count), .mr_addr(mr_addr), .mr_data(mr_data),
    .init_busy(init_busy), .init_done(init_done), .init_error(init_error),
    .err_cfg(err_cfg), .err_phy_timeout(err_phy_timeout), .err_phy_lost(err_phy_lost),
    .init_state(init_state),
    .dfi_init_start(dfi_init_start), .dfi_init_complete(dfi_init_complete),
    .dfi_reset_n(dfi_reset_n), .dfi_cs(init_cs), .dfi_address(init_addr),
    .dfi_2n_mode(dfi_2n_mode), .dfi_dram_clk_disable(dfi_dram_clk_disable),
    .dfi_cmd_freq_ratio(dfi_cmd_freq_ratio), .dfi_data_freq_ratio(dfi_data_freq_ratio)
  );

  for (genvar c = 0; c < N_CH; c++) begin : g_ch
    rmc_mc_top #(
      .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .MR_ADDR_W(MR_ADDR_W), .MR_DATA_W(MR_DATA_W),
      .PHASES(PHASES), .RDV_W(RDV_W), .N_DEV(N_DEV)
    ) u_mc (
      .mclk(mclk), .mreset(mreset),
      .rd_pkt_valid(rd_pkt_valid[c]), .rd_pkt(rd_pkt[c]), .rd_tcam_ready(rd_tcam_ready[c]),
      .wr_pkt_valid(wr_pkt_valid[c]), .wr_pkt(wr_pkt[c]), .wr_tcam_ready(wr_tcam_ready[c]),
      .out_valid(out_valid[c]), .out_is_read(out_is_read[c]), .out_packet(out_packet[c]),
      .out_bank_vector(out_bank_vector[c]),
      .t_rd_dq(t_rd_dq), .t_wr_dq(t_wr_dq), .ref_req(ref_req[c]), .ref_done(ref_done[c]),
      .init_done(init_done), .t_mrd(t_mrd),
      .mr_wr_req(mr_wr_req[c]), .mr_wr_ready(mr_wr_ready[c]), .mr_wr_addr(mr_wr_addr[c]),
      .mr_wr_data(mr_wr_data[c]), .mr_wr_rank(mr_wr_rank[c]),
      .mr_wr_require_idle(mr_wr_require_idle[c]),
      .mr_wr_busy(mr_wr_busy[c]), .mr_wr_done(mr_wr_done[c]), .mr_wr_error(mr_wr_error[c]),
      .gate_pwr(gate_pwr[c]), .gate_mr(gate_mr[c]),
      .mr_issue_pending(mr_issue_pending[c]), .mr_issue_rank(mr_issue_rank[c]),
      .mr_issue_addr(mr_issue_addr[c]), .mr_issue_data(mr_issue_data[c]),
      .mr_issue_is_read(mr_issue_is_read[c]),
      .mrr_req(mrr_req[c]), .mrr_ready(mrr_ready[c]), .mrr_req_addr(mrr_req_addr[c]),
      .mrr_req_rank(mrr_req_rank[c]), .mrr_busy(mrr_busy[c]),
      .mrr_data_valid(mrr_data_valid[c]), .mrr_data(mrr_data[c]), .mrr_rank(mrr_rank[c]),
      .mrr_error(mrr_error[c]), .mr_fatal(mr_fatal[c]), .rd_unexpected(rd_unexpected[c]),
      .t_mrr(t_mrr), .t_mrr_timeout(t_mrr_timeout), .t_rddata_en(t_rddata_en),
      .t_rddata_cs(t_rddata_cs), .t_rddata_cs_len(t_rddata_cs_len),
      .cfg_mrr_lane(cfg_mrr_lane[c]), .cfg_ui_hi_first(cfg_ui_hi_first),
      .dfi_init_start(dfi_init_start[c]), .dfi_rddata_en(dfi_rddata_en[c]),
      .dfi_rddata_cs(dfi_rddata_cs[c]), .dfi_rddata(dfi_rddata[c]),
      .dfi_rddata_valid(dfi_rddata_valid[c]),
      .poll_interval(poll_interval), .cfg_poll_mr_addr(cfg_poll_mr_addr),
      .cfg_poll_rank_en(cfg_poll_rank_en), .cfg_poll_dev_en(cfg_poll_dev_en),
      .cfg_poll_lane(cfg_poll_lane[c]), .poll_busy(poll_busy[c]), .poll_halted(poll_halted[c]),
      .poll_data(poll_data[c]), .poll_valid(poll_valid[c]), .poll_err(poll_err[c]),
      .poll_mr_addr(poll_mr_addr[c]), .poll_update(poll_update[c]),
      .poll_update_rank(poll_update_rank[c]),
      .cfg_act_enable(cfg_act_enable), .dfi_cs(core_cs[c]), .dfi_address(core_addr[c]),
      .t_rcd(t_rcd), .t_rp(t_rp), .t_ras(t_ras), .t_rtp(t_rtp), .t_wr(t_wr),
      .t_rrd_s(t_rrd_s), .t_rrd_l(t_rrd_l), .t_faw(t_faw), .t_ccd_s(t_ccd_s), .t_ccd_l(t_ccd_l),
      .t_ccd_l_wr(t_ccd_l_wr), .t_rtw(t_rtw), .t_wtr_s(t_wtr_s), .t_wtr_l(t_wtr_l),
      .t_cs_rr(t_cs_rr), .t_cs_ww(t_cs_ww), .t_cs_rw(t_cs_rw), .t_cs_wr(t_cs_wr),
      .rank_idle(rank_idle[c]), .dq_drained(dq_drained[c])
    );

    // INIT owns the command pins until it has finished
    assign dfi_cs[c]      = init_done ? core_cs[c]   : init_cs[c];
    assign dfi_address[c] = init_done ? core_addr[c] : init_addr[c];
  end

endmodule : rmc_mc_subsys
