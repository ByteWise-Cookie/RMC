// rmc_mc_subsys.sv
// Memory-controller subsystem: one APB CSR block, one DRAM initialization sequencer for all
// channels, and one MC core (rmc_mc_top) per channel.
//
// INIT wiring: CSR INIT_KICK -> rmc_init; rmc_init status -> CSR INIT_STATUS; rmc_init.init_done
// -> every core, where it gates all command grants. While init_done is low the DFI command pins
// belong to rmc_init.
//
// NOT HERE (integration still needed):
//   - the DFI mux and command path from the cores: only rmc_init drives dfi_* below
//   - the source of the INIT timing values and mode-register table (ports; no registers yet)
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
  parameter int MR_ADDR_W = 6,
  parameter int MR_DATA_W = 8,
  parameter int TMR_W     = 24,                // INIT timing-value width
  parameter int MR_N      = 16,                // INIT mode-register table depth
  parameter int APB_AW    = 13,

  // derived
  localparam int PKT_W    = ROB_IDX_W + SLOT_W + DADDR_W,
  localparam int MRC_W    = $clog2(MR_N + 1),
  localparam int TIMER_W  = 11,                // must match rmc_mc_top
  localparam int TMRD_W   = 14                 // must match rmc_mc_top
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

  // DFI initialization / command pins, per channel (driven by rmc_init only)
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
  input  logic [N_CH-1:0]                           mr_sched_ack,
  output logic [N_CH-1:0][N_RANKS-1:0]              rank_idle,
  output logic [N_CH-1:0]                           dq_drained
);

  logic       init_kick, init_busy, err_cfg, err_phy_timeout, err_phy_lost;
  logic [3:0] init_state;

  rmc_csr #( .APB_AW(APB_AW), .MR_ADDR_W(MR_ADDR_W), .MR_DATA_W(MR_DATA_W) ) u_csr (
    .pclk(mclk), .presetn(presetn), .mreset(mreset),
    .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr), .pwdata(pwdata),
    .prdata(prdata), .pready(pready), .pslverr(pslverr),
    .init_kick(init_kick),
    .init_busy(init_busy), .init_done(init_done), .init_error(init_error),
    .init_err_phy_timeout(err_phy_timeout), .init_err_phy_lost(err_phy_lost),
    .init_err_cfg(err_cfg), .init_state(init_state),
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
    .dfi_reset_n(dfi_reset_n), .dfi_cs(dfi_cs), .dfi_address(dfi_address),
    .dfi_2n_mode(dfi_2n_mode), .dfi_dram_clk_disable(dfi_dram_clk_disable),
    .dfi_cmd_freq_ratio(dfi_cmd_freq_ratio), .dfi_data_freq_ratio(dfi_data_freq_ratio)
  );

  for (genvar c = 0; c < N_CH; c++) begin : g_ch
    rmc_mc_top #(
      .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .MR_ADDR_W(MR_ADDR_W), .MR_DATA_W(MR_DATA_W)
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
      .mr_sched_ack(mr_sched_ack[c]), .rank_idle(rank_idle[c]), .dq_drained(dq_drained[c])
    );
  end

endmodule : rmc_mc_subsys
