// rmc_mc_tcam_pair.sv
// Formal top: one rank's read + write TCAM, cross-wired as in rmc_mc_top, with the real WLRE and
// bank readiness left free. Reference model for one symbolic DRAM line: packets queue in commit
// order (read first when both commit in one cycle). A write may leave only from the head; a read
// only from ahead of every write. So RAW, WAR and WAW on a line are all checked, plus payload.

import rmc_cfg_pkg::*;

module rmc_mc_tcam_pair #(
  parameter int DEPTH     = 2,
  parameter int ROB_IDX_W = 2,
  parameter int SLOT_W    = 2,
  parameter int QUANTUM   = 2,

  localparam int ADDR_W = DADDR_W,
  localparam int META_W = ROB_IDX_W + SLOT_W,
  localparam int PKT_W  = META_W + ADDR_W,
  localparam int PTR_W  = (DEPTH > 1) ? $clog2(DEPTH) : 1,
  localparam int Q_N    = 2 * DEPTH,
  localparam int QC_W   = $clog2(Q_N + 1)
)(
  input  logic              mclk,
  input  logic              mreset,
  input  logic              rd_pkt_valid,
  input  logic [PKT_W-1:0]  rd_pkt,
  input  logic              wr_pkt_valid,
  input  logic [PKT_W-1:0]  wr_pkt,
  input  logic [N_BANK-1:0] bank_ready
);

  logic              mode, r_valid, w_valid, r_has_ready, w_has_ready;
  logic              r_tcam_ready, w_tcam_ready;
  logic [PTR_W-1:0]  r_rd_ptr, w_rd_ptr, r_s_hit_ptr, w_s_hit_ptr;
  logic [ADDR_W-1:0] r_q_search, w_q_search;
  logic              r_q_valid, w_q_valid, r_s_hit, w_s_hit, r_s_hit_staging, w_s_hit_staging;
  logic [PKT_W-1:0]  r_packet, w_packet;
  logic [N_BANK-1:0] r_bank, w_bank;

  rmc_mc_wlre #(.QUANTUM (QUANTUM)) u_wlre (
    .mclk (mclk), .mreset (mreset),
    .rd_has_ready (r_has_ready), .wr_has_ready (w_has_ready),
    .rd_issued (r_valid), .wr_issued (w_valid), .mode (mode));

  rmc_mc_packet_tcam #(.DIR_IS_READ (1'b1), .DEPTH (DEPTH), .ROB_IDX_W (ROB_IDX_W), .SLOT_W (SLOT_W)) u_read (
    .mclk (mclk), .mreset (mreset),
    .pkt_valid (rd_pkt_valid), .pkt (rd_pkt), .tcam_ready (r_tcam_ready),
    .wlre_mode (mode), .bank_ready_vector (bank_ready),
    .packet (r_packet), .packet_valid (r_valid), .bank_valid_vector (r_bank), .has_ready (r_has_ready),
    .rd_ptr (r_rd_ptr), .compl_rd_ptr (w_rd_ptr), .compl_rd_fire (w_valid),
    .q_search (r_q_search), .q_valid (r_q_valid),
    .q_hit (w_s_hit), .q_hit_ptr (w_s_hit_ptr), .q_hit_staging (w_s_hit_staging),
    .s_search (w_q_search), .s_valid (w_q_valid),
    .s_hit (r_s_hit), .s_hit_ptr (r_s_hit_ptr), .s_hit_staging (r_s_hit_staging));

  rmc_mc_packet_tcam #(.DIR_IS_READ (1'b0), .DEPTH (DEPTH), .ROB_IDX_W (ROB_IDX_W), .SLOT_W (SLOT_W)) u_write (
    .mclk (mclk), .mreset (mreset),
    .pkt_valid (wr_pkt_valid), .pkt (wr_pkt), .tcam_ready (w_tcam_ready),
    .wlre_mode (mode), .bank_ready_vector (bank_ready),
    .packet (w_packet), .packet_valid (w_valid), .bank_valid_vector (w_bank), .has_ready (w_has_ready),
    .rd_ptr (w_rd_ptr), .compl_rd_ptr (r_rd_ptr), .compl_rd_fire (r_valid),
    .q_search (w_q_search), .q_valid (w_q_valid),
    .q_hit (r_s_hit), .q_hit_ptr (r_s_hit_ptr), .q_hit_staging (r_s_hit_staging),
    .s_search (r_q_search), .s_valid (r_q_valid),
    .s_hit (w_s_hit), .s_hit_ptr (w_s_hit_ptr), .s_hit_staging (w_s_hit_staging));

`ifdef FORMAL
`define ASSERT(name, expr) name: assert property (@(posedge mclk) disable iff (!mreset) (expr))
`define COVER(name, expr)  name: cover  property (@(posedge mclk) disable iff (!mreset) (expr))

  logic fv_started = 1'b0;
  always_ff @(posedge mclk) fv_started <= 1'b1;
  m_reset_first: assume property (@(posedge mclk) fv_started || !mreset);

  // packed views of the table state (hierarchical refs need a constant index)
  logic [DEPTH-1:0]            r_v, w_v, r_st, w_st;
  logic [DEPTH-1:0][PTR_W-1:0] r_dep, w_dep;
  for (genvar i = 0; i < DEPTH; i++) begin : g_view
    assign r_v[i]   = u_read.valid_vector[i];
    assign w_v[i]   = u_write.valid_vector[i];
    assign r_st[i]  = u_read.stall_vector[i];
    assign w_st[i]  = u_write.stall_vector[i];
    assign r_dep[i] = u_read.dependant_ptr[i];
    assign w_dep[i] = u_write.dependant_ptr[i];
    // a stall is released only when its blocker issues, so the blocker must still be there
    `ASSERT(a_dep_live_r, !(r_v[i] && r_st[i]) || w_v[r_dep[i]]);
    `ASSERT(a_dep_live_w, !(w_v[i] && w_st[i]) || r_v[w_dep[i]]);
  end

  // symbolic watched line (held constant, free at start)
  logic [ADDR_W-1:0] fv_line;
  always_ff @(posedge mclk) fv_line <= fv_line;

  wire r_commit = u_read.s0_fire  && u_read.s0_pkt[ADDR_W-1:0]  == fv_line;
  wire w_commit = u_write.s0_fire && u_write.s0_pkt[ADDR_W-1:0] == fv_line;
  wire r_issue  = r_valid && r_packet[ADDR_W-1:0] == fv_line;
  wire w_issue  = w_valid && w_packet[ADDR_W-1:0] == fv_line;
  wire [META_W-1:0] r_c_meta = u_read.s0_pkt[ADDR_W +: META_W];
  wire [META_W-1:0] w_c_meta = u_write.s0_pkt[ADDR_W +: META_W];
  wire [META_W-1:0] r_i_meta = r_packet[ADDR_W +: META_W];
  wire [META_W-1:0] w_i_meta = w_packet[ADDR_W +: META_W];

  // commit-order queue of the watched line: index 0 is oldest
  logic [Q_N-1:0]             q_rd;
  logic [Q_N-1:0][META_W-1:0] q_meta;
  logic [QC_W-1:0]            q_cnt;

  // read issue: a matching read ahead of every write
  logic r_found;
  int   r_pos;
  always_comb begin
    r_found = 1'b0;
    r_pos   = 0;
    for (int i = Q_N-1; i >= 0; i--)
      if (32'(i) < 32'(q_cnt)) begin
        if (!q_rd[i]) begin r_found = 1'b0; end        // a write: nothing at or above it counts
        else if (q_meta[i] == r_i_meta) begin r_found = 1'b1; r_pos = i; end
      end
  end
  // write issue: must be the head
  wire w_found = q_cnt != '0 && !q_rd[0] && q_meta[0] == w_i_meta;

  logic [Q_N-1:0]             n_rd;
  logic [Q_N-1:0][META_W-1:0] n_meta;
  logic [QC_W:0]              n_cnt;
  always_comb begin
    n_rd = q_rd; n_meta = q_meta; n_cnt = (QC_W+1)'(q_cnt);
    if ((r_issue && r_found) || (w_issue && w_found)) begin
      for (int i = 0; i < Q_N-1; i++)
        if (i >= (r_issue ? r_pos : 0)) begin
          n_rd[i]   = n_rd[i+1];
          n_meta[i] = n_meta[i+1];
        end
      n_cnt = n_cnt - 1'b1;
    end
    if (r_commit && 32'(n_cnt) < Q_N) begin
      n_rd[n_cnt[QC_W-1:0]]   = 1'b1;
      n_meta[n_cnt[QC_W-1:0]] = r_c_meta;
      n_cnt = n_cnt + 1'b1;
    end
    if (w_commit && 32'(n_cnt) < Q_N) begin
      n_rd[n_cnt[QC_W-1:0]]   = 1'b0;
      n_meta[n_cnt[QC_W-1:0]] = w_c_meta;
      n_cnt = n_cnt + 1'b1;
    end
  end
  always_ff @(posedge mclk or negedge mreset)
    if (!mreset) q_cnt <= '0;
    else begin
      q_rd   <= n_rd;
      q_meta <= n_meta;
      q_cnt  <= n_cnt[QC_W-1:0];
    end

  // ordering + payload on the watched line
  `ASSERT(a_order_rd, !r_issue || r_found);
  `ASSERT(a_order_wr, !w_issue || w_found);

  // issue port
  `ASSERT(a_one_dir,  !(r_valid && w_valid));
  `ASSERT(a_rd_mode,  !r_valid || mode);
  `ASSERT(a_wr_mode,  !w_valid || !mode);
  `ASSERT(a_rd_bank,  r_valid ? (r_bank == (N_BANK'(1) << r_packet[ROW_W+COL_W +: BANK_W])
                                 && bank_ready[r_packet[ROW_W+COL_W +: BANK_W]]) : r_bank == '0);
  `ASSERT(a_wr_bank,  w_valid ? (w_bank == (N_BANK'(1) << w_packet[ROW_W+COL_W +: BANK_W])
                                 && bank_ready[w_packet[ROW_W+COL_W +: BANK_W]]) : w_bank == '0);

  `COVER(c_rd_stalled,  |(r_v & r_st));
  `COVER(c_wr_stalled,  |(w_v & w_st));
  `COVER(c_both_commit, r_commit && w_commit);
  `COVER(c_war,         w_issue && q_cnt >= 2 && $past(r_issue));
  `COVER(c_raw,         r_issue && $past(w_issue));
  `COVER(c_full,        &r_v && &w_v);
`undef ASSERT
`undef COVER
`endif

endmodule : rmc_mc_tcam_pair
