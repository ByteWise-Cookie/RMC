// rmc_mc_tag_tb.sv
// rmc_mc_top must keep {rob_index, slot} from the intake to the bank's CAS payload (out_sptr), so a
// future data path can complete the request. CAS is not issued by the core yet: the testbench
// stands in by forcing arb_grant_cas whenever a bank says it is ready.
// Run with the CORE file list of the repo regression (see rmc_mc_cas_dir_tb) plus this file.

`timescale 1ns/1ps

module rmc_mc_tag_tb;
  import rmc_cfg_pkg::*;

  localparam int NR = N_RANKS, NB = N_BANK;
  localparam int PKT_W = 5 + 6 + DADDR_W;

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic [NR-1:0]            rd_pkt_valid, wr_pkt_valid, rd_tcam_ready, wr_tcam_ready;
  logic [NR-1:0][PKT_W-1:0] rd_pkt, wr_pkt;
  logic [NR-1:0]            out_valid, out_is_read;
  logic [NR-1:0][PKT_W-1:0] out_packet;
  logic [NR-1:0][NB-1:0]    out_bank_vector;
  logic [10:0]              t_rd_dq = 11'd12, t_wr_dq = 11'd20;
  logic [NR-1:0][NB-1:0]    ref_req = '0, ref_done = '0;
  logic                     init_done = 0;
  logic [13:0]              t_mrd = 14'd8;
  logic                     mr_wr_req = 0, mr_wr_ready, mr_wr_require_idle = 0;
  logic [7:0]               mr_wr_addr = '0, mr_issue_addr;
  logic [7:0]               mr_wr_data = '0, mr_issue_data;
  logic [RANK_W-1:0]        mr_wr_rank = '0, mr_issue_rank;
  logic                     mr_wr_busy, mr_wr_done, mr_wr_error, mr_issue_pending;
  logic [NR-1:0]            gate_pwr = '0, gate_mr, rank_idle;
  logic                     dq_drained;

  // MRR side held idle: covered by tb/tests/module_level/mrr
  logic                     mr_issue_is_read, mrr_req = 0, mrr_ready, mrr_busy, mrr_data_valid;
  logic [7:0]               mrr_req_addr = '0, mrr_data;
  logic [RANK_W-1:0]        mrr_req_rank = '0, mrr_rank;
  logic                     mrr_error, mr_fatal, rd_unexpected, dfi_init_start = 0, cfg_ui_hi_first = 0;
  logic [13:0]              t_mrr = 14'd8;
  logic [19:0]              t_mrr_timeout = 20'd1000;
  logic [7:0]               t_rddata_en = 8'd4, t_rddata_cs = 8'd0, t_rddata_cs_len = 8'd0;
  logic [4:0]               cfg_mrr_lane = '0;
  logic [3:0]               dfi_rddata_en;
  logic [3:0][NR-1:0]       dfi_rddata_cs;
  logic [3:0][63:0]         dfi_rddata = '0;
  logic [3:0][3:0]          dfi_rddata_valid = '0;

  // MR polling off here: covered by tb/tests/module_level/mr_poll
  logic [19:0]                poll_interval = '0;
  logic [7:0]                 cfg_poll_mr_addr = 8'd4;
  logic [NR-1:0]              cfg_poll_rank_en = '0;
  logic [7:0]                 cfg_poll_dev_en = '0;
  logic [7:0][4:0]            cfg_poll_lane = '0;
  logic                       poll_busy, poll_halted, poll_update;
  logic [NR-1:0][7:0][7:0]    poll_data;
  logic [NR-1:0][7:0]         poll_valid, poll_err, poll_mr_addr;
  logic [RANK_W-1:0]          poll_update_rank;

  // command issue: ACT enabled, with CAS (and refresh) stand-ins forced where noted
  logic                     cfg_act_enable = 1;
  logic [10:0]              t_rcd = 1, t_rp = 1, t_ras = 1, t_rtp = 3, t_wr = 40;
  logic [7:0]               t_rrd_s = 2, t_rrd_l = 3, t_faw = 10, t_ccd_s = 2, t_ccd_l = 3, t_ccd_l_wr = 8,
                            t_rtw = 4, t_wtr_s = 9, t_wtr_l = 12, t_cs_rr = 3, t_cs_ww = 3,
                            t_cs_rw = 4, t_cs_wr = 4;
  logic [3:0][NR-1:0]       dfi_cs;
  logic [3:0][13:0]         dfi_address;

  rmc_mc_top dut (.*);

  localparam int N_PKT = 64;                   // one per column value, so a column names a packet
  function automatic logic [10:0] tag_of(input int col);
    return {5'(col * 7 + 3), 6'(col ^ 6'h2A)}; // {rob_index, slot}, neither equal to the column
  endfunction

  int errors = 0, n_cas = 0, n_wr_cas = 0;
  logic seen [N_PKT];
  int   p_rank [N_PKT], p_bank [N_PKT], p_wr [N_PKT];

  for (genvar g = 0; g < NR; g++) begin : g_r
    for (genvar b = 0; b < NB; b++) begin : g_b
      logic f_cas = 0;                         // %force needs a scalar source
      always @(negedge mclk) f_cas = (dut.g_rank[g].g_bank[b].u_bank.cas_rdy === 1'b1);
      initial force dut.g_rank[g].g_bank[b].arb_grant_cas = f_cas;
      always @(posedge mclk)
        if (mreset && dut.g_rank[g].g_bank[b].grant_cas === 1'b1) begin
          int col;
          col = int'(dut.g_rank[g].g_bank[b].u_bank.out_col);
          n_cas++;
          if (dut.g_rank[g].g_bank[b].u_bank.out_sptr !== tag_of(col) ||
              seen[col] !== 1'b0 || p_rank[col] != g || p_bank[col] != b ||
              dut.g_rank[g].g_bank[b].u_bank.out_op !== 1'(p_wr[col])) begin
            errors++;
            $display("FAIL col %0d: tag %h want %h", col,
                     dut.g_rank[g].g_bank[b].u_bank.out_sptr, tag_of(col));
          end
          seen[col] = 1'b1;
          n_wr_cas += p_wr[col];
        end
    end
  end

  initial begin
    rd_pkt_valid = '0; wr_pkt_valid = '0; rd_pkt = '0; wr_pkt = '0;
    for (int i = 0; i < N_PKT; i++) seen[i] = 1'b0;
    repeat (3) @(negedge mclk);
    mreset = 1; init_done = 1;
    repeat (2) @(negedge mclk);
    for (int i = 0; i < N_PKT; i++) begin
      logic [PKT_W-1:0] p;
      p_rank[i] = $urandom % NR; p_bank[i] = $urandom % 4; p_wr[i] = $urandom % 2;
      p = {tag_of(i), RANK_W'(p_rank[i]), BANK_W'(p_bank[i]), ROW_W'($urandom % 2), COL_W'(i)};
      for (int r = 0; r < NR; r++) begin rd_pkt[r] = p; wr_pkt[r] = p; end
      #1;
      while ((p_wr[i] ? wr_tcam_ready[p_rank[i]] : rd_tcam_ready[p_rank[i]]) !== 1'b1) begin
        @(negedge mclk); #1;
      end
      if (p_wr[i]) wr_pkt_valid[p_rank[i]] = 1'b1;
      else         rd_pkt_valid[p_rank[i]] = 1'b1;
      @(negedge mclk);
      rd_pkt_valid = '0; wr_pkt_valid = '0;
    end
    repeat (4000) @(negedge mclk);
    if (n_cas != N_PKT) begin errors++; $display("FAIL %0d of %0d packets reached CAS", n_cas, N_PKT); end
    if (n_wr_cas == 0 || n_wr_cas == n_cas) begin errors++; $display("FAIL one direction untested"); end
    if (errors == 0) $display("TEST PASSED (%0d CAS, %0d writes)", n_cas, n_wr_cas);
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

endmodule : rmc_mc_tag_tb
