// rmc_mc_rank_timing.sv
// Rank and bank-group timing eligibility for one channel. A FILTER, not an arbiter: it watches the
// commands that have been granted and says, per {rank, bank group}, whether an ACT, RD or WR could
// be granted this cycle. Selection stays with the arbiter. Per-bank timing (tRCD, tRAS, tRP, tRTP,
// write recovery) stays in rmc_mc_bank_sb; the two results are ANDed. PRE needs nothing from here
// (tPPD is 2 DRAM clocks, always met at one command per mclk), nor do MRW / MRR (their spacing is
// held by the MR driver).
//
// VALUES are minimum distances between two GRANTS, in mclk cycles. Conversion from DRAM clocks,
// speed grade, PHY and board is done outside; there are no defaults, and every input must be driven
// (a value of 0 means "no restriction", so a forgotten input silently removes a rule).
//
//   value        earlier -> later    applies to
//   t_rrd_s      ACT -> ACT          same rank, other bank group
//   t_rrd_l      ACT -> ACT          same rank, same bank group
//   t_faw        ACT -> 4th ACT after it (the 5th of a group of five), same rank
//   t_ccd_s      RD -> RD, WR -> WR  same rank, other bank group
//   t_ccd_l      RD -> RD            same rank, same bank group
//   t_ccd_l_wr   WR -> WR            same rank, same bank group (tCCD_L_WR; WR2 is not used)
//   t_rtw        RD -> WR            same rank, any bank group
//   t_wtr_s      WR -> RD            same rank, other bank group (CWL + BL/2 + tWTR_S)
//   t_wtr_l      WR -> RD            same rank, same bank group  (CWL + BL/2 + tWTR_L)
//   t_cs_rr/ww/rw/wr                 RD->RD, WR->WR, RD->WR, WR->RD between DIFFERENT ranks
// Rules are independent: where several apply, the latest one wins. Values are static from
// initialization on (a change applies only to commands granted afterwards).
//
// BOUNDARY: with value D, after a grant in cycle N the later command is eligible from cycle N+D
// (it may be granted in cycle N+D). D = 0 and D = 1 both allow cycle N+1, the next possible grant.
//
//   t_rrd_l = 3, ACT to bank group g granted in cycle N:
//     cycle          N    N+1   N+2   N+3
//     grant_valid    1     0     0     -
//     counter        0     2     1     0
//     act_ok[r][g]   1     0     0     1
//
// TIMING PATH: the outputs depend only on registers, so there is no loop through the arbiter. A
// grant in cycle N restricts from N+1. Every command reaches the pins a fixed one cycle after its
// grant, always in phase 0, so pin spacing equals grant spacing.
//
// The grant must be the committed command of the cycle (at most one per channel). CMD_NONE, PRE,
// MRW, MRR and REF are ignored. A grant that was not eligible is still recorded.

import rmc_cmd_pkg::*;

module rmc_mc_rank_timing #(
  parameter int N_RANKS = 2,
  parameter int N_BG    = 8,
  parameter int T_W     = 8,                   // timing value width

  localparam int RANK_W = (N_RANKS > 1) ? $clog2(N_RANKS) : 1,
  localparam int BG_W   = (N_BG > 1) ? $clog2(N_BG) : 1
)(
  input  logic                          mclk,
  input  logic                          mreset,        // async, active-low

  input  logic                          grant_valid,
  input  rmc_cmd_pkg::cmd_kind_e        grant_kind,
  input  logic [RANK_W-1:0]             grant_rank,
  input  logic [BG_W-1:0]               grant_bg,

  input  logic [T_W-1:0]                t_rrd_s,
  input  logic [T_W-1:0]                t_rrd_l,
  input  logic [T_W-1:0]                t_faw,
  input  logic [T_W-1:0]                t_ccd_s,
  input  logic [T_W-1:0]                t_ccd_l,
  input  logic [T_W-1:0]                t_ccd_l_wr,
  input  logic [T_W-1:0]                t_rtw,
  input  logic [T_W-1:0]                t_wtr_s,
  input  logic [T_W-1:0]                t_wtr_l,
  input  logic [T_W-1:0]                t_cs_rr,
  input  logic [T_W-1:0]                t_cs_ww,
  input  logic [T_W-1:0]                t_cs_rw,
  input  logic [T_W-1:0]                t_cs_wr,

  output logic [N_RANKS-1:0][N_BG-1:0]  act_ok,
  output logic [N_RANKS-1:0][N_BG-1:0]  rd_ok,
  output logic [N_RANKS-1:0][N_BG-1:0]  wr_ok
);

  // a rank that does not exist is no command (the packer drops it too)
  wire counted = grant_valid && (32'(grant_rank) < N_RANKS);
  wire is_act  = counted && (grant_kind == CMD_ACT);
  wire is_rd   = counted && (grant_kind == CMD_RD);
  wire is_wr   = counted && (grant_kind == CMD_WR);

  // remaining cycles after loading for a distance of d
  function automatic logic [T_W-1:0] hold(input logic [T_W-1:0] d);
    hold = (d == '0) ? '0 : d - 1'b1;
  endfunction

  // one cycle passes, and a new restriction may apply: the longer one stays
  function automatic logic [T_W-1:0] advance(input logic [T_W-1:0] cur, input logic load,
                                             input logic [T_W-1:0] d);
    logic [T_W-1:0] n;
    n = (cur == '0) ? '0 : cur - 1'b1;
    advance = (load && hold(d) > n) ? hold(d) : n;
  endfunction

  // each rank has four activate windows, used in turn: the next one to reuse is the oldest
  for (genvar r = 0; r < N_RANKS; r++) begin : g_rank
    wire here = (32'(grant_rank) == r);

    logic [T_W-1:0] faw [4];
    logic [1:0]     faw_ptr;
    wire            faw_free = (faw[faw_ptr] == '0);

    always_ff @(posedge mclk or negedge mreset) begin
      if (!mreset)             faw_ptr <= '0;
      else if (is_act && here) faw_ptr <= faw_ptr + 2'd1;
    end

    for (genvar i = 0; i < 4; i++) begin : g_faw
      always_ff @(posedge mclk or negedge mreset) begin
        if (!mreset)                                   faw[i] <= '0;
        else if (is_act && here && faw_ptr == 2'(i))   faw[i] <= hold(t_faw);
        else if (faw[i] != '0)                         faw[i] <= faw[i] - 1'b1;
      end
    end

    // per {rank, bank group}: cycles until each kind of command is allowed
    for (genvar g = 0; g < N_BG; g++) begin : g_bg
      wire same_bg = (32'(grant_bg) == g);

      logic [T_W-1:0] act_wait, rd_wait, wr_wait;

      // which distance the command being granted imposes on this {rank, group}
      wire [T_W-1:0] act_d = same_bg ? t_rrd_l : t_rrd_s;
      wire [T_W-1:0] rd_d  = !here ? (is_rd ? t_cs_rr : t_cs_wr)
                           : is_rd ? (same_bg ? t_ccd_l : t_ccd_s)
                           :         (same_bg ? t_wtr_l : t_wtr_s);
      wire [T_W-1:0] wr_d  = !here ? (is_rd ? t_cs_rw : t_cs_ww)
                           : is_rd ? t_rtw
                           :         (same_bg ? t_ccd_l_wr : t_ccd_s);

      always_ff @(posedge mclk or negedge mreset) begin
        if (!mreset) begin
          act_wait <= '0;
          rd_wait  <= '0;
          wr_wait  <= '0;
        end else begin
          act_wait <= advance(act_wait, is_act && here, act_d);   // ACT rules stay in the rank
          rd_wait  <= advance(rd_wait, is_rd || is_wr, rd_d);
          wr_wait  <= advance(wr_wait, is_rd || is_wr, wr_d);
        end
      end

      assign act_ok[r][g] = (act_wait == '0) && faw_free;
      assign rd_ok[r][g]  = (rd_wait == '0);
      assign wr_ok[r][g]  = (wr_wait == '0);
    end
  end

endmodule : rmc_mc_rank_timing
