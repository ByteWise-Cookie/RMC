// rmc_ddr5_cmd_enc.sv
// DDR5 command encoder: neutral command -> CA words. Combinational. Everything specific to DDR5 is
// here; the packer that places the words in DFI phases knows none of it.
//
// Encodings: JESD79-5 table 241 (pages 103-104). Bit i of a word is CA[i]; word 0 goes with CS_n
// low, word 1 (two-cycle commands only) with CS_n high. CA1 low marks a two-cycle command.
//
//   cmd    CA0..CA4        word 0, remaining bits                     word 1
//   ACT    L L R0 R1 R2    CA5=R3, CA7:6=BA, CA10:8=BG,               CA12:0=R16:R4,
//                          CA11=CID0, CA12=CID1, CA13=CID2/DDPID      CA13=CID3/R17
//   PRE    H H L H H       CA5=CID3, CA7:6=BA, CA10:8=BG,             (one cycle)
//   (pb)                   CA11=CID0, CA12=CID1, CA13=CID2/DDPID
//   MRW    H L H L L       CA12:5=MRA, CA13=V/DDPID                   CA7:0=OP, CA9:8=V,
//                                                                     CA10=CW, CA13:11=V
//   MRR    H L H L H       CA12:5=MRA, CA13=V/DDPID                   CA0=L, CA1=L, CA9:2=V,
//                                                                     CA10=CW, CA13:11=V
//
// ASSUMPTIONS (choices where the table leaves a value open)
//   - Monolithic, non-3DS, non-DDP DRAM: every CID bit and DDPID position is driven 0, except
//     CA13 of ACT word 1, which carries row bit 17 (note 17; 0 for smaller devices).
//   - "V" (valid, either level) bits are driven 1, as rmc_init_cmd does, so MRW is bit-identical
//     to the initialization MRW.
//   - CW=0: an MRW executes (note 13). MRR ignores CW.
//   - Row bits above the device's row count must already be 0 in cmd_row.
//
// cmd_col is part of the neutral command for READ/WRITE; none of the commands supported here
// carries a column. CMD_RD / CMD_WR / CMD_REF raise unsupported and produce no command.

import rmc_cmd_pkg::*;

module rmc_ddr5_cmd_enc #(
  parameter int RANK_W = 1,
  parameter int ROW_W  = 18,                  // <= 18
  parameter int COL_W  = 10
)(
  input  logic                cmd_valid,
  input  rmc_cmd_pkg::cmd_kind_e cmd_kind,
  input  logic [RANK_W-1:0]   cmd_rank,
  input  logic [2:0]          cmd_bg,         // bank group
  input  logic [1:0]          cmd_ba,         // bank within the group
  input  logic [ROW_W-1:0]    cmd_row,
  input  logic [COL_W-1:0]    cmd_col,        // not used yet
  input  logic [7:0]          cmd_mra,
  input  logic [7:0]          cmd_mr_data,

  output logic                enc_valid,      // a supported command is presented
  output logic                enc_unsupported,
  output logic                enc_two_cycle,
  output logic [RANK_W-1:0]   enc_rank,
  output logic [13:0]         enc_ca0,
  output logic [13:0]         enc_ca1
);

  if (ROW_W > 18 || ROW_W < 5) begin : g_row_check
    $error("rmc_ddr5_cmd_enc: ROW_W must be 5..18");
  end

  wire [17:0] row = 18'(cmd_row);

  logic known, two;

  always_comb begin
    known   = 1'b1;
    two     = 1'b1;
    enc_ca0 = '1;
    enc_ca1 = '1;
    case (cmd_kind)
      CMD_ACT: begin
        enc_ca0 = {1'b0, 1'b0, 1'b0, cmd_bg, cmd_ba, row[3:0], 1'b0, 1'b0};
        enc_ca1 = {row[17], row[16:4]};
      end
      CMD_PRE: begin
        two     = 1'b0;
        enc_ca0 = {1'b0, 1'b0, 1'b0, cmd_bg, cmd_ba, 1'b0, 5'b11011};
      end
      CMD_MRW: begin
        enc_ca0 = {1'b1, cmd_mra, 5'b00101};
        enc_ca1 = {3'b111, 1'b0 /*CW*/, 2'b11, cmd_mr_data};
      end
      CMD_MRR: begin
        enc_ca0 = {1'b1, cmd_mra, 5'b10101};
        enc_ca1 = {3'b111, 1'b0 /*CW*/, 8'hFF, 2'b00};
      end
      default: known = 1'b0;
    endcase
  end

  assign enc_valid       = cmd_valid && known;
  assign enc_unsupported = cmd_valid && !known && (cmd_kind != CMD_NONE);
  assign enc_two_cycle   = two;
  assign enc_rank        = cmd_rank;

  wire unused_col = ^cmd_col;

endmodule : rmc_ddr5_cmd_enc
