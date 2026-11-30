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
//   WR     H L H H L       CA5=BL*, CA7:6=BA, CA10:8=BG,              CA0=V, CA8:1=C10:C3,
//                          CA11=CID0, CA12=CID1, CA13=CID2/DDPID      CA9=V, CA10=AP,
//                                                                     CA11=WR_Partial, CA12=V,
//                                                                     CA13=CID3
//   RD     H L H H H       as WR                                      CA8:0=C10:C2, CA9=V,
//                                                                     CA10=AP, CA12:11=V,
//                                                                     CA13=CID3
//
// COLUMN. cmd_col is a 64-byte line index within the row, not a DRAM column address: a BL16 line
// covers 16 columns, so cmd_col drives C[9:4]. C2 (RD only) and C3 are 0, so every burst starts at
// its first beat; C10 is 0 (x8 and x16 devices have columns C9:C0 only). COL_W <= 6.
//
// ASSUMPTIONS (choices where the table leaves a value open)
//   - Monolithic, non-3DS, non-DDP DRAM: every CID bit and DDPID position is driven 0, except
//     CA13 of ACT word 1, which carries row bit 17 (note 17; 0 for smaller devices).
//   - "V" (valid, either level) bits are driven 1, as rmc_init_cmd does, so MRW is bit-identical
//     to the initialization MRW.
//   - RD / WR use the default burst length (CA5 = H, note 15), which is BL16 only while the DRAM
//     has MR0 OP[1:0] = 00B. Nothing here checks that.
//   - RD / WR never auto-precharge (CA10 = H); the banks precharge explicitly. RDA, WRA and WRP
//     are not encoded.
//   - WR: cmd_wr_partial = 1 drives WR_Partial low (note 12). It must be set for a write with any
//     data masked, and must be 0 while the DRAM has data mask disabled (MR5 OP[5] = 0), JESD79-5
//     4.8.1. The caller knows both; this block only encodes. Ignored by every other command.
//   - CW=0: an MRW executes (note 13). MRR ignores CW.
//   - Row bits above the device's row count must already be 0 in cmd_row.
//
// CMD_REF raises unsupported and produces no command.

import rmc_cmd_pkg::*;

module rmc_ddr5_cmd_enc #(
  parameter int RANK_W = 1,
  parameter int ROW_W  = 18,                  // <= 18
  parameter int COL_W  = 6                    // line index within the row, <= 6
)(
  input  logic                cmd_valid,
  input  rmc_cmd_pkg::cmd_kind_e cmd_kind,
  input  logic [RANK_W-1:0]   cmd_rank,
  input  logic [2:0]          cmd_bg,         // bank group
  input  logic [1:0]          cmd_ba,         // bank within the group
  input  logic [ROW_W-1:0]    cmd_row,
  input  logic [COL_W-1:0]    cmd_col,        // RD / WR: 64-byte line index (C[9:4])
  input  logic                cmd_wr_partial, // WR: partial write (needs read-modify-write)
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
  if (COL_W > 6 || COL_W < 1) begin : g_col_check
    $error("rmc_ddr5_cmd_enc: COL_W must be 1..6");
    // $error is only a warning under Verilator -Wno-fatal; this stops the build in both tools
    localparam logic STOP_COL_W_must_be_1_to_6 = {-1{1'b1}};
  end

  wire [17:0] row  = 18'(cmd_row);
  wire [5:0]  line = 6'(cmd_col);             // C[9:4]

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
      CMD_RD: begin
        enc_ca0 = {3'b000, cmd_bg, cmd_ba, 1'b1 /*BL16*/, 5'b11101};
        //         CID3  V     AP=H  V     C10   C9:C4 C3    C2
        enc_ca1 = {1'b0, 2'b11, 1'b1, 1'b1, 1'b0, line, 1'b0, 1'b0};
      end
      CMD_WR: begin
        enc_ca0 = {3'b000, cmd_bg, cmd_ba, 1'b1 /*BL16*/, 5'b01101};
        //         CID3  V     WR_Partial       AP=H  V     C10   C9:C4 C3    V
        enc_ca1 = {1'b0, 1'b1, ~cmd_wr_partial, 1'b1, 1'b1, 1'b0, line, 1'b0, 1'b1};
      end
      default: known = 1'b0;
    endcase
  end

  assign enc_valid       = cmd_valid && known;
  assign enc_unsupported = cmd_valid && !known && (cmd_kind != CMD_NONE);
  assign enc_two_cycle   = two;
  assign enc_rank        = cmd_rank;

endmodule : rmc_ddr5_cmd_enc
