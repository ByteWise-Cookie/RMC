// rmc_mc_dfi_ca.sv
//
// DFI command/address encoder, gear-1 (one DFI command phase per mclk). Takes the single command
// the L3 CA-mux picks each cycle and drives it onto the DFI CA bus (dfi_cs_n + dfi_address = CA[13:0])
// per the DDR5 Command Truth Table (JESD79-5 Table 241).
//
// DDR5 ACT / RD / WR are TWO-cycle commands (CA[13:0] over two consecutive CK): the first beat on
// CS_n=L, the second on CS_n=H. PRE (PREpb) and REF (REFab) are one-cycle. So a two-cycle command
// holds the CA bus for the next cycle too; dfi_arb_ca_busy stalls the scheduler's next issue while the
// second beat is driven. dfi_arb_accept pulses the cycle a command is actually taken (= the issue grant).
//
// Gear-1 only: one command phase per cycle. Multi-gear (2/4 phases/cycle for a geared-down mclk) is
// a later change and needs multi-command issue upstream.
//
// Fixed-pin assumptions (single-die, no auto-precharge here - PRE is explicit; default burst):
//   CID[3:0]=0, DDPID=0 (single logical device), AP=H (no auto-precharge on RD/WR), BL*=H (default
//   BL16), WR_Partial=H (full write), RIR=H (1x refresh rate). Column bit alignment onto C[10:2]
//   (RD) / C[10:3] (WR) follows the address map; C[1:0] are burst-critical bits, not transmitted.

module rmc_mc_dfi_ca #(
  parameter int CA_W  = 14,
  parameter int ROW_W = 18,                 // R[17:0]
  parameter int COL_W = 11,                 // C[10:0]
  parameter int BG_W  = 3,                  // BG[2:0]
  parameter int BA_W  = 2                   // BA[1:0]
)(
  input  logic              clk,
  input  logic              rst_n,

  // from the L3 CA-mux / grant decode
  input  logic              arb_dfi_cmd_valid,
  input  logic [2:0]        arb_dfi_cmd_kind,       // KIND_*
  input  logic [BG_W-1:0]   arb_dfi_bg,
  input  logic [BA_W-1:0]   arb_dfi_ba,
  input  logic [ROW_W-1:0]  arb_dfi_row,            // ACT arb_dfi_row address
  input  logic [COL_W-1:0]  arb_dfi_col,            // RD/WR column address C[10:0]

  // DFI gear-1 command/address (one phase)
  output logic              dfi_cs_n,
  output logic [CA_W-1:0]   dfi_address,

  // back to the scheduler
  output logic              dfi_arb_ca_busy,        // 2nd beat of a 2-cycle command occupies the CA bus
  output logic              dfi_arb_accept          // cmd taken this cycle (= issue grant to the arb/banks)
);

  localparam logic [2:0] KIND_NOP = 3'd0, KIND_ACT = 3'd1, KIND_RD = 3'd2,
                         KIND_WR  = 3'd3, KIND_PRE = 3'd4, KIND_REF = 3'd5;

  // fixed pin levels
  localparam logic BL_DFLT = 1'b1;          // BL*=H  -> default BL16
  localparam logic AP_OFF  = 1'b1;          // CA10=H -> no auto-precharge
  localparam logic WRP_OFF = 1'b1;          // WR_Partial=H -> full write
  localparam logic RIR_1X  = 1'b1;          // refresh interval rate = 1x

  // normalize address fields to the DDR5 pin counts (zero-fill if a config is narrower)
  wire [17:0] r   = 18'(arb_dfi_row);
  wire [10:0] c   = 11'(arb_dfi_col);
  wire [2:0]  gbg = 3'(arb_dfi_bg);
  wire [1:0]  bba = 2'(arb_dfi_ba);

  wire two_cycle = (arb_dfi_cmd_kind == KIND_ACT) || (arb_dfi_cmd_kind == KIND_RD) || (arb_dfi_cmd_kind == KIND_WR);

  // 2nd-beat sequencer
  logic              busy;
  logic [2:0]        k_q;
  logic [17:0]       r_q;
  logic [10:0]       c_q;
  logic [2:0]        gbg_q;
  logic [1:0]        bba_q;

  assign dfi_arb_accept  = arb_dfi_cmd_valid & ~busy;       // a new command can be taken only when the bus is free
  assign dfi_arb_ca_busy = busy;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy  <= 1'b0;
      k_q   <= KIND_NOP;
      r_q   <= '0; c_q <= '0; gbg_q <= '0; bba_q <= '0;
    end else if (dfi_arb_accept & two_cycle) begin
      busy  <= 1'b1;                         // drive the 2nd beat next cycle
      k_q   <= arb_dfi_cmd_kind;
      r_q   <= r; c_q <= c; gbg_q <= gbg; bba_q <= bba;
    end else begin
      busy  <= 1'b0;
    end
  end

  // CA[13:0] builders. bit index = CA pin number.
  function automatic logic [CA_W-1:0] enc_cyc0
      (input logic [2:0] k, input logic [2:0] g, input logic [1:0] b,
       input logic [17:0] rr);
    logic [CA_W-1:0] ca;
    ca = '0;
    unique case (k)
      KIND_ACT: ca = {3'b000, g[2], g[1], g[0], b[1], b[0], rr[3], rr[2], rr[1], rr[0], 1'b0, 1'b0};
      KIND_RD:  ca = {3'b000, g[2], g[1], g[0], b[1], b[0], BL_DFLT, 1'b1, 1'b1, 1'b1, 1'b0, 1'b1};
      KIND_WR:  ca = {3'b000, g[2], g[1], g[0], b[1], b[0], BL_DFLT, 1'b0, 1'b1, 1'b1, 1'b0, 1'b1};
      KIND_PRE: ca = {3'b000, g[2], g[1], g[0], b[1], b[0], 1'b0 /*CID3*/, 1'b1, 1'b1, 1'b0, 1'b1, 1'b1};
      // CA13..0: 0 0 0 | CA10=L CA9=H CA8=RIR | CA7=0 CA6=0 CA5=CID3 | CA4=H CA3=L CA2=L | CA1=H CA0=H
      KIND_REF: ca = {4'b0000, 1'b1, RIR_1X, 3'b000, 1'b1, 2'b00, 2'b11};
      // NOP: CA0..CA4 = H, CA5..CA13 = 0
      default:  ca = {9'b0, 5'b11111};
    endcase
    return ca;
  endfunction

  function automatic logic [CA_W-1:0] enc_cyc1
      (input logic [2:0] k, input logic [17:0] rr, input logic [10:0] cc);
    logic [CA_W-1:0] ca;
    ca = '0;
    unique case (k)
      // CA0..CA12 = R4..R16, CA13 = R17
      KIND_ACT: ca = {rr[17], rr[16:4]};
      // CA0=C2 .. CA8=C10, CA9=V, CA10=AP, CA11..13=V
      KIND_RD:  ca = {3'b000, AP_OFF, 1'b0, cc[10], cc[9], cc[8], cc[7], cc[6], cc[5], cc[4], cc[3], cc[2]};
      // CA0=V, CA1=C3 .. CA8=C10, CA9=V, CA10=AP, CA11=WR_Partial, CA12..13=V
      KIND_WR:  ca = {2'b00, WRP_OFF, AP_OFF, 1'b0, cc[10], cc[9], cc[8], cc[7], cc[6], cc[5], cc[4], cc[3], 1'b0};
      default:  ca = '0;
    endcase
    return ca;
  endfunction

  always_comb begin
    if (busy) begin
      dfi_cs_n    = 1'b1;                     // 2nd beat of a 2-cycle command is on CS_n=H
      dfi_address = enc_cyc1(k_q, r_q, c_q);
    end else if (dfi_arb_accept) begin
      dfi_cs_n    = 1'b0;                     // command beat on CS_n=L
      dfi_address = enc_cyc0(arb_dfi_cmd_kind, gbg, bba, r);
    end else begin
      dfi_cs_n    = 1'b1;                     // Deselect
      dfi_address = '0;
    end
  end

endmodule : rmc_mc_dfi_ca
