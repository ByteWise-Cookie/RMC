// rmc_init_cmd.sv
// Command shapes for DDR5 initialization: turns "send this command" into per-phase CS_n / CA
// beats. No sequencing and no timing decisions - rmc_init owns those. Unbuffered DDR5 (no RCD):
// CA[13:0] maps 1:1 onto dfi_address[13:0] (DFI 5.2 3.1.1), dfi_cs is active low, 2N timing.
//
// While go is high one mclk beat of PHASES DRAM clocks (CK) is produced per cycle, phase 0 first;
// last marks the final beat. go must stay high up to and including that beat, with the other
// inputs stable. Outputs are combinational and idle (deselect) while go is low.
//
//   kind        CK length  CS_n low        CA
//   NOP_BURST       6      CK 0, 2, 4      all ones      (three NOPs, never on consecutive CK)
//   MRW             4      CK 0            word 1 on CK 0-1, word 2 on CK 2-3
//   MPC            12      CK 4-7          stable CK 0-11 (multi-cycle form, JESD79-5 4.15.3:
//                                          required until ZQ calibration, MR2:OP[4]=0)

module rmc_init_cmd #(
  parameter int PHASES  = 4,                  // DFI phases (DRAM clocks) per mclk: 1, 2 or 4
  parameter int N_RANKS = 2
)(
  input  logic                            mclk,
  input  logic                            mreset,       // async, active-low

  input  logic                            go,
  input  logic [1:0]                      kind,         // 0 = NOP_BURST, 1 = MPC, 2 = MRW
  input  logic [N_RANKS-1:0]              rank_sel,     // 1 = rank gets the CS_n pulse
  input  logic [7:0]                      mra,          // MRW register address
  input  logic [7:0]                      op,           // MRW data, or MPC opcode

  output logic [PHASES-1:0][N_RANKS-1:0]  cs_n,
  output logic [PHASES-1:0][13:0]         ca,
  output logic                            last
);

  localparam logic [1:0] K_NOP = 2'd0, K_MPC = 2'd1, K_MRW = 2'd2;

  // JESD79-5 Table 241, bit 0 = CA0
  wire [13:0] mpc_word  = {1'b1, op, 5'b01111};
  wire [13:0] mrw_word1 = {1'b1, mra, 5'b00101};
  wire [13:0] mrw_word2 = {3'b111, 1'b0 /*CW: write*/, 2'b11, op};

  logic [3:0] beat;                           // up to 12 beats at PHASES=1
  wire  [4:0] len   = (kind == K_NOP) ? 5'd6 : (kind == K_MPC) ? 5'd12 : 5'd4;
  wire  [4:0] first = 5'(32'(beat) * PHASES);  // CK index of phase 0 of this beat

  assign last = go & ((32'(first) + PHASES) >= 32'(len));

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset)          beat <= '0;
    else if (go && !last) beat <= beat + 4'd1;
    else                  beat <= '0;
  end

  for (genvar p = 0; p < PHASES; p++) begin : g_phase
    wire [4:0] k = first + 5'(p);             // CK index within the command
    wire         odd = k[0];
    logic        sel;
    logic [13:0] word;

    always_comb begin
      sel  = 1'b0;
      word = '1;
      if (go && (k < len)) begin
        case (kind)
          K_NOP: sel = ~odd;
          K_MPC: begin sel = (k >= 5'd4) && (k < 5'd8); word = mpc_word; end
          K_MRW: begin sel = (k == 5'd0); word = (k < 5'd2) ? mrw_word1 : mrw_word2; end
          default: ;
        endcase
      end
    end

    assign cs_n[p] = sel ? ~rank_sel : '1;
    assign ca[p]   = word;
  end

endmodule : rmc_init_cmd
