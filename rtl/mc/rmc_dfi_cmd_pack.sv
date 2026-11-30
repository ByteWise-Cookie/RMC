// rmc_dfi_cmd_pack.sv
// Places one encoded command per mclk into the four DFI command phases, in 2N timing. Generic: it
// knows only "one or two CA words, chip select with the first one", nothing about their meaning.
//
// PLACEMENT (v1: one command per mclk, always starting in phase 0)
//             phase 0            phase 1     phase 2     phase 3
//   one word  CS low, word 0     word 0      deselect    deselect
//   two words CS low, word 0     word 0      word 1      word 1
// CS is low for the addressed rank only, in phase 0 only (never in consecutive clocks, also across
// back-to-back commands). Each word is held two clocks (DFI 5.2 3.1.1 / 3.1.5, 2N). Deselect is
// CS high on every rank and CA = CA_IDLE. No command crosses into the next mclk, so the next one
// can follow immediately.
//
// TIMING: outputs are registered. A command presented with in_valid in cycle N is on the pins in
// cycle N+1, unconditionally: there is no queue, stall or cancel (reset aside). out_valid marks
// that cycle - it is the "command is being driven" indication, with out_phase the phase of its CS.
//
// dfi_cs is active low like the DRAM CS_n. dfi_cs and dfi_address are taken to need the same
// delay (tcmd_lat = 0); the PHY's own command delay is not modelled here. Shapes match one channel
// of rmc_init's dfi_cs / dfi_address, so the two can share an output multiplexer.

module rmc_dfi_cmd_pack #(
  parameter int PHASES  = 4,                  // only 4 is supported
  parameter int N_RANKS = 2,
  parameter int CA_W    = 14,
  parameter logic [CA_W-1:0] CA_IDLE = '1,

  localparam int RANK_W = (N_RANKS > 1) ? $clog2(N_RANKS) : 1,
  localparam int PH_W   = $clog2(PHASES)
)(
  input  logic                              mclk,
  input  logic                              mreset,        // async, active-low

  input  logic                              in_valid,
  input  logic                              in_two_word,
  input  logic [RANK_W-1:0]                 in_rank,
  input  logic [CA_W-1:0]                   in_ca0,
  input  logic [CA_W-1:0]                   in_ca1,

  output logic [PHASES-1:0][N_RANKS-1:0]    dfi_cs,
  output logic [PHASES-1:0][CA_W-1:0]       dfi_address,
  output logic                              out_valid,     // a command is on the pins this cycle
  output logic [PH_W-1:0]                   out_phase      // phase of its CS (always 0 in v1)
);

  if (PHASES != 4) begin : g_phase_check
    $error("rmc_dfi_cmd_pack: only PHASES = 4 is supported");
  end

  // a rank that does not exist selects nothing: no command
  wire                  take = in_valid && (32'(in_rank) < N_RANKS);
  wire [N_RANKS-1:0]    sel  = ~(N_RANKS'(1) << in_rank);

  logic [PHASES-1:0][N_RANKS-1:0] cs_n;
  logic [PHASES-1:0][CA_W-1:0]    ca_n;

  always_comb begin
    cs_n = '1;
    ca_n = {PHASES{CA_IDLE}};
    if (take) begin
      cs_n[0] = sel;
      ca_n[0] = in_ca0;
      ca_n[1] = in_ca0;
      if (in_two_word) begin
        ca_n[2] = in_ca1;
        ca_n[3] = in_ca1;
      end
    end
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      dfi_cs      <= '1;
      dfi_address <= {PHASES{CA_IDLE}};
      out_valid   <= 1'b0;
    end else begin
      dfi_cs      <= cs_n;
      dfi_address <= ca_n;
      out_valid   <= take;
    end
  end

  assign out_phase = '0;

endmodule : rmc_dfi_cmd_pack
