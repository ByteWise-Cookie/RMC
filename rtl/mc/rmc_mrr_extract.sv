// rmc_mrr_extract.sv
// Mode-register value out of one captured MRR burst. Combinational; all knowledge of the data
// layout is here, so it can change without touching the capture controller.
//
// DRAM side (JESD79-5 3.4.1, tables 14-19): BL16. On every DQ, UI 0-7 carry one flag value and UI
// 8-15 carry OP0-OP7; a flag of 1 means the later UIs are inverted (DRAMs do this on odd DQs).
// The flag of the sampled DQ is used to undo it, so no particular lane parity is assumed. UI 0-7
// that disagree with each other give fmt_err.
//
// DFI side (DFI 5.2 4.10.4): word n holds the two UIs of DQS cycle n, so 8 words per burst, each
// 2*DQ_W bits. Within a half, bit i is taken to be DQ i.
// NOT FIXED BY THE SPECIFICATION, so inputs:
//   cfg_lane        : which DQ to sample. Each DRAM device returns its OWN registers, so this
//                     also chooses the device. Registers using another map (x16 DFE, table 18/19)
//                     need a lane on the right byte.
//   cfg_ui_hi_first : 1 if the first UI of a word is in the upper half

module rmc_mrr_extract #(
  parameter int DQ_W = 32,
  localparam int LANE_W = $clog2(DQ_W)
)(
  input  logic [7:0][2*DQ_W-1:0] words,        // words[0] = first received
  input  logic [LANE_W-1:0]      cfg_lane,
  input  logic                   cfg_ui_hi_first,
  output logic [7:0]             data,
  output logic                   fmt_err
);

  logic [15:0] ui;                              // the sampled DQ, UI 0 first

  for (genvar w = 0; w < 8; w++) begin : g_word
    wire [DQ_W-1:0] lo = words[w][DQ_W-1:0];
    wire [DQ_W-1:0] hi = words[w][2*DQ_W-1:DQ_W];
    assign ui[2*w]     = cfg_ui_hi_first ? hi[cfg_lane] : lo[cfg_lane];
    assign ui[2*w + 1] = cfg_ui_hi_first ? lo[cfg_lane] : hi[cfg_lane];
  end

  assign data    = ui[15:8] ^ {8{ui[0]}};
  assign fmt_err = (ui[7:0] != 8'h00) && (ui[7:0] != 8'hFF);

endmodule : rmc_mrr_extract
