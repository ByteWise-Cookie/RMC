// rmc_mc_dfi_adapter.sv
// Thin bridge from the per-rank rmc_mc_dfi_ca output to the DFI 5.2 ctrl CA side.
// Keeps rmc_mc_dfi_ca unchanged; this only reshapes: CS active-low -> active-high,
// de-fan-out the per-rank CA onto the one shared address bus (one rank issues per
// cycle at gear-1), and tie off the DDR4-legacy / unused control lines.

module rmc_mc_dfi_adapter #(
  parameter int G       = 1,
  parameter int CA_W    = 14,
  parameter int N_RANKS = 2,
  localparam int N_CS   = N_RANKS
)(
  input  logic dfi_clk,
  input  logic dfi_rst_n,

  // from the per-rank rmc_mc_dfi_ca (our CA, CS active-LOW)
  input  logic [N_RANKS-1:0]            mc_adp_cs_n,
  input  logic [N_RANKS-1:0][CA_W-1:0]  mc_adp_address,

  // to the DFI ctrl CA side
  output logic [G*CA_W-1:0]  adp_dfi_address,
  output logic [G*N_CS-1:0]  adp_dfi_cs,                 // active HIGH per DFI 5.x
  output logic [G-1:0]       adp_dfi_act_n,               // DDR4 legacy, tie off
  output logic [G-1:0]       adp_dfi_cke,
  output logic [G-1:0]       adp_dfi_odt,
  output logic [G-1:0]       adp_dfi_parity_in,           // no DDR5 CA parity, tie off
  output logic               adp_dfi_reset_n,
  output logic               adp_dfi_dram_clk_disable,

  // init handshake passthrough (the device bring-up sequencer owns the traffic)
  output logic               adp_dfi_init_start,
  input  logic               dfi_adp_init_complete
);

  // TODO: CS invert, per-rank mux onto the shared CA bus, tie-offs. No logic yet.

endmodule : rmc_mc_dfi_adapter
