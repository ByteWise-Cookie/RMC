// rmc_master_reset.sv
// Master reset: turns one external asynchronous active-low reset into the MC and CIF domain
// resets. Both assert asynchronously (no clock needed) and deassert synchronously to their own
// clock. The MC side is released first, so the CIF cannot start sending requests to an MC that
// is still in reset.
//
//   arst_n low  : mreset and aresetn go low at once.
//   release     : mreset  rises on the SYNC_STAGES-th mclk edge after arst_n rises.
//                 aresetn rises on the SYNC_STAGES-th aclk edge that samples mreset high.
//   re-assert   : arst_n low at any point, including mid-release, clears both chains, so the
//                 next release runs the full sequence again.
//
// The aclk chain takes mreset (an mclk-domain flop) as its data input, so that one chain does
// both the mclk -> aclk crossing and the synchronous deassertion. Its flops are cleared directly
// by arst_n, so assertion does not depend on either clock. No backward path: aresetn never
// affects mreset.
//
// mreset  : MC and DFI-side controller logic (dfi_clk shares it). Active-low despite the name,
//           matching the existing MC port. It is NOT the DRAM reset: dfi_reset_n belongs to the
//           INIT FSM.
// aresetn : CIF.
// Not handled here: APB PRESETn (external), SOFT_RESET, glitch filtering, scan bypass.
// Standalone, no pkg dep.

module rmc_master_reset #(
  parameter int SYNC_STAGES = 2       // flops per release chain, >= 2
)(
  input  logic arst_n,                // external reset, asynchronous, active-low

  input  logic mclk,
  input  logic aclk,

  output logic mreset,                // MC / DFI-side logic reset, active-low
  output logic aresetn                // CIF reset, active-low
);

  if (SYNC_STAGES < 2) begin : g_param_check
    $error("rmc_master_reset: SYNC_STAGES must be >= 2");
  end

  logic [SYNC_STAGES-1:0] m_sync;     // release chain, mclk domain
  logic [SYNC_STAGES-1:0] a_sync;     // release chain, aclk domain

  // MC domain: shift in 1s once arst_n is high
  always_ff @(posedge mclk or negedge arst_n) begin
    if (!arst_n) m_sync <= '0;
    else         m_sync <= {m_sync[SYNC_STAGES-2:0], 1'b1};
  end

  assign mreset = m_sync[SYNC_STAGES-1];

  // CIF domain: shift in the MC release, so it can only follow it
  always_ff @(posedge aclk or negedge arst_n) begin
    if (!arst_n) a_sync <= '0;
    else         a_sync <= {a_sync[SYNC_STAGES-2:0], mreset};
  end

  assign aresetn = a_sync[SYNC_STAGES-1];

endmodule : rmc_master_reset
