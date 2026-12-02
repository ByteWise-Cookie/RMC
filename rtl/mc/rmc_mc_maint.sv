// rmc_mc_maint.sv
//
// Per-rank maintenance engine. For now it does periodic all-bank refresh (REFab); same-bank refresh
// (REFsb), RFM and ZQ are later. Timers use the same gc timestamp scheme as the scoreboards (no
// down-counters): deadlines are absolute gc values, eligibility a wrap-safe sign compare.
//
// A tREFI tick raises a pending-refresh credit (postponement allowed, saturating). While a
// refresh is pending the engine asserts maint_bank_pending, which tells every bank to stop activating,
// drain and precharge. Once all banks report idle it raises maint_arb_req to the L3 CA-mux (refresh is
// top priority); when the mux consumes it (arb_maint_granted) a tRFC timer runs, then maint_bank_done pulses
// to release the banks (MAINTING -> IDLE) and one credit is retired.
//
// maint_bank_pending stays asserted through the whole drain + refresh so no new ACT slips in; the top
// ANDs ~maint_bank_pending into each bank's can_act. The all-bank grant is driven by the top (grant_maint
// to every bank of the rank) on the picked maint command.

module rmc_mc_maint #(
  parameter int GC_W   = 20,
  parameter int REFI_W = 14,                // tREFI width
  parameter int RFC_W  = 12,                // tRFC width
  parameter int PEND_W = 4                  // postponed-refresh credit counter
)(
  input  logic              clk,
  input  logic              rst_n,
  input  logic [GC_W-1:0]   gc,

  // timing (from the CSR timing shadow)
  input  logic [REFI_W-1:0] t_refi,         // refresh interval
  input  logic [RFC_W-1:0]  t_rfc,          // refresh cycle (all-bank)

  // rank state / arb handshake
  input  logic              bank_maint_all_idle, // every bank precharged (state == IDLE)
  input  logic              arb_maint_granted,  // the L3 CA-mux consumed the maint command this cycle

  // to the banks and the arb
  output logic              maint_arb_req,       // request to the L3 priority (top)
  output logic              maint_bank_pending,   // banks: stop activating, drain + precharge
  output logic              maint_bank_done       // banks: tRFC elapsed, 1-cycle resume pulse
);

  localparam logic [1:0] S_CNT = 2'd0, S_DRAIN = 2'd1, S_REF = 2'd2;

  logic [1:0]        state;
  logic [GC_W-1:0]   next_refi, rfc_dl;
  logic [PEND_W-1:0] pend;

  // wraparound-safe "a >= b"
  function automatic logic gc_ge(input logic [GC_W-1:0] a, input logic [GC_W-1:0] b);
    logic [GC_W-1:0] diff;
    diff  = a - b;
    gc_ge = ~diff[GC_W-1];
  endfunction

  wire refi_due = gc_ge(gc, next_refi);                 // a new refresh interval elapsed
  wire rfc_due  = (state == S_REF) & gc_ge(gc, rfc_dl); // the running refresh finished
  wire pend_max = &pend;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state     <= S_CNT;
      next_refi <= GC_W'(t_refi);           // first refresh owed one interval after reset
      rfc_dl    <= '0;
      pend      <= '0;
      maint_bank_done<= 1'b0;
    end else begin
      maint_bank_done <= 1'b0;                   // default; pulsed on refresh completion

      // tREFI interval: bump the pending credit (saturating) and re-arm the next deadline
      if (refi_due) next_refi <= gc + GC_W'(t_refi);

      // credit accounting: +1 on an interval tick, -1 when a refresh completes (net on a clash)
      unique case ({refi_due, rfc_due})
        2'b10:   if (!pend_max) pend <= pend + 1'b1;
        2'b01:   if (pend != 0) pend <= pend - 1'b1;
        default: pend <= pend;              // 00 or 11 (tick and retire cancel)
      endcase

      unique case (state)
        S_CNT:   if (pend != 0) state <= S_DRAIN;        // a refresh is owed
        S_DRAIN: if (bank_maint_all_idle & arb_maint_granted) begin
                   state  <= S_REF;                      // granted while drained -> run tRFC
                   rfc_dl <= gc + GC_W'(t_rfc);
                 end
        S_REF:   if (rfc_due) begin
                   maint_bank_done <= 1'b1;                   // release the banks
                   // more owed (counting the tick this cycle) -> drain again, else resume counting
                   state <= ((pend + {{(PEND_W-1){1'b0}}, refi_due}) > 1) ? S_DRAIN : S_CNT;
                 end
        default: state <= S_CNT;
      endcase
    end
  end

  assign maint_arb_req     = (state == S_DRAIN) & bank_maint_all_idle;
  assign maint_bank_pending = (state != S_CNT);

endmodule : rmc_mc_maint
