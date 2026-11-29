// rmc_mc_mrw_driver.sv
// Runtime mode-register write (MR_Write FSM, Maintenance Engine sub-FSM 7), per
// RMC_MR_Programming_and_Power_Management_v1_9_11 section A. Software-triggered, one write at a
// time, no queue. Runtime only: it accepts nothing before init_done, and nothing here assumes the
// boot-time INIT sequence uses it.
//
//   IDLE -> WAIT_REQ -> GATE_CHECK -> ISSUE_MRW -> WAIT_TMRD -> DONE -> IDLE
//
// REQUEST CONTRACT (mr_wr_ready is an addition to the spec's pulse-only request)
//   A request transfers on a clock edge where mr_wr_req && mr_wr_ready; {rank, mr address, data}
//   are captured on that edge and need only be valid then (require_idle is ignored, see below). mr_wr_ready is high only
//   in WAIT_REQ: it is low before init_done, during reset, while busy, and for the one IDLE cycle
//   after DONE. A request seen while mr_wr_ready is low has no effect and is not remembered, so a
//   requester that must not lose it holds mr_wr_req until the transfer, then drops it (a request
//   still held at the next mr_wr_ready is taken again). No internal queue.
//   mr_wr_busy rises the cycle after the transfer; a CSR block that holds a request should report
//   busy from the software write onwards.
//
// STATES
//   GATE_CHECK : wait for gate_pwr[rank]==0, then close the rank and wait until BOTH
//                rank_idle[rank] (every bank's real state is IDLE) and dq_drained. No timeout.
//                Power Mgmt may take the rank while this waits (v1.9.11 A.13, accepted); the close
//                request is dropped while it holds the rank.
//   ISSUE_MRW  : issue_pending and req_* stay unchanged until sched_ack. Only reset withdraws them.
//   WAIT_TMRD  : until gc - issue_gc >= t_mrd.
//   DONE       : one cycle. gate_mr drops; mr_wr_done sets and mr_wr_busy clears on leaving.
//
// DRAIN HANDSHAKE
//   close_req[rank] : GATE_CHECK (not power gated) through WAIT_TMRD. The rank's banks precharge
//                     and start no new ACT, so they cannot reopen before or during tMRD.
//   cas_hold        : from the moment the rank is idle, in GATE_CHECK, through ISSUE_MRW. No new
//                     CAS on ANY rank: the DQ bus is shared, and without this another rank's
//                     traffic could keep it busy for ever. It also means no CAS can slip in between
//                     seeing dq_drained and issuing.
//   Every MR write is gated this way. mr_wr_require_idle is accepted and IGNORED (the port stays
//   for the CSR block): a mode register write needs all banks closed, it is not a software option.
//
// gate_mr / gate_pwr (v1.9.11 A.12-4, B.12-6: never both set for a rank)
//   gate_mr[rank] rises combinationally in the GATE_CHECK cycle in which the check passes and holds
//   through ISSUE_MRW and WAIT_TMRD. It is NOT how the rank is closed: it blocks the scheduler,
//   including the precharges the drain needs.
//   Required of the integration (this module cannot enforce it):
//     - gate_pwr is registered, and rises only on an edge at which Power Mgmt sampled
//       gate_mr==0. A multi-step entry must test gate_mr on the very edge that sets gate_pwr.
//     - gate_pwr, rank_idle and dq_drained do not depend combinationally on gate_mr, close_req
//       or cas_hold (loop).
//     - the scheduler does not let gate_mr block this MRW itself.
//
// TIMING UNITS - NOT YET CONFIRMED
//   t_mrd is compared against gc differences, so it MUST be expressed in gc units. Nothing here
//   knows whether gc counts DRAM clocks (as the sched_rebuild documents say) or mclk cycles (as the
//   gc in rmc_mc_top does today), so no DRAM-clock accuracy is claimed.
//     - gc counts DRAM clocks and t_mrd is in DRAM clocks: intended case, see phase margin.
//     - gc counts mclk and t_mrd is in DRAM clocks: errs long (safe) when mclk is slower than CK.
//     - gc counts DRAM clocks and t_mrd is in mclk: TOO SHORT. Not allowed.
//   Phase margin: if gc advances by G per mclk and the command can leave in a later phase than the
//   one gc names, the wait is short by up to G-1 units. Whoever programs t_mrd adds that margin.
//   Counter width: TMRD_W <= GC_W (checked). The compare is modular, so gc may wrap, provided
//   t_mrd <= 2^GC_W - G; a larger value can be stepped over and never match. Defaults (14-bit
//   t_mrd, 20-bit gc) satisfy this. A 13-bit gc needs TMRD_W <= 13.
//   gc must be free-running and never jump: resetting or reloading it during WAIT_TMRD (for
//   example a future SOFT_RESET of gc alone) would end the wait early.
//
// RESET (mreset: async assert, release synchronous to mclk, see rmc_master_reset)
//   Everything clears at once: no request, no pending issue, no gate_mr, busy/done low. A pending
//   issue is withdrawn. A reset during WAIT_TMRD abandons the wait: the MRW may already be on its
//   way to the DRAM, no completion is reported, and tMRD is not enforced across the reset.
//   Software reissues if needed.
//
// COMMAND CHANNEL - NOT YET AGREED. v1.9.11 section E-1 leaves the runtime-MRW request line, the
// address/data carriage and the me_cmd_type encoding OPEN. issue_pending and req_* are only this
// FSM's state and captured registers brought out for a future adapter. They are not me_cmd_*.
//
// sched_ack MEANING - UNRESOLVED, awaiting the scheduler owner. The documents differ ("command
// emitted" in v1.9.11, "packer accepted" in mc_block_ports, a separate fsm_commit issue edge in
// scheduler_io). This module ASSUMES sched_ack marks the issue of this MRW: the gc sampled with it
// starts tMRD. If it is only an upstream acceptance and the command leaves later, tMRD comes out
// short by that delay. It counts only on an edge where issue_pending is high, and must be the
// acknowledge for THIS request (sharing it between ME sub-FSMs is the adapter's job).
//
// CONFIGURATION - widths not final
//   MR_ADDR_W : 6 per v1.9.11; the opcode table carries 8 and ddr5_ref lists registers above 63.
//   N_RANKS   : from the package, 1 or a power of two. With one rank mr_wr_rank is ignored.
//
// NOT IMPLEMENTED: MR_WR_VERIFY (VERIFY_MRR / WAIT_RDDATA / CHECK_MATCH). There is no MRR path in
// the RTL yet, so there is no verify input and mr_wr_error (a verify mismatch only) stays 0.
// The CSR block must not offer MR_WR_VERIFY until those states exist.

import rmc_cfg_pkg::*;

module rmc_mc_mrw_driver #(
  parameter int MR_ADDR_W = 6,        // MR_WR_ADDR width
  parameter int MR_DATA_W = 8,        // MR_WR_DATA width
  parameter int GC_W      = 20,       // global cycle counter width
  parameter int TMRD_W    = 14        // timing value width (<= GC_W)
)(
  input  logic                   mclk,
  input  logic                   mreset,          // async, active-low

  input  logic                   init_done,
  input  logic [GC_W-1:0]        gc,              // free-running global cycle counter
  input  logic [TMRD_W-1:0]      t_mrd,           // T_MRD, in gc units (see header)

  // CSR request, already in the mclk domain
  input  logic                   mr_wr_req,
  output logic                   mr_wr_ready,
  input  logic [MR_ADDR_W-1:0]   mr_wr_addr,
  input  logic [MR_DATA_W-1:0]   mr_wr_data,
  input  logic [RANK_W-1:0]      mr_wr_rank,
  input  logic                   mr_wr_require_idle,   // ignored, see header

  // CSR status
  output logic                   mr_wr_busy,
  output logic                   mr_wr_done,      // sticky until the next accepted request
  output logic                   mr_wr_error,     // verify mismatch; 0 (verify not implemented)

  // rank state
  input  logic [N_RANKS-1:0]     gate_pwr,
  input  logic [N_RANKS-1:0]     rank_idle,       // every bank of the rank is precharged
  input  logic                   dq_drained,      // no data of any rank still on the DQ bus
  output logic [N_RANKS-1:0]     gate_mr,
  output logic [N_RANKS-1:0]     close_req,       // precharge the rank, start no new ACT
  output logic                   cas_hold,        // start no new CAS on any rank

  // issue boundary (see header: placeholder until the command channel is agreed)
  output logic                   issue_pending,
  output logic [RANK_W-1:0]      req_rank,
  output logic [MR_ADDR_W-1:0]   req_mr_addr,
  output logic [MR_DATA_W-1:0]   req_mr_data,
  input  logic                   sched_ack        // meaning unresolved, see header
);

  if (TMRD_W > GC_W) begin : g_width_check
    $error("rmc_mc_mrw_driver: TMRD_W must not exceed GC_W");
  end
  if (N_RANKS < 1 || (N_RANKS & (N_RANKS - 1)) != 0) begin : g_rank_check
    $error("rmc_mc_mrw_driver: N_RANKS must be 1 or a power of two");
  end

  typedef enum logic [2:0] { IDLE, WAIT_REQ, GATE_CHECK, ISSUE_MRW, WAIT_TMRD, DONE } mrw_state_e;
  mrw_state_e state;

  logic [GC_W-1:0] issue_gc;
  logic            done_q;

  // one rank: RANK_W is still 1 bit, so force it to 0 rather than index a rank that is not there
  wire [RANK_W-1:0] rank_in = (N_RANKS > 1) ? mr_wr_rank : '0;

  wire accept     = mr_wr_req & mr_wr_ready;
  wire closing    = (state == GATE_CHECK) & ~gate_pwr[req_rank];
  wire gate_pass  = closing & rank_idle[req_rank] & dq_drained;
  wire issue_fire = issue_pending & sched_ack;

  wire [GC_W-1:0] elapsed   = gc - issue_gc;
  wire            tmrd_done = (elapsed >= GC_W'(t_mrd));

  assign mr_wr_ready   = (state == WAIT_REQ);
  assign issue_pending = (state == ISSUE_MRW);
  assign mr_wr_busy    = (state != IDLE) & (state != WAIT_REQ);
  assign mr_wr_done    = done_q;
  assign mr_wr_error   = 1'b0;
  assign cas_hold      = (closing & rank_idle[req_rank]) | (state == ISSUE_MRW);

  always_comb begin
    close_req = '0;
    if (closing || (state == ISSUE_MRW) || (state == WAIT_TMRD)) close_req[req_rank] = 1'b1;
  end

  always_comb begin
    gate_mr = '0;
    if (gate_pass || (state == ISSUE_MRW) || (state == WAIT_TMRD)) gate_mr[req_rank] = 1'b1;
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      state          <= IDLE;
      req_rank       <= '0;
      req_mr_addr    <= '0;
      req_mr_data    <= '0;
      issue_gc       <= '0;
      done_q         <= 1'b0;
    end else begin
      if (accept) begin
        req_rank       <= rank_in;
        req_mr_addr    <= mr_wr_addr;
        req_mr_data    <= mr_wr_data;
        done_q         <= 1'b0;
      end

      unique case (state)
        IDLE:       if (init_done) state <= WAIT_REQ;
        WAIT_REQ:   if (accept)    state <= GATE_CHECK;
        GATE_CHECK: if (gate_pass) state <= ISSUE_MRW;
        ISSUE_MRW:  if (issue_fire) begin
          issue_gc <= gc;
          state    <= WAIT_TMRD;
        end
        WAIT_TMRD:  if (tmrd_done) state <= DONE;
        DONE: begin
          done_q <= 1'b1;
          state  <= IDLE;
        end
        default:                   state <= IDLE;
      endcase
    end
  end

endmodule : rmc_mc_mrw_driver
