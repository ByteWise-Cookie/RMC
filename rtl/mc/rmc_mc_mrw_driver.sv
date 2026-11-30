// rmc_mc_mrw_driver.sv
// Runtime mode-register transaction driver: writes (MR_Write FSM, Maintenance Engine sub-FSM 7,
// per RMC_MR_Programming_and_Power_Management_v1_9_11 section A) and reads (MRR). One
// transaction at a time, no queue, so MRW and MRR are serialised. Runtime only: it accepts nothing
// before init_done. (The module keeps its original name.)
//
//   write: IDLE -> WAIT_REQ -> GATE_CHECK -> ISSUE_MRW -> WAIT_TMRD   -> DONE -> IDLE
//   read : IDLE -> WAIT_REQ -> GATE_CHECK -> ISSUE_MRW -> WAIT_RDDATA -> DONE -> IDLE
//                                                             \-> FATAL (data never came)
//
// MRR
//   Request: mrr_req && mrr_ready captures {mrr_req_rank, mrr_req_addr}. If both a write and a read
//   are waiting they alternate (write first after reset).
//   The same drain as a write (DDR5 allows MRR only with all banks of the rank idle). ISSUE_MRW
//   presents it on the same issue boundary with req_is_read=1. rd_start marks the issue cycle for
//   the read-data capture block, which returns rd_done; the register value goes to the requester
//   from that block, not through here.
//   WAIT_RDDATA ends when the burst is captured AND gc - issue_gc >= t_mrr AND dq_drained.
//   cas_hold, close_req and gate_mr stay up until then. t_mrr must cover the DRAM spacing after
//   an MRR: max(tMRD, CL+BL/2+1, tMRR) (JESD79-5 table 22), in gc units.
//   FATAL: no data by gc - issue_gc >= t_mrr_timeout. mr_fatal is sticky until reset. cas_hold
//   stays up for ever, so nothing can use the DQ bus on which late data could still appear, and
//   no further MR transaction is accepted. close_req and gate_mr drop: refresh and precharge go on.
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
//   cas_hold        : from the moment the rank is idle, in GATE_CHECK, through ISSUE_MRW (a read:
//                     through WAIT_RDDATA too). No new CAS on ANY rank: the DQ bus is shared, and without this another rank's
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
// COMMAND CHANNEL - not built. issue_pending, req_is_read and req_* are this FSM's state and
// captured registers brought out for a future adapter (v1.9.11 E-1 leaves me_cmd_* open).
//
// sched_ack (defined): high in the mclk cycle in which the first phase of THIS command is actually
// driven on DFI - not when it is queued or accepted by a packer. It counts only on an edge where
// issue_pending is high. tMRD / t_mrr start there, and the read-data timing is measured from it.
//
// CONFIGURATION
//   MR_ADDR_W : 8 (DDR5 mode-register addresses are 8 bits).
//   N_RANKS   : from the package, 1 or a power of two. With one rank the rank fields are ignored.
//   Timing inputs are static while a transaction is outstanding.
//
// NOT IMPLEMENTED: MR_WR_VERIFY (read back and compare). mr_wr_error stays 0 and the CSR block
// still refuses VERIFY.

import rmc_cfg_pkg::*;

module rmc_mc_mrw_driver #(
  parameter int MR_ADDR_W = 8,        // mode-register address width
  parameter int MR_DATA_W = 8,        // MR_WR_DATA width
  parameter int GC_W      = 20,       // global cycle counter width
  parameter int TMRD_W    = 14        // timing value width (<= GC_W)
)(
  input  logic                   mclk,
  input  logic                   mreset,          // async, active-low

  input  logic                   init_done,
  input  logic [GC_W-1:0]        gc,              // free-running global cycle counter
  input  logic [TMRD_W-1:0]      t_mrd,           // T_MRD, in gc units (see header)
  input  logic [TMRD_W-1:0]      t_mrr,           // MRR issue -> release, gc units
  input  logic [GC_W-1:0]        t_mrr_timeout,   // MRR issue -> data captured, gc units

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

  // mode-register read request / status
  input  logic                   mrr_req,
  output logic                   mrr_ready,
  input  logic [MR_ADDR_W-1:0]   mrr_req_addr,
  input  logic [RANK_W-1:0]      mrr_req_rank,
  output logic                   mrr_busy,
  output logic                   mr_fatal,        // sticky: MRR data never arrived

  // read-data capture (rmc_mc_rd_capture)
  output logic                   rd_start,        // the MRR command is driven this cycle
  input  logic                   rd_done,         // its burst has been captured
  output logic                   rd_abort,        // give the transaction up

  // rank state
  input  logic [N_RANKS-1:0]     gate_pwr,
  input  logic [N_RANKS-1:0]     rank_idle,       // every bank of the rank is precharged
  input  logic                   dq_drained,      // no data of any rank still on the DQ bus
  output logic [N_RANKS-1:0]     gate_mr,
  output logic [N_RANKS-1:0]     close_req,       // precharge the rank, start no new ACT
  output logic                   cas_hold,        // start no new CAS on any rank

  // issue boundary (see header: placeholder until the command channel is agreed)
  output logic                   issue_pending,
  output logic                   req_is_read,
  output logic [RANK_W-1:0]      req_rank,
  output logic [MR_ADDR_W-1:0]   req_mr_addr,
  output logic [MR_DATA_W-1:0]   req_mr_data,
  input  logic                   sched_ack        // command driven this cycle, see header
);

  if (TMRD_W > GC_W) begin : g_width_check
    $error("rmc_mc_mrw_driver: TMRD_W must not exceed GC_W");
  end
  if (N_RANKS < 1 || (N_RANKS & (N_RANKS - 1)) != 0) begin : g_rank_check
    $error("rmc_mc_mrw_driver: N_RANKS must be 1 or a power of two");
  end

  typedef enum logic [2:0] {
    IDLE, WAIT_REQ, GATE_CHECK, ISSUE_MRW, WAIT_TMRD, DONE, WAIT_RDDATA, FATAL
  } mrw_state_e;
  mrw_state_e state;

  logic [GC_W-1:0] issue_gc;
  logic            done_q;
  logic            got_data;
  logic            prefer_mrr;                  // which goes first when both are waiting

  // one rank: RANK_W is still 1 bit, so force it to 0 rather than index a rank that is not there
  wire [RANK_W-1:0] wr_rank_in = (N_RANKS > 1) ? mr_wr_rank   : '0;
  wire [RANK_W-1:0] rd_rank_in = (N_RANKS > 1) ? mrr_req_rank : '0;

  wire accept_wr  = mr_wr_req & mr_wr_ready;
  wire accept_rd  = mrr_req & mrr_ready;
  wire closing    = (state == GATE_CHECK) & ~gate_pwr[req_rank];
  wire gate_pass  = closing & rank_idle[req_rank] & dq_drained;
  wire issue_fire = issue_pending & sched_ack;
  wire active     = (state != IDLE) & (state != WAIT_REQ) & (state != FATAL);

  wire [GC_W-1:0] elapsed   = gc - issue_gc;
  wire            tmrd_done = (elapsed >= GC_W'(t_mrd));
  wire            have_data = got_data | rd_done;
  wire            mrr_done  = have_data & (elapsed >= GC_W'(t_mrr)) & dq_drained;

  assign mr_wr_ready   = (state == WAIT_REQ) & ~(mrr_req & prefer_mrr);
  assign mrr_ready     = (state == WAIT_REQ) & ~(mr_wr_req & ~prefer_mrr);
  assign issue_pending = (state == ISSUE_MRW);
  assign mr_wr_busy    = active & ~req_is_read;
  assign mr_wr_done    = done_q;
  assign mr_wr_error   = 1'b0;
  assign mrr_busy      = active & req_is_read;
  assign mr_fatal      = (state == FATAL);
  assign rd_start      = issue_fire & req_is_read;
  assign rd_abort      = (state == FATAL);
  assign cas_hold      = (closing & rank_idle[req_rank]) | (state == ISSUE_MRW) |
                         (state == WAIT_RDDATA) | (state == FATAL);

  wire holding = (state == ISSUE_MRW) || (state == WAIT_TMRD) || (state == WAIT_RDDATA);

  always_comb begin
    close_req = '0;
    if (closing || holding) close_req[req_rank] = 1'b1;
  end

  always_comb begin
    gate_mr = '0;
    if (gate_pass || holding) gate_mr[req_rank] = 1'b1;
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      state       <= IDLE;
      req_is_read <= 1'b0;
      req_rank    <= '0;
      req_mr_addr <= '0;
      req_mr_data <= '0;
      issue_gc    <= '0;
      done_q      <= 1'b0;
      got_data    <= 1'b0;
      prefer_mrr  <= 1'b0;
    end else begin
      if (accept_wr) begin
        req_is_read <= 1'b0;
        req_rank    <= wr_rank_in;
        req_mr_addr <= mr_wr_addr;
        req_mr_data <= mr_wr_data;
        done_q      <= 1'b0;
        prefer_mrr  <= 1'b1;
      end
      if (accept_rd) begin
        req_is_read <= 1'b1;
        req_rank    <= rd_rank_in;
        req_mr_addr <= mrr_req_addr;
        req_mr_data <= '0;
        prefer_mrr  <= 1'b0;
      end

      unique case (state)
        IDLE:       if (init_done)             state <= WAIT_REQ;
        WAIT_REQ:   if (accept_wr | accept_rd) state <= GATE_CHECK;
        GATE_CHECK: if (gate_pass)             state <= ISSUE_MRW;
        ISSUE_MRW:  if (issue_fire) begin
          issue_gc <= gc;
          got_data <= 1'b0;
          if (req_is_read) state <= WAIT_RDDATA;
          else             state <= WAIT_TMRD;
        end
        WAIT_TMRD:  if (tmrd_done) state <= DONE;
        WAIT_RDDATA: begin
          if (rd_done) got_data <= 1'b1;
          if (mrr_done)                                   state <= DONE;
          else if (!have_data && elapsed >= t_mrr_timeout) state <= FATAL;
        end
        DONE: begin
          if (!req_is_read) done_q <= 1'b1;
          state <= IDLE;
        end
        FATAL:                                 state <= FATAL;
        default:                               state <= IDLE;
      endcase
    end
  end

endmodule : rmc_mc_mrw_driver
