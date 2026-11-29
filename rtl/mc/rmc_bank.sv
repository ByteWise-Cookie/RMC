// rmc_bank.sv
// One per-bank cell {rank,bank}. Open-page, single open row. Exploits the STAGE-24
// address map: a request's packets arrive as a ROW-STREAK on a bank, so same-row
// packets are contiguous. Two comparators classify the admit stream:
//
//   CMP1: admit_row == open_row (and state==OPEN)  -> HIT  -> cas_fifo
//   CMP2: admit_row == last_miss_row               -> toggle: same row keeps the
//         toggle, a new row flips it. MISS -> row_miss_fifo tagged with the toggle.
//
// The 1-bit toggle delimits row-groups in row_miss_fifo (valid because runs are
// contiguous): draining the head group = pop while toggle == cur_toggle, i.e. one
// PRE+ACT opens the row, then CAS the whole group. cas_fifo holds hits to the row
// already open. Depths = BANK_Q_DEPTH = P_MAX (the row-hit train).
//
// Fairness cap: cas_weight counts CAS to the open row (reset on PRE). Once it hits
// MAX_WEIGHT and another row (or a refresh) is waiting, the bank stops admitting, so no
// new hit can join the train; the hits already queued are served and the page closes.
//
// Invariant: cas_fifo is non-empty only while its page is open. Its entries carry no row,
// so the page is never closed with entries still queued, and a hit arriving in the PRE
// grant cycle is queued as a miss. Grants are expected in the same cycle as their *_rdy.
//
// Maintenance: while maint_pending is high the bank starts no new ACT, finishes the row group and
// queued hits it already has, then precharges. bank_idle is the real DRAM state (page closed and
// tRP elapsed), not queue occupancy: requests may still be queued while it is high, and the queues
// may be empty while a row is open. cas_hold blocks CAS only (channel-wide DQ drain).
//
// FSM: IDLE -ACT-> ACTING -(can_cas=tRCD)-> OPEN -(CAS drain)-> PRE -> PREING
//      -(can_act=tRP)-> IDLE ; MAINTING for refresh/RFM. Scoreboard can_* gate issue and
// clock the transient states; the arb grants the actual command.
//
// First cut. Open: program-order between the two fifos, packets admitted during
// ACTING re-grouping (benign re-open). Flagged below.

import rmc_cfg_pkg::*;

module rmc_bank #(
  parameter int Q_DEPTH    = BANK_Q_DEPTH, // cas_fifo / row_miss_fifo depth (= P_MAX)
  parameter int SPTR_W     = 10,           // payload pointer (mem_ptr / sram slot)
  parameter int MAX_WEIGHT = 8             // row-hit streak cap: close the page after this many hits
)(
  input  logic              clk,
  input  logic              rst_n,
  //FIX: input from the tcam is {idx, phy_adr{row, col}, memeory_ptr, w/r_bit}
  // admit one packet into this bank (from the decoder, after the lookahead)
  input  logic              admit_valid,
  output logic              admit_ready,
  output logic              admit_rdy_any,  // room for one more regardless of hit/miss (scheduler can_drain)
  input  logic [ROW_W-1:0]  admit_row,
  input  logic [COL_W-1:0]  admit_col,
  input  logic              admit_op,       // 0 = read, 1 = write
  input  logic [SPTR_W-1:0] admit_sptr,

  // timing legality from the scoreboard (per this bank)
  input  logic              can_act,
  input  logic              can_cas,
  input  logic              can_pre,

  // maintenance (covers both refresh and RFM/rowhammer): close the page, recover, resume
  input  logic              maint_pending,
  input  logic              maint_done,
  output logic              bank_idle,      // state==IDLE: precharged, no row open or opening
  input  logic              cas_hold,       // block new CAS while the DQ bus is being drained

  // command readiness to the arb tree
  output logic              act_rdy,
  output logic              cas_rdy,
  output logic              pre_rdy,

  // grants back (one-hot; the granted command advances the FSM / pops a fifo)
  input  logic              grant_act,
  input  logic              grant_cas,
  input  logic              grant_pre,
  input  logic              grant_maint,

  // issued-command payload (packer picks by command)
  output logic [ROW_W-1:0]  out_row,        // ACT
  output logic [COL_W-1:0]  out_col,        // CAS
  output logic              out_op,         // CAS
  output logic [SPTR_W-1:0] out_sptr        // CAS
);

  // FSM state
  typedef enum logic [2:0] { IDLE, ACTING, OPEN, PREING, MAINTING } bank_state_e;
  bank_state_e state;

  logic [ROW_W-1:0] open_row;      // currently open DRAM row (valid in OPEN)
  logic             cur_toggle;    // toggle of the group whose row is open
  logic [ROW_W-1:0] last_miss_row; // CMP2 target (admit-side grouping)
  logic             toggle;        // current admit-side group toggle

  // cas_fifo: hits to the open row. entry = {col, op, sptr}
  localparam int CAS_W = COL_W + 1 + SPTR_W;
  logic             cas_empty, cas_full;
  logic [CAS_W-1:0] cas_head;
  logic             cas_wr, cas_rd;
  logic [COL_W-1:0]  cas_col;  logic cas_op;  logic [SPTR_W-1:0] cas_sptr;
  assign {cas_col, cas_op, cas_sptr} = cas_head;

  // row_miss_fifo: misses, grouped by toggle. entry = {row, col, op, sptr, tgl}
  localparam int MISS_W = ROW_W + COL_W + 1 + SPTR_W + 1;
  logic              rm_empty, rm_full;
  logic [MISS_W-1:0] rm_head;
  logic              rm_wr, rm_rd;
  logic [ROW_W-1:0]  rm_row;  logic [COL_W-1:0] rm_col;  logic rm_op;
  logic [SPTR_W-1:0] rm_sptr; logic rm_tgl;
  assign {rm_row, rm_col, rm_op, rm_sptr, rm_tgl} = rm_head;

  // row-hit streak cap: count CAS to the open row, reset on PRE. Once the cap is hit AND another
  // row (or a refresh) is waiting, stop admitting (cap_stall), drain what is queued and close
  // the page so the waiting row gets served - keeps a long row-hit train from starving a queued miss.
  localparam int CW = (MAX_WEIGHT > 1) ? $clog2(MAX_WEIGHT+1) : 1;
  logic [CW-1:0] cas_weight;
  wire weight_cap = (cas_weight == CW'(MAX_WEIGHT));
  wire cap_stall  = weight_cap & (~rm_empty | maint_pending); // cap reached and something else waits

  // admit classify: CMP1 = hit to the currently open row
  logic hit, adm_fire, adm_miss, new_row, push_tgl;
  // a page being precharged this cycle takes no more hits: the packet goes to the miss queue
  assign hit      = (state == OPEN) & (admit_row == open_row) & ~grant_pre; // CMP1
  assign admit_ready = (hit ? ~cas_full : ~rm_full) & ~cap_stall;
  // row-independent readiness for the scheduler: room whether the next packet hits or misses. Not
  // a function of admit_row, so it does not form a loop with the issue pick that drives admit_row.
  assign admit_rdy_any = ~cas_full & ~rm_full & ~cap_stall;
  assign adm_fire = admit_valid & admit_ready;
  assign adm_miss = adm_fire & ~hit;
  assign new_row  = adm_miss & (admit_row != last_miss_row);             // CMP2
  assign push_tgl = new_row ? ~toggle : toggle;

  assign cas_wr = adm_fire & hit;
  assign rm_wr  = adm_miss;

  // CAS source: the just-opened group (row_miss head whose toggle matches), then the queued hits
  logic miss_grp_valid, cas_src_miss, cas_src_hit;
  assign miss_grp_valid = (state == OPEN) & ~rm_empty & (rm_tgl == cur_toggle);
  assign cas_src_miss   = miss_grp_valid;
  assign cas_src_hit    = (state == OPEN) & ~cas_empty & ~miss_grp_valid;

  // command readiness to the arb
  logic need_switch;
  // current group done, queued hits all served, and another row (or a refresh) is waiting
  // -> close the page
  assign need_switch = (state == OPEN) & ~miss_grp_valid &
                       (~rm_empty | maint_pending) & cas_empty;
  assign act_rdy = (state == IDLE) & ~rm_empty & can_act & ~maint_pending; // no reopen while draining
  assign cas_rdy = (state == OPEN) & can_cas & (cas_src_miss | cas_src_hit) & ~cas_hold;
  assign bank_idle = (state == IDLE);
  assign pre_rdy = need_switch & can_pre;

  // pop a fifo on the matching CAS grant
  assign cas_rd = grant_cas & cas_src_hit;
  assign rm_rd  = grant_cas & cas_src_miss;

  // issued-command payload
  assign out_row  = rm_row;                                   // ACT opens group's row
  assign out_col  = cas_src_miss ? rm_col  : cas_col;
  assign out_op   = cas_src_miss ? rm_op   : cas_op;
  assign out_sptr = cas_src_miss ? rm_sptr : cas_sptr;

  // the two queues
  rmc_fifo #(.WIDTH(CAS_W), .DEPTH(Q_DEPTH), .FWFT(1'b1)) u_cas_fifo (
    .clk(clk), .rst_n(rst_n),
    .wr_en(cas_wr), .wr_data({admit_col, admit_op, admit_sptr}),
    .rd_en(cas_rd), .rd_data(cas_head), .rd_valid(),
    .full(cas_full), .empty(cas_empty),
    .almost_full(), .almost_empty(), .count(), .overflow(), .underflow()
  );

  rmc_fifo #(.WIDTH(MISS_W), .DEPTH(Q_DEPTH), .FWFT(1'b1)) u_row_miss_fifo (
    .clk(clk), .rst_n(rst_n),
    .wr_en(rm_wr), .wr_data({admit_row, admit_col, admit_op, admit_sptr, push_tgl}),
    .rd_en(rm_rd), .rd_data(rm_head), .rd_valid(),
    .full(rm_full), .empty(rm_empty),
    .almost_full(), .almost_empty(), .count(), .overflow(), .underflow()
  );

  // admit-side grouping state (tracks the row/toggle of the last miss)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      toggle        <= 1'b0;
      last_miss_row <= '0;
    end else if (adm_miss) begin
      toggle        <= push_tgl;
      last_miss_row <= admit_row;
    end
  end

  // row-hit streak counter: ++ per granted row-hit CAS (saturating), reset when the page closes
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)                              cas_weight <= '0;
    else if (grant_pre)                      cas_weight <= '0;             // page closed
    else if (grant_cas & cas_src_hit & ~weight_cap) cas_weight <= cas_weight + CW'(1);
  end

  // FSM transitions
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state      <= IDLE;
      open_row   <= '0;
      cur_toggle <= 1'b0;
    end else begin
      unique case (state)
        IDLE: begin
          if (maint_pending & grant_maint) state <= MAINTING;
          else if (grant_act) begin
            state      <= ACTING;
            open_row   <= rm_row;       // open the head group's row
            cur_toggle <= rm_tgl;       // lock the group being served
          end
        end
        ACTING:  if (can_cas)  state <= OPEN;    // tRCD elapsed
        OPEN:    if (grant_pre) state <= PREING; // row miss / switch
        PREING:  if (can_act)  state <= IDLE;    // tRP elapsed
        MAINTING: if (maint_done) state <= IDLE;  // tRFC / RFM recovery elapsed
        default:               state <= IDLE;
      endcase
    end
  end

endmodule : rmc_bank
