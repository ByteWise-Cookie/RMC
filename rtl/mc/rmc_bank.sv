// rmc_bank.sv
// One per-bank cell {rank,bank}. Open-page, single open row. Exploits the STAGE-24
// address map: a request's packets arrive as a ROW-STREAK on a bank, so same-row
// packets are contiguous. Two comparators classify the admit stream:
//
//   CMP1: tcam_bank_row == open_row (and state==OPEN)  -> HIT  -> cas_fifo
//   CMP2: tcam_bank_row == last_miss_row               -> toggle: same row keeps the
//         toggle, a new row flips it. MISS -> row_miss_fifo tagged with the toggle.
//
// The 1-bit toggle delimits row-groups in row_miss_fifo (valid because runs are
// contiguous): draining the head group = pop while toggle == cur_toggle, i.e. one
// PRE+ACT opens the row, then CAS the whole group. cas_fifo holds hits to the row
// already open. Depths = BANK_Q_DEPTH = P_MAX (the row-hit train).
//
// Open-page drain: the page serves its opened miss-group, then the queued row-hits, and only
// closes (for a waiting row/refresh) once cas_fifo is empty - it never closes with a hit queued.
// A fairness cap (cas_weight, reset on PRE) bounds the row-hit run: after MAX_WEIGHT served hits,
// new hits stop entering cas_fifo and overflow down the miss path as their own row-group (re-opened
// later), so cas drains and the page can hand over. Lossless. In the STAGE-24 map a row-streak is
// <= P_MAX << MAX_WEIGHT, so the cap is defensive and rarely trips.
//
// FSM: IDLE -ACT-> ACTING -(sb_bank_can_cas=tRCD)-> OPEN -(CAS drain)-> PRE -> PREING
//      -(sb_bank_can_act=tRP)-> IDLE ; MAINTING for refresh/RFM. Scoreboard can_* gate issue and
// clock the transient states; the arb grants the actual command.
//
// First cut. Open: program-order between the two fifos, packets admitted during
// ACTING re-grouping (benign re-open). Flagged below.

import rmc_cfg_pkg::*;

module rmc_bank #(
  parameter int CAS_DEPTH  = BANK_Q_DEPTH, // cas_fifo depth (row-hit train, = P_MAX)
  parameter int RM_DEPTH   = BANK_Q_DEPTH, // row_miss_fifo depth
  parameter int IDX_W      = CFG_ROB_IDX_W, // CIF rob_index tag width (= clog2 CFG_ROB_DEPTH)
  parameter int SPTR_W     = CFG_SLOT_W,    // payload pointer / sram slot (= clog2 LINE_BUDGET)
  parameter int MAX_WEIGHT = 12             // row-hit run cap; beyond it new hits overflow to the miss path
)(
  input  logic              clk,
  input  logic              rst_n,
  // admit one packet into this bank (from the decoder, after the lookahead)
  input  logic              tcam_bank_valid,
  output logic              bank_tcam_ready,    // room to stage the next packet (scheduler can_drain); row-independent
  input  logic [IDX_W-1:0]  tcam_bank_idx,      // CIF rob_index, returned with the CAS
  input  logic [ROW_W-1:0]  tcam_bank_row,
  input  logic [COL_W-1:0]  tcam_bank_col,
  input  logic              tcam_bank_op,       // 0 = read, 1 = write
  input  logic [SPTR_W-1:0] tcam_bank_sptr,

  // timing legality from the scoreboard (per this bank)
  input  logic              sb_bank_can_act, // RENAME ti sb_can_act or s_bank_can_act
  input  logic              sb_bank_can_cas,
  input  logic              sb_bank_can_pre,

  // maintenance (covers both refresh and RFM/rowhammer): close the page, recover, resume
  input  logic              maint_bank_pending,
  input  logic              maint_bank_done,

  // command readiness to the arb tree
  output logic              bank_arb_act_rdy,
  output logic              bank_arb_cas_rdy,
  output logic              bank_arb_pre_rdy,

  // grants back (one-hot; the granted command advances the FSM / pops a fifo)
  input  logic              arb_bank_grant_act,
  input  logic              arb_bank_grant_cas,
  input  logic              arb_bank_grant_pre,
  input  logic              arb_bank_grant_maint, // WATCH out for maint_bank_done and this signals should be handled carefully

  // issued-command payload (packer picks by command)
  output logic [ROW_W-1:0]  bank_arb_row,        // ACT
  output logic [IDX_W-1:0]  bank_arb_idx,        // CAS
  output logic [COL_W-1:0]  bank_arb_col,        // CAS
  output logic              bank_arb_op,         // CAS
  output logic [SPTR_W-1:0] bank_arb_sptr,       // CAS

  // idle (precharged) - the rank refresh engine waits for every bank to be idle before refreshing
  output logic              bank_maint_idle
);

  // FSM state
  typedef enum logic [2:0] { IDLE, ACTING, OPEN, PREING, MAINTING } bank_state_e;
  bank_state_e state;

  assign bank_maint_idle = (state == IDLE);

  logic [ROW_W-1:0] open_row;      // row latched at ACT
  logic             open_row_valid; // open_row is open and CAS-able: set once tRCD is met (ACTING->OPEN), cleared on PRE
  logic             cur_toggle;    // toggle of the group whose row is open // RENAME to row miss toggle like row_miss_toggle
  logic [ROW_W-1:0] last_miss_row; // CMP2 target (admit-side grouping)
  logic             toggle;        // current admit-side group toggle // WHAT is the use of toggle and cur_toggle

  // cas_fifo: hits to the open row. entry = {idx, col, op, sptr}
  localparam int CAS_W = IDX_W + COL_W + 1 + SPTR_W;
  logic             cas_empty, cas_full;
  logic [CAS_W-1:0] cas_head;
  logic             cas_wr, cas_rd;
  logic [IDX_W-1:0]  cas_idx;
  logic [COL_W-1:0]  cas_col;  logic cas_op;  logic [SPTR_W-1:0] cas_sptr;
  assign {cas_idx, cas_col, cas_op, cas_sptr} = cas_head;

  // row_miss_fifo: misses, grouped by toggle. entry = {idx, row, col, op, sptr, tgl}
  localparam int MISS_W = IDX_W + ROW_W + COL_W + 1 + SPTR_W + 1;
  logic              rm_empty, rm_full;
  logic [MISS_W-1:0] rm_head;
  logic              rm_wr, rm_rd;
  logic [IDX_W-1:0]  rm_idx;
  logic [ROW_W-1:0]  rm_row;  logic [COL_W-1:0] rm_col;  logic rm_op;
  logic [SPTR_W-1:0] rm_sptr; logic rm_tgl;
  assign {rm_idx, rm_row, rm_col, rm_op, rm_sptr, rm_tgl} = rm_head;

  // admit staging: one registered packet, classified BEFORE it enters a fifo. hit/miss is computed
  // off the REGISTERED row (stg_row), never the live tcam port, so the readiness the scheduler sees
  // does not depend on tcam_bank_row and cannot form a loop with the issue pick. The classify
  // re-evaluates each cycle, so a packet that misses while the page is closed becomes a hit if its
  // row opens before the target fifo frees up.
  logic              stg_valid;
  logic [IDX_W-1:0]  stg_idx;
  logic [ROW_W-1:0]  stg_row;
  logic [COL_W-1:0]  stg_col;
  logic              stg_op;
  logic [SPTR_W-1:0] stg_sptr;

  // two comparators on the staged (registered) row, in parallel:
  //  CMP1 row_hit   = staged row == the open row, gated by open_row_valid (set only after ACTING,
  //       once the row is really open; open_row is stale in IDLE/ACTING/PREING).
  //  CMP2 same_last = staged row == last_miss_row. Admit-side grouping: a miss to the same row as
  //       the last miss keeps the toggle, a miss to a new row flips it.
  // row-hit run counter (reset on PRE); gates cas intake at the cap below.
  localparam int CW = (MAX_WEIGHT > 1) ? $clog2(MAX_WEIGHT+1) : 1;
  logic [CW-1:0] cas_weight;
  wire weight_cap = (cas_weight == CW'(MAX_WEIGHT));

  logic row_hit, row_miss, same_last, new_row, push_tgl, stg_consume, to_miss;
  assign row_hit   = stg_valid & open_row_valid & (stg_row == open_row);
  assign row_miss  = stg_valid & ~row_hit;
  assign same_last = (stg_row == last_miss_row);

  // fairness cap: once the open row has taken MAX_WEIGHT hits, stop admitting new hits into cas_fifo
  // and overflow them down the miss path (cap_hit). Lossless - the overflow always forms a row-group
  // AFTER the open one: if it would keep the open group's toggle (same_last and toggle == cur_toggle)
  // it flips, otherwise it would rejoin the open group, drain as cas_src_miss past the cap and hold
  // the page (and a pending refresh) forever. It re-opens the same row later.
  wire cap_hit = row_hit & weight_cap;
  assign to_miss  = row_miss | cap_hit;              // what actually enters row_miss_fifo
  assign new_row  = to_miss & (~same_last | (cap_hit & (toggle == cur_toggle)));
  assign push_tgl = new_row ? ~toggle : toggle;

  // route the staged packet: hit (under the cap) -> cas_fifo, miss or overflow hit -> row_miss_fifo.
  assign cas_wr = row_hit & ~weight_cap & ~cas_full;
  assign rm_wr  = to_miss & ~rm_full;
  assign stg_consume = cas_wr | rm_wr;

  // scheduler-facing readiness: room to stage the next packet (empty, or the staged one is consumed
  // this cycle). Row-independent -> no loop with the issue pick that drives tcam_bank_row.
  assign bank_tcam_ready = ~stg_valid | stg_consume;

  // CAS source: the just-opened group (row_miss head whose toggle matches), then the queued hits
  logic miss_grp_valid, cas_src_miss, cas_src_hit;
  assign miss_grp_valid = (state == OPEN) & ~rm_empty & (rm_tgl == cur_toggle);
  assign cas_src_miss   = miss_grp_valid;
  assign cas_src_hit    = (state == OPEN) & ~cas_empty & ~miss_grp_valid;

  // command readiness to the arb
  logic need_switch;
  // current group drained AND all open-row hits completed (cas_empty, and no hit entering cas_fifo
  // this cycle), and another row-group or a refresh is waiting -> close the page. The page never
  // closes with a hit still queued.
  assign need_switch = (state == OPEN) & ~miss_grp_valid &
                       (~rm_empty | maint_bank_pending) & cas_empty & ~cas_wr;
  assign bank_arb_act_rdy = (state == IDLE) & ~rm_empty & sb_bank_can_act & ~maint_bank_pending;
  assign bank_arb_cas_rdy = (state == OPEN) & sb_bank_can_cas & (cas_src_miss | cas_src_hit); //
  assign bank_arb_pre_rdy = need_switch & sb_bank_can_pre;

  // pop a fifo on the matching CAS grant
  assign cas_rd = arb_bank_grant_cas & cas_src_hit;
  assign rm_rd  = arb_bank_grant_cas & cas_src_miss;

  // issued-command payload
  assign bank_arb_row  = rm_row;                                   // ACT opens group's row
  assign bank_arb_idx  = cas_src_miss ? rm_idx  : cas_idx;
  assign bank_arb_col  = cas_src_miss ? rm_col  : cas_col;
  assign bank_arb_op   = cas_src_miss ? rm_op   : cas_op;
  assign bank_arb_sptr = cas_src_miss ? rm_sptr : cas_sptr;

  // the two queues
  rmc_fifo #(.WIDTH(CAS_W), .DEPTH(CAS_DEPTH), .FWFT(1'b1)) u_cas_fifo (
    // inputs
    .clk(clk), .rst_n(rst_n),
    .wr_en(cas_wr), .wr_data({stg_idx, stg_col, stg_op, stg_sptr}),
    .rd_en(cas_rd),

    // outputs
    .rd_data(cas_head), .rd_valid(),
    .full(cas_full), .empty(cas_empty),
    .almost_full(), .almost_empty(), .count(), .overflow(), .underflow()
  );

  rmc_fifo #(.WIDTH(MISS_W), .DEPTH(RM_DEPTH), .FWFT(1'b1)) u_row_miss_fifo (
    // inputs
    .clk(clk), .rst_n(rst_n),
    .wr_en(rm_wr), .wr_data({stg_idx, stg_row, stg_col, stg_op, stg_sptr, push_tgl}),
    .rd_en(rm_rd),

    // outputs
    .rd_data(rm_head), .rd_valid(),
    .full(rm_full), .empty(rm_empty),
    .almost_full(), .almost_empty(), .count(), .overflow(), .underflow()
  );

  // admit staging register: load from the TCAM when there is room (empty or consumed this cycle).
  // The push to a fifo uses the OLD staged entry (combinational, this cycle) before the reg reloads.
  wire stg_load = tcam_bank_valid & bank_tcam_ready;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) stg_valid <= 1'b0;
    else if (stg_load) begin
      stg_valid <= 1'b1;
      stg_idx <= tcam_bank_idx; stg_row <= tcam_bank_row; stg_col <= tcam_bank_col;
      stg_op  <= tcam_bank_op;  stg_sptr <= tcam_bank_sptr;
    end else if (stg_consume) begin
      stg_valid <= 1'b0;
    end
  end

  // admit-side grouping state (tracks the row/toggle of the last pushed miss)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      toggle        <= 1'b0;
      last_miss_row <= '0;
    end else if (rm_wr) begin
      toggle        <= push_tgl;
      last_miss_row <= stg_row;
    end
  end

  // row-hit run counter: ++ per granted row-hit CAS (saturating at the cap), reset when page closes.
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)                  cas_weight <= '0;
    else if (arb_bank_grant_pre) cas_weight <= '0;
    else if (arb_bank_grant_cas & cas_src_hit & ~weight_cap) cas_weight <= cas_weight + CW'(1);
  end

  // FSM transitions
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state          <= IDLE;
      open_row       <= '0;
      open_row_valid <= 1'b0;
      cur_toggle     <= 1'b0;
    end else begin
      unique case (state)
        IDLE: begin
          if (maint_bank_pending & arb_bank_grant_maint) state <= MAINTING;
          else if (arb_bank_grant_act & ~maint_bank_pending) begin
            // never start a new row with a refresh pending - drain to MAINTING instead. act_rdy
            // already drops combinationally when maint rises; this makes that explicit in the FSM.
            state      <= ACTING;
            open_row   <= rm_row;       // open the head group's row
            cur_toggle <= rm_tgl;       // lock the group being served
          end
        end
        ACTING:  if (sb_bank_can_cas) begin               // tRCD elapsed
                   state          <= OPEN;
                   open_row_valid <= 1'b1;
                 end
        OPEN:    if (arb_bank_grant_pre) begin            // row miss / switch
                   state          <= PREING;
                   open_row_valid <= 1'b0;
                 end
        PREING:  if (sb_bank_can_act)  state <= IDLE;    // tRP elapsed
        MAINTING: if (maint_bank_done) state <= IDLE;  // tRFC / RFM recovery elapsed
        default:               state <= IDLE;
      endcase
    end
  end

endmodule : rmc_bank
