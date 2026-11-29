// rmc_mc_mr_poll.sv
// Periodic mode-register read (MR_Poll) for one channel. It only REQUESTS: the MRR itself goes
// through the MR transaction driver (rank drain, DQ drain, issue, capture) like any other.
//
//   every `interval` cycles: for each enabled rank in turn
//       request one MRR of cfg_mr_addr, wait for its burst, store every device's byte
//
// ONE MRR PER RANK, ALL DEVICES. Each DRAM returns its own register on its own DQs, and all of
// them are in the same burst, so each configured lane has its own extractor. Reading lane by lane
// with one MRR each would be wrong for MR4: any MR4 read clears TUF in every device of the rank.
//
// CONFIGURATION
//   interval      : period between round starts, mclk cycles (MRR_POLL_INTERVAL). 0 = off
//   cfg_mr_addr   : register to poll (the documented use is MR4)
//   cfg_rank_en   : ranks to poll
//   cfg_dev_en    : which of the N_DEV result slots are used
//   cfg_lane[d]   : DQ sampled for slot d, one per DRAM device (x8 on 32 DQ: 0, 8, 16, 24)
//   cfg_ui_hi_first : as for rmc_mrr_extract
// Polling is off while interval, cfg_rank_en or cfg_dev_en is 0, and before init_done. The first
// round starts one interval after it is turned on. A round that overruns the interval is followed
// at once by the next; missed periods do not accumulate.
//
// BEHAVIOUR
//   req/ready   : req may be withdrawn before it is accepted (the arbiter in rmc_mc_top gives
//                 software priority). After acceptance the poller waits for `done`.
//   disable     : an accepted read still completes and is stored; nothing further is requested.
//   gate_pwr    : a power-gated rank is skipped for that round.
//   fatal       : poll_halted until reset. Nothing more is requested; stored values remain and
//                 are STALE from then on.
//
// RESULTS, per {rank, slot}: poll_data, poll_valid (a good value has been stored), poll_err (the
// last burst was badly formed on that lane; valid drops, data keeps the previous value).
// poll_mr_addr[rank] is the register the rank's values came from. poll_update pulses with
// poll_update_rank when a rank's results change.
//
// NOT HERE: any reaction to the values (derating, tREFI). The documents' "TUF=1 means halve
// tREFI" conflicts with JESD79-5, where TUF (OP[7]) flags a change and OP[2:0] gives the rate.

module rmc_mc_mr_poll #(
  parameter int N_RANKS    = 2,
  parameter int N_DEV      = 8,                // result slots (x4 devices on 32 DQ)
  parameter int DQ_W       = 32,
  parameter int INTERVAL_W = 20,

  localparam int RK_W   = (N_RANKS > 1) ? $clog2(N_RANKS) : 1,
  localparam int LANE_W = $clog2(DQ_W)
)(
  input  logic                                  mclk,
  input  logic                                  mreset,     // async, active-low
  input  logic                                  init_done,

  input  logic [INTERVAL_W-1:0]                 interval,
  input  logic [7:0]                            cfg_mr_addr,
  input  logic [N_RANKS-1:0]                    cfg_rank_en,
  input  logic [N_DEV-1:0]                      cfg_dev_en,
  input  logic [N_DEV-1:0][LANE_W-1:0]          cfg_lane,
  input  logic                                  cfg_ui_hi_first,
  input  logic [N_RANKS-1:0]                    gate_pwr,

  // to the MR transaction driver
  output logic                                  req,
  input  logic                                  ready,
  output logic [7:0]                            req_addr,
  output logic [RK_W-1:0]                       req_rank,
  input  logic                                  done,       // the burst of OUR read is captured
  input  logic [7:0][2*DQ_W-1:0]                burst,
  input  logic                                  fatal,

  output logic                                  poll_busy,  // a round is in progress
  output logic                                  poll_halted,
  output logic [N_RANKS-1:0][N_DEV-1:0][7:0]    poll_data,
  output logic [N_RANKS-1:0][N_DEV-1:0]         poll_valid,
  output logic [N_RANKS-1:0][N_DEV-1:0]         poll_err,
  output logic [N_RANKS-1:0][7:0]               poll_mr_addr,
  output logic                                  poll_update,
  output logic [RK_W-1:0]                       poll_update_rank
);

  typedef enum logic [2:0] { P_WAIT, P_SELECT, P_REQ, P_RESP, P_HALT } state_e;
  state_e state;

  wire enabled = init_done && (interval != '0) && (cfg_rank_en != '0) && (cfg_dev_en != '0);

  logic [INTERVAL_W-1:0] cnt;                  // cycles since the last period boundary
  logic                  due;                  // a round is owed (one at most)
  logic [RK_W-1:0]       rank;
  logic [7:0]            addr_q;               // register of the accepted read

  wire period_end = enabled && (cnt >= interval - 1'b1);
  wire rank_ok    = cfg_rank_en[rank] && !gate_pwr[rank];
  wire last_rank  = (32'(rank) == N_RANKS - 1);

  assign req         = (state == P_REQ) && enabled && rank_ok && !fatal;
  assign req_addr    = cfg_mr_addr;
  assign req_rank    = rank;
  assign poll_busy   = (state == P_SELECT) || (state == P_REQ) || (state == P_RESP);
  assign poll_halted = (state == P_HALT);

  // one extractor per device slot
  logic [N_DEV-1:0][7:0] ex_data;
  logic [N_DEV-1:0]      ex_err;
  for (genvar d = 0; d < N_DEV; d++) begin : g_dev
    rmc_mrr_extract #( .DQ_W(DQ_W) ) u_extract (
      .words(burst), .cfg_lane(cfg_lane[d]), .cfg_ui_hi_first(cfg_ui_hi_first),
      .data(ex_data[d]), .fmt_err(ex_err[d])
    );
  end

  wire store = (state == P_RESP) && done && !fatal;

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      state  <= P_WAIT;
      cnt    <= '0;
      due    <= 1'b0;
      rank   <= '0;
      addr_q <= '0;
    end else begin
      if (!enabled)        cnt <= '0;
      else if (period_end) cnt <= '0;
      else                 cnt <= cnt + 1'b1;

      if (!enabled)        due <= 1'b0;
      else if (period_end) due <= 1'b1;
      else if (state == P_WAIT && due) due <= 1'b0;      // this round consumes it

      case (state)
        P_WAIT:   if (enabled && due) begin rank <= '0; state <= P_SELECT; end
        P_SELECT: begin
          if (!enabled)       state <= P_WAIT;
          else if (rank_ok)   state <= P_REQ;
          else if (last_rank) state <= P_WAIT;
          else                rank  <= rank + 1'b1;
        end
        P_REQ: begin
          if (req && ready) begin addr_q <= cfg_mr_addr; state <= P_RESP; end
          else if (!enabled || !rank_ok) state <= P_SELECT;
        end
        P_RESP: if (done) begin
          if (!enabled || last_rank) state <= P_WAIT;
          else begin rank <= rank + 1'b1; state <= P_SELECT; end
        end
        P_HALT:  ;
        default: state <= P_WAIT;
      endcase
      if (fatal) state <= P_HALT;
    end
  end

  // one register set per {rank, slot}
  for (genvar r = 0; r < N_RANKS; r++) begin : g_res_rank
    wire here = store && (32'(rank) == r);

    always_ff @(posedge mclk or negedge mreset) begin
      if (!mreset)   poll_mr_addr[r] <= '0;
      else if (here) poll_mr_addr[r] <= addr_q;
    end

    for (genvar d = 0; d < N_DEV; d++) begin : g_res_dev
      always_ff @(posedge mclk or negedge mreset) begin
        if (!mreset) begin
          poll_data[r][d]  <= '0;
          poll_valid[r][d] <= 1'b0;
          poll_err[r][d]   <= 1'b0;
        end else if (here) begin
          if (cfg_dev_en[d] && !ex_err[d]) poll_data[r][d] <= ex_data[d];
          poll_valid[r][d] <= cfg_dev_en[d] & ~ex_err[d];
          poll_err[r][d]   <= cfg_dev_en[d] &  ex_err[d];
        end
      end
    end
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      poll_update      <= 1'b0;
      poll_update_rank <= '0;
    end else begin
      poll_update <= store;
      if (store) poll_update_rank <= rank;
    end
  end

endmodule : rmc_mc_mr_poll
