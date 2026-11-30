// rmc_csr.sv
// Runtime configuration / status registers for RMC, accessed over APB.
// Build-time structure lives in rmc_cfg_pkg.sv, not here.
//
// SCOPE: the Mode Register Programming registers (RMC_MR_Programming_and_Power_Management
// v1.9.11, section D) plus INIT_KICK. The rest of that inventory (scheduler, refresh, power,
// PHY, timing_reg_file, DFI fabric) is not implemented here; those addresses are unmapped.
//
// APB: APB3, 32-bit data, 13-bit byte address, zero wait states (pready tied high). No PSTRB /
// PPROT. Writes take effect on the edge ending the access phase. Unused write bits are ignored
// and unused read bits are 0; every field is right-justified in its own word.
//
// REGISTER MAP
//   THE ADDRESSES ARE A PROJECT-LEVEL ALLOCATION. No specification mandates them:
//   RMC_APB_Interface.md fixes windows and grouping only, not per-register offsets.
//
//   addr    register             width   access  reset  behaviour
//   0x0000  INIT_KICK            1       WO      0      write 1: one-cycle init_kick pulse; reads 0
//   0x0004  TRAIN_EN             -       RSVD    -      reserved, not implemented
//   0x0008  SOFT_RESET           -       RSVD    -      reserved, not implemented
//   0x000C  INIT_STATUS          [11:0]  RO      0      rmc_init status, live (see below)
//   0x0204  MRR_POLL_INTERVAL    [19:0]  RW      param  MR poll period in mclk (gc) cycles, 0 = off
//   0x1000  MR_WR_REQ            1       WO      0      write 1: request an MR write; reads 0
//   0x1004  MR_WR_ADDR           [7:0]   RW      0
//   0x1008  MR_WR_DATA           [7:0]   RW      0
//   0x100C  MR_WR_RANK           RANK_W  RW      0      ignored by the driver with one rank
//   0x1010  MR_WR_REQUIRE_IDLE   1       RW      1
//   0x1014  MR_WR_VERIFY         1       RW      0      verification NOT implemented, see below
//   0x1018  MR_WR_BUSY           1       RO      0
//   0x101C  MR_WR_DONE           1       RO      0
//   0x1020  MR_WR_ERROR          1       RO      0
//   (Reset value 0 for ADDR / DATA / RANK is a project choice; the spec states none.)
//
// MRR_POLL_INTERVAL: the documented default is 32 x tREFI, which depends on the clock, so the
//   reset value is the parameter MRR_POLL_RST (0 = off unless the integrator sets it). The poller
//   uses it live, so it is reset by mreset only ("persistent"): an APB reset neither changes it
//   nor disturbs the MC through an asynchronous clear. Writes in the APB-reset window of
//   RESET AND CLOCK are NOT blocked for this register.
//
// INIT_STATUS, straight from rmc_init (same clock as pclk, see RESET AND CLOCK):
//   [0] busy   [1] done   [2] error (init failed, scheduler stays blocked until mreset)
//   [3] PHY init_complete timeout   [4] PHY init_complete lost   [5] bad configuration
//   [11:8] FSM state (rmc_init encoding)
//   All zero between a write to INIT_KICK and the kick reaching rmc_init, so software polls for
//   done or error rather than for busy to fall.
//
// PSLVERR (high only in the access phase; an erroring write changes nothing, a read returns 0)
//   - RESERVED: a recognised, documented register whose fields are still open (the RSVD rows).
//   - UNMAPPED: any other address, including documented registers outside this block's scope.
//   - UNALIGNED: paddr[1:0] != 0.
//   - a write to a read-only register.
//   - a write of 1 to MR_WR_REQ while MR_WR_VERIFY is 1. Nothing is issued.
//   RESERVED and UNMAPPED answer alike on the bus but are decoded separately below.
//
// MR WRITE REQUEST
//   A write of 1 to MR_WR_REQ is TAKEN if no request is outstanding (MR_WR_BUSY==0) and VERIFY
//   is 0. Taking it copies {ADDR, DATA, RANK, REQUIRE_IDLE} into the request registers that
//   drive the driver, raises mr_wr_req, and holds both unchanged until mr_wr_req && mr_wr_ready.
//   Software may rewrite the staging registers meanwhile without affecting that request.
//   While busy a further write of 1 is ignored with an OKAY response (v1.9.11 A.12-3). There is
//   no queue. A write of 0 does nothing.
//   Before init_done the driver is not ready, so a taken request simply waits (BUSY stays 1).
//   There is no cancel.
//
// STATUS - refers to the most recent request taken since the last reset
//   MR_WR_BUSY  = request pending here, or the driver is active.
//   MR_WR_DONE  = the driver finished that request. Reads 0 from the moment a new request is
//                 taken ("auto-clears on next MR_WR_REQ"). Ignored or rejected writes leave it.
//   MR_WR_ERROR = driver verify-mismatch flag, masked the same way. With verification not
//                 implemented the driver ties it to 0, so it never reads 1 today.
//
// VERIFY: the bit is stored and readable so the documented register exists, but nothing can
// verify an MR write yet; requesting one with VERIFY==1 is refused as above.
//
// RESET AND CLOCK
//   pclk and mclk are ASSUMED to be the same clock (one clock tree). There is no CDC logic here.
//
//   presetn may assert at any time, independently of mreset. It is never used directly except as
//   the asynchronous clear of the two-part synchroniser below:
//     apb_rst_n   : presetn with asynchronous assert and release synchronised to pclk
//                   (SYNC_STAGES flops). Resets the APB-side registers (the staging registers).
//     apb_alive   : apb_rst_n sampled through SYNC_STAGES further flops, so it changes only just
//                   after a pclk edge, in both directions. It is a SYNCHRONOUS clear for the
//                   request side. A presetn pulse of any width the first flops can capture is seen.
//
//   Two reset domains:
//     APB side     (async reset apb_rst_n): ADDR, DATA, RANK, REQUIRE_IDLE, VERIFY.
//     Request side (async reset mreset)   : everything the MRW driver or INIT sees - pending,
//                   mr_wr_req, the request payload, init_kick - and the status flag. The MC
//                   side therefore never has a flop of its input path reset asynchronously by
//                   presetn.
//
//   Launch delay: mr_wr_req rises (and init_kick pulses) SYNC_STAGES+2 cycles after the write.
//   An APB reset landing on or just before the write edge can leave the staging registers, bus
//   signals and therefore the captured payload inconsistent; the delay lets apb_alive fall and
//   cancel the request before anything outside this block sees it.
//
//   Effect of presetn: staging registers clear at once; the request side is cleared
//   SYNC_STAGES+1 edges later.
//     - presetn asserted before, on, or less than two cycles after the write edge: the request
//       never appears on mr_wr_req.
//     - asserted later than that: the request may already be launching. It can appear, or stay,
//       on mr_wr_req for a few edges (never more than SYNC_STAGES+1 after presetn falls) and
//       the driver may accept it. It is then intact, because it was captured before the reset.
//   After that mr_wr_req stays low for the rest of the APB reset. The request payload registers
//   are not cleared by presetn. A request the driver has already accepted completes normally.
//   After presetn release: staging writes are lost for the first SYNC_STAGES edges, and a write
//   of 1 to MR_WR_REQ or INIT_KICK is answered OKAY and discarded for the first 2*SYNC_STAGES.
//
//   mreset : the MC reset (see rmc_master_reset), async assert, synchronous release. It drops
//            the pending request, payload, status and any kick at once, so a stale request can
//            never replay after the MC is reset. Staging registers keep their values.
//            After such a drop, BUSY==0 with DONE==0 means the request was not completed (the
//            driver may or may not already have issued the command). A write of 1 to MR_WR_REQ
//            while mreset is low is answered OKAY and discarded.

import rmc_cfg_pkg::*;

module rmc_csr #(
  parameter int APB_AW    = 13,
  parameter int APB_DW    = 32,
  parameter int MR_ADDR_W = 8,        // must match rmc_mc_mrw_driver
  parameter int MR_DATA_W = 8,        // must match rmc_mc_mrw_driver
  parameter int SYNC_STAGES = 2,      // flops per presetn synchroniser stage, >= 2
  parameter int POLL_W    = 20,       // MRR_POLL_INTERVAL width (gc width)
  parameter int MRR_POLL_RST = 0      // its reset value, 0 = polling off
)(
  input  logic                 pclk,
  input  logic                 presetn,
  input  logic                 mreset,          // MC reset, async, active-low

  // APB target
  input  logic                 psel,
  input  logic                 penable,
  input  logic                 pwrite,
  input  logic [APB_AW-1:0]    paddr,
  input  logic [APB_DW-1:0]    pwdata,
  output logic [APB_DW-1:0]    prdata,
  output logic                 pready,
  output logic                 pslverr,

  // to / from the INIT FSM (rmc_init)
  output logic                 init_kick,
  input  logic                 init_busy,
  input  logic                 init_done,
  input  logic                 init_error,
  input  logic                 init_err_phy_timeout,
  input  logic                 init_err_phy_lost,
  input  logic                 init_err_cfg,
  input  logic [3:0]           init_state,

  // to the MR pollers
  output logic [POLL_W-1:0]    mrr_poll_interval,

  // MR write request / status (rmc_mc_mrw_driver)
  output logic                 mr_wr_req,
  input  logic                 mr_wr_ready,
  output logic [MR_ADDR_W-1:0] mr_wr_addr,
  output logic [MR_DATA_W-1:0] mr_wr_data,
  output logic [RANK_W-1:0]    mr_wr_rank,
  output logic                 mr_wr_require_idle,
  input  logic                 mr_wr_busy,
  input  logic                 mr_wr_done,
  input  logic                 mr_wr_error
);

  if (APB_AW < 13) begin : g_aw_check
    $error("rmc_csr: APB_AW must be at least 13");
  end
  if (APB_DW != 32) begin : g_dw_check
    $error("rmc_csr: APB_DW must be 32");
  end
  if (SYNC_STAGES < 2) begin : g_sync_check
    $error("rmc_csr: SYNC_STAGES must be >= 2");
  end
  if (MR_ADDR_W > 32 || MR_DATA_W > 32) begin : g_mr_check
    $error("rmc_csr: MR_ADDR_W and MR_DATA_W must fit in one register");
  end

  // project-level allocation, see header
  localparam logic [APB_AW-1:0] A_INIT_KICK          = APB_AW'('h0000);
  localparam logic [APB_AW-1:0] A_TRAIN_EN           = APB_AW'('h0004);   // reserved
  localparam logic [APB_AW-1:0] A_SOFT_RESET         = APB_AW'('h0008);   // reserved
  localparam logic [APB_AW-1:0] A_INIT_STATUS        = APB_AW'('h000C);
  localparam logic [APB_AW-1:0] A_MRR_POLL_INTERVAL  = APB_AW'('h0204);   // reserved
  localparam logic [APB_AW-1:0] A_MR_WR_REQ          = APB_AW'('h1000);
  localparam logic [APB_AW-1:0] A_MR_WR_ADDR         = APB_AW'('h1004);
  localparam logic [APB_AW-1:0] A_MR_WR_DATA         = APB_AW'('h1008);
  localparam logic [APB_AW-1:0] A_MR_WR_RANK         = APB_AW'('h100C);
  localparam logic [APB_AW-1:0] A_MR_WR_REQUIRE_IDLE = APB_AW'('h1010);
  localparam logic [APB_AW-1:0] A_MR_WR_VERIFY       = APB_AW'('h1014);
  localparam logic [APB_AW-1:0] A_MR_WR_BUSY         = APB_AW'('h1018);
  localparam logic [APB_AW-1:0] A_MR_WR_DONE         = APB_AW'('h101C);
  localparam logic [APB_AW-1:0] A_MR_WR_ERROR        = APB_AW'('h1020);

  // ---------------------------------------------------------------- APB reset synchronisation
  logic [SYNC_STAGES-1:0] rst_chain;     // async clear by presetn, synchronous release
  logic [SYNC_STAGES-1:0] alive_chain;   // plain synchroniser of apb_rst_n

  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) rst_chain <= '0;
    else          rst_chain <= {rst_chain[SYNC_STAGES-2:0], 1'b1};
  end
  wire apb_rst_n = rst_chain[SYNC_STAGES-1];

  // preset to "alive" by mreset: nothing can be pending then, and no window of ignored requests
  // is added after an MC reset
  always_ff @(posedge pclk or negedge mreset) begin
    if (!mreset) alive_chain <= '1;
    else         alive_chain <= {alive_chain[SYNC_STAGES-2:0], apb_rst_n};
  end
  wire apb_alive = alive_chain[SYNC_STAGES-1];

  // ---------------------------------------------------------------- APB phases
  assign pready = 1'b1;                                   // zero wait states
  wire access   = psel & penable;
  wire wr_phase = access & pwrite;

  // ---------------------------------------------------------------- registers
  // staging (software view)
  logic [MR_ADDR_W-1:0] stg_addr;
  logic [MR_DATA_W-1:0] stg_data;
  logic [RANK_W-1:0]    stg_rank;
  logic                 stg_require_idle;
  logic                 stg_verify;

  localparam int LAUNCH = SYNC_STAGES + 2;   // cycles from the write to mr_wr_req / init_kick

  logic                 pending;       // request taken, not yet accepted by the driver
  logic [LAUNCH-1:0]    launch;        // fills while pending; mr_wr_req when full
  logic [LAUNCH-1:0]    kick_pipe;     // INIT_KICK pulses delayed the same way
  logic                 txn;           // a request has been taken since reset: status is its own

  // ---------------------------------------------------------------- status
  wire sw_busy  = pending | mr_wr_busy;
  wire sw_done  = txn & ~pending & mr_wr_done;
  wire sw_error = txn & ~pending & mr_wr_error;

  wire [11:0] init_status = {init_state, 2'b00, init_err_cfg, init_err_phy_lost,
                             init_err_phy_timeout, init_error, init_done, init_busy};

  // ---------------------------------------------------------------- decode + read mux
  logic              is_mapped;        // implemented register
  logic              is_reserved;      // recognised but not implemented
  logic              is_read_only;
  logic [APB_DW-1:0] rd_value;

  wire unaligned = (paddr[1:0] != 2'b00);

  always_comb begin
    is_mapped    = 1'b1;
    is_reserved  = 1'b0;
    is_read_only = 1'b0;
    rd_value     = '0;
    case (paddr)
      A_INIT_KICK:          rd_value = '0;                          // pulse: reads 0
      A_INIT_STATUS: begin  rd_value = APB_DW'(init_status); is_read_only = 1'b1; end
      A_MR_WR_REQ:          rd_value = '0;                          // pulse: reads 0
      A_MRR_POLL_INTERVAL:  rd_value = APB_DW'(mrr_poll_interval);
      A_MR_WR_ADDR:         rd_value = APB_DW'(stg_addr);
      A_MR_WR_DATA:         rd_value = APB_DW'(stg_data);
      A_MR_WR_RANK:         rd_value = APB_DW'(stg_rank);
      A_MR_WR_REQUIRE_IDLE: rd_value = APB_DW'(stg_require_idle);
      A_MR_WR_VERIFY:       rd_value = APB_DW'(stg_verify);
      A_MR_WR_BUSY:  begin  rd_value = APB_DW'(sw_busy);  is_read_only = 1'b1; end
      A_MR_WR_DONE:  begin  rd_value = APB_DW'(sw_done);  is_read_only = 1'b1; end
      A_MR_WR_ERROR: begin  rd_value = APB_DW'(sw_error); is_read_only = 1'b1; end
      A_TRAIN_EN,
      A_SOFT_RESET: begin is_mapped = 1'b0; is_reserved = 1'b1; end
      default:             is_mapped = 1'b0;                        // unmapped
    endcase
  end

  // a request write (value 1) is refused outright while verify is selected
  wire req_write  = wr_phase & (paddr == A_MR_WR_REQ) & pwdata[0];
  wire verify_rej = req_write & stg_verify;

  wire unmapped = ~is_mapped & ~is_reserved;
  wire acc_err  = unaligned | is_reserved | unmapped | (pwrite & is_read_only);

  assign pslverr = access & (acc_err | verify_rej);
  assign prdata  = (psel & ~pwrite & ~acc_err) ? rd_value : '0;

  wire wr_ok = wr_phase & ~pslverr;                        // a write that takes effect

  // ---------------------------------------------------------------- staging registers
  always_ff @(posedge pclk or negedge apb_rst_n) begin
    if (!apb_rst_n) begin
      stg_addr         <= '0;
      stg_data         <= '0;
      stg_rank         <= '0;
      stg_require_idle <= 1'b1;
      stg_verify       <= 1'b0;
    end else if (wr_ok) begin
      case (paddr)
        A_MR_WR_ADDR:         stg_addr         <= pwdata[MR_ADDR_W-1:0];
        A_MR_WR_DATA:         stg_data         <= pwdata[MR_DATA_W-1:0];
        A_MR_WR_RANK:         stg_rank         <= pwdata[RANK_W-1:0];
        A_MR_WR_REQUIRE_IDLE: stg_require_idle <= pwdata[0];
        A_MR_WR_VERIFY:       stg_verify       <= pwdata[0];
        default:              ;
      endcase
    end
  end

  // live configuration: reset with the MC, not by the APB reset (see header)
  always_ff @(posedge pclk or negedge mreset) begin
    if (!mreset)                                    mrr_poll_interval <= POLL_W'(MRR_POLL_RST);
    else if (wr_ok && paddr == A_MRR_POLL_INTERVAL) mrr_poll_interval <= pwdata[POLL_W-1:0];
  end

  // ---------------------------------------------------------------- request + pulses
  // Request side: asynchronous reset by mreset only; APB reset arrives as apb_alive (see header).
  wire take    = wr_ok & (paddr == A_MR_WR_REQ) & pwdata[0] & ~sw_busy;
  wire kick_wr = wr_ok & (paddr == A_INIT_KICK) & pwdata[0];
  wire accept  = mr_wr_req & mr_wr_ready;

  assign mr_wr_req = pending & launch[LAUNCH-1];
  assign init_kick = kick_pipe[LAUNCH-1];

  always_ff @(posedge pclk or negedge mreset) begin
    if (!mreset) begin
      pending            <= 1'b0;
      launch             <= '0;
      kick_pipe          <= '0;
      txn                <= 1'b0;
      mr_wr_addr         <= '0;
      mr_wr_data         <= '0;
      mr_wr_rank         <= '0;
      mr_wr_require_idle <= 1'b0;
    end else if (!apb_alive) begin            // synchronous: APB reset seen. Payload is left alone
      pending   <= 1'b0;
      launch    <= '0;
      kick_pipe <= '0;
      txn       <= 1'b0;
    end else begin
      kick_pipe <= {kick_pipe[LAUNCH-2:0], kick_wr};

      if (take) begin                         // only when idle, so never overwrites a live request
        pending            <= 1'b1;
        launch             <= '0;
        txn                <= 1'b1;
        mr_wr_addr         <= stg_addr;
        mr_wr_data         <= stg_data;
        mr_wr_rank         <= stg_rank;
        mr_wr_require_idle <= stg_require_idle;
      end else begin
        launch <= {launch[LAUNCH-2:0], pending};
        if (accept) pending <= 1'b0;
      end
    end
  end

endmodule : rmc_csr
