// rmc_cif_mc_bridge.sv
// Boundary between rmc_cif (aclk) and the MC cores (mclk). Per channel it owns:
//   - a request FIFO and a completion FIFO for each direction (the only clock crossings)
//   - the rank demux from the request FIFO head onto the MC per-rank intake
//   - the WD-SRAM (CIF writes data + strobes, MC reads) and the RD-SRAM (MC writes, CIF reads)
//
// MC packet = {rob_index, slot, daddr}; daddr = {rank, bg, bank, row, col}. It is carried
// unchanged. A full rank intake stalls the packets queued behind it for the other ranks.
//
// SLOT OWNERSHIP. CIF allocates and frees every slot; the bridge only stores.
//   WD slot: CIF writes it before sending the request. The MC reads it before it completes that
//            request. CIF does not rewrite it until the request has retired.
//   RD slot: the MC writes it no later than the cycle in which it sends the completion. CIF reads it
//            after the request has retired.
// So no SRAM location is written and read at the same time, and the data crossing needs no
// synchronizer: the FIFO carrying the request / completion orders it. For synthesis, constrain the
// SRAM array -> other-domain register paths as such (false path / max delay).
//
// MC OBLIGATIONS (not enforceable here, rob_index alone does not name a slot):
//   - exactly one completion per request, no earlier than the cycle after the request handshake
//   - read:  completion no earlier than the RD-SRAM write
//   - write: completion after the DFI write-data transfer
//
// SRAM TIMING
//   WD read (mclk):  mc_wdb_re and mc_wdb_raddr in cycle N, data and strobes valid from N+1 and
//                    held until the next mc_wdb_re.
//   RD write (mclk): one 64-byte line per mc_rdb_we.
//   RD read (aclk):  combinational in rdb_addr, as rmc_cif_r_resp requires. rdb_re is not needed.
//
// COMPLETIONS have no ready on either side. Each channel and direction has its own slot space and
// its own completion FIFO of N_SLOTS entries, and that FIFO cannot overflow, given:
//   A1  every completion answers one outstanding request, exactly once
//   A2  every outstanding request owns a different slot
//   A3  a slot is reused only after its request's completion has been consumed on aclk
// Entries really in the FIFO answer outstanding requests (A1), so there are at most N_SLOTS (A2).
// The write side however sees pops late, through a synchronizer. This does not matter: a slot's new
// request is sent after the old completion was popped (A3) and crosses to mclk through a
// synchronizer of the same depth, so by the time the MC receives it the write side has already seen
// that pop. Completions the write side still counts therefore all belong to different slots, so
// there are at most N_SLOTS - 1 of them when another one is written.
// If A1..A3 are broken and a completion arrives while the FIFO is full, it is LOST: its request can
// never retire. cmpl_overflow stays set until reset. This is a fault indication, not a recovery.
//
// RESET CONTRACT: aresetn and mreset must be asserted together (rmc_master_reset does this); their
// release may be at different times. Asserting only one is UNSUPPORTED and is not recovered from:
// one end of each FIFO restarts at zero while the other does not, so old requests are presented to
// the MC again and/or old completions are delivered to CIF again. Only asserting both clears it.

// Icarus 13 aborts in rmc_sram when COLLIDE and "WRITE_FIRST" differ in length. With RD_LAT = 0 any
// other value is read-first, so Icarus alone gets the value padded to that length.
`ifdef __ICARUS__
  `define RMC_BRIDGE_COLLIDE " READ_FIRST"
`else
  `define RMC_BRIDGE_COLLIDE "READ_FIRST"
`endif

module rmc_cif_mc_bridge
  import rmc_cfg_pkg::*;
#(
  parameter int ROB_IDX_W   = 5,
  parameter int SLOT_W      = 6,
  parameter int REQ_DEPTH   = 8,               // request FIFO entries: power of two, >= 4
  parameter int SYNC_STAGES = 2,

  // derived
  localparam int N_SLOTS = 1 << SLOT_W,
  localparam int PKT_W   = ROB_IDX_W + SLOT_W + DADDR_W,
  localparam int LINE_W  = PKT_BYTES * 8,
  localparam int STRB_W  = PKT_BYTES
)(
  input  logic aclk,
  input  logic aresetn,
  input  logic mclk,
  input  logic mreset,                         // async, active-low

  // ---- CIF side (aclk), names as on rmc_cif ----
  input  logic [N_CH-1:0]                  async_mc_rd_req_valid,
  output logic [N_CH-1:0]                  async_mc_rd_req_ready,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   async_mc_rd_req_rob_index,
  input  logic [N_CH-1:0][DADDR_W-1:0]     async_mc_rd_req_daddr,
  input  logic [N_CH-1:0][SLOT_W-1:0]      async_mc_rd_req_slot,

  input  logic [N_CH-1:0]                  async_mc_wr_req_valid,
  output logic [N_CH-1:0]                  async_mc_wr_req_ready,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   async_mc_wr_req_rob_index,
  input  logic [N_CH-1:0][DADDR_W-1:0]     async_mc_wr_req_daddr,
  input  logic [N_CH-1:0][SLOT_W-1:0]      async_mc_wr_req_slot,

  output logic [N_CH-1:0]                  async_mc_rd_cmpl_valid,
  output logic [N_CH-1:0][ROB_IDX_W-1:0]   async_mc_rd_cmpl_rob_index,
  output logic [N_CH-1:0]                  async_mc_rd_cmpl_err,
  output logic [N_CH-1:0]                  async_mc_wr_cmpl_valid,
  output logic [N_CH-1:0][ROB_IDX_W-1:0]   async_mc_wr_cmpl_rob_index,
  output logic [N_CH-1:0]                  async_mc_wr_cmpl_err,

  input  logic [N_CH-1:0]                  wdb_we,
  input  logic [N_CH-1:0][SLOT_W-1:0]      wdb_addr,
  input  logic [N_CH-1:0][LINE_W-1:0]      wdb_din,
  input  logic [N_CH-1:0][STRB_W-1:0]      wdb_dstrb,

  input  logic [N_CH-1:0]                  rdb_re,
  input  logic [N_CH-1:0][SLOT_W-1:0]      rdb_addr,
  output logic [N_CH-1:0][LINE_W-1:0]      rdb_dout,

  // ---- MC intake (mclk), names as on rmc_mc_subsys ----
  output logic [N_CH-1:0][N_RANKS-1:0]             rd_pkt_valid,
  output logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0]  rd_pkt,
  input  logic [N_CH-1:0][N_RANKS-1:0]             rd_tcam_ready,
  output logic [N_CH-1:0][N_RANKS-1:0]             wr_pkt_valid,
  output logic [N_CH-1:0][N_RANKS-1:0][PKT_W-1:0]  wr_pkt,
  input  logic [N_CH-1:0][N_RANKS-1:0]             wr_tcam_ready,

  // ---- MC data side (mclk) ----
  input  logic [N_CH-1:0]                  mc_wdb_re,
  input  logic [N_CH-1:0][SLOT_W-1:0]      mc_wdb_raddr,
  output logic [N_CH-1:0][LINE_W-1:0]      mc_wdb_rdata,
  output logic [N_CH-1:0][STRB_W-1:0]      mc_wdb_rstrb,

  input  logic [N_CH-1:0]                  mc_rdb_we,
  input  logic [N_CH-1:0][SLOT_W-1:0]      mc_rdb_waddr,
  input  logic [N_CH-1:0][LINE_W-1:0]      mc_rdb_wdata,

  input  logic [N_CH-1:0]                  mc_rd_cmpl_valid,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   mc_rd_cmpl_rob_index,
  input  logic [N_CH-1:0]                  mc_rd_cmpl_err,
  input  logic [N_CH-1:0]                  mc_wr_cmpl_valid,
  input  logic [N_CH-1:0][ROB_IDX_W-1:0]   mc_wr_cmpl_rob_index,
  input  logic [N_CH-1:0]                  mc_wr_cmpl_err,

  output logic [N_CH-1:0]                  cmpl_overflow     // sticky, mclk
);

  // Parameter guards. $error / $fatal are only warnings to Verilator (-Wno-fatal continues), so
  // the negative replication is what stops the build: an error in both tools that no option turns
  // into a warning, and ignored while the branch is not elaborated.
  // The rank is the top field of daddr, so every value of that field must name a rank.
  if (N_RANKS < 2 || (N_RANKS & (N_RANKS - 1)) != 0) begin : g_chk_ranks
    $error("rmc_cif_mc_bridge: N_RANKS must be a power of two and >= 2");
    localparam logic STOP_N_RANKS_must_be_a_power_of_two_and_at_least_2 = {-1{1'b1}};
  end
  if (REQ_DEPTH < 4 || (REQ_DEPTH & (REQ_DEPTH - 1)) != 0) begin : g_chk_depth
    $error("rmc_cif_mc_bridge: REQ_DEPTH must be a power of two and >= 4");
    localparam logic STOP_REQ_DEPTH_must_be_a_power_of_two_and_at_least_4 = {-1{1'b1}};
  end
  if (SYNC_STAGES < 2) begin : g_chk_sync
    $error("rmc_cif_mc_bridge: SYNC_STAGES must be >= 2");
    localparam logic STOP_SYNC_STAGES_must_be_at_least_2 = {-1{1'b1}};
  end

`ifndef SYNTHESIS
  int sim_chk_rd [N_CH];                       // assertion failures, per channel and direction
  int sim_chk_wr [N_CH];
`endif

  for (genvar c = 0; c < N_CH; c++) begin : g_ch
    logic ovf_rd, ovf_wr;
    assign cmpl_overflow[c] = ovf_rd | ovf_wr;

    rmc_cif_mc_bridge_dir #(
      .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .REQ_DEPTH(REQ_DEPTH), .SYNC_STAGES(SYNC_STAGES)
    ) u_rd (
      .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
      .req_valid(async_mc_rd_req_valid[c]), .req_ready(async_mc_rd_req_ready[c]),
      .req_rob_index(async_mc_rd_req_rob_index[c]), .req_daddr(async_mc_rd_req_daddr[c]),
      .req_slot(async_mc_rd_req_slot[c]),
      .cmpl_valid(async_mc_rd_cmpl_valid[c]), .cmpl_rob_index(async_mc_rd_cmpl_rob_index[c]),
      .cmpl_err(async_mc_rd_cmpl_err[c]),
      .pkt_valid(rd_pkt_valid[c]), .pkt(rd_pkt[c]), .tcam_ready(rd_tcam_ready[c]),
      .mc_cmpl_valid(mc_rd_cmpl_valid[c]), .mc_cmpl_rob_index(mc_rd_cmpl_rob_index[c]),
      .mc_cmpl_err(mc_rd_cmpl_err[c]), .overflow(ovf_rd),
      .cif_acc(rdb_re[c]), .cif_acc_addr(rdb_addr[c]),
      .mc_acc(mc_rdb_we[c]), .mc_acc_addr(mc_rdb_waddr[c])
    );

    rmc_cif_mc_bridge_dir #(
      .ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .REQ_DEPTH(REQ_DEPTH), .SYNC_STAGES(SYNC_STAGES)
    ) u_wr (
      .aclk(aclk), .aresetn(aresetn), .mclk(mclk), .mreset(mreset),
      .req_valid(async_mc_wr_req_valid[c]), .req_ready(async_mc_wr_req_ready[c]),
      .req_rob_index(async_mc_wr_req_rob_index[c]), .req_daddr(async_mc_wr_req_daddr[c]),
      .req_slot(async_mc_wr_req_slot[c]),
      .cmpl_valid(async_mc_wr_cmpl_valid[c]), .cmpl_rob_index(async_mc_wr_cmpl_rob_index[c]),
      .cmpl_err(async_mc_wr_cmpl_err[c]),
      .pkt_valid(wr_pkt_valid[c]), .pkt(wr_pkt[c]), .tcam_ready(wr_tcam_ready[c]),
      .mc_cmpl_valid(mc_wr_cmpl_valid[c]), .mc_cmpl_rob_index(mc_wr_cmpl_rob_index[c]),
      .mc_cmpl_err(mc_wr_cmpl_err[c]), .overflow(ovf_wr),
      .cif_acc(wdb_we[c]), .cif_acc_addr(wdb_addr[c]),
      .mc_acc(mc_wdb_re[c]), .mc_acc_addr(mc_wdb_raddr[c])
    );

`ifndef SYNTHESIS
    assign sim_chk_rd[c] = u_rd.sim_errors;
    assign sim_chk_wr[c] = u_wr.sim_errors;
`endif

    // WD-SRAM: {strobes, data}. Write port on aclk; combinational read, registered here on mclk.
    logic [STRB_W+LINE_W-1:0] wd_q;
    rmc_sram #(
      .WIDTH(STRB_W + LINE_W), .DEPTH(N_SLOTS), .RD_LAT(0), .COLLIDE(`RMC_BRIDGE_COLLIDE)
    ) u_wd_sram (
      .clk(aclk),
      .we(wdb_we[c]), .waddr(wdb_addr[c]), .wdata({wdb_dstrb[c], wdb_din[c]}),
      .re(1'b1), .raddr(mc_wdb_raddr[c]), .rdata(wd_q)
    );
    always_ff @(posedge mclk)
      if (mc_wdb_re[c]) {mc_wdb_rstrb[c], mc_wdb_rdata[c]} <= wd_q;

    // RD-SRAM: write port on mclk; the read is combinational and so has no clock.
    rmc_sram #(
      .WIDTH(LINE_W), .DEPTH(N_SLOTS), .RD_LAT(0), .COLLIDE(`RMC_BRIDGE_COLLIDE)
    ) u_rd_sram (
      .clk(mclk),
      .we(mc_rdb_we[c]), .waddr(mc_rdb_waddr[c]), .wdata(mc_rdb_wdata[c]),
      .re(rdb_re[c]), .raddr(rdb_addr[c]), .rdata(rdb_dout[c])
    );
  end

endmodule : rmc_cif_mc_bridge
`undef RMC_BRIDGE_COLLIDE


// One channel, one direction: request crossing, rank demux, completion crossing.
module rmc_cif_mc_bridge_dir
  import rmc_cfg_pkg::*;
#(
  parameter int ROB_IDX_W   = 5,
  parameter int SLOT_W      = 6,
  parameter int REQ_DEPTH   = 8,
  parameter int SYNC_STAGES = 2,
  localparam int PKT_W  = ROB_IDX_W + SLOT_W + DADDR_W,
  localparam int CMPL_W = ROB_IDX_W + 1
)(
  input  logic                           aclk,
  input  logic                           aresetn,
  input  logic                           mclk,
  input  logic                           mreset,

  // aclk
  input  logic                           req_valid,
  output logic                           req_ready,
  input  logic [ROB_IDX_W-1:0]           req_rob_index,
  input  logic [DADDR_W-1:0]             req_daddr,
  input  logic [SLOT_W-1:0]              req_slot,
  output logic                           cmpl_valid,
  output logic [ROB_IDX_W-1:0]           cmpl_rob_index,
  output logic                           cmpl_err,

  // mclk
  output logic [N_RANKS-1:0]             pkt_valid,
  output logic [N_RANKS-1:0][PKT_W-1:0]  pkt,
  input  logic [N_RANKS-1:0]             tcam_ready,
  input  logic                           mc_cmpl_valid,
  input  logic [ROB_IDX_W-1:0]           mc_cmpl_rob_index,
  input  logic                           mc_cmpl_err,
  output logic                           overflow,

  // SRAM accesses, observed by the assertions only
  input  logic                           cif_acc,          // aclk
  input  logic [SLOT_W-1:0]              cif_acc_addr,
  input  logic                           mc_acc,           // mclk
  input  logic [SLOT_W-1:0]              mc_acc_addr
);

  // ---- requests: aclk -> mclk ----
  logic             req_full, req_empty, req_pop;
  logic [PKT_W-1:0] req_head;

  assign req_ready = ~req_full;

  rmc_async_fifo #(
    .WIDTH(PKT_W), .DEPTH(REQ_DEPTH), .SYNC_STAGES(SYNC_STAGES), .GEN_ALMOST(1'b0)
  ) u_req_fifo (
    .wclk(aclk), .wrst_n(aresetn), .wr_en(req_valid), .wr_data({req_rob_index, req_slot, req_daddr}),
    .wfull(req_full), .walmost_full(),
    .rclk(mclk), .rrst_n(mreset), .rd_en(req_pop), .rd_data(req_head), .rd_valid(),
    .rempty(req_empty), .ralmost_empty()
  );

  // ---- rank demux ----
  wire [RANK_W-1:0] head_rank = req_head[DADDR_W-1 -: RANK_W];

  for (genvar r = 0; r < N_RANKS; r++) begin : g_rank
    assign pkt_valid[r] = ~req_empty & (head_rank == RANK_W'(r));
    assign pkt[r]       = req_head;
  end
  assign req_pop = |(pkt_valid & tcam_ready);

  // ---- completions: mclk -> aclk. Popped as soon as visible: one cycle of valid per entry ----
  logic cmpl_full, cmpl_empty;

  rmc_async_fifo #(
    .WIDTH(CMPL_W), .DEPTH(1 << SLOT_W), .SYNC_STAGES(SYNC_STAGES), .GEN_ALMOST(1'b0)
  ) u_cmpl_fifo (
    .wclk(mclk), .wrst_n(mreset), .wr_en(mc_cmpl_valid), .wr_data({mc_cmpl_rob_index, mc_cmpl_err}),
    .wfull(cmpl_full), .walmost_full(),
    .rclk(aclk), .rrst_n(aresetn), .rd_en(cmpl_valid), .rd_data({cmpl_rob_index, cmpl_err}),
    .rd_valid(), .rempty(cmpl_empty), .ralmost_empty()
  );

  assign cmpl_valid = ~cmpl_empty;

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset)                        overflow <= 1'b0;
    else if (mc_cmpl_valid & cmpl_full) overflow <= 1'b1;
  end

  // ---- assertions (simulation only) ----
`ifndef SYNTHESIS
  int sim_errors, errs_a, errs_m, errs_ovf;
  assign sim_errors = errs_a + errs_m + errs_ovf;

  // CIF view: a slot sent with a request is hands-off until its rob_index has no request left
  rmc_cif_mc_bridge_chk #(.ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .ACC_NEEDS_HELD(1'b0)) u_chk_cif (
    .clk(aclk), .rst_n(aresetn),
    .give(req_valid & req_ready), .give_slot(req_slot), .give_rob(req_rob_index),
    .done(cmpl_valid), .done_rob(cmpl_rob_index),
    .acc(cif_acc), .acc_addr(cif_acc_addr), .errors(errs_a)
  );

  // MC view: the MC may only touch a slot of a request it has taken and not yet completed
  rmc_cif_mc_bridge_chk #(.ROB_IDX_W(ROB_IDX_W), .SLOT_W(SLOT_W), .ACC_NEEDS_HELD(1'b1)) u_chk_mc (
    .clk(mclk), .rst_n(mreset),
    .give(req_pop), .give_slot(req_head[DADDR_W +: SLOT_W]),
    .give_rob(req_head[PKT_W-1 -: ROB_IDX_W]),
    .done(mc_cmpl_valid), .done_rob(mc_cmpl_rob_index),
    .acc(mc_acc), .acc_addr(mc_acc_addr), .errors(errs_m)
  );

  initial errs_ovf = 0;
  always @(posedge mclk)
    if (mreset && mc_cmpl_valid && cmpl_full) begin
      errs_ovf = errs_ovf + 1;
      $display("ASSERT FAIL %m @%0t: completion FIFO overflow, rob_index %0d lost",
               $time, mc_cmpl_rob_index);
    end
`endif

endmodule : rmc_cif_mc_bridge_dir


`ifndef SYNTHESIS
// Slot ownership and completion accounting, seen from one clock domain. A completion names only a
// rob_index, so a request's slots are released when its rob_index has nothing outstanding. That can
// release early while a request is still being split (weaker check), never late (no false failure).
module rmc_cif_mc_bridge_chk #(
  parameter int ROB_IDX_W      = 5,
  parameter int SLOT_W         = 6,
  parameter bit ACC_NEEDS_HELD = 1'b0       // 1: an access must hit a held slot; 0: must not
)(
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 give,        // a request changes hands
  input  logic [SLOT_W-1:0]    give_slot,
  input  logic [ROB_IDX_W-1:0] give_rob,
  input  logic                 done,        // a completion
  input  logic [ROB_IDX_W-1:0] done_rob,
  input  logic                 acc,         // an SRAM access
  input  logic [SLOT_W-1:0]    acc_addr,
  output int                   errors
);

  bit                   held [1 << SLOT_W];
  logic [ROB_IDX_W-1:0] tag  [1 << SLOT_W];
  int                   outstanding [1 << ROB_IDX_W];
  int                   total;                  // requests given and not completed

  initial errors = 0;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int i = 0; i < (1 << SLOT_W); i++)    held[i] = 1'b0;
      for (int i = 0; i < (1 << ROB_IDX_W); i++) outstanding[i] = 0;
      total = 0;
    end else begin
      // against the state before this cycle: an access with its own completion is legal
      if (acc && held[acc_addr] != ACC_NEEDS_HELD) begin
        errors = errors + 1;
        $display("ASSERT FAIL %m @%0t: slot %0d accessed while %s", $time, acc_addr,
                 ACC_NEEDS_HELD ? "not owned" : "handed over");
      end
      if (done) begin
        if (outstanding[done_rob] == 0) begin
          errors = errors + 1;
          $display("ASSERT FAIL %m @%0t: completion for rob_index %0d with nothing outstanding",
                   $time, done_rob);
        end else begin
          outstanding[done_rob] = outstanding[done_rob] - 1;
          total = total - 1;
          if (outstanding[done_rob] == 0)
            for (int i = 0; i < (1 << SLOT_W); i++)
              if (held[i] && tag[i] == done_rob) held[i] = 1'b0;
        end
      end
      if (give) begin
        if (held[give_slot]) begin
          errors = errors + 1;
          $display("ASSERT FAIL %m @%0t: slot %0d reused while outstanding", $time, give_slot);
        end
        held[give_slot] = 1'b1;
        tag[give_slot]  = give_rob;
        outstanding[give_rob] = outstanding[give_rob] + 1;
        total = total + 1;
        // the bound the completion FIFO is sized by
        if (total > (1 << SLOT_W)) begin
          errors = errors + 1;
          $display("ASSERT FAIL %m @%0t: %0d requests outstanding, only %0d slots", $time, total,
                   1 << SLOT_W);
        end
      end
    end
  end

endmodule : rmc_cif_mc_bridge_chk
`endif
