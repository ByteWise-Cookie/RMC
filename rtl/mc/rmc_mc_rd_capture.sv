// rmc_mc_rd_capture.sv
// The DFI read-data boundary of one channel: drives dfi_rddata_en / dfi_rddata_cs and is the only
// consumer of dfi_rddata / dfi_rddata_valid.
//
// v1 handles ONE outstanding mode-register read and no normal READ. Normal reads must come through
// this block too (never a second return path): they share the word pointer and the DQ bus, and
// would add an in-order queue of tags {kind, rank, rob_index, slot} where start/rank are today,
// each completed burst popping one tag and being routed by kind. MRR data goes out on mrr_*; it
// never enters the CIF reorder buffer.
//
// RECEIVE (DFI 5.2 4.10.4): words arrive contiguously in a rolling order across transfers, e.g.
// w2,w3,w0,w1. The pointer follows every valid word, expected or not, and returns to 0 on reset
// and while ptr_clr (dfi_init_start) is high. A BL16 burst is 8 words; CRC (BL18) is NOT supported.
// A valid word nobody asked for, or out of rolling order, sets the sticky rd_unexpected.
// DFI clock = mclk.
//
// TIMING INPUTS, in DFI data clocks (= DRAM clocks; PHASES per mclk), counted from the first phase
// of the command (start cycle, phase start_phase). The values come from the PHY; none is assumed.
// The reference point for a two-cycle DDR5 command is NOT stated by DFI: program these to match.
//   t_rddata_en     : to the first dfi_rddata_en phase (trddata_en). 8 phases are enabled
//   t_rddata_cs     : to the first phase with dfi_rddata_cs asserted (tphy_rdcslat)
//   t_rddata_cs_len : how many phases it stays asserted (0 = never)
// dfi_rddata_cs is active low like dfi_cs. A data slice's valid is sampled for the slice that
// carries cfg_lane (RDV_W = number of dfi_rddata_valid bits per word, set by the PHY).
//
// abort (level): the transaction is abandoned; nothing is delivered for it.

module rmc_mc_rd_capture #(
  parameter int PHASES  = 4,                   // 1, 2 or 4
  parameter int N_RANKS = 2,
  parameter int DQ_W    = 32,
  parameter int RDV_W   = DQ_W / 8,            // dfi_rddata_valid bits per word
  parameter int T_W     = 8,                   // timing input width

  localparam int RK_W   = (N_RANKS > 1) ? $clog2(N_RANKS) : 1,
  localparam int PH_W   = (PHASES > 1) ? $clog2(PHASES) : 1,
  localparam int LANE_W = $clog2(DQ_W)
)(
  input  logic                                mclk,
  input  logic                                mreset,      // async, active-low
  input  logic                                ptr_clr,

  // one transaction
  input  logic                                start,       // the MRR command is on DFI this cycle
  input  logic [RK_W-1:0]                     start_rank,
  input  logic [PH_W-1:0]                     start_phase,
  input  logic                                abort,
  output logic                                done,        // pulse: the burst has been captured
  output logic [7:0][2*DQ_W-1:0]              burst,       // its words, first received at [0];
                                                           // valid with done

  // configuration, static while a transaction is outstanding
  input  logic [T_W-1:0]                      t_rddata_en,
  input  logic [T_W-1:0]                      t_rddata_cs,
  input  logic [T_W-1:0]                      t_rddata_cs_len,
  input  logic [LANE_W-1:0]                   cfg_lane,
  input  logic                                cfg_ui_hi_first,

  // DFI read data interface
  output logic [PHASES-1:0]                   dfi_rddata_en,
  output logic [PHASES-1:0][N_RANKS-1:0]      dfi_rddata_cs,
  input  logic [PHASES-1:0][2*DQ_W-1:0]       dfi_rddata,
  input  logic [PHASES-1:0][RDV_W-1:0]        dfi_rddata_valid,

  // mode-register read result
  output logic                                mrr_data_valid,  // pulse, with done
  output logic [7:0]                          mrr_data,
  output logic [RK_W-1:0]                     mrr_rank,
  output logic                                mrr_error,       // pulse, with done: bad burst format
  output logic                                rd_unexpected    // sticky
);

  if (PHASES != 1 && PHASES != 2 && PHASES != 4) begin : g_phase_check
    $error("rmc_mc_rd_capture: PHASES must be 1, 2 or 4");
  end
  if (RDV_W < 1 || (DQ_W % RDV_W) != 0) begin : g_rdv_check
    $error("rmc_mc_rd_capture: DQ_W must be a multiple of RDV_W");
  end

  localparam int BURST_WORDS = 8;              // BL16 / 2
  localparam int DC_W        = T_W + 4;        // data-clock arithmetic

  // ---------------------------------------------------------------- enable / chip-select window
  logic             win;                        // window open (from start until both are over)
  logic [DC_W-1:0]  base_q;                     // data clock of this mclk's phase 0
  logic [PH_W-1:0]  phase_q;
  logic [RK_W-1:0]  rank_q;

  wire              open_now  = (start | win) & ~abort;
  wire [DC_W-1:0]   base      = start ? '0 : base_q;
  wire [PH_W-1:0]   phase_now = start ? start_phase : phase_q;
  wire [RK_W-1:0]   rank_now  = start ? start_rank  : rank_q;

  wire [DC_W-1:0] en_first = DC_W'(phase_now) + DC_W'(t_rddata_en);
  wire [DC_W-1:0] en_end   = en_first + DC_W'(BURST_WORDS);
  wire [DC_W-1:0] cs_first = DC_W'(phase_now) + DC_W'(t_rddata_cs);
  wire [DC_W-1:0] cs_end   = cs_first + DC_W'(t_rddata_cs_len);
  wire [DC_W-1:0] next     = base + DC_W'(PHASES);
  wire            win_over = (next >= en_end) && (next >= cs_end);

  for (genvar p = 0; p < PHASES; p++) begin : g_phase
    wire [DC_W-1:0] dc = base + DC_W'(p);
    assign dfi_rddata_en[p] = open_now && (dc >= en_first) && (dc < en_end);
    assign dfi_rddata_cs[p] = (open_now && (dc >= cs_first) && (dc < cs_end))
                              ? ~(N_RANKS'(1) << rank_now) : '1;
  end

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      win     <= 1'b0;
      base_q  <= '0;
      phase_q <= '0;
      rank_q  <= '0;
    end else begin
      if (start) begin
        phase_q <= start_phase;
        rank_q  <= start_rank;
      end
      win    <= open_now && !win_over;
      base_q <= open_now ? next : '0;
    end
  end

  // ---------------------------------------------------------------- data capture
  logic                    busy;                // a burst is owed
  logic [3:0]              cnt;                 // words taken
  logic [PH_W-1:0]         ptr;                 // next expected data word
  logic [2*DQ_W-1:0]       store [BURST_WORDS];

  wire collecting = (start | busy) & ~abort;
  wire [3:0] have = start ? 4'd0 : cnt;
  localparam int SL_W = (RDV_W > 1) ? $clog2(RDV_W) : 1;
  wire [SL_W-1:0] slice = SL_W'(32'(cfg_lane) / (DQ_W / RDV_W));

  logic [PHASES-1:0] word_valid;                // by data word, for the sampled slice
  for (genvar w = 0; w < PHASES; w++) begin : g_valid
    assign word_valid[w] = dfi_rddata_valid[w][slice];
  end

  // walk the words in rolling order from ptr
  int                   n_run;                  // valid words in the contiguous run
  int                   n_take;                 // of those, how many belong to the burst
  logic [PHASES-1:0]    in_run;
  logic                 contiguous;
  always_comb begin
    n_run      = 0;
    n_take     = 0;
    in_run     = '0;
    contiguous = 1'b1;
    for (int k = 0; k < PHASES; k++) begin
      int w;
      w = (32'(ptr) + k) % PHASES;
      contiguous = contiguous & word_valid[w];
      if (contiguous) begin
        in_run[w] = 1'b1;
        n_run     = n_run + 1;
        if (collecting && (32'(have) + n_take < BURST_WORDS)) n_take = n_take + 1;
      end
    end
  end

  wire full_now = collecting && (32'(have) + n_take == BURST_WORDS);
  wire stray    = ((word_valid & ~in_run) != '0) || (n_run != n_take);

  always_ff @(posedge mclk or negedge mreset) begin
    if (!mreset) begin
      busy          <= 1'b0;
      cnt           <= '0;
      ptr           <= '0;
      done          <= 1'b0;
      mrr_rank      <= '0;
      rd_unexpected <= 1'b0;
      for (int i = 0; i < BURST_WORDS; i++) store[i] <= '0;
    end else begin
      for (int k = 0; k < PHASES; k++)
        if (k < n_take) store[3'(32'(have) + k)] <= dfi_rddata[(32'(ptr) + k) % PHASES];

      cnt  <= collecting ? 4'(32'(have) + n_take) : '0;
      busy <= collecting && !full_now;
      done <= full_now;
      if (start) mrr_rank <= start_rank;
      ptr  <= ptr_clr ? '0 : PH_W'((32'(ptr) + n_run) % PHASES);
      if (stray) rd_unexpected <= 1'b1;
    end
  end

  // ---------------------------------------------------------------- result
  for (genvar w = 0; w < BURST_WORDS; w++) begin : g_words
    assign burst[w] = store[w];
  end

  logic fmt_err;
  rmc_mrr_extract #( .DQ_W(DQ_W) ) u_extract (
    .words(burst), .cfg_lane(cfg_lane), .cfg_ui_hi_first(cfg_ui_hi_first),
    .data(mrr_data), .fmt_err(fmt_err)
  );

  assign mrr_data_valid = done & ~fmt_err;
  assign mrr_error      = done &  fmt_err;

endmodule : rmc_mc_rd_capture
