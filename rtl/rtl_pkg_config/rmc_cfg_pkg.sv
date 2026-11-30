// rmc_cfg_pkg.sv
// Compile-time configuration for RMC. ONE DDR generation per build.
// Select the generation with DDR_GEN; structural widths/counts derive here.
// Runtime-tunable values (timing, mode registers) live in rmc_csr.sv, not here.

package rmc_cfg_pkg;

  // ---- DDR generation select (build-time) ----
  typedef enum logic [2:0] {
    DDR1 = 3'd1,
    DDR2 = 3'd2,
    DDR3 = 3'd3,
    DDR4 = 3'd4,
    DDR5 = 3'd5
  } ddr_gen_e;

  // pick the generation for this build
  parameter ddr_gen_e DDR_GEN = DDR5;

  // ---- structural counts (keep parametric, never hardcode) ----
  parameter int N_RANKS = 2;

  // per-gen structural params, resolved at elaboration from DDR_GEN
  // TODO: fill real values for DDR1..4
  function automatic int bg_count(ddr_gen_e g);
    case (g)
      DDR4:    return 4;    // 4 bank groups
      DDR5:    return 8;    // 8 bank groups
      default: return 1;    // DDR1-3: no bank groups  (TODO verify)
    endcase
  endfunction

  function automatic int banks_per_bg(ddr_gen_e g);
    case (g)
      DDR4:    return 4;
      DDR5:    return 4;
      default: return 8;    // flat bank array (DDR1-3)  TODO verify
    endcase
  endfunction

  parameter int N_BG          = bg_count(DDR_GEN);
  parameter int N_BANK_PER_BG = banks_per_bg(DDR_GEN);
  parameter int N_BANK        = N_BG * N_BANK_PER_BG;   // banks per rank

  // address geometry  (TODO: set per gen / density)
  // 16 Gb x8, four per 32-bit subchannel. col is a 64-byte LINE index in the row, not a DRAM
  // column address: a BL16 line covers 16 columns, so col = DRAM C[9:4].
  parameter int ROW_W = 16;
  parameter int COL_W = 6;

  // data / burst  (TODO: per gen)
  parameter int BL   = 16;   // burst length (DDR5 default)
  parameter int DQ_W = 32;   // sub-channel data width

  // derived index widths
  parameter int RANK_W       = (N_RANKS       > 1) ? $clog2(N_RANKS)       : 1;
  parameter int BG_W         = (N_BG          > 1) ? $clog2(N_BG)          : 1;
  parameter int BANK_W       = (N_BANK        > 1) ? $clog2(N_BANK)        : 1; // full {bg,bank}
  parameter int BANK_PER_BG_W= (N_BANK_PER_BG > 1) ? $clog2(N_BANK_PER_BG) : 1; // bank within a BG

  // canonical DRAM-coord width {rank, bg, bank_in_bg, row, col}
  parameter int DADDR_W = RANK_W + BG_W + BANK_PER_BG_W + ROW_W + COL_W;

  // ---- packet / channel geometry ----
  parameter int PKT_BYTES = BL * DQ_W / 8;              // 64 B (BL16 x 32b subchannel)
  parameter int PKT_OFF_W = $clog2(PKT_BYTES);          // 6  (byte-in-line, = LINE_LSB)
  parameter int N_CH      = 2;                           // channels (1 MC core each)
  parameter int CH_W      = (N_CH > 1) ? $clog2(N_CH) : 1;

  // Smallest page the AXI map guarantees (JESD: 4 KB). An INCR burst never crosses it,
  // so within one request only the in-page line bits [PAGE_LSB-1:PKT_OFF_W] vary; every
  // address bit >= PAGE_LSB is constant for the whole request. The read response rebuild
  // relies on this: it stores ar_addr[PAGE_LSB-1:0] (the varying part) and recovers the
  // out-of-page channel bits from base_ch (which freezes them). Single source for the
  // splitter and the read ROB.
  parameter int PAGE_LSB  = 12;                          // log2(4 KB)
  parameter int PG_LINES  = 1 << (PAGE_LSB - PKT_OFF_W); // lines per page (64)

  // AXI data-path width
  // AXI_DW = PKT_BYTES*8 = 64 B, so one AXI beat carries a whole 64 B line (one DRAM
  // packet) and beat<->slot is 1:1 across CIF (no sub-beat chunks). The AXI side is then
  // wider than the DRAM per-cycle rate (N_CH*DDR_CHANNEL_W); the WD/RD SRAMs and the ready
  // back-pressure absorb the difference. DDR_CHANNEL_W is kept for the MC/DDR side (the
  // earlier matched-per-cycle width was N_CH*DDR_CHANNEL_W).
  parameter int DDR_CHANNEL_W = 2 * DQ_W;                // per-channel data width (2 subch)
  parameter int AXI_DW        = PKT_BYTES * 8;           // system AXI data width = one 64 B line
  parameter int AXI_LEN_W     = 8;                       // AXI4 ARLEN/AWLEN width (beats-1), fixed

  // ---- packet interleave / packets-per-bank (STAGE 24) ----
  // A request fans into packets; P_MAX = packets mapped to one bank (row-hit train).
  // Spread the rest across BGs (rotate) so consecutive packets are different-BG (tCCD_S)
  // and ACTs hide. P_MAX sets the per-bank row-hit store / cas_fifo depth.
  parameter int MAX_REQ_BYTES = 4096;                   // 4 KB max burst
  parameter int MAX_REQ_PKTS  = MAX_REQ_BYTES / PKT_BYTES;          // 64
  parameter int PKTS_PER_RANK = MAX_REQ_PKTS / (N_CH * N_RANKS);    // 16
  parameter int P_MAX         = 4;                      // packets/bank (CSR-knob down to 2)
  parameter int BANKS_USED    = PKTS_PER_RANK / P_MAX;  // 4 banks (in 4 different BGs)
  parameter int BG_LO_W       = (BANKS_USED > 1) ? $clog2(BANKS_USED) : 1; // BGs rotated
  parameter int BG_HI_W       = BG_W - BG_LO_W;         // remaining BG bits (which BG set)
  parameter int COL_LO_W      = (P_MAX > 1) ? $clog2(P_MAX) : 1;    // row-hit revisit bits
  parameter int COL_HI_W      = COL_W - COL_LO_W;

  // ---- interleave bit positions (LSB->MSB), running sum (STAGE 24 layout) ----
  parameter int OFF_POS   = 0;                        // [PKT_OFF_W-1:0] byte-in-packet
  parameter int CH_POS    = OFF_POS   + PKT_OFF_W;    // channel  (cache-line interleave)
  parameter int RANK_POS  = CH_POS    + CH_W;         // rank
  parameter int BGLO_POS  = RANK_POS  + RANK_W;       // BG rotate (consecutive pkt -> diff BG)
  parameter int COLLO_POS = BGLO_POS  + BG_LO_W;      // col-lo = row-hit revisit (= P)
  parameter int BGHI_POS  = COLLO_POS + COL_LO_W;     // BG high (which BG set)
  parameter int BANK_POS  = BGHI_POS  + BG_HI_W;      // bank within BG
  parameter int COLHI_POS = BANK_POS  + BANK_PER_BG_W;// col-high
  parameter int ROW_POS   = COLHI_POS + COL_HI_W;     // row (MSB)

  // meaningful system-address bits: [0 .. MAP_ADDR_W-1] map to a DRAM coord; any
  // address with a bit set at/above MAP_ADDR_W is out of range (reqvalidator err).
  parameter int MAP_ADDR_W = ROW_POS + ROW_W;

  // ---- per-bank path sizing (STAGE 24 -> STAGE 12/15) ----
  parameter int BANK_Q_DEPTH = P_MAX;    // row-hit store / cas_fifo depth per bank

  // ---- programmable address map (runtime, CSR-driven) ----
  // The map is a per-destination-bit source select: every decoded output bit
  // (col/row/bank/bg/rank/ch/offset) is a mux that picks one sys_addr bit. The
  // decode is then a pure bit permutation of the input - no popcount. The CSR
  // holds DEC_W selects; reset value = default_addr_map() = the STAGE-24 layout.
  parameter int SYS_ADDR_W = 48;                                     // AXI byte-addr width the map indexes (== CIF AXI_AW)
  parameter int MAP_SEL_W  = (SYS_ADDR_W > 1) ? $clog2(SYS_ADDR_W) : 1;
  parameter int DEC_W      = DADDR_W + CH_W + PKT_OFF_W;             // total decoded (destination) bits

  // Destination bit layout (LSB->MSB): offset | ch | daddr,
  // where daddr = {rank, bg, bank, row, col} so its LSB is col[0].
  // Returns the reset map that reproduces the fixed STAGE-24 field slicing.
  function automatic logic [DEC_W-1:0][MAP_SEL_W-1:0] default_addr_map();
    logic [DEC_W-1:0][MAP_SEL_W-1:0] m;
    int d;
    m = '0;
    d = 0;
    for (int j = 0; j < PKT_OFF_W;     j++) m[d++] = MAP_SEL_W'(OFF_POS   + j); // offset
    for (int j = 0; j < CH_W;          j++) m[d++] = MAP_SEL_W'(CH_POS    + j); // ch
    // daddr, LSB->MSB: col_lo, col_hi, row, bank, bg_lo, bg_hi, rank
    for (int j = 0; j < COL_LO_W;      j++) m[d++] = MAP_SEL_W'(COLLO_POS + j);
    for (int j = 0; j < COL_HI_W;      j++) m[d++] = MAP_SEL_W'(COLHI_POS + j);
    for (int j = 0; j < ROW_W;         j++) m[d++] = MAP_SEL_W'(ROW_POS   + j);
    for (int j = 0; j < BANK_PER_BG_W; j++) m[d++] = MAP_SEL_W'(BANK_POS  + j);
    for (int j = 0; j < BG_LO_W;       j++) m[d++] = MAP_SEL_W'(BGLO_POS  + j);
    for (int j = 0; j < BG_HI_W;       j++) m[d++] = MAP_SEL_W'(BGHI_POS  + j);
    for (int j = 0; j < RANK_W;        j++) m[d++] = MAP_SEL_W'(RANK_POS  + j);
    return m;
  endfunction

  // Channel a byte address maps to, under a live map. This is exactly the ch slice of the
  // addr_map decode (ch = dec[PKT_OFF_W +: CH_W], dec[b] = byte_addr[addr_map[b]]) with the
  // active-channel mask applied: CH bits at or above n_ch_log2 are forced 0, folding
  // inactive channels away. The read burst splitter's precompute (per-line counts) and its
  // per-channel engines (line select) BOTH call this, so a count can never disagree with the
  // mask it is checked against. Keep this the single source of the channel decode.
  function automatic logic [CH_W-1:0] line_channel(
      input logic [SYS_ADDR_W-1:0]           byte_addr,
      input logic [DEC_W-1:0][MAP_SEL_W-1:0] amap,
      input logic [$clog2(CH_W+1)-1:0]       n_ch_log2);
    logic [CH_W-1:0] c;
    c = '0;
    for (int k = 0; k < CH_W; k++)
      c[k] = (k < int'(n_ch_log2)) ? byte_addr[ amap[PKT_OFF_W + k] ] : 1'b0;
    return c;
  endfunction

endpackage : rmc_cfg_pkg
