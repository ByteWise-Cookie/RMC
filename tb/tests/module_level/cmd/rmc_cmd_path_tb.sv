// rmc_cmd_path_tb.sv
// rmc_ddr5_cmd_enc + rmc_dfi_cmd_pack, checked from the pins.
//
// The checker is a DRAM-side decoder written bit by bit from JESD79-5 table 241: it rebuilds the
// DRAM-clock stream from the four phases, takes a command where CS_n is low, reads CA1 to learn
// whether a second cycle follows (two clocks later in 2N), and recovers every field. It shares no
// expressions with the encoder. Also: hand-written golden words, walking-one on every field, idle
// and reset behaviour, back-to-back commands, and MRW identity with rmc_init_cmd. RD / WR are
// also swept over every rank, bank group, bank and line index; the decoder rebuilds the DRAM column
// address and expects 16 x the line index.
//
//   iverilog -g2012 -s rmc_cmd_path_tb -o /tmp/cmd.vvp rtl/mc/rmc_cmd_pkg.sv \
//     rtl/mc/rmc_ddr5_cmd_enc.sv rtl/mc/rmc_dfi_cmd_pack.sv rtl/mc/rmc_init_cmd.sv \
//     tb/tests/module_level/cmd/rmc_cmd_path_tb.sv && vvp /tmp/cmd.vvp

`timescale 1ns/1ps

module rmc_cmd_path_tb
  import rmc_cmd_pkg::*;
#(
  parameter int N_RANKS = 2
);
  localparam int RANK_W = (N_RANKS > 1) ? $clog2(N_RANKS) : 1, ROW_W = 18, COL_W = 6;

  logic mclk = 0, mreset = 0;
  always #5 mclk = ~mclk;

  logic              cmd_valid = 0;
  cmd_kind_e         cmd_kind = CMD_NONE;
  logic [RANK_W-1:0] cmd_rank = '0;
  logic [2:0]        cmd_bg = '0;
  logic [1:0]        cmd_ba = '0;
  logic [ROW_W-1:0]  cmd_row = '0;
  logic [COL_W-1:0]  cmd_col = '0;
  logic              cmd_wr_partial = 0;
  logic [7:0]        cmd_mra = '0, cmd_mr_data = '0;
  logic              enc_valid, enc_unsupported, enc_two_cycle;
  logic [RANK_W-1:0] enc_rank;
  logic [13:0]       enc_ca0, enc_ca1;
  logic [3:0][N_RANKS-1:0] dfi_cs;
  logic [3:0][13:0]  dfi_address;
  logic              out_valid;
  logic [1:0]        out_phase;

  rmc_ddr5_cmd_enc #(.RANK_W(RANK_W), .ROW_W(ROW_W), .COL_W(COL_W)) u_enc (.*);
  rmc_dfi_cmd_pack #(.N_RANKS(N_RANKS)) u_pack (
    .mclk(mclk), .mreset(mreset), .in_valid(enc_valid), .in_two_word(enc_two_cycle),
    .in_rank(enc_rank), .in_ca0(enc_ca0), .in_ca1(enc_ca1),
    .dfi_cs(dfi_cs), .dfi_address(dfi_address), .out_valid(out_valid), .out_phase(out_phase));

  // the packer on its own, with arbitrary words: it must not depend on what the encoder drives
  logic                    k_valid = 0, k_two = 0, k_ov;
  logic [RANK_W-1:0]       k_rank = '0;
  logic [13:0]             k_ca0 = '0, k_ca1 = '0;
  logic [3:0][N_RANKS-1:0] k_cs;
  logic [3:0][13:0]        k_ca;
  logic [1:0]              k_ph;
  int                      n_raw = 0;
  rmc_dfi_cmd_pack #(.N_RANKS(N_RANKS)) u_raw (
    .mclk(mclk), .mreset(mreset), .in_valid(k_valid), .in_two_word(k_two), .in_rank(k_rank),
    .in_ca0(k_ca0), .in_ca1(k_ca1), .dfi_cs(k_cs), .dfi_address(k_ca), .out_valid(k_ov), .out_phase(k_ph));

  // initialization's MRW, for the identity check
  logic                  i_go = 0, i_last;
  logic [7:0]            i_mra = '0, i_op = '0;
  logic [3:0][N_RANKS-1:0] i_cs;
  logic [3:0][13:0]      i_ca;
  rmc_init_cmd #(.PHASES(4), .N_RANKS(N_RANKS)) u_init_cmd (
    .mclk(mclk), .mreset(mreset), .go(i_go), .kind(2'd2), .rank_sel(N_RANKS'(1)), .mra(i_mra),
    .op(i_op), .cs_n(i_cs), .ca(i_ca), .last(i_last));

  int errors = 0;
  task automatic fail(input string what);
    errors++;
    if (errors <= 12) $display("FAIL t=%0t %s", $time, what);
  endtask

  // ------------------------------------------------------------------ what must appear
  logic              e_valid = 0;               // expectation for the mclk now on the pins
  cmd_kind_e         e_kind;
  int                e_rank, e_bg, e_ba, e_row, e_mra, e_op, e_col;
  logic               e_partial;
  int n_cas_sweep = 0;
  int n_kind [8];
  int n_b2b = 0, n_idle = 0, n_decoded = 0, n_unsup = 0;
  logic prev_cmd = 0, prev_cs3_low = 0;

  function automatic logic one_cmd_kind(input cmd_kind_e k);
    return k == CMD_ACT || k == CMD_PRE || k == CMD_MRW || k == CMD_MRR || k == CMD_RD ||
           k == CMD_WR;
  endfunction

  // ------------------------------------------------------------------ DRAM-side decoder
  function automatic int dram_column(input logic [13:0] w, input logic is_rd);
    int c;
    c = 0;
    for (int b = 3; b <= 10; b++) c += int'(w[b - 2]) << b;
    if (is_rd) c += int'(w[0]) << 2;
    return c;
  endfunction

  task automatic check_pins();
    logic [13:0] w0, w1;
    logic two, any_low;
    int rank, nlow;
    any_low = 0;
    for (int p = 0; p < 4; p++) if (dfi_cs[p] !== '1) any_low = 1;
    if (!e_valid) begin
      n_idle++;
      for (int p = 0; p < 4; p++)
        if (dfi_cs[p] !== '1 || dfi_address[p] !== 14'h3FFF) fail($sformatf("phase %0d not deselect when idle", p));
      if (out_valid !== 1'b0) fail("out_valid while idle");
      prev_cmd = 0;
      return;
    end
    if (out_valid !== 1'b1 || out_phase !== 2'd0) fail("out_valid / out_phase");
    if (prev_cmd) n_b2b++;
    prev_cmd = 1;
    // chip select: low for exactly the addressed rank, in phase 0 only
    nlow = 0; rank = -1;
    for (int r = 0; r < N_RANKS; r++) if (dfi_cs[0][r] === 1'b0) begin nlow++; rank = r; end
    if (nlow != 1 || rank != e_rank) fail($sformatf("CS in phase 0: %b, rank %0d", dfi_cs[0], e_rank));
    for (int p = 1; p < 4; p++) if (dfi_cs[p] !== '1) fail($sformatf("CS low in phase %0d", p));

    w0 = dfi_address[0];
    if (dfi_address[1] !== w0) fail("word 0 not held for 2N");
    two = (w0[1] === 1'b0);                       // table 241: CA1 L = two-cycle command
    if (two) begin
      w1 = dfi_address[2];
      if (dfi_address[3] !== w1) fail("word 1 not held");
    end else if (dfi_address[2] !== 14'h3FFF || dfi_address[3] !== 14'h3FFF) fail("one-cycle tail not idle");

    n_decoded++;
    if (w0[0] == 0 && w0[1] == 0) begin                                   // ACT
      int row;
      if (e_kind != CMD_ACT) fail("decoded ACT");
      row = {w1[13], w1[12:0], w0[5], w0[4], w0[3], w0[2]};
      if (row != e_row) fail($sformatf("ACT row %h expected %h", row, e_row));
      if (int'({w0[7], w0[6]}) != e_ba || int'({w0[10], w0[9], w0[8]}) != e_bg) fail("ACT bank");
      if (w0[11] !== 1'b0 || w0[12] !== 1'b0 || w0[13] !== 1'b0) fail("ACT CID/DDPID not 0");
    end else if (w0[0] && w0[1] && !w0[2] && w0[3] && w0[4]) begin          // PREpb
      if (e_kind != CMD_PRE) fail("decoded PRE");
      if (two) fail("PRE is one cycle");
      if (int'({w0[7], w0[6]}) != e_ba || int'({w0[10], w0[9], w0[8]}) != e_bg) fail("PRE bank");
      if (w0[5] !== 1'b0 || w0[11] !== 1'b0 || w0[12] !== 1'b0 || w0[13] !== 1'b0) fail("PRE CID not 0");
    end else if (w0[0] && !w0[1] && w0[2] && !w0[3] && !w0[4]) begin        // MRW
      if (e_kind != CMD_MRW) fail("decoded MRW");
      if (int'(w0[12:5]) != e_mra || int'(w1[7:0]) != e_op) fail("MRW fields");
      if (w1[10] !== 1'b0) fail("MRW CW must be low");
      if (w0[13] !== 1'b1 || w1[9:8] !== 2'b11 || w1[13:11] !== 3'b111) fail("MRW V bits");
    end else if (w0[0] && !w0[1] && w0[2] && !w0[3] && w0[4]) begin         // MRR
      if (e_kind != CMD_MRR) fail("decoded MRR");
      if (int'(w0[12:5]) != e_mra) fail("MRR register address");
      if (w1[1:0] !== 2'b00) fail("MRR second cycle CA[1:0] must be low (note 25)");
      if (w1[10] !== 1'b0 || w1[9:2] !== 8'hFF || w1[13:11] !== 3'b111) fail("MRR V bits / CW");
    end else if (w0[0] && !w0[1] && w0[2] && w0[3]) begin                   // RD (CA4 H) / WR (L)
      int column;
      if (e_kind != (w0[4] ? CMD_RD : CMD_WR)) fail("decoded RD / WR");
      if (!two) fail("RD / WR are two cycles");
      if (int'({w0[7], w0[6]}) != e_ba || int'({w0[10], w0[9], w0[8]}) != e_bg) fail("CAS bank");
      if (w0[5] !== 1'b1) fail("CAS must use the default burst length");
      if (w0[11] !== 1'b0 || w0[12] !== 1'b0 || w0[13] !== 1'b0 || w1[13] !== 1'b0) fail("CAS CID");
      if (w1[10] !== 1'b1) fail("CAS must not auto-precharge");
      if (w1[9] !== 1'b1 || w1[12] !== 1'b1) fail("CAS V bits");
      // DRAM column address: C10..C3 on CA8..CA1; RD also sends C2 on CA0
      column = dram_column(w1, w0[4]);
      if (column != 16 * e_col) fail($sformatf("column %0d for line %0d", column, e_col));
      if (w0[4]) begin
        if (w1[11] !== 1'b1) fail("RD CA11 V bit");
      end else begin
        if (w1[0] !== 1'b1) fail("WR CA0 V bit");
        if (w1[11] !== !e_partial) fail("WR_Partial");
      end
    end else fail($sformatf("undecodable word %b", w0));
  endtask

  // present one cycle of input; check the pins one cycle later
  task automatic apply(input logic v, input cmd_kind_e k, input int rank, input int bg, input int ba,
                       input int row, input int mra, input int op, input int col, input logic partial);
    cmd_valid = v; cmd_kind = k; cmd_rank = RANK_W'(rank); cmd_bg = 3'(bg); cmd_ba = 2'(ba);
    cmd_row = ROW_W'(row); cmd_mra = 8'(mra); cmd_mr_data = 8'(op); cmd_col = COL_W'(col);
    cmd_wr_partial = partial;
    #1;
    if (enc_valid !== (v && one_cmd_kind(k))) fail("enc_valid");
    if (enc_unsupported !== (v && !one_cmd_kind(k) && k != CMD_NONE)) fail("enc_unsupported");
    if (enc_unsupported === 1'b1) n_unsup++;
    @(negedge mclk);
    e_valid = v && one_cmd_kind(k) && rank < N_RANKS;
    e_kind = k; e_rank = rank; e_bg = bg; e_ba = ba; e_row = row; e_mra = mra; e_op = op;
    e_col = col; e_partial = partial;
    if (e_valid) n_kind[k]++;
    check_pins();
  endtask

  // column and partial flag random: commands that do not use them must ignore them
  task automatic drive(input logic v, input cmd_kind_e k, input int rank, input int bg, input int ba,
                       input int row, input int mra, input int op);
    apply(v, k, rank, bg, ba, row, mra, op, int'($urandom % (1 << COL_W)), 1'($urandom));
  endtask

  task automatic golden_cas(input cmd_kind_e k, input int bg, input int ba, input int col,
                            input logic partial, input logic [13:0] g0, input logic [13:0] g1,
                            input string name);
    cmd_valid = 1; cmd_kind = k; cmd_rank = '0; cmd_bg = 3'(bg); cmd_ba = 2'(ba);
    cmd_col = COL_W'(col); cmd_wr_partial = partial; cmd_row = '1; cmd_mra = '1; cmd_mr_data = '1;
    #1;
    if (enc_ca0 !== g0 || enc_ca1 !== g1 || enc_two_cycle !== 1'b1 || enc_valid !== 1'b1)
      fail($sformatf("golden %s: %b %b", name, enc_ca0, enc_ca1));
    cmd_valid = 0; #1;
  endtask

  task automatic golden(input cmd_kind_e k, input int bg, input int ba, input int row, input int mra,
                        input int op, input logic two, input logic [13:0] g0, input logic [13:0] g1,
                        input string name);
    cmd_valid = 1; cmd_kind = k; cmd_rank = '0; cmd_bg = 3'(bg); cmd_ba = 2'(ba);
    cmd_row = ROW_W'(row); cmd_mra = 8'(mra); cmd_mr_data = 8'(op);
    #1;
    if (enc_ca0 !== g0 || enc_two_cycle !== two || (two && enc_ca1 !== g1))
      fail($sformatf("golden %s: %b %b", name, enc_ca0, enc_ca1));
    cmd_valid = 0; #1;
  endtask

  int i, k_i;
  initial begin
    for (i = 0; i < 8; i++) n_kind[i] = 0;

    // golden words, written out from the table.     13 .............. 0
    golden(CMD_ACT, 3'b000, 2'b00, 18'h00000, 0, 0, 1, 14'b000_000_00_0000_0_0, 14'b0_0000000000000, "ACT zero");
    golden(CMD_ACT, 3'b101, 2'b10, 18'h2A5C3, 0, 0, 1, 14'b000_101_10_0011_0_0, 14'b1_0101001011100, "ACT");
    golden(CMD_PRE, 3'b000, 2'b00, 0, 0, 0, 0,         14'b000_000_00_0_11011, '1, "PRE zero");
    golden(CMD_PRE, 3'b111, 2'b11, 0, 0, 0, 0,         14'b000_111_11_0_11011, '1, "PRE");
    golden(CMD_MRW, 0, 0, 0, 8'hA5, 8'h3C, 1,          14'b1_10100101_00101, 14'b111_0_11_00111100, "MRW");
    golden(CMD_MRR, 0, 0, 0, 8'h04, 8'hFF, 1,          14'b1_00000100_10101, 14'b111_0_11111111_00, "MRR");

    golden_cas(CMD_RD, 3'b000, 2'b00, 6'h00, 0, 14'b000_000_00_1_11101, 14'b0_1111_0_000000_00, "RD zero");
    golden_cas(CMD_RD, 3'b101, 2'b10, 6'h29, 0, 14'b000_101_10_1_11101, 14'b0_1111_0_101001_00, "RD");
    golden_cas(CMD_RD, 3'b111, 2'b11, 6'h3F, 1, 14'b000_111_11_1_11101, 14'b0_1111_0_111111_00, "RD ones");
    golden_cas(CMD_WR, 3'b000, 2'b00, 6'h00, 0, 14'b000_000_00_1_01101, 14'b0_1111_0_000000_01, "WR zero");
    golden_cas(CMD_WR, 3'b101, 2'b10, 6'h29, 0, 14'b000_101_10_1_01101, 14'b0_1111_0_101001_01, "WR");
    golden_cas(CMD_WR, 3'b101, 2'b10, 6'h29, 1, 14'b000_101_10_1_01101, 14'b0_1011_0_101001_01, "WR partial");

    // reset: pins idle even with a command presented
    cmd_valid = 1; cmd_kind = CMD_ACT;
    repeat (3) @(negedge mclk);
    e_valid = 0; check_pins();
    cmd_valid = 0; mreset = 1; @(negedge mclk);

    // walking one through every field of every command, each rank, then idle
    for (int r = 0; r < N_RANKS; r++) begin
      for (int b = 0; b < ROW_W; b++) begin drive(1, CMD_ACT, r, 0, 0, 1 << b, 0, 0); drive(0, CMD_NONE, 0,0,0,0,0,0); end
      for (int b = 0; b < 3; b++) begin drive(1, CMD_ACT, r, 1 << b, 0, 0, 0, 0); drive(1, CMD_PRE, r, 1 << b, 0, 0, 0, 0); end
      for (int b = 0; b < 2; b++) begin drive(1, CMD_ACT, r, 0, 1 << b, 0, 0, 0); drive(1, CMD_PRE, r, 0, 1 << b, 0, 0, 0); end
      for (int b = 0; b < 8; b++) begin
        drive(1, CMD_MRW, r, 0, 0, 0, 1 << b, 0); drive(1, CMD_MRW, r, 0, 0, 0, 0, 1 << b);
        drive(1, CMD_MRR, r, 0, 0, 0, 1 << b, 0);
      end
    end

    // RD and WR (full and partial): every rank, bank group, bank and line index, back to back
    for (int r = 0; r < N_RANKS; r++)
      for (int g = 0; g < 8; g++)
        for (int a = 0; a < 4; a++)
          for (int c = 0; c < (1 << COL_W); c++) begin
            apply(1, CMD_RD, r, g, a, 0, 0, 0, c, 0);
            apply(1, CMD_WR, r, g, a, 0, 0, 0, c, 0);
            apply(1, CMD_WR, r, g, a, 0, 0, 0, c, 1);
            n_cas_sweep += 3;
          end

    // every pair of commands back to back, rank changing
    for (i = 0; i < 6; i++) for (k_i = 0; k_i < 6; k_i++) begin
      drive(1, cmd_kind_e'(1 + i), 0, $urandom%8, $urandom%4, $urandom & 18'h3FFFF, $urandom%256, $urandom%256);
      drive(1, cmd_kind_e'(1 + k_i), N_RANKS-1, $urandom%8, $urandom%4, $urandom & 18'h3FFFF, $urandom%256, $urandom%256);
    end

    // random: all kinds including the unsupported ones, with gaps
    for (i = 0; i < 45000; i++)
      drive($urandom % 5 != 0, cmd_kind_e'($urandom % 8), $urandom % N_RANKS, $urandom % 8,
            $urandom % 4, $urandom & 18'h3FFFF, $urandom % 256, $urandom % 256);

    // reset in the middle of traffic: idle at once (asynchronous), clean afterwards
    for (i = 0; i < 200; i++) begin
      drive(1, cmd_kind_e'(1 + $urandom % 6), $urandom % N_RANKS, 1, 1, 5, 6, 7);
      #($urandom % 3) mreset = 0; #1;
      e_valid = 0; check_pins();
      @(negedge mclk); check_pins();
      cmd_valid = 0; mreset = 1; @(negedge mclk); check_pins();
      drive(1, CMD_ACT, 0, 2, 3, 18'h155, 0, 0);
    end

    // packer placement for any words, one or two of them
    for (i = 0; i < 5000; i++) begin
      logic v, two; logic [13:0] a, b; int r;
      v = ($urandom % 4 != 0); two = 1'($urandom); a = 14'($urandom); b = 14'($urandom);
      r = $urandom % N_RANKS;
      k_valid = v; k_two = two; k_ca0 = a; k_ca1 = b; k_rank = RANK_W'(r);
      @(negedge mclk);
      if (k_ov !== v || k_ph !== 2'd0) fail("raw packer valid");
      if (k_cs[0] !== (v ? ~(N_RANKS'(1) << r) : {N_RANKS{1'b1}})) fail("raw packer CS phase 0");
      for (int p = 1; p < 4; p++) if (k_cs[p] !== '1) fail("raw packer CS later phase");
      if (k_ca[0] !== (v ? a : 14'h3FFF) || k_ca[1] !== (v ? a : 14'h3FFF)) fail("raw packer word 0");
      if (k_ca[2] !== ((v && two) ? b : 14'h3FFF) || k_ca[3] !== ((v && two) ? b : 14'h3FFF))
        fail("raw packer word 1 / idle tail");
      n_raw++;
    end
    k_valid = 0;

    // MRW is bit-identical to the one INIT drives (same table, same 2N placement)
    for (i = 0; i < 200; i++) begin
      int mra, op;
      mra = $urandom % 256; op = $urandom % 256;
      drive(1, CMD_MRW, 0, 0, 0, 0, mra, op);
      i_mra = 8'(mra); i_op = 8'(op); i_go = 1; #1;
      if (i_cs !== dfi_cs || i_ca !== dfi_address) fail("MRW differs from rmc_init_cmd");
      i_go = 0;
    end

    $display("N_RANKS=%0d act=%0d pre=%0d mrw=%0d mrr=%0d rd=%0d wr=%0d cas_sweep=%0d decoded=%0d back_to_back=%0d idle=%0d unsupported=%0d",
             N_RANKS, n_kind[CMD_ACT], n_kind[CMD_PRE], n_kind[CMD_MRW], n_kind[CMD_MRR],
             n_kind[CMD_RD], n_kind[CMD_WR], n_cas_sweep, n_decoded, n_b2b, n_idle, n_unsup);
    if (n_kind[CMD_ACT] < 4000 || n_kind[CMD_PRE] < 4000 || n_kind[CMD_MRW] < 4000 ||
        n_kind[CMD_MRR] < 4000 || n_kind[CMD_RD] < 4000 || n_kind[CMD_WR] < 4000 ||
        n_cas_sweep != N_RANKS * 8 * 4 * (1 << COL_W) * 3 ||
        n_b2b < 5000 || n_idle < 5000 || n_unsup < 3000)   // only REF is unsupported
      fail("coverage too low");
    if (errors == 0) $display("TEST PASSED");
    else             $display("TEST FAILED: %0d errors", errors);
    $finish;
  end

  initial begin
    #4_000_000;
    $display("TEST FAILED: timeout");
    $finish;
  end

endmodule : rmc_cmd_path_tb
