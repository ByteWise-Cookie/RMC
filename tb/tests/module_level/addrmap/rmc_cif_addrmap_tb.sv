// rmc_cif_addrmap_tb.sv
// Directed TB for the programmable address map. No FV harness. The decode is a pure per-destination
// bit permutation: dec[b] = sys_addr[addr_map[b]], sliced as offset | ch | daddr (LSB->MSB). The TB
// drives the default map (rmc_cfg_pkg::default_addr_map) and a custom map, computes the expected
// permutation the same way, and checks offset/ch/daddr against it.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_addrmap_tb;
  localparam int AW = SYS_ADDR_W;

  logic [AW-1:0]                 sys_addr;
  logic [DEC_W-1:0][MAP_SEL_W-1:0] addr_map;
  logic [DADDR_W-1:0]            daddr;
  logic [CH_W-1:0]               ch;
  logic [PKT_OFF_W-1:0]          offset;

  rmc_cif_addrmap #(.AXI_AW(AW), .DADDR_W(DADDR_W)) dut (
    // inputs
    .sys_addr(sys_addr), .addr_map(addr_map),
    // outputs
    .daddr(daddr), .ch(ch), .offset(offset)
  );

  // reference decode, same rule as the DUT
  function automatic logic [DEC_W-1:0] ref_dec(input logic [AW-1:0] a,
                                               input logic [DEC_W-1:0][MAP_SEL_W-1:0] m);
    logic [DEC_W-1:0] d;
    for (int b = 0; b < DEC_W; b++) d[b] = a[m[b]];
    return d;
  endfunction

  logic [DEC_W-1:0] ed;

  task automatic check_against_map(input logic [AW-1:0] a, input string tag);
    sys_addr = a;
    ed = ref_dec(a, addr_map);
    #1;
    `CHK(offset === ed[PKT_OFF_W-1:0],                 {tag, ": offset slice matches the permutation"});
    `CHK(ch     === ed[PKT_OFF_W +: CH_W],             {tag, ": ch slice matches the permutation"});
    `CHK(daddr  === ed[PKT_OFF_W + CH_W +: DADDR_W],   {tag, ": daddr slice matches the permutation"});
  endtask

  initial begin
    addr_map = default_addr_map();

    `TEST("default map: offset is the low byte-in-packet bits of sys_addr")
      sys_addr = '0; sys_addr[PKT_OFF_W-1:0] = PKT_OFF_W'(6'h2D); #1;
      `CHK(offset === 6'h2D, "offset = sys_addr[PKT_OFF_W-1:0] under the default map");

    `TEST("default map: ch is the channel-interleave bit above the offset")
      sys_addr = '0; sys_addr[CH_POS +: CH_W] = CH_W'(1); #1;
      `CHK(ch === CH_W'(1), "ch picks sys_addr[CH_POS +: CH_W]");

    `TEST("default map reproduces the STAGE-24 permutation on assorted addresses")
      sys_addr = 48'h0000_0000_0000; check_against_map(sys_addr, "zero");
      sys_addr = 48'h0000_DEAD_BEEF; check_against_map(sys_addr, "beef");
      sys_addr = 48'h1234_5678_9ABC; check_against_map(sys_addr, "mix");
      sys_addr = {AW{1'b1}};         check_against_map(sys_addr, "ones");

    `TEST("a custom map re-routes a destination bit to a chosen source bit")
      // route every decoded bit to source bit 7; a 1 there lights all decoded bits, a 0 clears them
      for (int b = 0; b < DEC_W; b++) addr_map[b] = MAP_SEL_W'(7);
      sys_addr = '0; sys_addr[7] = 1'b1; #1;
      `CHK(offset === {PKT_OFF_W{1'b1}}, "all offset bits follow source bit 7 = 1");
      `CHK(daddr  === {DADDR_W{1'b1}},   "all daddr bits follow source bit 7 = 1");
      sys_addr[7] = 1'b0; #1;
      `CHK(offset === '0 && daddr === '0, "all decoded bits clear when source bit 7 = 0");

    `TEST("custom map: an arbitrary permutation still matches the reference decode")
      for (int b = 0; b < DEC_W; b++) addr_map[b] = MAP_SEL_W'((b * 3 + 1) % AW);
      check_against_map(48'h0F0F_0F0F_0F0F, "perm");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_addrmap_tb
