// rmc_cif_reqvalidator_tb.sv
// Directed TB for the pre-ROB address validator. No FV harness. req_ok = address in range, i.e. no
// sys_addr bit at or above MAP_ADDR_W is set (anything above aliases and is tagged err). len/size
// checks are a documented TODO in the RTL and are not validated here.

`include "tb_util.svh"
import rmc_cfg_pkg::*;

module rmc_cif_reqvalidator_tb;
  localparam int AW = SYS_ADDR_W;

  logic [AW-1:0] req_addr;
  logic [7:0]    req_len;
  logic [2:0]    req_size;
  logic          req_ok;

  rmc_cif_reqvalidator #(.AXI_AW(AW)) dut (
    // inputs
    .req_addr(req_addr), .req_len(req_len), .req_size(req_size),
    // outputs
    .req_ok(req_ok)
  );

  initial begin
    req_len = 0; req_size = 0;

    `TEST("address zero is in range")
      req_addr = '0; #1;
      `CHK(req_ok === 1'b1, "all-zero address decodes ok");

    `TEST("the highest in-range address is accepted")
      req_addr = '0; req_addr[MAP_ADDR_W-1] = 1'b1; #1;
      `CHK(req_ok === 1'b1, "a bit just below MAP_ADDR_W is still in range");

    `TEST("a bit at MAP_ADDR_W marks an out-of-range error")
      req_addr = '0; req_addr[MAP_ADDR_W] = 1'b1; #1;
      `CHK(req_ok === 1'b0, "the first unmapped bit aliases -> err");

    `TEST("a high address bit marks an error")
      req_addr = '0; req_addr[AW-1] = 1'b1; #1;
      `CHK(req_ok === 1'b0, "top address bit set -> out of range");

    `TEST("all-ones address is an error")
      req_addr = {AW{1'b1}}; #1;
      `CHK(req_ok === 1'b0, "every bit set is out of range");

    `TEST("len/size do not affect the address-only check (TODO in RTL)")
      req_addr = '0; req_len = 8'hFF; req_size = 3'h7; #1;
      `CHK(req_ok === 1'b1, "an in-range address stays ok regardless of len/size");

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_cif_reqvalidator_tb
