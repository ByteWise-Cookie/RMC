// tb_util.svh
// Shared directed-testbench helpers. Each block TB includes this, counts its checks, and ends with
// $finish; a nonzero exit (via $fatal on failure summary) fails the run. Keep the TBs readable:
// one `TEST("...") banner per scenario, then `CHK(cond, "what this proves") lines under it.

`ifndef TB_UTIL_SVH
`define TB_UTIL_SVH

integer tb_tests = 0;
integer tb_fails = 0;
string  tb_cur   = "";

`define TEST(name) begin tb_cur = name; $display("\n[TEST] %s", name); end

`define CHK(cond, msg) do begin \
  tb_tests = tb_tests + 1; \
  if (cond) $display("   ok  : %s", msg); \
  else begin tb_fails = tb_fails + 1; $display("   FAIL: %s   (in: %s)", msg, tb_cur); end \
end while (0)

`define TB_SUMMARY do begin \
  $display("\n==== %0d checks, %0d failed ====", tb_tests, tb_fails); \
  if (tb_fails != 0) $fatal(1, "TB FAILED"); \
  else $display("TB PASSED"); \
end while (0)

`endif
