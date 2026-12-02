// rmc_mc_dfi_ca_tb.sv
// Directed TB for the gear-1 DFI CA encoder. No FV harness exists; golden values come from the
// DDR5 Command Truth Table (JESD79-5 Table 241) as captured in the RTL. Covers the two-cycle vs
// one-cycle command protocol (ACT/RD/WR hold the bus a second beat; PRE/REF do not), the
// accept/ca_busy throttle, CS_n beat levels, Deselect when idle, and the field placement that
// distinguishes the command kinds and carries row/column onto the CA pins.

`include "tb_util.svh"

module rmc_mc_dfi_ca_tb;
  localparam int CA_W = 14, ROW_W = 18, COL_W = 11, BG_W = 3, BA_W = 2;
  localparam logic [2:0] K_NOP=3'd0, K_ACT=3'd1, K_RD=3'd2, K_WR=3'd3, K_PRE=3'd4, K_REF=3'd5;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  task automatic step(int n = 1); repeat (n) @(posedge clk); #1; endtask

  logic              cmd_valid;
  logic [2:0]        cmd_kind;
  logic [BG_W-1:0]   bg;
  logic [BA_W-1:0]   ba;
  logic [ROW_W-1:0]  row;
  logic [COL_W-1:0]  col;
  logic              dfi_cs_n;
  logic [CA_W-1:0]   dfi_address;
  logic              ca_busy, accept;

  rmc_mc_dfi_ca #(.CA_W(CA_W), .ROW_W(ROW_W), .COL_W(COL_W), .BG_W(BG_W), .BA_W(BA_W)) dut (
    // inputs
    .clk(clk), .rst_n(rst_n),
    .arb_dfi_cmd_valid(cmd_valid), .arb_dfi_cmd_kind(cmd_kind), .arb_dfi_bg(bg), .arb_dfi_ba(ba), .arb_dfi_row(row), .arb_dfi_col(col),
    // outputs
    .dfi_cs_n(dfi_cs_n), .dfi_address(dfi_address), .dfi_arb_ca_busy(ca_busy), .dfi_arb_accept(accept)
  );

  task automatic drive(input logic v, input logic [2:0] k); cmd_valid=v; cmd_kind=k; endtask

  initial begin
    cmd_valid=0; cmd_kind=K_NOP; bg=0; ba=0; row=0; col=0;
    rst_n=0; step(3); rst_n=1; step(1);

    `TEST("idle -> Deselect on the CA bus")
      drive(1'b0, K_NOP); #1;
      `CHK(dfi_cs_n === 1'b1,   "CS_n high (Deselect) when no command is valid");
      `CHK(accept  === 1'b0,    "accept low when idle");
      `CHK(ca_busy === 1'b0,    "bus not busy when idle");

    `TEST("ACT is a two-cycle command: beat0 on CS_n=L, beat1 on CS_n=H")
      bg=3'b101; ba=2'b10; row=18'h255AA;
      drive(1'b1, K_ACT); #1;
      `CHK(accept   === 1'b1,   "command accepted on the first beat");
      `CHK(dfi_cs_n === 1'b0,   "beat0 drives CS_n low");
      `CHK(dfi_address[10:8] === bg,       "beat0 CA[10:8] = bank group");
      `CHK(dfi_address[7:6]  === ba,       "beat0 CA[7:6] = bank address");
      `CHK(dfi_address[5:2]  === row[3:0], "beat0 CA[5:2] = row[3:0]");
      step(1);
      `CHK(ca_busy === 1'b1,    "second beat holds the CA bus busy");
      `CHK(accept  === 1'b0,    "no new command accepted while the bus is busy");
      `CHK(dfi_cs_n === 1'b1,   "beat1 drives CS_n high");
      `CHK(dfi_address[12:0] === row[16:4], "beat1 CA[12:0] = row[16:4]");
      `CHK(dfi_address[13]   === row[17],   "beat1 CA[13] = row[17]");
      drive(1'b0, K_NOP); step(1);
      `CHK(ca_busy === 1'b0, "bus free again the cycle after the second beat");

    `TEST("RD is two-cycle and carries the column on beat1")
      bg=3'b011; ba=2'b01; col=11'h5A3;
      drive(1'b1, K_RD); #1;
      `CHK(dfi_cs_n === 1'b0,     "RD beat0 CS_n low");
      `CHK(dfi_address[0] === 1'b1 && dfi_address[1] === 1'b0, "beat0 CA0=H CA1=L marks a column command");
      `CHK(dfi_address[4] === 1'b1, "beat0 CA4=H selects READ");
      step(1);
      `CHK(dfi_cs_n === 1'b1,     "RD beat1 CS_n high");
      `CHK(dfi_address[8:0] === col[10:2], "beat1 CA[8:0] = column C[10:2]");
      `CHK(dfi_address[10]  === 1'b1,      "beat1 CA10=H = auto-precharge off");
      drive(1'b0, K_NOP); step(1);

    `TEST("WR is two-cycle and differs from RD at the direction bit")
      drive(1'b1, K_WR); #1;
      `CHK(dfi_address[0] === 1'b1 && dfi_address[1] === 1'b0, "beat0 CA0=H CA1=L marks a column command");
      `CHK(dfi_address[4] === 1'b0, "beat0 CA4=L selects WRITE (vs RD's CA4=H)");
      step(1);
      `CHK(ca_busy === 1'b1, "WR also occupies a second beat");
      drive(1'b0, K_NOP); step(1);

    `TEST("PRE is a one-cycle command: no second beat")
      bg=3'b110; ba=2'b11;
      drive(1'b1, K_PRE); #1;
      `CHK(accept   === 1'b1, "PRE accepted");
      `CHK(dfi_cs_n === 1'b0, "PRE beat on CS_n low");
      `CHK(dfi_address[1:0] === 2'b11, "beat0 CA1:0=HH distinguishes PRE from RD/WR");
      step(1);
      `CHK(ca_busy === 1'b0, "PRE leaves the bus free the next cycle");

    `TEST("REF is one-cycle with its fixed truth-table encoding")
      drive(1'b1, K_REF); #1;
      `CHK(accept   === 1'b1, "REF accepted");
      `CHK(dfi_cs_n === 1'b0, "REF beat on CS_n low");
      `CHK(dfi_address[1:0] === 2'b11, "REF CA1:0=HH");
      `CHK(dfi_address[9]   === 1'b1,  "REF CA9=H per the truth table");
      `CHK(dfi_address[10]  === 1'b0,  "REF CA10=L per the truth table");
      step(1);
      `CHK(ca_busy === 1'b0, "REF leaves the bus free the next cycle");

    `TEST("accept/ca_busy throttle: back-to-back two-cycle commands issue every other cycle")
      drive(1'b1, K_ACT);
      #1; `CHK(accept === 1'b1 && ca_busy === 1'b0, "cycle 0: accept, bus free");
      step(1); `CHK(accept === 1'b0 && ca_busy === 1'b1, "cycle 1: second beat, no accept");
      step(1); `CHK(accept === 1'b1 && ca_busy === 1'b0, "cycle 2: next command accepted");
      step(1); `CHK(accept === 1'b0 && ca_busy === 1'b1, "cycle 3: its second beat");
      drive(1'b0, K_NOP); step(1);

    `TB_SUMMARY;
    $finish;
  end
endmodule : rmc_mc_dfi_ca_tb
