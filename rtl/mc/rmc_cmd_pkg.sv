// rmc_cmd_pkg.sv
// Generation-neutral command representation: what a command source (arbiter, MR driver) says it
// wants. Turning it into CA bits is the job of a generation-specific encoder.

package rmc_cmd_pkg;

  typedef enum logic [2:0] {
    CMD_NONE = 3'd0,
    CMD_ACT  = 3'd1,                          // rank, bg, ba, row
    CMD_PRE  = 3'd2,                          // rank, bg, ba   (single bank)
    CMD_MRW  = 3'd3,                          // rank, mra, mr_data
    CMD_MRR  = 3'd4,                          // rank, mra
    CMD_RD   = 3'd5,                          // rank, bg, ba, col (not issued by the core yet)
    CMD_WR   = 3'd6,                          // rank, bg, ba, col, partial (not issued yet)
    CMD_REF  = 3'd7                           // reserved: not encodable yet
  } cmd_kind_e;

endpackage : rmc_cmd_pkg
