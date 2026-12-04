// rmc_mc_data_fabric.sv
// Moves bulk data between this channel's data SRAMs and the DFI data bus. One mc_top is one
// channel, so there is a single WD-SRAM and a single RD-SRAM here; chan is constant (implicit).
// The MC core hands over only {rob_index, slot} per accepted CAS; this block does the bytes.
// WR: WL cycles after a WR CAS, read WD-SRAM[slot], serialize onto dfi wrdata.
// RD: RL cycles after a RD CAS, deserialize dfi rddata, write RD-SRAM[slot].
// Gear-1: one phase/cycle, BL16 = 8 dfi cycles, WL/RL line is an integer cycle shift (phase term
// is 0 at G=1). SRAM read is sync RD_LAT=1; data stability comes from the req/compl pointer
// crossing, the data itself is never synchronised.

import rmc_cfg_pkg::*;

module rmc_mc_data_fabric #(
  parameter int G         = 1,
  parameter int DQ_BITS   = rmc_cfg_pkg::DQ_W,
  parameter int N_RANKS   = rmc_cfg_pkg::N_RANKS,
  parameter int ROB_IDX_W = CFG_ROB_IDX_W,
  parameter int SLOT_W    = CFG_SLOT_W,

  localparam int PH_DATA_W = 2 * DQ_BITS,                 // one phase = one tCK = 2 UI
  localparam int PH_MASK_W = 2 * (DQ_BITS/8),
  localparam int LINE_W    = rmc_cfg_pkg::PKT_BYTES * 8,  // 64 B SRAM line = 512 b
  localparam int N_CS      = N_RANKS,
  localparam int LAT_W     = 8                            // WL/RL in dfi cycles (gear-1)
)(
  input  logic dfi_clk,
  input  logic dfi_rst_n,                                 // at G=1 dfi_clk is 1:1 with mclk

  // CAS commit from the MC core (L3 grant / dfi_ca accept): one per accepted RD/WR
  input  logic                 mc_fab_cas_valid,
  input  logic                 mc_fab_is_read,            // 1 = RD, 0 = WR
  input  logic [ROB_IDX_W-1:0] mc_fab_rob_idx,            // completion tag, opaque (resp path)
  input  logic [SLOT_W-1:0]    mc_fab_slot,               // data-SRAM slot pointer

  // launch latencies from the timing CSR / PHY (dfi cycles, gear-1 integer)
  input  logic [LAT_W-1:0]     csr_fab_t_wrlat,           // WL/G
  input  logic [LAT_W-1:0]     csr_fab_t_rdlat,           // RL/G

  // WD-SRAM read port (CIF writes the data, fabric reads it)
  output logic              fab_wds_re,
  output logic [SLOT_W-1:0] fab_wds_raddr,
  input  logic [LINE_W-1:0] wds_fab_rdata,

  // RD-SRAM write port (fabric writes, CIF drains via r_resp)
  output logic              fab_rds_we,
  output logic [SLOT_W-1:0] fab_rds_waddr,
  output logic [LINE_W-1:0] fab_rds_wdata,

  // DFI write-data to the PHY
  output logic [G-1:0]              fab_dfi_wrdata_en,
  output logic [G*PH_DATA_W-1:0]    fab_dfi_wrdata,
  output logic [G*PH_MASK_W-1:0]    fab_dfi_wrdata_mask,
  output logic [G*N_CS-1:0]         fab_dfi_wrdata_cs,

  // DFI read-data from the PHY (fabric drives the capture enable)
  output logic [G-1:0]              fab_dfi_rddata_en,
  input  logic [G*PH_DATA_W-1:0]    dfi_fab_rddata,
  input  logic [G-1:0]              dfi_fab_rddata_valid,
  input  logic [G*N_CS-1:0]         dfi_fab_rddata_cs,

  // completion to the CIF ROBs (through the compl async FIFO)
  output logic                 fab_cmpl_valid,
  output logic                 fab_cmpl_is_read,
  output logic [ROB_IDX_W-1:0] fab_cmpl_rob_idx,
  output logic [1:0]           fab_cmpl_status            // 00 OKAY / 10 SLVERR
);

  // TODO: WL/RL delay lines; WD-SRAM read + serialise onto wrdata; rddata capture + deserialise
  // + RD-SRAM write; completion generation. No logic yet.

endmodule : rmc_mc_data_fabric
