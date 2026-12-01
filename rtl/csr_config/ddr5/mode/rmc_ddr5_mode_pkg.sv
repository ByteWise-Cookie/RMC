// rmc_ddr5_mode_pkg.sv
// DDR5 (JESD79-5) mode-register shadow: the MR0..MR63 bytes the controller programs into the DRAM
// at init (via MRW). This is the DRAM-side state, NOT what the controller times against. Only the
// MRs the init sequencer writes are set; the rest default 0. Placeholder encodings - fill the exact
// op-codes from the JESD79-5 mode-register tables.

package rmc_ddr5_mode_pkg;
  import rmc_csr_types_pkg::mode_cfg_t;
  import rmc_csr_types_pkg::N_MR;

  function automatic mode_cfg_t ddr5_mode;
    for (int i = 0; i < N_MR; i++) ddr5_mode[i] = 8'h00;
    ddr5_mode[0]  = 8'h00;   // MR0  : burst length + CAS latency (CL)        TODO exact encode
    ddr5_mode[2]  = 8'h00;   // MR2  : write latency (CWL), 2N mode           TODO
    ddr5_mode[4]  = 8'h00;   // MR4  : refresh rate / refresh trip            TODO
    ddr5_mode[8]  = 8'h00;   // MR8  : read/write preamble                    TODO
    ddr5_mode[34] = 8'h00;   // MR34 : RFM required / RAAIMT                   TODO
    // TODO: ODT (MR32/33), Vref (MR10/11), DFE, duty-cycle, CA/CS training MRs.
  endfunction

endpackage : rmc_ddr5_mode_pkg
