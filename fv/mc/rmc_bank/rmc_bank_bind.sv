// rmc_bank_bind.sv
bind rmc_bank rmc_bank_fv #(.SPTR_W (SPTR_W), .MAX_WEIGHT (MAX_WEIGHT)) u_fv (
  .*, .idle (state == IDLE), .maint (state == MAINTING));
