// rmc_mc_wrr_arb_bind.sv
bind rmc_mc_wrr_arb rmc_mc_wrr_arb_fv #(
  .INPUT_WIDTH (INPUT_WIDTH), .WEIGHT_WIDTH (WEIGHT_WIDTH), .PRIO_WIDTH (PRIO_WIDTH),
  .PRIORITY_EN (PRIORITY_EN), .SEL_W (SEL_W), .KEY_W (KEY_W)
) u_fv (.*);
