# ddr5_model — behavioral DDR5 SDRAM device model

A pin-level DDR5 SDRAM model written from **JEDEC JESD79-5**, built to sit on the
other end of the RMC controller's DFI/PHY and fail loudly when the controller
gets a timing or protocol rule wrong.

This is verification collateral. It lives outside `rtl/` and is not part of the
controller RTL.

## Status

| Stage | Scope | State |
|---|---|---|
| 1 | CA decode (Table 241), bank FSM, core timing matrix, mode registers, sparse array, DQ/DQS read+write datapath | **done** |
| 2 | Refresh management (RAA counters, MR58), power-down / self-refresh, ZQCal, CA parity + ALERT_n, initialization sequence | todo |
| 3 | On-die ECC (SEC 128b+8b), ECS scrubbing, write CRC | todo |
| 4 | Training: CA / CS, write levelling, read+write DQ training, PDA, Vref ramps, DFE, DQS-strobed capture | todo |
| 5 | DFI 5.2 PHY bridge so `rmc_top` plugs in without pin-level wiring | todo |

Every `TODO stage N` comment in the source marks the hook a later stage attaches to.

## Layout

| Path | Contents |
|---|---|
| `rtl/ddr5_pkg.sv` | Organization, command enum, CA decode, MPC opcodes, MR map, burst order |
| `rtl/ddr5_timing_pkg.sv` | Speed-bin timing tables, resolved to whole nCK at elaboration |
| `rtl/ddr5_device.sv` | The device model |
| `tb/tb_ddr5_smoke.sv` | Stage 1 smoke test: MRW / ACT / WR / RD / PRE plus a tRCD negative test |
| `sim/run.sh` | Verilator-in-podman runner |

## Running

```sh
./sim/run.sh                 # tb_ddr5_smoke
./sim/run.sh <tb_name>       # any tb/<tb_name>.sv
```

**Verilator is required — Icarus will not do.** The pinned `hdlc/iverilog` image
in this workspace rejects interfaces as module ports, has no associative arrays,
and aborts with an internal assertion on multi-dimensional unpacked arrays. The
runner uses `docker.io/verilator/verilator:latest` (5.050 at time of writing),
which handles all three. Override with `DDR5_SIM_IMAGE`.

## Configuration

Defaults are the **32 Gb x16** part from JESD79-5 Table 7 — 4 bank groups x 4
banks = 16 banks, R0~R16, C0~C9, 2 KB page, 4 GB. That is exactly the RMC anchor
in `rmc_pkg.sv` (`BG_BITS=2`, `BANK_BITS=2`, `ROW_BITS=17`, `COL_BITS=10`) and
exactly one device per channel.

For the 32-bit subchannel used in `rmc_theory/docs/datapath_busy_timing.md`,
instantiate two devices side by side.

```systemverilog
ddr5_device #(
  .DQ_BITS(16), .BG_BITS(2), .BA_BITS(2), .ROW_BITS(17), .COL_BITS(10),
  .SPEED_BIN(BIN_DDR5_4800B), .DENSITY(DEN_32G),
  .CHECK(1'b1), .VERBOSE(1'b0)
) u_dram ( ... );
```

`SPEED_BIN` also accepts `BIN_TOY_200MHZ` — the 5 ns column from
`datapath_busy_timing.md`, kept so waveforms stay readable and the
`RMC_Handoff §18` worked example still cross-checks.

## How timing is checked

Every check is an integer compare on a free-running CK counter. JEDEC states many
parameters as `max(nCK floor, ns floor)`; that `max` is resolved once, at
elaboration, in `ddr5_timing_pkg`. Nothing at runtime depends on simulator time
resolution, and the numbers the checker enforces are the same numbers the
scheduler's CSRs are loaded with.

Spacing for a two-cycle command is measured from its **first** CA cycle, per
JEDEC, not from the cycle where the model finally has all the operands.

Violations print and increment a counter; they do not stop the simulation. A
testbench decides what is fatal:

```systemverilog
if (u_dram.error_count() != 0) $fatal(1, "DRAM protocol errors");
```

Checks live in Stage 1: tRCD, tRP, tRAS, tRC, tRTP, tWR, tRRD_S/L, tFAW,
tCCD_S/L, tCCD_L_WR, tWTR_S/L, tPPD, tRTW, tRFC1/2, tRFCsb, tMRW/tMRR/tMRD, tXP,
plus CAS-to-closed-bank, ACT-to-open-bank, row/column range, RFU encodings, and
the Table 241 NOTE 11 rule that a two-cycle command with no ODT control is
abandoned if CS_n is low again on its second cycle.

## What this is not

Not a signoff model. JEDEC compliance is a claim a VIP vendor validates, not one
this repo can make. Use it for controller bring-up and regression; if the project
ever needs a compliance signoff, that is Cadence DDR5 VIP or Denali, not this.

## Sources

- JESD79-5, Tables 4-8 (addressing), 24-26 (mode registers), 241 (command truth
  table), 242/243 (burst order), 281-283 (refresh), 289-291 (MPC)
- `rmc_theory/docs/datapath_busy_timing.md` §1 — the DDR5-4800B timing column,
  already cross-checked against JESD79-5
