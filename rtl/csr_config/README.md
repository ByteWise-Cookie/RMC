# rtl/csr_config — RMC configuration & CSR layer

Everything the MC needs as runtime config, organised **per DDR generation, then per category**.
The *mechanism* (the APB register block that the host writes) is version-agnostic and lives at the
root; the *values* (what each timing/mode/phy field is for a given generation) live under the
version folder. Add a DDR generation by adding its folder, not by editing the mechanism.

```
csr_config/
  rmc_csr.sv              APB target: the register block the host reads/writes (version-agnostic)
  common/                 version-agnostic TYPES shared by every generation
    rmc_csr_types_pkg.sv    phy_cfg_t / mode_cfg_t / maint_cfg_t struct shapes
  ddr5/                   JESD79-5 values
    timing/   per-bank/bg/rank AC timing (tRCD, tRP, tCCD_*, tFAW, tWTR, tRFC, ...)
    phy/      gear ratio, CL/CWL, read/write preamble, DFI wrlat/rdlat, WCK
    apb/      the APB register map: base/offset of every CSR block
    mode/     DRAM mode-register (MR0..MR63) shadow default values
    maint/    refresh (tREFI/tRFC*), RFM (RAA counters), ZQ calibration config
  ddr4/                   JESD79-4 values (stubs; fill from the DDR4 AC tables)
    timing/ phy/ ...
```

## which is which
- **timing**  — the absolute AC timing the scheduler scoreboards consume (gc-relative deadlines).
  The full field set currently lives in `rtl/rtl_pkg_config/rmc_mc_timing_pkg.sv` as `rmc_timing_t`
  (groups 1-10); `ddr5/timing` re-exports the DDR5 default values from there. MIGRATION TODO: move
  the numbers physically under `ddr5/timing` and keep only the *type* in a common package, so each
  generation's timing is one file.
- **phy**     — board/PHY-facing: gear (1:1/1:2/1:4), CAS latencies, preamble, DFI command/data
  latency. Drives the phaser + DFI encoders, not the scoreboards.
- **apb**     — the register MAP only (addresses/offsets). No values; it says where each block sits
  in the APB space so `rmc_csr` can decode.
- **mode**    — the DRAM-side mode registers (MRW shadow). What gets programmed into the DRAM at
  init, not what the controller times against.
- **maint**   — refresh / RFM / ZQ scheduling config (some overlaps the timing group today; kept
  separate here because the maintenance engine owns it).

## generation selection
`rmc_cfg_pkg::DDR_GEN` (a `ddr_gen_e`) picks the active generation at elaboration, the same way
`rmc_cmd_pkg` keys its command attribute table. A per-category `*_cfg(DDR_GEN)` function returns the
right generation's values; unpopulated generations fall back with a TODO.
