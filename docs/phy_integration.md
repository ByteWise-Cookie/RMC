# PHY integration: MC DFI output → DDR5 PHY bridge `dfi_if`

Design note. Maps the adapter needed to connect the RMC MC's DFI command output
to the behavioral DDR5 PHY bridge (`dfi_ddr5_phy` + `dfi_if`) that lives in the
DDR5 model repo, and scopes the integration work. No RTL is changed by this
document.

Two repos:

- **MC (impl):** `Work_libs/rtls/RMC`, branch `mc-fv`. Emits DFI from
  `rtl/mc/rmc_mc_top.sv` → `rtl/mc/rmc_mc_dfi_ca.sv`, fed by
  `rtl/mc/rmc_mc_rank_d_abr.sv`. Geometry in `rtl/rtl_pkg_config/rmc_cfg_pkg.sv`,
  command set in `rtl/rtl_pkg_config/rmc_cmd_pkg.sv`.
- **PHY + device (verif):** `~/Documents/rmc`, branch `ddr5-model`, under
  `verif/ddr5_model/rtl/` (`dfi_if.sv`, `dfi_pkg.sv`, `dfi_ddr5_phy.sv`,
  `ddr5_device.sv`), reference usage in `tb/tb_dfi_smoke.sv`.

---

## 1. `dfi_if` signal map (what the bridge consumes)

`dfi_if #(G, DQ_BITS, CA_W, N_CS)` — `G` = gear (dfi_clk:tCK = 1/2/4), per-phase
fields are packed, phase *N* of a *W*-bit field at `[N*W +: W]`. Derived:
`PH_DATA_W = 2*DQ_BITS` (2 UI per tCK), `PH_MASK_W = 2*(DQ_BITS/8)`. The MC drives
the `ctrl` modport; the PHY drives `phy`.

| Signal | Width | Dir (ctrl) | Per-phase | Notes |
|---|---|---|---|---|
| `dfi_clk` | 1 | in | — | **PHY-sourced.** The bridge owns the PLL and hands the controller its clock. |
| `address` | `G*CA_W` | out | yes | **Pre-encoded CA[13:0]** per phase. Bridge drives it straight to the CA pins — it does *not* re-encode. |
| `cs` | `G*N_CS` | out | yes | **Active HIGH** per DFI 5.x. Bridge forms `CS_n = ~(|cs[phase])`. |
| `act_n` | `G` | out | yes | DDR4 legacy, unused for DDR5. |
| `cke` | `G` | out | yes | Accepted and ignored (DDR5 has no CKE ball). |
| `odt` | `G` | out | yes | Accepted and ignored (ODT is MR-controlled in DDR5). |
| `parity_in` | `G` | out | yes | No CA-parity in DDR5; unused. |
| `reset_n` | 1 | out | — | Drives `RESET_n` pin. |
| `dram_clk_disable` | 1 | out | — | Unused by model. |
| `wrdata_en` | `G` | out | yes | One enable bit per phase. |
| `wrdata` | `G*PH_DATA_W` | out | yes | 2 beats × DQ_BITS per phase. |
| `wrdata_mask` | `G*PH_MASK_W` | out | yes | DM per byte-lane per beat; 1 = **unmasked** at the pin (bridge drives `DM_n = ~mask`). |
| `wrdata_cs` | `G*N_CS` | out | yes | Per-rank write targeting. |
| `rddata_en` | `G` | out | yes | Opens the capture window. |
| `rddata` | `G*PH_DATA_W` | in | yes | Returned 2 beats × DQ_BITS per phase. |
| `rddata_valid` | `G` | in | yes | Mirrors `rddata_en` through the capture pipe. |
| `rddata_cs` | `G*N_CS` | in | yes | Per-rank return tag (model ties to 0; TODO when `N_CS>1`). |
| `init_start` | 1 | out | — | Handshake to init FSM. |
| `init_complete` | 1 | in | — | High `INIT_CK` tCK after `init_start`. |
| `ctrlupd_req / _ack` | 1 / 1 | out / in | — | Controller-initiated update; model acks next cycle. |
| `phyupd_req / _ack` | 1 / 1 | in / out | — | PHY-initiated (model drives via task). |
| `phyupd_type` | 2 | in | — | — |
| `phymstr_req / _ack` | 1 / 1 | in / out | — | — |
| `error` | 1 | in | — | Model raises on fabric bug. |
| `error_info` | 4 | in | — | e.g. `ERR_MULTI_CS` = >1 rank selected in a phase. |

**Latency exports** (not in `dfi_if`; separate `dfi_ddr5_phy` output ports, in
dfi_clk cycles for phase 0): `t_phy_wrlat = WL/G − 2`, `t_rddata_en = RL/G`,
`t_phy_rdlat = RL/G + 2`. RL/WL are MR0 state → the init FSM calls
`u_phy.set_latency(rl,wl)` and the controller reloads its `t_phy_*` CSRs from
these. When `WL%G`/`RL%G` ≠ 0 the launch must add `dfi_pkg::lat_phase()` on top of
the cycle count (moot at gear-1, where the remainder is always 0).

**Device/PHY pin side (for sizing):** `dfi_ddr5_phy #(G, DQ_BITS, N_CS, TCK_PS,
INIT_CK, RL_INIT, WL_INIT)` drives `CK_t/CK_c, CS_n, CA[CA_BITS-1:0], RESET_n,
DQ[DQ_BITS-1:0], DQS_t/c, DM_n`. `CA_BITS = 14` (`ddr5_pkg`). Default instance is a
single **x16, N_CS=1** device (`TCK_PS=416.7` ⇒ DDR5-4800B).

---

## 2. The MC's current DFI output

The L3 CA-mux winner is arbitrated across ranks by `rmc_mc_rank_d_abr` into a
command bundle slot 0 (`{vld0, kind0 (cmd_e), rank0, bank0, row0, col0}`; slot 1 is
1:4 co-issue, unused at gear-1). `rmc_mc_top` maps `cmd_e → KIND_*` and feeds the
single shared `rmc_mc_dfi_ca` encoder. That encoder produces, **gear-1 only**, one
CA command phase per mclk:

| MC output (`rmc_mc_top`) | Width | Meaning |
|---|---|---|
| `dfi_cs_n[N_RANKS]` | 1 each | **Active LOW.** Shared-bus routing: only the winner rank's `CS_n` is asserted, all others held high. |
| `dfi_address[N_RANKS][CA_W]` | 14 each | Same encoded `CA[13:0]` **broadcast** to every rank. |

Internally `rmc_mc_dfi_ca` drives one shared `{dfi_cs_n, dfi_address[13:0]}` pair
plus `dfi_arb_ca_busy` / `dfi_arb_accept` back to the arbiter. ACT/RD/WR are
2-cycle (beat 0 on `CS_n=L`, beat 1 on `CS_n=H`); PRE/REF are 1-cycle; `ca_busy`
stalls the next issue during beat 1. CA bit layout is hand-built per JESD79-5
Table 241 in `enc_cyc0`/`enc_cyc1` with fixed pins (CID=0, AP=H, BL=H/BL16,
WR_Partial=H, RIR=1x).

**What the MC does NOT drive today:** no `wrdata*`, no `rddata*` (no data path at
all — `dq_free` is a `1'b1` stub, `bank_arb_idx`/`bank_arb_sptr` slot tags are
produced but unconsumed), no `reset_n`/`init_start`/update/error handshakes, no
MRW/MPC/ZQCAL commands (the `cmd_e` enum has them; the `rmc_mc_dfi_ca` `KIND_*`
decode covers only NOP/ACT/RD/WR/PRE/REF). Gear fixed at `2'b00` (1:1).

---

## 3. The adapter

### 3.1 Correcting the premise: the bridge does NOT re-encode CA

The worry was that `rmc_mc_dfi_ca` already encodes CA while `dfi_ddr5_phy` expects
"standard DFI command fields" and does its own CA encode — a double-encode
conflict. **It does not exist.** `dfi_ddr5_phy` latches `dfi.address` and drives it
straight to the `CA` pins (`ca_pin <= ca_src[nph*CA_BITS +: CA_BITS]`); there is no
command field, no encoder in the bridge. `dfi_if` carries `address` (= the raw CA
bus) and `cs`, nothing more. CA encoding in this stack is done **upstream of the
interface** — by the testbench today (`ddr5_pkg::enc_act1/enc_cas1/...`), by our
`rmc_mc_dfi_ca` tomorrow. Both sides are already "pre-encoded CA" designs, so they
are architecturally compatible.

The real risk is therefore **two independent encoders for the same Table 241**: our
`rmc_mc_dfi_ca.enc_cyc0/1` vs the device's reference `ddr5_pkg.enc_*` (which the
device decoder is validated against). A bit-level spot check was done for this
note:

- **ACT** `enc_cyc0` ↔ `enc_act1`: match. `{CA1,CA0}=00`, `CA[5:2]=R[3:0]`,
  `CA[7:6]=BA`, `CA[10:8]=BG`. `enc_cyc1` ↔ `enc_act2`: `CA[12:0]=R[16:4]` match
  (our extra `CA13=R17` is benign for the model's 17-bit row).
- **RD** `enc_cyc0` ↔ `enc_cas1(is_rd=1)`: match. `{CA0..CA5}=1,0,1,1,1,1`,
  `BA@[7:6]`, `BG@[10:8]`. `enc_cyc1` ↔ `enc_cas2`: `CA[8:0]=C[10:2]`, `CA10=AP(H)`
  match.
- **WR** `enc_cyc0` ↔ `enc_cas1(is_rd=0)`: match (`CA4=0`). `enc_cyc1`: `CA[8:1]=
  C[10:3]`, `CA10=AP(H)`, `CA11=WR_Partial(H)` match.

So the encoders agree on the datapath commands — which de-risks keeping ours.

### 3.2 The actual gaps to bridge

| Gap | MC side | `dfi_if` side | Adapter |
|---|---|---|---|
| CS polarity | `dfi_cs_n` active LOW, per rank | `cs` active HIGH, per phase/rank | invert: `cs[rank] = ~dfi_cs_n[rank]` |
| CS width / ranks | `[N_RANKS]` one-hot winner | `[G*N_CS]`, needs `N_CS = N_RANKS` | instance `N_CS=2`; map winner rank → its `cs` bit |
| Address fan-out | `dfi_address[N_RANKS][14]` broadcast | `address[G*CA_W]` single CA bus | drop the per-rank replication; drive the one shared `CA` into `address[0 +: CA_W]` (phase 0 at gear-1) |
| Clock source | MC assumes it owns `mclk` | PHY **produces** `dfi_clk` | at gear-1 `dfi_clk = CK`; feed PHY's `dfi_clk` as the MC's `mclk` (or mesochronous 1:1) |
| Init / MR path | none | bridge needs real JESD79-5 bring-up before it accepts traffic | **new** MC init sequencer (see §5) — the single largest functional gap |
| Data path | none | `wrdata*` / `rddata*` | **new** data fabric (see §4) |

### 3.3 Options and recommendation

- **Option A — drop `rmc_mc_dfi_ca`, re-encode CA with `ddr5_pkg::enc_*`.**
  Guarantees bit-match by construction (one encoder). But it couples the MC RTL to
  a verification package in another repo, pulls the model's package into synthesis,
  and throws away a generation-agnostic controller block. Rejected for product RTL.

- **Option B — keep `rmc_mc_dfi_ca`, add a thin packing/pin adapter, lock
  equivalence in sim.** The bridge is already a transparent CA conduit, so no
  "thinner pin-level PHY" is needed — `dfi_ddr5_phy` *is* that thin PHY. The adapter
  is the §3.2 glue (CS invert + width, address de-fan-out, clock) plus the data
  fabric. Equivalence to Table 241 is held by an assertion/scoreboard in
  `tb_dfi_smoke` that compares our encoded CA against `ddr5_pkg::enc_*`, and by the
  device decoder failing loudly on any drift.

**Recommendation: Option B.** The encoders already agree on ACT/RD/WR; our encoder
is the real controller artifact and stays. Keep `ddr5_pkg::enc_*` as the *golden
reference in verification only*, never in the datapath. The adapter is a small
wrapper, not a rewrite.

### 3.4 Geometry / width reconcile

- **Ranks:** instance the bridge/device with `N_CS = N_RANKS = 2` (default is 1).
  With two ranks sharing one physical DQ bus, `ERR_MULTI_CS` becomes live — the
  arbiter's one-hot winner guarantees ≤1 CS per phase, which is already true.
- **Data width:** MC line = `PKT_BYTES = 64 B`, `DDR_CHANNEL_W = 2*DQ_W = 64 b`/cyc.
  `dfi_if` at `DQ_BITS=16` carries `PH_DATA_W = 32 b`/phase; at `DQ_BITS=32` it
  carries 64 b/phase = matches `DDR_CHANNEL_W`. So instance the bridge/device as
  **x32** (one `DQ_BITS=32` instance, or two x16 side-by-side as the model README
  describes). A 64 B line is then 8 dfi cycles × 64 b at gear-1.
- **Gear:** both sides do 1:1. `dfi_if G` defaults to 2 but is parametric; our MC is
  gear-1 only (`csr_dabr_gear_cfg=2'b00`). **Start at `G=1`** (`dfi_clk = CK`,
  `lat_phase ≡ 0`, one phase per cycle). Multi-gear is a later, separate change on
  both sides.
- **Column:** `rmc_mc_dfi_ca` is instanced with `COL_W=11`; `cfg_pkg COL_W=10`.
  Harmless (zero-fill), but pin to the device's `COL_BITS` when instancing.

---

## 4. Data-path requirement

At `G=1`, per dfi cycle the MC data fabric must drive / consume (`N_CS=N_RANKS`,
`PH_DATA_W=2*DQ_BITS`, `PH_MASK_W=2*(DQ_BITS/8)`):

| `dfi_if` field | Dir | Driven/consumed by | Ties to |
|---|---|---|---|
| `wrdata_en[0]` | out | write launch aligner | asserted `t_phy_wrlat` (+`lat_phase`) dfi cycles after the WR CA cycle |
| `wrdata[PH_DATA_W-1:0]` | out | WD-SRAM read port | line fetched by the WR's **slot tag** (`bank_arb_idx`/`bank_arb_sptr`), serialized 64 B → 8 beats |
| `wrdata_mask[PH_MASK_W-1:0]` | out | WD-SRAM byte-enable | per-byte DM; 1 = unmasked |
| `wrdata_cs[N_CS-1:0]` | out | launch aligner | = the WR's winner rank |
| `rddata_en[0]` | out | read capture aligner | asserted `t_rddata_en` dfi cycles after the RD CA cycle |
| `rddata[PH_DATA_W-1:0]` | in | RD-SRAM write port | lands `t_phy_rdlat` after the RD; written to the slot tag carried through a matched delay line |
| `rddata_valid[0]` | in | capture collector | gates the RD-SRAM write; collector reassembles 8 beats → 64 B line |
| `rddata_cs[N_CS-1:0]` | in | return demux | per-rank return tag (model ties 0 until `N_CS>1` tagging lands) |

Mechanism (mirrors `tb_dfi_smoke`'s `dfi_write_burst`/`dfi_read_burst` and the
`dfi_pkg` latency math, but driven from the SRAMs instead of a pattern array):

1. On CAS issue (`dabr_phsr_kind0 ∈ {RD,WR}`), capture the bundle's slot tag + rank
   into a small scoreboard keyed by delay.
2. **Write:** wait `t_phy_wrlat` dfi cycles, read the WD-SRAM slot, drive
   `wrdata/wrdata_en/wrdata_mask/wrdata_cs` for `ceil(BL/2/G)` = 8 cycles (G=1).
3. **Read:** wait `t_rddata_en`, hold `rddata_en` for 8 cycles; `t_phy_rdlat`
   later, push `rddata` beats (on `rddata_valid`) into the RD-SRAM at the matched
   slot; retire when the line is whole.
4. **DQ occupancy:** this is what finally replaces the `dq_free=1'b1` stub in
   `rmc_mc_rank_d_abr` — the shared DQ bus allows one burst per `tCCD_S`, so
   `dq_free` becomes a real cross-rank occupancy counter.

The sizing is already provisioned: `CFG_N_WDB`/`CFG_N_RDB` = `LINE_BUDGET` per
channel, slot widths `CFG_WD_SLOT_W`/`CFG_RD_SLOT_W` in `rmc_cfg_pkg`.

---

## 5. Task breakdown (TODOs)

Three gaps, sequenced. (ii) unblocks a real smoke; (i) unblocks real bandwidth;
(iii) is the plumbing that lets the existing perf harness measure it.

### (i) MC data-path fabric  — *large*

- **Touches:** new `rtl/mc/` data-fabric block(s) (WD-SRAM/RD-SRAM read/write
  ports, launch/capture aligners, slot-tag scoreboard, DQ occupancy counter);
  `rmc_mc_top` to surface `wrdata*`/`rddata*`; `rmc_mc_rank_d_abr.dq_free` becomes
  real; consumes `bank_arb_idx`/`bank_arb_sptr`.
- **Depends on:** §4 field list; the `t_phy_*` latency values (from the bridge or
  CSR). Independent of (ii)/(iii) for design, but needs (ii) to test end-to-end.
- **Size:** largest of the three — new SRAMs, two aligners, delay matching,
  occupancy tracking.
- **First step:** add the `wrdata*`/`rddata*` ports to `rmc_mc_top` and a
  write-only launch aligner driven by the slot tag; prove one WR burst lands at
  `t_phy_wrlat` against the model.

### (ii) DFI reconcile / adapter  — *small–medium*

- **Touches:** a new thin `rmc_mc_dfi_adapter` (or wiring inside the integration
  wrapper): CS invert + `N_CS=N_RANKS` mapping, address de-fan-out to one CA bus,
  `dfi_clk` as the gear-1 MC clock, tie-offs for `cke/odt/parity_in/act_n`; bring
  up `reset_n`/`init_start`; **new MC init sequencer** issuing Set-1N → DLL reset →
  ZQCal Start/Latch → MRW MR0 (the device refuses traffic until this runs, and
  `rmc_mc_dfi_ca` cannot encode MRW/MPC today — this is the real functional gap, not
  the pin glue).
- **Depends on:** the §3.4 geometry decisions (`N_CS=2`, `DQ_BITS=32`, `G=1`).
- **Size:** pin glue is trivial; the init/MR sequencer and the MRW/MPC encoding are
  the bulk.
- **First step:** add a `tb_dfi_smoke`-style equivalence assertion comparing
  `rmc_mc_dfi_ca` CA output to `ddr5_pkg::enc_*` for ACT/RD/WR/PRE/REF; then stand
  up the init sequencer so `init_complete` asserts.

### (iii) Branch / build-flow reconcile  — *small*

- **Touches:** the perf/trace flow (`verif/mc_trace/Makefile`, `mc_perf_top.sv`,
  `sim_main.cpp`). Decide: vendor `verif/ddr5_model/` into the RMC repo's build, or
  point the harness source list at `~/Documents/rmc/verif/ddr5_model/rtl`. The DDR5
  model is Verilator-only (interfaces-as-ports, assoc arrays) — matches the harness
  toolchain.
- **Depends on:** (i) and (ii) existing enough to elaborate together.
- **Size:** small — source-list + wrapper, no new logic.
- **First step:** extend `mc_perf_top` into (or beside) a wrapper that instances
  `rmc_mc_top` + adapter + `dfi_ddr5_phy` + `ddr5_device`, replacing the C++
  CA-decode stub with the real bridge; keep the refresh-free segmenting until the
  maint/refresh RTL deadlock (flagged in `PLAN.md`) is fixed.

### How this lands real DQ-bound bandwidth (25.6 vs 51.2)

Today the harness derives "bandwidth" from the **CAS issue rate** on the shared CA
bus: per-rank peak = one 64 B line / `tCCD_S=8` nCK × 3.2 GHz = **25.6 GB/s**, and
it reports the shared-bus aggregate as `N_RANKS × 25.6 = 51.2 GB/s`. That 51.2 is a
**command-path fiction**: both ranks share **one physical DQ bus**, so the x32
channel can move only one BL16 line per `tCCD_S` regardless of how many ranks the CA
bus commands. The real DQ-bound ceiling is **25.6 GB/s per channel** — a single rank
streaming row-hits already saturates DQ.

Wiring the data fabric (i) through the real bridge (ii)/(iii) makes this
measurable instead of asserted: `rddata_valid`/`wrdata_en` beats are counted at the
DFI data interface, the `dq_free` occupancy counter enforces the one-burst-per-
`tCCD_S` DQ limit across ranks, and the reported number collapses from the 51.2
command-path aggregate to the ~25.6 DQ-bound truth (minus refresh). That is the
headline the integration exists to produce.
