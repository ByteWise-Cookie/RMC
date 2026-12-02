# RMC Buffer Sizing — Analytic Depths per DDR Generation

**Scope:** every FIFO, reorder buffer and data SRAM in the RMC datapath (CIF + MC), sized
analytically per DDR generation. Knobs and their derived depths live in
`rtl/rtl_pkg_config/rmc_cfg_pkg.sv`; the CIF integration defaults are in `rtl/cif/rmc_cif.sv`;
the MC packet tag/slot widths follow the same single source.

## Sizing principle

No internal MC/CIF queue may backpressure the AXI client before a *genuine downstream limit*
does. The only legal sources of client backpressure are DRAM throughput and refresh/maintenance
(tRFC/RFM) stalls. Therefore every buffer is sized to satisfy, in its natural unit:

- **(a) bandwidth-delay product (BDP):** cover the full round-trip latency at the peak line
  issue rate, so the command pipeline never drains and the DRAM data bus stays 100% busy;
- **(b) refresh absorption:** hold the lines produced at peak during one worst-case tRFC
  all-bank refresh blackout, so a refresh never propagates backpressure upstream.

Each depth below is `max`/`sum` of the binding constraint(s), derived from JEDEC timing and the
datapath — never a round number.

## Assumptions (stated; see edge cases)

1. **Speed bins / density.** DDR5 build → **DDR5-6400, 16 Gb** (the bin the timing package
   already encodes: `t_rfc1=1312`, `t_refi=12480`, `t_rcd=46`, `t_ccd_s=8`). DDR4 build →
   **DDR4-3200, 8 Gb** (representative DDR4-3200 density). Both are compile-time selected by
   `rmc_cfg_pkg::DDR_GEN`; one generation per build.
2. **Clock / gearing.** The MC is gear-1 today (memory note *RMC MC scheduler build*), so
   `1 mclk = 1 nCK` and all nCK timings equal mclk cycles. DDR5-6400 `tCK = 0.3125 ns`,
   DDR4-3200 `tCK = 0.625 ns`.
3. **Line = 64 B** (one AXI beat = one DRAM CAS): `PKT_BYTES = BL*DQ_W/8 = 64` for both gens
   (DDR5 BL16×32b subchannel; DDR4 BL8×64b). So `MAX_REQ_PKTS = 4 KB / 64 B = 64` is
   gen-independent.
4. **Peak line rate = 1 line / tCCD_S** (`tCCD_S = BL/2`): the DQ bus is busy BL/2 nCK per CAS,
   so back-to-back different-bank-group CAS saturate it at one 64 B line every tCCD_S nCK.
5. **Round-trip latency `L_rt` (read, row-miss)** is an **assumption** — the DFI/PHY update and
   fabric are stubbed (`upd_valid=0`, DFI accept tied). Budget = `tRCD + CL + BL/2 + PHY_rt +
   CDC_rt + CIF_pipe`. The PHY leg is estimated (~12 ns); refresh dominates the line budget by
   ~8×, so this estimate is non-critical to the result.

## Timing inputs (nCK unless noted)

| quantity | DDR4-3200 (8 Gb) | DDR5-6400 (16 Gb) | source |
|----------|------------------|-------------------|--------|
| `tCK` | 0.625 ns | 0.3125 ns | data rate / 2 |
| `BL` | 8 | 16 | JESD79-4 / JESD79-5 |
| `tCCD_S = BL/2` | 4 | 8 | peak CAS cadence |
| `tRCD` | 22 (13.75 ns) | 46 (14.4 ns) | AC timing table |
| `CL` (tAA) | 22 | 48 | AC timing table |
| `tRFC1` (all-bank refresh) | 560 (350 ns) | 1312 (410 ns) | JESD79-4 / JESD79-5 refresh table |
| `tREFI` (1×) | 12480 (7.8 µs) | 12480 (3.9 µs) | refresh table |
| refresh duty `tRFC/tREFI` | 4.5 % | 10.5 % | — |
| `L_rt` (assumed) | 86 | 160 | assumption (see #5) |

`L_rt` breakdown — DDR5: `46(tRCD)+48(CL)+8(BL/2)+40(PHY)+8(CDC)+10(CIF)=160`;
DDR4: `22+22+4+20(PHY)+8(CDC)+10(CIF)=86`.

## Derived line budget (per channel)

```
REFRESH_LINES  = tRFC1 / tCCD_S                        # lines produced at peak during one tRFC
BW_DELAY_LINES = ceil(L_rt / tCCD_S)                   # lines in flight over one round trip
LINE_BUDGET    = REFRESH_LINES + BW_DELAY_LINES        # per-channel line-holding depth
```

| | DDR4-3200 | DDR5-6400 |
|--|-----------|-----------|
| `REFRESH_LINES` | 560/4 = **140** | 1312/8 = **164** |
| `BW_DELAY_LINES` | ⌈86/4⌉ = **22** | ⌈160/8⌉ = **20** |
| `LINE_BUDGET` | **162** | **184** |

## Master sizing table

Columns are the derived depth per generation (current build = DDR5). "old" is the depth before
this change.

| buffer | RTL location (knob) | DDR4-3200 | DDR5-6400 | old | governing constraint |
|--------|---------------------|-----------|-----------|-----|----------------------|
| RD-SRAM slots / channel | `rmc_cif` `N_RDB` → `rmc_sram`/`rmc_cif_frptr`/`rrob`/`r_resp` (`CFG_N_RDB`) | 162 | **184** | 64 | refresh + BDP, in lines |
| WD-SRAM slots / channel | `rmc_cif` `N_WDB` → `rmc_sram`/`frptr`/`w_pkt_gen` (`CFG_N_WDB`) | 162 | **184** | 64 | refresh + BDP, in lines |
| read ROB depth | `rmc_cif_rrob.ROB_DEPTH` via `rmc_cif` (`CFG_ROB_DEPTH`) | 64 | **64** | 32 | N_CH × BDP (requests), pow2 |
| write ROB depth | `rmc_cif_wrob.ROB_DEPTH` via `rmc_cif` (`CFG_ROB_DEPTH`) | 64 | **64** | 32 | N_CH × BDP (requests), pow2 |
| AW request buffer | `rmc_cif_aw_reqbuf.DEPTH` (`CFG_AW_REQBUF_DEPTH`) | 64 | **64** | 32 | ≥ ROB depth (never fills first) |
| W-data FIFO | `rmc_cif_w_data_fifo.DEPTH` (`CFG_W_DATA_FIFO_DEPTH`) | 8 | 8 | 8 | write front-end decoupling |
| async req FIFO / ch / dir | `rmc_async_fifo.DEPTH` (`CFG_ASYNC_REQ_DEPTH`) | 32 | 32 | n/a | BDP (pkts) + CDC slack, pow2 |
| async cmpl FIFO / ch / dir | `rmc_async_fifo.DEPTH` (`CFG_ASYNC_CMPL_DEPTH`) | 32 | 32 | n/a | BDP (pkts) + CDC slack, pow2 |
| MC scheduler TCAM / dir / rank | `rmc_mc_packet_tcam.DEPTH` = `PKTS_PER_RANK` | 16 | 16 | 16 | per-rank BDP (= 1 max-req / rank) |
| per-bank `cas_fifo` | `rmc_bank.Q_DEPTH` = `BANK_Q_DEPTH` = `P_MAX` | 4 | 4 | 4 | interleave row-hit train |
| per-bank `row_miss_fifo` | `rmc_bank.Q_DEPTH` = `BANK_Q_DEPTH` = `P_MAX` | 4 | 4 | 4 | interleave row-hit train |
| lines per request | `rmc_cfg_pkg.MAX_REQ_PKTS` | 64 | 64 | 64 | architectural (4 KB / 64 B) |
| rob_idx tag width (derived) | `CFG_ROB_IDX_W` = ⌈log2 ROB_DEPTH⌉ | 6 | 6 | 5 | follows ROB depth |
| slot width (derived) | `CFG_SLOT_W` = ⌈log2 LINE_BUDGET⌉ | 8 | 8 | 6 | follows SRAM depth |

## Per-buffer derivation

### RD-SRAM / WD-SRAM slots per channel — `CFG_N_RDB`, `CFG_N_WDB`
The per-channel data SRAMs are the refresh absorbers. A read reserves slots at issue and frees
them at R-drain; a write holds staged data until the MC reads it. Both are line-holding, so the
depth is the per-channel `LINE_BUDGET`:
```
N_RDB = N_WDB = REFRESH_LINES + BW_DELAY_LINES
DDR5: 164 + 20 = 184 slots   DDR4: 140 + 22 = 162 slots
```
- **Constraint (a):** `BW_DELAY_LINES` keeps the command pipe full in steady state.
- **Constraint (b):** `REFRESH_LINES` absorbs a full tRFC blackout (worst case: a stream
  targeting the one refreshing rank — independent of `N_RANKS`).
- **Not forced to a power of two** — `rmc_cif_frptr` wraps modulo `N_SLOTS` (not a pointer mask),
  so the exact derived depth is kept. `N_RDB ≥ MAX_PKTS (64)` self-deadlock floor is satisfied.
- **Bottleneck found:** old `64` covers only `64 - BW_DELAY_LINES ≈ 44` lines of refresh —
  ~0.27 of a tRFC — so a refresh backpressured the client well before the physical stall ended.
  Fixed.

### Read / write ROB depth — `CFG_ROB_DEPTH`
ROB entries hold *outstanding AXI requests*, not lines; each is held until full retire (through
any refresh of its rank). Sized to cover the BDP across all channels for the worst case of
one-line requests, rounded up to a power of two (the read splitter's shared queue depth
`QUEUE_DEPTH = ROB_DEPTH` must be pow2), and capped far below `2^AXI_IDW (256)`:
```
ROB_DEPTH = next_pow2( N_CH * BW_DELAY_LINES )
DDR5: next_pow2(2*20=40) = 64   DDR4: next_pow2(2*22=44) = 64
```
- **Constraint:** N_CH × BDP (requests) — keeps both channels' request pipelines full.
- **Stated decision:** full single-line refresh hiding would need `N_CH * LINE_BUDGET` (≈368)
  entries. That is deliberately **not** provisioned: an all-single-beat stream is latency- not
  bandwidth-bound and cannot saturate DRAM, so it may legitimately refresh-stall. Bandwidth
  traffic uses multi-line bursts, where 64 entries × up to 64 lines each vastly exceed the line
  budget. The per-channel data SRAM remains the refresh absorber.
- **Bottleneck found:** old `32 < N_CH*BDP (40/44)` under-covered the two-channel single-line
  BDP. Fixed (→64). `ROB_IDX_W` 5→6.

### AW request buffer — `CFG_AW_REQBUF_DEPTH`
Holds write-request descriptors between the validator and the write splitter. Per the CIF MAS it
must be `≥ ROB_DEPTH` so it never fills before the write ROB: `= CFG_ROB_DEPTH = 64`. Follows the
ROB bump (old 32).

### W-data FIFO — `CFG_W_DATA_FIFO_DEPTH`
Decouples the AXI W stream from AW/split timing. It is **not** a refresh absorber — the WD-SRAM
is. Depth need only cover the write front-end pipeline (AW capture + stage-shape + pkt_gen, a few
cycles) so W never stalls between requests. `= 8` (gen-independent). Confirmed adequate; kept, but
de-hardcoded from an inline literal to the named config knob.

### Async CDC FIFOs (request + completion, per channel, per direction) — `CFG_ASYNC_*_DEPTH`
The CIF↔MC boundary (rank demux + async FIFOs) is not yet instantiated; the knob lives in the
config for when it lands. These carry packets (not raw data — data stays in the SRAMs), so they
need only cover the BDP in packets plus the Gray-pointer/synchroniser crossing slack, rounded up
to a power of two (Gray-code wrap requires pow2):
```
ASYNC_DEPTH = next_pow2( BW_DELAY_LINES + (2*SYNC_STAGES + 2) )
DDR5: next_pow2(20 + 6 = 26) = 32   DDR4: next_pow2(22 + 6 = 28) = 32
```
Request and completion use the same depth (symmetry; completion is a small `{rob_idx,err}`).

### MC scheduler TCAM depth — `PKTS_PER_RANK`
`DEPTH = PKTS_PER_RANK = MAX_REQ_PKTS / (N_CH * N_RANKS) = 64/4 = 16`. Must cover the per-rank
command BDP so the scheduler never runs dry between issues:
```
per-rank BDP ≈ BW_DELAY_LINES / N_RANKS ≈ 20/2 = 10  <=  16  (OK)
```
Also equals one max-size request's share for the rank — a natural architectural floor. Confirmed
correct; unchanged. The bulk refresh backlog is absorbed upstream in the CIF SRAMs (when the TCAM
and async FIFO fill during a refresh, backpressure stops at the CIF, which keeps accepting into
the ROB/SRAM).

### Per-bank `cas_fifo` / `row_miss_fifo` — `BANK_Q_DEPTH = P_MAX`
`Q_DEPTH = BANK_Q_DEPTH = P_MAX = 4`. This is the maximum row-hit train the STAGE-24 interleave
maps to a single bank (`BANKS_USED = PKTS_PER_RANK / P_MAX = 4`, integer), i.e. an address-map
parameter, not a throughput/refresh buffer. Confirmed correctly sized; unchanged.

### Lines per request — `MAX_REQ_PKTS`
`4 KB / 64 B = 64`, architectural and gen-independent. Unchanged.

## Edge cases / notes

- **Unknown PHY/DFI latency** (assumption #5): `L_rt` is estimated. Because refresh dominates
  `LINE_BUDGET` ~8×, a ±50% error in the PHY leg moves `N_RDB/N_WDB` by only a few slots.
- **Power-of-two rounding** applied only where the implementation requires it: `ROB_DEPTH`
  (shared ring `QUEUE_DEPTH` is masked) and the async FIFOs (Gray pointers). Data SRAMs keep the
  exact derived depth (modulo frptr).
- **Tag/slot width consistency.** Raising `N_RDB/N_WDB` past 64 makes the slot field 8 bits and
  `ROB_DEPTH` past 32 makes rob_idx 6 bits. Both the CIF and the MC packet (`rmc_mc_top`,
  `rmc_mc_packet_tcam`, `rmc_bank`) now derive these widths from the same `rmc_cfg_pkg` knobs, so
  the `{rob_idx, slot}` packet field stays consistent across the CIF↔MC boundary when it is
  wired. (The boundary is stubbed today, so this is a forward-consistency fix, not a live bug.)
- **Refresh duty caveat.** A client sustaining exactly the peak tCCD_S rate can never *recover* a
  refresh bubble; long-term throughput is bounded by `peak × (1 − tRFC/tREFI)` (DDR5 ≈ 89.5%,
  DDR4 ≈ 95.5%). Sizing to `REFRESH_LINES` guarantees a *single* refresh event never stalls the
  client; sustained over-rate is legitimately throughput-limited.

## Summary of changes

| file | param | old | new (DDR5 build) |
|------|-------|-----|------------------|
| `rtl/rtl_pkg_config/rmc_cfg_pkg.sv` | (new) `CFG_N_RDB`/`CFG_N_WDB` | — | 184 |
| | (new) `CFG_ROB_DEPTH` | — | 64 |
| | (new) `CFG_AW_REQBUF_DEPTH` | — | 64 |
| | (new) `CFG_W_DATA_FIFO_DEPTH` | — | 8 |
| | (new) `CFG_ASYNC_REQ_DEPTH`/`CFG_ASYNC_CMPL_DEPTH` | — | 32 |
| | (new) `CFG_ROB_IDX_W` / `CFG_SLOT_W` | — | 6 / 8 |
| `rtl/cif/rmc_cif.sv` | `ROB_DEPTH` | 32 | `CFG_ROB_DEPTH` (64) |
| | `N_WDB` / `N_RDB` | 64 | `CFG_N_WDB` / `CFG_N_RDB` (184) |
| | `w_data_fifo .DEPTH` | 8 (literal) | `CFG_W_DATA_FIFO_DEPTH` (8) |
| `rtl/mc/rmc_mc_top.sv` | `ROB_IDX_W` / `SLOT_W` | 5 / 6 | `CFG_ROB_IDX_W` / `CFG_SLOT_W` (6 / 8) |
| `rtl/mc/rmc_mc_packet_tcam.sv` | `ROB_IDX_W` / `SLOT_W` | 5 / 6 | `CFG_ROB_IDX_W` / `CFG_SLOT_W` |
| `rtl/mc/rmc_bank.sv` | `IDX_W` / `SPTR_W` | 5 / 10 | `CFG_ROB_IDX_W` / `CFG_SLOT_W` |

`aw_reqbuf` tracks `ROB_DEPTH` via its existing `rmc_cif` instantiation (32→64 automatically).
No RTL logic changed — parameters/config only.
