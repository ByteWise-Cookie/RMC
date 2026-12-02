# MC trace harness - plan

## ACTUAL BUILD (this session) - scheduler performance harness (deviation from the v1 plan below)

The v1 plan below targets the FULL datapath (CIF -> async FIFO -> MC -> DFI) behind a new
`rmc_top` wrapper, dual-clock, AXI request files and a DRAM-responder loop. That wrapper and the
async-FIFO boundary do not exist yet, so this session built a narrower, self-contained
**scheduler command-throughput harness** that drives `rmc_mc_top` directly. Files added here:

- `mc_perf_top.sv` - thin Verilator wrapper: unpacks `rmc_mc_top`'s packed per-rank port arrays
  into unpacked arrays for clean C++ per-rank access. Instantiates `rmc_mc_top` with its DEFAULT
  `T_INIT` = `RMC_TIMING_DFLT` (REAL DDR5-6400 nCK, NOT the demo TB's `scaled()` set). No logic.
- `sim_main.cpp` - C++ driver: synthetic per-rank read/write intake (backpressure-driven so the
  scheduler is the bottleneck), DFI CA-bus decode (reverse of `rmc_mc_dfi_ca`), metrics + per-cycle
  CSV command traces.
- `Makefile` - `verilator --cc --exe --build --timing` over the exact scheduler-TB source list.
- `logs/` - `trace_<pattern>.csv` (per-cycle command stream) + `metrics_summary.txt` (table).

What it measures: SCHEDULER-ACHIEVED COMMAND THROUGHPUT only. `rmc_mc_top` is the command path:
no data path, no data SRAM (`bank_arb_idx/sptr` TODO, `dq_free=1` stub). "Bandwidth" is derived
from the CAS issue rate (CAS/cyc * 64 B * 3.2 GHz), command-path-derived, NOT measured data bytes.
The DFI is the just-wired shared CA bus (`rmc_mc_rank_d_abr`): one command/cycle, gear-1, winner
rank's CS asserted, address broadcast. N_RANKS is read at runtime from the port-array size.

REFRESH MODELED IN C (RTL refresh is WIP, left alone): the RTL maint/refresh path deadlocks at the
first tREFI boundary (see finding below). To benchmark anyway without touching RTL, the wrapper
forces the DUT's `t_refi` to its 14-bit max so the RTL maint engine NEVER fires (DUT runs
refresh-free; every other timing stays real DDR5-6400). Refresh is then accounted in the harness
from the real numbers (tREFI=12480, tRFC1=1312 nCK): every tREFI of elapsed mclk a refresh is
charged and a tRFC1 bus-busy penalty is added to the cycle denominator. The summary reports BOTH
raw (refresh-free) and refresh-adjusted throughput; the adjustment factor
(= cycles/(cycles+refr*tRFC1) ~ 0.895 = 1 - tRFC1/tREFI) is computed from the counter, not
hardcoded. To keep the DUT refresh-free at ANY run length, each pattern is run in SEGMENTS kept
below t_refi and reset between chunks; metrics accumulate across segments, inter-segment reset
bubbles are not counted. This makes all patterns stall-free at 8000+ reqs. The eighth pattern,
`normal`, is a representative profile: 2:1 read:write (per stream), 70% sequential row-hits within
the open 4 KB page + 30% random new bank+row (miss), uniform bank/BG spread on misses.

Deltas vs the v1 plan: single `mclk` (no dual-clock / async FIFO - that boundary isn't built);
synthetic per-rank packet intake instead of an AXI request file + CIF split; no DRAM-responder
completion loop (not needed - the scheduler retires packets as it issues their CAS); seven built-in
synthetic traffic patterns instead of a `.axi` file; no `/*verilator public*/` internal taps (all
measured signals are top-level ports). The v1 full-datapath plan below stands as the next step once
`rmc_top` + the async-FIFO boundary land.

Ninth pattern `axi_normal` benchmarks NORMAL AXI traffic through our REAL best address map: it
generates realistic AXI byte addresses (1 GiB span, 64 B-aligned, AXI INCR bursts of 1-16 lines up
to a 4 KB page, 70% sequential / 30% random jumps, 2:1 read:write per burst) and decodes each line
through the STAGE-24 interleave (rmc_cfg_pkg::default_addr_map / rmc_cif_addrmap, replicated bit-
exact in C) to get {rank,bg,ba,row,col}, then drives that into the scheduler. This couples the real
interleave with the scheduler: result is full spread across all 64 banks / 16 BGs, ~54% row-hit,
~35% CA util, ~22 raw / ~20 refresh-adjusted GB/s. `plot_normal.py` (numpy + cairosvg, no
matplotlib) renders four slide-ready graphs (SVG + PNG) under `plots/`: bandwidth vs ceiling, CA
utilisation over the run, accept->first-CAS latency CDF, and per-bank command spread.

Build:  `make -C verif/mc_trace build`   Run (9 patterns):  `make -C verif/mc_trace run REQS=8000`
Deck graphs:  `make -C verif/mc_trace plots`  (runs the suite, then plot_normal.py -> plots/)

Scheduler finding (WIP refresh deadlock, worked around in C -- see metrics_summary.txt): with the
real t_refi the MC DEADLOCKS at the first refresh boundary (tREFI = 12480 nCK) once the RTL
maintenance engine engages -- the loaded rank(s) stop issuing and never complete a refresh. It
reproduces across all patterns (any run crossing tREFI). Root area: `rmc_mc_maint` +
`rmc_mc_rank_d_abr`, whose own comments flag the maint/refresh integration as TODO
("Maintenance/refresh is a flagged TODO"; the per-rank refresh is not folded into the cross-rank
slot-0 arbitration). RTL left unchanged, as instructed; the harness sidesteps it by running the DUT
refresh-free (t_refi maxed) and modeling refresh in C, so all 8 patterns now run stall-free at
8000+ reqs and the perf numbers do not depend on the unfinished RTL refresh.

---

## What it is
A Verilator cycle-accurate trace harness for the whole datapath (CIF -> async FIFO -> MC -> DFI).
Drive it with a plain AXI-request file; it emits filterable, per-cycle, disassembly-style logs of
what the MC is doing at every pipeline stage and on the DRAM command bus, honoring all pipeline and
timing delays. A "golden trace / MC visualizer." Doubles as the lightweight functional verification
path (no DDR VIP needed).

Not a CDC checker: Verilator is 2-state, zero-delay. Dual-clock is modeled at a fixed integer ratio
(mesochronous), which exercises the async FIFO functionally but does NOT catch metastability /
setup-hold across domains. CDC hazards stay the job of the FV harness or a static CDC tool.

## v1 scope
IN:
- Command path end to end: CIF admit/split -> async req FIFO -> MC scheduler -> DFI CA command.
- Dual clock at an integer ratio (aclk : mclk), FIFO in the path.
- Timing numbers from a generated `timing_cfg.svh` (override the shadow's reset defaults).
- Per-cycle trace: command disassembly + one log stream per stage (rob, req_valid, tcam,
  scheduler, dfi), columnar and filterable by rank/bg/bank/cmd.
- A C++ "DRAM responder" stub that closes the loop: watches each issued DFI command and injects the
  matching completion pulse back into the MC->CIF completion FIFO after a programmed latency, so
  requests actually retire and the pipeline keeps flowing.

OUT (deferred, tie off / stub for v1):
- Read/write DATA payload + the data-path fabric (WD/RD-SRAM movement). v1 traces commands, not data.
- Cross-rank command selector (ranks stay independent; trace per-rank DFI).
- Init sequencer, MRW / mode-register path, ZQ, RFM.
- Real CDC timing, multi-gear DFI.
- PHY update/training handshake.

## Prerequisites (RTL that must exist / connect first)
1. `rmc_top.sv` wrapper (new) wiring CIF <-> async FIFOs <-> MC, exposing AXI slave, CSR/timing, DFI.
2. The MC->CIF completion path must have a driveable input (today `async_mc_*_cmpl_*` are MC-driven;
   for v1 the DRAM-responder stub drives them instead of a real data fabric).
3. `rmc_async_fifo` instanced on each per-channel req path and each completion path.
Nothing else new is required for v1; data-fabric and cross-rank stay stubbed.

## File layout
```
verif/mc_trace/
  rmc_top.sv          # synthesizable wrapper: CIF + async FIFOs + MC + DFI, flat ports
  timing_cfg.svh      # our timing numbers (overrides shadow reset defaults); hand- or script-written
  sim_main.cpp        # driver (AXI stimulus) + DRAM responder stub + tracer
  ca_decode.hpp       # reverse of rmc_mc_dfi_ca: dfi_address -> {cmd, bg, ba, row/col} for the disasm
  reqs/
    smoke.axi         # example request files
  logs/               # output (gitignored)
  Makefile            # verilator build + run targets
  PLAN.md
```

## Clocking (dual clock at ratio)
- Parameters: `ACLK_PER`, `MCLK_PER` in timebase ticks (e.g. 3 and 2 => aclk:mclk = 2:3).
- C++ loop walks a unit timebase; toggles each clock when its half-period elapses; calls `eval()`
  after every edge; advances Verilated time.
- Each log line is tagged with the domain that produced it (`[A]` aclk / `[M]` mclk) and the global
  tick, so the two timelines read cleanly in one file.
- Ratio is a runtime plusarg (`+aclk=2 +mclk=3`) so sweeps need no rebuild.

## Request file format
One request per line, `#` comments allowed:
```
# op  addr          len  size  id   [data...]   (data only for W, len+1 beats)
W     0x0000_1040   3    6     0    0xDE 0xAD .. # 4 beats, 64B each
R     0x0000_1040   3    6     0
R     0x0001_0000   0    6     1
```
- op: R | W
- addr: byte address (hex)
- len: AXI arlen/awlen (beats-1)
- size: AXI arsize/awsize (log2 bytes/beat)
- id: AXI id
- data: W only; v1 may ignore payload (command trace) but the field is parsed for forward-compat.
A loader turns each line into AXI channel activity with proper valid/ready handshaking.

## Timing config
`timing_cfg.svh` defines the `rmc_timing_t` field values we want. The wrapper passes them as the
`rmc_mc_timing_csr` reset defaults (parameter override) instead of the pkg placeholders, so the
scheduler enforces our numbers without needing the (unbuilt) PHY update port. One file = one timing
scenario; swap it to sweep. The DRAM-responder latencies (CL, CWL, tRFC-ish) live here too.

## Internal visibility
Mark the state we trace `/*verilator public*/` (or `public_flat_rd`) in the RTL and read it
hierarchically from C++ - no debug ports added to the RTL. Signals to expose, per stage:
- rob        : rrob/wrob alloc_ptr, retire_ptr, occ, per-entry inflow_complt, outflow_cnt
- req_valid  : ar/aw valid+ready, admit_valid, admit_npkts, per-channel pkt_valid/pkt_ready
- tcam       : per-rank packet_valid, bank_valid_vector, q_hit/s_hit (hazard), rd_ptr, has_ready
- scheduler  : sel_act/sel_cas/sel_pre/sel_maint, act_bank/cas_bank, grant_act/cas/pre/maint, accept,
               ca_busy, the can_* gate results
- dfi        : dfi_cs_n, dfi_address (decoded by ca_decode.hpp into the disasm)
Keep the public list in one include so it is easy to see what the tracer watches.

## Log format
Columnar, one event per line, fixed fields so plain `grep`/`awk`/`--filter` works:
```
<tick> <dom> <stage> rank<r> bg<g> ba<b> <field=val> ...
```
Command-stream (the disassembly), one line per issued CA command:
```
  1423 [M] dfi   rank0 bg2 ba1  ACT  row=0x01234
  1451 [M] dfi   rank0 bg2 ba1  RD   col=0x040  ap=0
  1512 [M] dfi   rank0 bg2 ba1  PRE
  1980 [M] dfi   rank0 --- ---  REF  (all-bank)
```
Per-stage streams either as separate files (`logs/<stage>.log`) or one file with the `stage` column
(choose at runtime). Filters: `--filter rank=0,bg=2` or just grep. Delays appear naturally because
every stage is sampled every clock, so the gap between e.g. ACT and its RD is the real tRCD.

## Driver loop (pseudocode)
```
load timing_cfg, open logs, parse reqs
reset both clocks (hold aresetn/mreset low N ticks)
while (reqs pending || inflight || !quiesced):
    advance timebase one tick; for each clock whose edge lands this tick: toggle, eval()
    on aclk posedge:
        drive next AXI beat(s) per the handshake; capture R/B responses
        trace CIF stages (rob, req_valid)
    on mclk posedge:
        DRAM responder: for each DFI command seen, schedule a completion at +latency;
                        fire due completions into the compl FIFO
        trace MC stages (tcam, scheduler, dfi); decode dfi_address -> disasm line
    stop after all reqs retired + a drain margin
report: #reqs, #commands by type, cycles, any protocol assert fires
```

## Verilator build (Makefile targets)
- `make build`  : verilator --cc --exe --build (or --binary), `--public-flat-rd`, `-Wno-...` as in the
  lint flow, top = rmc_top, sources = rtl + rmc_top.sv + sim_main.cpp.
- `make run REQ=reqs/smoke.axi CFG=timing_cfg.svh [RATIO=2:3]` : build if needed, run, write logs/.
- `make trace FILTER=...` : run + grep the command stream.
- `make clean`.

## Build order (milestones)
- M1  rmc_top.sv wrapper lints and elaborates (CIF+FIFO+MC+DFI wired; data fabric tied off).
- M2  Verilator builds; empty C++ main resets and ticks dual clock without X/assert.
- M3  AXI loader drives one read; DRAM-responder stub returns its completion; request retires.
- M4  tracer emits the dfi command disassembly for that read (ACT/RD/PRE visible with real gaps).
- M5  per-stage streams (rob/req_valid/tcam/scheduler) + filtering.
- M6  write path; mixed R/W request file; timing_cfg sweeps.
- M7  (later) add data payload once the data-path fabric lands; then cross-rank; then 2nd-clock true ratio sweeps.

## Open / to decide
- Clock ratio default (lean aclk:mclk = 2:3; make it a plusarg regardless).
- DRAM-responder latency model: fixed CL/CWL + tRFC gate, or per-command from timing_cfg (lean cfg).
- Per-stage = separate files vs one tagged file (lean: one file + `stage` column, split by a flag).
- Where this lives long term: `verif/mc_trace` (here) vs alongside the parked `verif/ddr5_model`.
