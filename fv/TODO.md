# CIF formal — status & log

Owned by the FV session. Keep this file current: flip status as proofs pass/fail,
note depth/assume caveats, and APPEND run logs at the bottom (newest last). RTL/
integration sessions only add new harness rows here; they do not run the proofs.

Run from `fv/`:  `make <target> [T=<task>]`  (OSS-CAD at ~/.local/opt/oss-cad-suite).
Tasks per block are in its `.sby` ([tasks]); typically `<cfg>_prove|cover|bmc`.

## Status

Legend: elab = verilator --assert elaborates ; prove/cover/bmc = sby task result.
(todo = not run, ok = clean, FAIL = counterexample, n/a = no such task)

| target  | module                | elab | prove | cover | bmc  | notes                         |
|---------|-----------------------|------|-------|-------|------|-------------------------------|
| rrob    | rmc_cif_rrob          | ok   | ok    | ok    | ok   | live d3/d4/full ok            |
| rspltr  | rmc_cif_r_burst_spltr | ok   | ok    | ok*   | ok   | *d4_cover >20 min; d2_cover ok |
| rresp   | rmc_cif_r_resp        | ok   | ok    | ok    | ok   | symbolic SRAM data check      |
| frptr   | rmc_cif_frptr         | ok   | ok    | ok    | ok   | shared read+write             |
| awbuf   | rmc_cif_aw_reqbuf     | ok   | ok    | ok    | ok   | data-order scoreboard         |
| wdfifo  | rmc_cif_w_data_fifo   | ok   | ok    | ok    | ok   | data-order scoreboard         |
| waccum  | rmc_cif_w_accum       | ok   | ok    | ok    | ok   | byte-lane/offset-walk model   |
| wspltr  | rmc_cif_w_burst_spltr | ok   | ok    | ok    | ok   |                               |
| wrob    | rmc_cif_wrob          | ok   | ok    | ok    | ok   | per-channel completion        |
| wpktgen | rmc_cif_w_pkt_gen     | ok   | ok    | ok    | ok   | two-stage commit              |
| wresp   | rmc_cif_w_resp        | ok   | ok    | ok    | ok   | B register slice              |
| tcam    | rmc_mc_packet_tcam    | ok   | FAIL  | ok    | FAIL | 5 ordering/hang bugs, see Open |
| wlre    | rmc_mc_wlre           | ok   | ok    | ok    | ok   | QUANTUM power of 2; q5_bmc FAIL |
| wrr     | rmc_mc_wrr_arb        | ok   | ok    | ok    | ok   | fairness proven w4; w8_bmc FAIL |
| pick2   | rmc_mc_pick2          | ok   | ok    | ok    | n/a  | w32 + w5                      |
| bank    | rmc_bank              | ok   | n/a   | ok    | FAIL | q4 ok; q4row, q4ord FAIL      |
| banksb  | rmc_mc_bank_sb        | ok   | n/a   | ok    | FAIL | g5ref, full ok; g5, g5av FAIL |
| mctop   | rmc_mc_top            | todo | todo  | todo  | todo | NEW, no harness yet           |

mc_req_arb removed (per-channel MC boundary; no arbiter).

## Open
- rspltr d4_cover: c_w_stall needs 16 lines on one channel, >20 min. Covered by
  d2_cover (8 slots, step 12). Drop c_w_stall from d4 or skip d4_cover in `make`.
- Do not run sby tasks in parallel from one work/ dir: the shared status db
  corrupts (sqlite "database disk image is malformed") and tasks die/hang.
- No checker for rmc_cif_addrmap / rmc_cif_reqvalidator.
- Checkers are reference-model where fleshed; confirm the neighbour `assume`s are
  not over-constraining (a vacuous pass hides bugs) — check the cover traces.
- rrob/wrob liveness (FV_LIVE) assumes fair RESP_READY / completion cadence; tune
  FV_*_MAX if the bound is too tight.
- No top-level (rmc_cif) formal; block-level only.
- RTL bugs with a trace from reset (tasks stay red until fixed):
  - rmc_bank q4row: row-hit admitted in the same cycle as grant_pre stays in cas_fifo and is CASed
    in the next row. Same result when the streak cap closes the page with hits still queued.
  - rmc_bank q4ord: a row-hit overtakes an older same-line packet waiting in row_miss_fifo.
  - rmc_mc_packet_tcam: (1) blocker issued in the cycle the dependent commits -> wakeup lost, then
    circular wait; (2) one dependant_ptr, several older blockers; (3) staging hit hides a committed
    hit; (4) WAW / same-direction reorder by the RR pick.
  - rmc_mc_bank_sb g5av: bank idle past 2^(GC_W-1) cycles -> can_act low for half a rollover.
    g5: row open that long -> tRTP/tWR skipped (unreachable while refresh closes rows).
  - rmc_mc_wlre q5: quantum not a power of 2 -> counter runs past QUANTUM.
  - rmc_mc_wrr_arb w8: more inputs than 2^WEIGHT_WIDTH -> high indices starve.
  - rmc_mc_top: cas_is_write uses the TCAM issue direction, not the bank's out_op (review, no task).
- rmc_mc_top: no harness (grants, timing values and maintenance still tied off / open).

## Log
(append: `YYYY-MM-DD  make <target> T=<task>  -> result / notes`)
2026-10-25  make (all tasks, main @ 9495ad5)  -> all prove/cover/bmc PASS except
            rrob d3/d4/full_live UNKNOWN (a_head_live induction) and
            rspltr d4_cover TIMEOUT
2026-10-25  rrob: add a_run_sum (sum per-channel run == npkts per live slot);
            induction start had runs 3+3 with npkts 0  -> d3/d4/full_live PASS,
            rrob prove/cover tasks still PASS
2026-10-31  handoff: #5 ARLEN width fix merged (PR #6); MC scheduler blocks
            (tcam/wlre/top) landed on main - rows added above, harnesses pending
2026-11-29  make wrr (w4_prove w4_cover p4_prove p4_bmc)  -> all PASS; rmc_mc_wrr_arb safety+aging locked
2026-11-29  make (all, main @ f03e2dc + local edits, serial)  -> CIF: all PASS (rspltr d4_cover
            skipped). New: wlre, tcam, pick2, bank, banksb harnesses; wrr fairness; rspltr ARLEN
            capture/hand-on (a_len_in/out) + rresp c_len64/c_len255. Reds listed under Open.
            bank/banksb/tcam are bounded (bank 14, banksb 40/20 steps), not proofs.
2026-11-29  mutations on the new checkers  -> all caught (copies only, RTL untouched)
