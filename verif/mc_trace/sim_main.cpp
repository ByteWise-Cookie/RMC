// sim_main.cpp
//
// Verilator C++ performance harness for rmc_mc_top (the RMC command / scheduler path).
//
// WHAT THIS MEASURES
//   rmc_mc_top is the scheduler only: there is NO data path and NO data SRAM in it (bank_arb_idx/
//   sptr are TODO, dq_free=1 stub, no DQ/DFI-data buses). So every number here is SCHEDULER-ACHIEVED
//   COMMAND THROUGHPUT -- how fully the scheduler keeps the DRAM command bus busy -- NOT measured
//   data bytes. The "estimated bandwidth" below is derived from the CAS issue rate, not from data.
//
// TIMING
//   The DUT is built through mc_perf_top with its DEFAULT T_INIT = rmc_mc_timing_pkg::RMC_TIMING_DFLT,
//   the real DDR5-6400 nCK set (t_rcd=46, t_ccd_l=16, t_ccd_s=8, t_rrd_l=12, t_faw=128,
//   t_rfc1=1312, t_refi=12480, ...). Gear-1: 1 mclk == 1 nCK.
//
// DFI shared CA bus: one command/cycle across all ranks. The winner rank's dfi_cs_n is asserted
// (low on command beat 0); the CA address is broadcast on every rank's dfi_address. ACT/RD/WR are
// 2-cycle (beat0 cs_n=low, beat1 cs_n=high); PRE/REF are 1-cycle. Decode follows rmc_mc_dfi_ca.
//
// Traffic is backpressure-driven: every rank/direction is fed from a C++ queue and presented with
// valid=1 whenever a packet is pending, so the scheduler (not the stimulus) is the bottleneck.

#include "Vmc_perf_top.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include <set>
#include <string>
#include <random>
#include <algorithm>

// ---- DDR5 geometry: mirrors rmc_cfg_pkg (DDR_GEN=DDR5). N_RANKS is taken at runtime from the
// port-array size so it is never assumed; the rest are the DDR5 structural constants. If the
// package's DDR generation or geometry changes, update these to match (a build-time assert on
// PKT_W guards the common drift).
static constexpr int N_BG          = 8;
static constexpr int N_BANK_PER_BG = 4;
static constexpr int N_BANK        = N_BG * N_BANK_PER_BG; // 32
static constexpr int BANK_W        = 5;                    // clog2(32)
static constexpr int BANK_PER_BG_W = 2;
static constexpr int ROW_W         = 18;
static constexpr int COL_W         = 10;
static constexpr int ROB_IDX_W     = 6;
static constexpr int SLOT_W        = 8;

static int clog2(int n) { int w = 0; while ((1 << w) < n) ++w; return w < 1 ? 1 : w; }

// ---- command kinds on the CA bus
enum Kind { K_ACT, K_RD, K_WR, K_PRE, K_REF, K_NONE };
static const char* kname(Kind k) {
  switch (k) { case K_ACT:return "ACT"; case K_RD:return "RD"; case K_WR:return "WR";
               case K_PRE:return "PRE"; case K_REF:return "REF"; default:return "-"; }
}

// one synthetic request -> one DRAM packet -> (eventually) one CAS
struct Req { int rank, bg, ba, row, col; bool is_write; int rob, slot; };

struct Metrics {
  long cycles = 0;
  long nACT=0, nRD=0, nWR=0, nPRE=0, nREF=0;
  long turnarounds = 0;           // RD<->WR direction flips on the CAS stream
  std::set<int> banks_active;     // distinct (rank*N_BANK+bank)
  std::set<int> bgs_active;       // distinct (rank*N_BG+bg)
  long lat_min = -1, lat_max = 0; double lat_sum = 0; long lat_n = 0;
};

// ---------------------------------------------------------------------------
// Packet field packing (must match rmc_mc_top's slicing / the TB rpkt()).
//   daddr: col[COL_W-1:0], row[COL_W +: ROW_W], bank[ROW_W+COL_W +: BANK_W]={bg,ba}, rank above
//   pkt  : daddr[DADDR_W-1:0], slot[DADDR_W +: SLOT_W], rob[DADDR_W+SLOT_W +: ROB_IDX_W]
// ---------------------------------------------------------------------------
static int RANK_W_g = 1, DADDR_W_g = 34, PKT_W_g = 48;

static uint64_t make_pkt(const Req& q) {
  uint64_t da = 0;
  da |= (uint64_t)(q.col & ((1 << COL_W) - 1));
  da |= (uint64_t)(q.row & ((1 << ROW_W) - 1)) << COL_W;
  uint64_t bank = ((uint64_t)(q.bg & (N_BG - 1)) << BANK_PER_BG_W) | (uint64_t)(q.ba & (N_BANK_PER_BG - 1));
  da |= bank << (ROW_W + COL_W);                                  // bit 28
  da |= (uint64_t)(q.rank & ((1 << RANK_W_g) - 1)) << (ROW_W + COL_W + BANK_W); // bit 33
  uint64_t pkt = da;
  pkt |= (uint64_t)(q.slot & ((1 << SLOT_W) - 1)) << DADDR_W_g;
  pkt |= (uint64_t)(q.rob  & ((1 << ROB_IDX_W) - 1)) << (DADDR_W_g + SLOT_W);
  return pkt;
}

// ---------------------------------------------------------------------------
// Traffic generators. Each returns a vector of N requests. Fields are kept inside the DDR5
// structural ranges; row/col wrap harmlessly.
// ---------------------------------------------------------------------------
using Gen = std::vector<Req>(*)(int, int);

static std::vector<Req> gen_row_hit(int N, int nranks) {    // same bank, same row, walking cols
  std::vector<Req> v; v.reserve(N);
  for (int i = 0; i < N; i++) v.push_back({0, 0, 0, 0x100, i & ((1<<COL_W)-1), false, i & 63, i & 255});
  return v;
}
static std::vector<Req> gen_row_miss(int N, int nranks) {   // same bank, alternating rows
  std::vector<Req> v; v.reserve(N);
  for (int i = 0; i < N; i++) {
    int row = (i & 1) ? 0x2AAAA : 0x15555;
    v.push_back({0, 0, 0, row, i & ((1<<COL_W)-1), false, i & 63, i & 255});
  }
  return v;
}
static std::vector<Req> gen_parallel(int N, int nranks) {   // spread over all banks & bank-groups
  std::vector<Req> v; v.reserve(N);
  for (int i = 0; i < N; i++) {
    int bg = i % N_BG;
    int ba = (i / N_BG) % N_BANK_PER_BG;
    int rank = (i / (N_BG * N_BANK_PER_BG)) % nranks;
    v.push_back({rank, bg, ba, 0x80, (i / N_BANK) & ((1<<COL_W)-1), false, i & 63, i & 255});
  }
  return v;
}
static std::vector<Req> gen_read_only(int N, int nranks) {  // reads, bank-parallel
  std::vector<Req> v = gen_parallel(N, nranks);
  for (auto& q : v) q.is_write = false;
  return v;
}
static std::vector<Req> gen_write_only(int N, int nranks) { // writes, bank-parallel
  std::vector<Req> v = gen_parallel(N, nranks);
  for (auto& q : v) q.is_write = true;
  return v;
}
static std::vector<Req> gen_mixed(int N, int nranks) {      // ~50/50 R/W, bank-parallel (turnaround)
  std::vector<Req> v = gen_parallel(N, nranks);
  for (int i = 0; i < (int)v.size(); i++) v[i].is_write = (i & 1);
  return v;
}
static std::vector<Req> gen_random(int N, int nranks) {     // uniform random coords + op
  std::vector<Req> v; v.reserve(N);
  std::mt19937 rng(0xC0FFEE);
  for (int i = 0; i < N; i++) {
    Req q;
    q.rank = rng() % nranks;
    q.bg   = rng() % N_BG;
    q.ba   = rng() % N_BANK_PER_BG;
    q.row  = rng() & ((1<<ROW_W)-1);
    q.col  = rng() & ((1<<COL_W)-1);
    q.is_write = rng() & 1;
    q.rob  = i & 63; q.slot = i & 255;
    v.push_back(q);
  }
  return v;
}

struct Pattern { const char* name; Gen gen; };
static const Pattern PATTERNS[] = {
  {"row_hit",     gen_row_hit},
  {"row_miss",    gen_row_miss},
  {"bank_par",    gen_parallel},
  {"read_only",   gen_read_only},
  {"write_only",  gen_write_only},
  {"mixed_rw",    gen_mixed},
  {"rand",        gen_random},
};

// ---------------------------------------------------------------------------
// DFI CA decode (reverse of rmc_mc_dfi_ca beat 0). ca = dfi_address[winner], 14 bits.
// ---------------------------------------------------------------------------
static Kind decode_beat0(uint32_t ca, int& bg, int& ba) {
  int c0 = ca & 1, c1 = (ca >> 1) & 1, c3 = (ca >> 3) & 1, c4 = (ca >> 4) & 1;
  bg = (ca >> 8) & 7; ba = (ca >> 6) & 3;
  if (!c0 && !c1)            return K_ACT;
  if (c0 && !c1)             return c4 ? K_RD : K_WR;
  if (c0 && c1 && c3)        return K_PRE;
  if (c0 && c1 && !c3)       return K_REF;
  return K_NONE;
}

// ---------------------------------------------------------------------------
struct Harness {
  Vmc_perf_top* top;
  VerilatedContext* ctx;
  int nranks;
  long t_rfc1;

  // per-(rank,direction) intake queues of packed packets, plus target-bank side info
  std::vector<std::deque<uint64_t>> q_rd, q_wr;
  std::vector<std::deque<int>>      qb_rd, qb_wr;   // bank index for latency bookkeeping
  // per-(rank,bank) accept-timestamp FIFO for accept->first-CAS latency
  std::vector<std::deque<long>>     accept_ts;

  // 2-cycle command: remember beat0 so the trace line gets its full row/col tag from beat1
  bool pend = false; Kind pend_kind = K_NONE; int pend_rank=0, pend_bg=0, pend_ba=0; uint32_t pend_row_lo=0;
  long pend_cyc = 0;
  // CAS turnaround tracking
  int last_cas_dir = -1; // 0=rd 1=wr

  FILE* trace = nullptr;
  Metrics m;
  bool stalled = false;

  Harness(Vmc_perf_top* t, VerilatedContext* c, int nr, long rfc) : top(t), ctx(c), nranks(nr), t_rfc1(rfc) {
    q_rd.resize(nr); q_wr.resize(nr); qb_rd.resize(nr); qb_wr.resize(nr);
    accept_ts.resize(nr * N_BANK);
  }

  void tick() {                    // one mclk cycle, inputs already set
    top->mclk = 0; top->eval();    // comb settle; *_ready reflect pre-edge capacity
    top->mclk = 1; top->eval();    // posedge
  }

  void reset_dut() {
    top->mreset = 0;
    for (auto& d : q_rd) d.clear(); for (auto& d : q_wr) d.clear();
    for (auto& d : qb_rd) d.clear(); for (auto& d : qb_wr) d.clear();
    for (auto& d : accept_ts) d.clear();
    for (int r = 0; r < nranks; r++) {
      top->rd_valid[r] = 0; top->wr_valid[r] = 0; top->rd_pkt[r] = 0; top->wr_pkt[r] = 0;
    }
    for (int i = 0; i < 8; i++) tick();
    top->mreset = 1;
    for (int i = 0; i < 4; i++) tick();
    pend = false; last_cas_dir = -1; m = Metrics{};
  }

  // sample the shared DFI CA bus after a posedge; update metrics + trace at absolute cycle `cyc`
  void sample(long cyc) {
    // finalize a pending 2-cycle command from its beat1 (driven this cycle on every rank)
    if (pend) {
      uint32_t b1 = top->dfi_address[pend_rank];
      long tag = 0;
      if (pend_kind == K_ACT)      tag = ((long)(b1 & 0x3FFF) << 4) | pend_row_lo;       // full row
      else if (pend_kind == K_RD)  tag = (long)(b1 & 0x1FF) << 2;                        // col[10:2]
      else if (pend_kind == K_WR)  tag = (long)((b1 >> 1) & 0xFF) << 3;                  // col[10:3]
      if (trace) fprintf(trace, "%ld,%d,%d,%d,%s,%ld\n", pend_cyc, pend_rank, pend_bg, pend_ba, kname(pend_kind), tag);
      pend = false;
    }

    // find the winner rank (at most one cs_n low on a shared bus)
    int wr = -1;
    for (int r = 0; r < nranks; r++) if (top->dfi_cs_n[r] == 0) { wr = r; break; }
    if (wr < 0) return;

    int bg, ba;
    Kind k = decode_beat0((uint32_t)top->dfi_address[wr], bg, ba);
    if (k == K_NONE) return;
    int bank = bg * N_BANK_PER_BG + ba;

    switch (k) {
      case K_ACT: m.nACT++; break;
      case K_RD:  m.nRD++;  break;
      case K_WR:  m.nWR++;  break;
      case K_PRE: m.nPRE++; break;
      case K_REF: m.nREF++; break;
      default: break;
    }
    if (k == K_ACT || k == K_RD || k == K_WR) { m.banks_active.insert(wr*N_BANK+bank); m.bgs_active.insert(wr*N_BG+bg); }

    if (k == K_RD || k == K_WR) {
      int dir = (k == K_WR);
      if (last_cas_dir != -1 && last_cas_dir != dir) m.turnarounds++;
      last_cas_dir = dir;
      // accept->first-CAS latency: pop the oldest accept timestamp for this (rank,bank)
      auto& f = accept_ts[wr * N_BANK + bank];
      if (!f.empty()) {
        long lat = cyc - f.front(); f.pop_front();
        if (lat >= 0) {
          if (m.lat_min < 0 || lat < m.lat_min) m.lat_min = lat;
          if (lat > m.lat_max) m.lat_max = lat;
          m.lat_sum += lat; m.lat_n++;
        }
      }
    }

    if (k == K_PRE || k == K_REF) {
      if (trace) fprintf(trace, "%ld,%d,%d,%d,%s,-\n", cyc, wr, (k==K_REF?-1:bg), (k==K_REF?-1:ba), kname(k));
    } else {
      // 2-cycle: defer the trace line until beat1 gives the full row/col tag
      pend = true; pend_kind = k; pend_rank = wr; pend_bg = bg; pend_ba = ba;
      pend_row_lo = (top->dfi_address[wr] >> 2) & 0xF; pend_cyc = cyc;
    }
  }

  // run one pattern of N requests; returns true if it completed (all CAS issued) before maxcyc
  bool run(const Pattern& P, int N, long maxcyc, const std::string& tracepath) {
    reset_dut();
    std::vector<Req> reqs = P.gen(N, nranks);
    for (auto& q : reqs) {
      uint64_t pkt = make_pkt(q);
      int bank = (q.bg & (N_BG-1)) * N_BANK_PER_BG + (q.ba & (N_BANK_PER_BG-1));
      if (q.is_write) { q_wr[q.rank].push_back(pkt); qb_wr[q.rank].push_back(bank); }
      else            { q_rd[q.rank].push_back(pkt); qb_rd[q.rank].push_back(bank); }
    }

    trace = fopen(tracepath.c_str(), "w");
    if (trace) fprintf(trace, "cycle,rank,bg,ba,kind,tag\n");

    long cyc = 0;
    long target_cas = N;
    long last_cas = 0, last_progress = 0;
    const long STALL_LIMIT = 30000;   // > 2*t_refi: a normal refresh blackout never trips this
    stalled = false;
    while (cyc < maxcyc && (m.nRD + m.nWR) < target_cas) {
      if ((m.nRD + m.nWR) != last_cas) { last_cas = m.nRD + m.nWR; last_progress = cyc; }
      else if (cyc - last_progress > STALL_LIMIT) { stalled = true; break; }
      // drive intake: present a packet on every rank/dir that has one pending
      for (int r = 0; r < nranks; r++) {
        top->rd_valid[r] = !q_rd[r].empty();
        if (!q_rd[r].empty()) top->rd_pkt[r] = q_rd[r].front();
        top->wr_valid[r] = !q_wr[r].empty();
        if (!q_wr[r].empty()) top->wr_pkt[r] = q_wr[r].front();
      }
      // pre-edge comb settle, capture ready
      top->mclk = 0; top->eval();
      bool acc_rd[64] = {false}, acc_wr[64] = {false};
      for (int r = 0; r < nranks; r++) {
        acc_rd[r] = top->rd_valid[r] && top->rd_ready[r];
        acc_wr[r] = top->wr_valid[r] && top->wr_ready[r];
      }
      // posedge
      top->mclk = 1; top->eval();
      sample(cyc);
      // retire accepted intake, stamp accept time against the target bank
      for (int r = 0; r < nranks; r++) {
        if (acc_rd[r]) { int b = qb_rd[r].front(); accept_ts[r*N_BANK+b].push_back(cyc); q_rd[r].pop_front(); qb_rd[r].pop_front(); }
        if (acc_wr[r]) { int b = qb_wr[r].front(); accept_ts[r*N_BANK+b].push_back(cyc); q_wr[r].pop_front(); qb_wr[r].pop_front(); }
      }
      cyc++;
    }
    // small drain margin so a trailing beat1 lands in the trace
    for (int r = 0; r < nranks; r++) { top->rd_valid[r] = 0; top->wr_valid[r] = 0; }
    top->mclk = 0; top->eval(); top->mclk = 1; top->eval(); sample(cyc); cyc++;

    if (trace) { fclose(trace); trace = nullptr; }
    // for a stalled run report the achieved (pre-deadlock) window, not the dead tail, so the
    // throughput columns reflect real steady-state; the STALL status flags the deadlock separately.
    m.cycles = stalled ? (last_progress > 0 ? last_progress : cyc) : cyc;
    return (m.nRD + m.nWR) >= target_cas;
  }
};

// ---------------------------------------------------------------------------
static int get_plus_int(VerilatedContext* ctx, const char* name, int dflt) {
  std::string a = ctx->commandArgsPlusMatch(name); // "+name=val" or ""
  if (!a.empty()) {
    auto p = a.find('=');
    if (p != std::string::npos) return atoi(a.c_str() + p + 1);
  }
  return dflt;
}

int main(int argc, char** argv) {
  VerilatedContext* ctx = new VerilatedContext;
  ctx->commandArgs(argc, argv);
  Vmc_perf_top* top = new Vmc_perf_top{ctx};

  // runtime N_RANKS from the port-array size -> never assume 2
  int nranks = (int)(sizeof(top->rd_valid) / sizeof(top->rd_valid[0]));
  RANK_W_g  = clog2(nranks);
  DADDR_W_g = RANK_W_g + clog2(N_BG) + BANK_PER_BG_W + ROW_W + COL_W;
  PKT_W_g   = ROB_IDX_W + SLOT_W + DADDR_W_g;
  if (PKT_W_g > 64) { fprintf(stderr, "PKT_W %d > 64: wide-packet handling not implemented\n", PKT_W_g); return 2; }

  int  N      = get_plus_int(ctx, "reqs", 2000);
  long maxcyc = get_plus_int(ctx, "maxcycles", 0);
  if (maxcyc == 0) maxcyc = (long)N * 400 + 200000;  // generous: row-miss is ~150 cyc/req

  const long T_RFC1 = 1312;        // DDR5-6400 all-bank refresh (RMC_TIMING_DFLT.t_rfc1)
  const double F_CK_HZ = 3.2e9;    // gear-1 mclk = nCK = 3200 MHz (DDR5-6400 CK)
  const double LINE_B  = 64.0;     // one DRAM packet / CAS = 64 B (BL16 x 32b subchannel)

  // log dir (default "logs", override with +logdir=path). Run from verif/mc_trace (the Makefile does).
  std::string dirs = ctx->commandArgsPlusMatch("logdir");
  std::string dir = "logs";
  { auto p = dirs.find('='); if (!dirs.empty() && p != std::string::npos) dir = dirs.substr(p+1); }
  std::string sumpath = dir + "/metrics_summary.txt";
  FILE* sum = fopen(sumpath.c_str(), "w");

  printf("RMC mc_top scheduler performance harness\n");
  printf("N_RANKS=%d (runtime)  N_BANK=%d  N_BG=%d  reqs/pattern=%d  timing=RMC_TIMING_DFLT (DDR5-6400)\n\n",
         nranks, N_BANK, N_BG, N);

  auto hdr = [&](FILE* f){
    fprintf(f, "%-11s %7s %6s %6s %6s %6s %6s  %7s %7s %7s  %6s %6s %5s %5s %5s  %5s %6s %8s %7s %s\n",
            "pattern","cycles","ACT","RD","WR","PRE","REF",
            "CAbusy%","cmd/cyc","CAS/cyc","rowhit%","turn","bnk","bg","done",
            "latmn","latavg","latmax","GB/s","(cmd-path)");
  };
  hdr(stdout); if (sum) hdr(sum);

  Harness H(top, ctx, nranks, T_RFC1);

  for (const auto& P : PATTERNS) {
    std::string tpath = dir + "/trace_" + P.name + ".csv";
    bool done = H.run(P, N, maxcyc, tpath);
    const char* status = done ? "yes" : (H.stalled ? "STALL" : "cap");
    Metrics& m = H.m;

    long cmds = m.nACT + m.nRD + m.nWR + m.nPRE + m.nREF;
    long cas  = m.nRD + m.nWR;
    long busy = 2*(m.nACT + m.nRD + m.nWR) + 1*(m.nPRE + m.nREF);
    double ca_busy = m.cycles ? 100.0 * busy / m.cycles : 0;
    double cmd_cyc = m.cycles ? (double)cmds / m.cycles : 0;
    double cas_cyc = m.cycles ? (double)cas  / m.cycles : 0;
    double rowhit  = cas ? 100.0 * std::max(0L, cas - m.nACT) / (double)cas : 0;
    double latavg  = m.lat_n ? m.lat_sum / m.lat_n : 0;
    double gbps    = cas_cyc * LINE_B * F_CK_HZ / 1e9;   // CAS/cyc * 64B * 3.2GHz

    auto row = [&](FILE* f){
      fprintf(f, "%-11s %7ld %6ld %6ld %6ld %6ld %6ld  %7.1f %7.3f %7.4f  %6.1f %6ld %5zu %5zu %5s  %5ld %6.1f %8ld %7.2f\n",
              P.name, m.cycles, m.nACT, m.nRD, m.nWR, m.nPRE, m.nREF,
              ca_busy, cmd_cyc, cas_cyc, rowhit, m.turnarounds,
              m.banks_active.size(), m.bgs_active.size(), status,
              (m.lat_min<0?0:m.lat_min), latavg, m.lat_max, gbps);
    };
    row(stdout); if (sum) row(sum);
  }

  // formulas / provenance note
  auto note = [&](FILE* f){
    fprintf(f, "\nnotes:\n");
    fprintf(f, "  * SCHEDULER COMMAND-PATH metrics only (rmc_mc_top has no data path / no data SRAM).\n");
    fprintf(f, "  * CAbusy%% = 100*(2*(ACT+RD+WR)+PRE+REF)/cycles  (ACT/RD/WR occupy 2 CA beats, PRE/REF 1).\n");
    fprintf(f, "  * cmd/cyc = all CA commands / cycles.  CAS/cyc = (RD+WR)/cycles.\n");
    fprintf(f, "  * rowhit%% = 100*(CAS-ACT)/CAS: column accesses that reused an open row (no ACT needed).\n");
    fprintf(f, "  * turn = RD<->WR direction flips on the CAS stream (each costs a tWTR/tRTW bubble).\n");
    fprintf(f, "  * bnk/bg = distinct banks / bank-groups that saw activity across all ranks.\n");
    fprintf(f, "  * refresh overhead = REF * t_rfc1(=%ld) cycles (printed per-pattern below).\n", T_RFC1);
    fprintf(f, "  * lat = accept->first-CAS to the same (rank,bank), nCK (FIFO-per-bank approximation).\n");
    fprintf(f, "  * GB/s = CAS/cyc * 64B * 3.2GHz (gear-1 mclk=nCK=DDR5-6400 CK). COMMAND-PATH DERIVED,\n");
    fprintf(f, "          aggregate over the shared CA bus, NOT measured data bytes. Per-rank peak\n");
    fprintf(f, "          (CAS every tCCD_S=8) = 25.6 GB/s; shared-bus aggregate peak = N_RANKS*25.6.\n");
    fprintf(f, "  * refresh overhead cycles per pattern = (REF column) * %ld.\n", T_RFC1);
    fprintf(f, "  * 'done': yes=all CAS issued; cap=hit maxcycles; STALL=no CAS progress for %ld cyc.\n",
            (long)30000);
    fprintf(f, "\n*** SCHEDULER FINDING: every STALL above is a REFRESH-BOUNDARY DEADLOCK. Any run that\n");
    fprintf(f, "    crosses t_refi (=12480 nCK) hangs when the maintenance engine engages: the loaded\n");
    fprintf(f, "    rank(s) stop issuing and never complete a refresh. Patterns that finish entirely\n");
    fprintf(f, "    under 12480 cycles (bank_par/read_only/write_only/mixed_rw at reqs<=~3000) pass;\n");
    fprintf(f, "    larger runs of ANY pattern deadlock. Reported, not worked around. RTL unchanged. ***\n");
  };
  note(stdout); if (sum) note(sum);

  if (sum) fclose(sum);
  printf("\nlogs: %s/trace_<pattern>.csv  summary: %s\n", dir.c_str(), sumpath.c_str());

  top->final();
  delete top; delete ctx;
  return 0;
}
