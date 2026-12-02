// sim_main.cpp
//
// Verilator C++ performance harness for rmc_mc_top (the RMC command / scheduler path).
//
// WHAT THIS MEASURES
//   rmc_mc_top is the scheduler only: there is NO data path and NO data SRAM in it (bank_arb_idx/
//   sptr are TODO, dq_free=1 stub, no DQ/DFI-data buses). So every number here is SCHEDULER-ACHIEVED
//   COMMAND THROUGHPUT -- how fully the scheduler keeps the DRAM command bus busy -- NOT measured
//   data bytes. "Bandwidth" is derived from the CAS issue rate, not from data.
//
// TIMING / REFRESH
//   The DUT (via mc_perf_top) uses the REAL DDR5-6400 nCK set (RMC_TIMING_DFLT: t_rcd=46,
//   t_ccd_l=16, t_ccd_s=8, t_rrd_l=12, t_faw=128, t_rfc1=1312, ...) with ONE override: t_refi is
//   maxed out so the WIP RTL refresh/maint engine NEVER fires (it deadlocks at the first tREFI
//   boundary). The harness therefore runs the DUT REFRESH-FREE and models refresh HERE, in C,
//   with the real numbers (tREFI=12480, tRFC1=1312): every tREFI of elapsed mclk a refresh is
//   accounted and a tRFC bus-busy penalty is added to the cycle denominator. Gear-1: 1 mclk=1 nCK.
//
//   To stay refresh-free regardless of run length, each pattern is run in SEGMENTS: the DUT is
//   reset, fed/drained for < t_refi cycles, then reset again for the next chunk -- so the RTL maint
//   engine's first deadline (gc == t_refi) is never reached in a single DUT session. Metrics are
//   accumulated across segments; the inter-segment reset bubbles are NOT counted. RTL is untouched.
//
// DFI shared CA bus: one command/cycle across all ranks. The winner rank's dfi_cs_n is asserted
// (low on command beat 0); the CA address is broadcast on every rank's dfi_address. ACT/RD/WR are
// 2-cycle (beat0 cs_n=low, beat1 cs_n=high); PRE/REF are 1-cycle. Decode follows rmc_mc_dfi_ca.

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
// port-array size so it is never assumed; the rest are the DDR5 structural constants.
static constexpr int N_BG          = 8;
static constexpr int N_BANK_PER_BG = 4;
static constexpr int N_BANK        = N_BG * N_BANK_PER_BG; // 32
static constexpr int BANK_W        = 5;                    // clog2(32)
static constexpr int BANK_PER_BG_W = 2;
static constexpr int ROW_W         = 18;
static constexpr int COL_W         = 10;
static constexpr int ROB_IDX_W     = 6;
static constexpr int SLOT_W        = 8;

// ---- REAL DDR5-6400 refresh numbers, used by the C-level refresh model (NOT the DUT)
static constexpr long T_REFI = 12480;   // refresh interval, nCK  (RMC_TIMING_DFLT.t_refi)
static constexpr long T_RFC1 = 1312;    // all-bank refresh,  nCK  (RMC_TIMING_DFLT.t_rfc1)

// ---- segmentation: keep each DUT session below t_refi (maxed to 0x3FFF=16383 in the wrapper)
static constexpr long SEG_FEED_STOP = 9000;    // stop presenting new packets at this local cycle
static constexpr long SEG_HARD_CAP  = 15800;   // < 16383: absolute per-segment cycle ceiling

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
  long nACT=0, nRD=0, nWR=0, nPRE=0, nREF=0;   // nREF stays 0 (DUT refresh-free)
  long turnarounds = 0;
  std::set<int> banks_active;
  std::set<int> bgs_active;
  long lat_min = -1, lat_max = 0; double lat_sum = 0; long lat_n = 0;
  long cycles = 0;                              // raw refresh-free active cycles (sum over segments)
};

// ---------------------------------------------------------------------------
// Packet field packing (must match rmc_mc_top's slicing / the TB rpkt()).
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
// Traffic generators.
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
static std::vector<Req> gen_read_only(int N, int nranks)  { auto v=gen_parallel(N,nranks); for(auto&q:v)q.is_write=false; return v; }
static std::vector<Req> gen_write_only(int N, int nranks) { auto v=gen_parallel(N,nranks); for(auto&q:v)q.is_write=true;  return v; }
static std::vector<Req> gen_mixed(int N, int nranks)      { auto v=gen_parallel(N,nranks); for(int i=0;i<(int)v.size();i++)v[i].is_write=(i&1); return v; }
static std::vector<Req> gen_random(int N, int nranks) {     // uniform random coords + op
  std::vector<Req> v; v.reserve(N);
  std::mt19937 rng(0xC0FFEE);
  for (int i = 0; i < N; i++) {
    Req q; q.rank=rng()%nranks; q.bg=rng()%N_BG; q.ba=rng()%N_BANK_PER_BG;
    q.row=rng()&((1<<ROW_W)-1); q.col=rng()&((1<<COL_W)-1); q.is_write=rng()&1;
    q.rob=i&63; q.slot=i&255; v.push_back(q);
  }
  return v;
}

// "normal" representative profile. ASSUMPTIONS (documented, chosen here):
//   * read:write = 2:1 (p_read = 2/3), assigned PER STREAM (a streaming burst keeps one direction,
//     like a real read/write burst), not per packet.
//   * locality: 70% of accesses continue the current open stream = same (rank,bg,ba,row), walking
//     the column -> row-buffer HITS. 30% start a NEW stream at a random (rank,bg,ba,row) -> a
//     row MISS. A stream's first access is a miss; expected row-hit rate ~= 70%.
//   * moderate bank/BG spread: new-stream jumps are uniform over all ranks x N_BG x N_BANK_PER_BG,
//     so over a run all banks/BGs are touched but at any moment only a few streams are hot.
//   * columns walk within the 4 KB page (64 lines) then wrap, staying on the open row.
static std::vector<Req> gen_normal(int N, int nranks) {
  std::vector<Req> v; v.reserve(N);
  std::mt19937 rng(0x1357BD);
  std::uniform_real_distribution<double> U(0.0, 1.0);
  const double p_seq = 0.70, p_read = 2.0/3.0;
  int rank=0, bg=0, ba=0, row=0, col=0; bool is_wr=false;
  for (int i = 0; i < N; i++) {
    if (i == 0 || U(rng) >= p_seq) {            // new stream (row miss): random bank + row + dir
      rank = rng()%nranks; bg = rng()%N_BG; ba = rng()%N_BANK_PER_BG;
      row  = rng()&((1<<ROW_W)-1); col = 0;
      is_wr = (U(rng) >= p_read);
    } else {                                     // sequential within the open page (row hit)
      col = (col + 1) & 63;                       // 64 lines / 4 KB page, same row
    }
    v.push_back({rank, bg, ba, row, col, is_wr, i & 63, i & 255});
  }
  return v;
}

// ---- REAL STAGE-24 address map (mirrors rmc_cfg_pkg::default_addr_map / rmc_cif_addrmap decode).
// A system BYTE address is a pure bit-permutation into {offset,ch,daddr}. Field bit positions for
// DDR5 (LSB->MSB): offset[5:0] | ch[6] | rank[7] | bg_lo[9:8] | col_lo[11:10] | bg_hi[12] |
// ba[14:13] | col_hi[22:15] | row[40:23].  daddr bg = {bg_hi,bg_lo}, col = {col_hi,col_lo}.
// ch (A[6]) is the inter-channel interleave; our DUT is one MC core (one channel), so ch is
// collapsed here (we feed the decoded {rank,bg,ba,row,col} regardless of ch).
static constexpr int AM_CH_POS=6, AM_RANK_POS=7, AM_BGLO_POS=8, AM_COLLO_POS=10, AM_BGHI_POS=12,
                     AM_BA_POS=13, AM_COLHI_POS=15, AM_ROW_POS=23;
static constexpr int AM_BG_LO_W=2, AM_BG_HI_W=1, AM_COL_LO_W=2;

static Req decode_axi(uint64_t A, bool is_write, int idx) {
  int rank   = (int)((A>>AM_RANK_POS)  & ((1<<RANK_W_g)-1));
  int bg_lo  = (int)((A>>AM_BGLO_POS)  & ((1<<AM_BG_LO_W)-1));
  int bg_hi  = (int)((A>>AM_BGHI_POS)  & ((1<<AM_BG_HI_W)-1));
  int ba     = (int)((A>>AM_BA_POS)    & ((1<<BANK_PER_BG_W)-1));
  int col_lo = (int)((A>>AM_COLLO_POS) & ((1<<AM_COL_LO_W)-1));
  int col_hi = (int)((A>>AM_COLHI_POS) & ((1<<(COL_W-AM_COL_LO_W))-1));
  int row    = (int)((A>>AM_ROW_POS)   & ((1<<ROW_W)-1));
  int bg  = (bg_hi<<AM_BG_LO_W) | bg_lo;
  int col = (col_hi<<AM_COL_LO_W) | col_lo;
  return {rank, bg, ba, row, col, is_write, idx & 63, idx & 255};
}

// "normal AXI memory traffic" through the REAL address map. ASSUMPTIONS (documented):
//   * 1 GiB address span (2^30 B), all accesses 64 B line-aligned (AXI_DW = one 64 B line).
//   * AXI INCR bursts, length in lines drawn from {1,2,4,8,16} with weights {.1,.15,.3,.3,.15}
//     (mean ~6.6 lines ~420 B); bursts never cross a 4 KB page (JEDEC/AXI rule -> truncated).
//   * 70% of bursts continue sequentially from the previous burst's end address; 30% jump to a
//     fresh random 64 B-aligned address in the span.
//   * read:write = 2:1, assigned PER BURST (whole burst one direction, like a real AXI master).
//   * each 64 B line of each burst becomes one request, decoded through the STAGE-24 map above.
static std::vector<Req> gen_axi_normal(int N, int nranks) {
  std::vector<Req> v; v.reserve(N);
  std::mt19937_64 rng(0xA11CE5);
  std::uniform_real_distribution<double> U(0.0, 1.0);
  const uint64_t SPAN = (1ull<<30), LINE = 64, PAGE = 4096;
  const double p_jump = 0.30, p_read = 2.0/3.0;
  const int    blens[5] = {1,2,4,8,16};
  const double bw[5]    = {0.10,0.15,0.30,0.30,0.15};
  uint64_t cursor = (rng()%(SPAN/LINE))*LINE;
  bool first = true;
  while ((int)v.size() < N) {
    uint64_t base;
    if (first || U(rng) < p_jump) base = (rng()%(SPAN/LINE))*LINE;
    else                          base = cursor % SPAN;
    first = false;
    double r = U(rng); int bi = 0; { double acc=0; for (int k=0;k<5;k++){ acc+=bw[k]; if (r<=acc){bi=k;break;} } }
    int blen = blens[bi];
    uint64_t in_page = (PAGE - (base % PAGE)) / LINE;           // lines left in this 4 KB page
    if ((uint64_t)blen > in_page) blen = (int)(in_page ? in_page : 1);
    bool is_wr = (U(rng) >= p_read);
    for (int i = 0; i < blen && (int)v.size() < N; i++)
      v.push_back(decode_axi(base + (uint64_t)i*LINE, is_wr, (int)v.size()));
    cursor = base + (uint64_t)blen*LINE;
  }
  return v;
}

struct Pattern { const char* name; Gen gen; };
static const Pattern PATTERNS[] = {
  {"row_hit",    gen_row_hit},   {"row_miss",   gen_row_miss},
  {"bank_par",   gen_parallel},  {"read_only",  gen_read_only},
  {"write_only", gen_write_only},{"mixed_rw",   gen_mixed},
  {"rand",       gen_random},    {"normal",     gen_normal},
  {"axi_normal", gen_axi_normal},
};

// ---------------------------------------------------------------------------
static Kind decode_beat0(uint32_t ca, int& bg, int& ba) {   // reverse of rmc_mc_dfi_ca beat 0
  int c0 = ca & 1, c1 = (ca >> 1) & 1, c3 = (ca >> 3) & 1, c4 = (ca >> 4) & 1;
  bg = (ca >> 8) & 7; ba = (ca >> 6) & 3;
  if (!c0 && !c1)      return K_ACT;
  if (c0 && !c1)       return c4 ? K_RD : K_WR;
  if (c0 && c1 && c3)  return K_PRE;
  if (c0 && c1 && !c3) return K_REF;
  return K_NONE;
}

// ---------------------------------------------------------------------------
struct Harness {
  Vmc_perf_top* top;
  int nranks;

  std::vector<std::deque<uint64_t>> q_rd, q_wr;
  std::vector<std::deque<int>>      qb_rd, qb_wr;
  std::vector<std::deque<long>>     accept_ts;     // per-(rank,bank), gcyc stamps, cleared per seg

  bool pend=false; Kind pend_kind=K_NONE; int pend_rank=0,pend_bg=0,pend_ba=0; uint32_t pend_row_lo=0;
  long pend_cyc=0;
  int last_cas_dir=-1;

  FILE* trace=nullptr;
  FILE* latf=nullptr;       // per-sample accept->first-CAS latencies (for the CDF plot)
  Metrics m;
  bool stalled=false;
  long gcyc=0;              // global active-cycle counter (excludes reset bubbles)

  Harness(Vmc_perf_top* t, int nr) : top(t), nranks(nr) {
    q_rd.resize(nr); q_wr.resize(nr); qb_rd.resize(nr); qb_wr.resize(nr);
    accept_ts.resize(nr * N_BANK);
  }

  void tick() { top->mclk=0; top->eval(); top->mclk=1; top->eval(); }  // used only during reset

  // reset DUT state (and per-segment C state) WITHOUT touching the C++ request queues or m/gcyc
  void reset_seg() {
    top->mreset = 0;
    for (auto& d : accept_ts) d.clear();
    for (int r = 0; r < nranks; r++) { top->rd_valid[r]=0; top->wr_valid[r]=0; top->rd_pkt[r]=0; top->wr_pkt[r]=0; }
    for (int i = 0; i < 8; i++) tick();
    top->mreset = 1;
    for (int i = 0; i < 4; i++) tick();
    pend = false; last_cas_dir = -1;
  }

  void sample(long cyc) {
    if (pend) {
      uint32_t b1 = top->dfi_address[pend_rank];
      long tag = 0;
      if (pend_kind == K_ACT)      tag = ((long)(b1 & 0x3FFF) << 4) | pend_row_lo;
      else if (pend_kind == K_RD)  tag = (long)(b1 & 0x1FF) << 2;
      else if (pend_kind == K_WR)  tag = (long)((b1 >> 1) & 0xFF) << 3;
      if (trace) fprintf(trace, "%ld,%d,%d,%d,%s,%ld\n", pend_cyc, pend_rank, pend_bg, pend_ba, kname(pend_kind), tag);
      pend = false;
    }
    int wr = -1;
    for (int r = 0; r < nranks; r++) if (top->dfi_cs_n[r] == 0) { wr = r; break; }
    if (wr < 0) return;
    int bg, ba;
    Kind k = decode_beat0((uint32_t)top->dfi_address[wr], bg, ba);
    if (k == K_NONE) return;
    int bank = bg * N_BANK_PER_BG + ba;
    switch (k) { case K_ACT:m.nACT++;break; case K_RD:m.nRD++;break; case K_WR:m.nWR++;break;
                 case K_PRE:m.nPRE++;break; case K_REF:m.nREF++;break; default:break; }
    if (k==K_ACT||k==K_RD||k==K_WR) { m.banks_active.insert(wr*N_BANK+bank); m.bgs_active.insert(wr*N_BG+bg); }
    if (k==K_RD||k==K_WR) {
      int dir = (k==K_WR);
      if (last_cas_dir!=-1 && last_cas_dir!=dir) m.turnarounds++;
      last_cas_dir = dir;
      auto& f = accept_ts[wr*N_BANK+bank];
      if (!f.empty()) {
        long lat = cyc - f.front(); f.pop_front();
        if (lat >= 0) { if (m.lat_min<0||lat<m.lat_min) m.lat_min=lat; if (lat>m.lat_max) m.lat_max=lat; m.lat_sum+=lat; m.lat_n++;
                        if (latf) fprintf(latf, "%ld\n", lat); }
      }
    }
    if (k==K_PRE||k==K_REF) {
      if (trace) fprintf(trace, "%ld,%d,%d,%d,%s,-\n", cyc, wr, (k==K_REF?-1:bg), (k==K_REF?-1:ba), kname(k));
    } else {
      pend=true; pend_kind=k; pend_rank=wr; pend_bg=bg; pend_ba=ba;
      pend_row_lo=(top->dfi_address[wr]>>2)&0xF; pend_cyc=cyc;
    }
  }

  bool queues_work() { for (int r=0;r<nranks;r++) if (!q_rd[r].empty()||!q_wr[r].empty()) return true; return false; }
  long outstanding() { long s=0; for (auto& f: accept_ts) s += (long)f.size(); return s; }

  // run one pattern of N requests, refresh-free, in segments; accumulate metrics in m (raw cycles)
  bool run(const Pattern& P, int N, const std::string& dir) {
    m = Metrics{}; gcyc = 0; stalled = false;
    for (auto& d : q_rd) d.clear(); for (auto& d : q_wr) d.clear();
    for (auto& d : qb_rd) d.clear(); for (auto& d : qb_wr) d.clear();

    std::vector<Req> reqs = P.gen(N, nranks);
    for (auto& q : reqs) {
      uint64_t pkt = make_pkt(q);
      int bank = (q.bg & (N_BG-1))*N_BANK_PER_BG + (q.ba & (N_BANK_PER_BG-1));
      if (q.is_write) { q_wr[q.rank].push_back(pkt); qb_wr[q.rank].push_back(bank); }
      else            { q_rd[q.rank].push_back(pkt); qb_rd[q.rank].push_back(bank); }
    }

    trace = fopen((dir + "/trace_" + std::string(P.name) + ".csv").c_str(), "w");
    if (trace) fprintf(trace, "cycle,rank,bg,ba,kind,tag\n");
    latf = fopen((dir + "/lat_" + std::string(P.name) + ".csv").c_str(), "w");
    if (latf) fprintf(latf, "lat_nck\n");

    int segments = 0;
    while (queues_work()) {
      reset_seg();
      segments++;
      long lc = 0;
      while (lc < SEG_HARD_CAP) {
        bool feed = (lc < SEG_FEED_STOP);
        for (int r = 0; r < nranks; r++) {
          top->rd_valid[r] = feed && !q_rd[r].empty();
          if (top->rd_valid[r]) top->rd_pkt[r] = q_rd[r].front();
          top->wr_valid[r] = feed && !q_wr[r].empty();
          if (top->wr_valid[r]) top->wr_pkt[r] = q_wr[r].front();
        }
        top->mclk = 0; top->eval();                 // pre-edge: ready reflects capacity
        bool acc_rd[64]={false}, acc_wr[64]={false};
        for (int r=0;r<nranks;r++){ acc_rd[r]=top->rd_valid[r]&&top->rd_ready[r]; acc_wr[r]=top->wr_valid[r]&&top->wr_ready[r]; }
        top->mclk = 1; top->eval();                 // posedge
        sample(gcyc);
        for (int r=0;r<nranks;r++){
          if (acc_rd[r]){ int b=qb_rd[r].front(); accept_ts[r*N_BANK+b].push_back(gcyc); q_rd[r].pop_front(); qb_rd[r].pop_front(); }
          if (acc_wr[r]){ int b=qb_wr[r].front(); accept_ts[r*N_BANK+b].push_back(gcyc); q_wr[r].pop_front(); qb_wr[r].pop_front(); }
        }
        gcyc++; lc++;
        // segment is drained once we are no longer feeding (or fed everything) and nothing is in-flight
        if ((!feed || !queues_work()) && outstanding()==0 && !pend) break;
      }
      if (lc >= SEG_HARD_CAP && outstanding() > 0) { stalled = true; break; }  // safety (should not trip)
      m.cycles += lc;
    }
    if (trace) { fclose(trace); trace = nullptr; }
    if (latf)  { fclose(latf);  latf  = nullptr; }
    return !stalled && (m.nRD + m.nWR) >= N;
  }
};

// ---------------------------------------------------------------------------
static int get_plus_int(VerilatedContext* ctx, const char* name, int dflt) {
  std::string a = ctx->commandArgsPlusMatch(name);
  if (!a.empty()) { auto p=a.find('='); if (p!=std::string::npos) return atoi(a.c_str()+p+1); }
  return dflt;
}

int main(int argc, char** argv) {
  VerilatedContext* ctx = new VerilatedContext;
  ctx->commandArgs(argc, argv);
  Vmc_perf_top* top = new Vmc_perf_top{ctx};

  int nranks = (int)(sizeof(top->rd_valid)/sizeof(top->rd_valid[0]));  // runtime: never assume 2
  RANK_W_g  = clog2(nranks);
  DADDR_W_g = RANK_W_g + clog2(N_BG) + BANK_PER_BG_W + ROW_W + COL_W;
  PKT_W_g   = ROB_IDX_W + SLOT_W + DADDR_W_g;
  if (PKT_W_g > 64) { fprintf(stderr, "PKT_W %d > 64 unsupported\n", PKT_W_g); return 2; }

  int N = get_plus_int(ctx, "reqs", 8000);
  std::string onlys = ctx->commandArgsPlusMatch("only");   // +only=<pattern> runs just one
  std::string only;
  { auto p=onlys.find('='); if (!onlys.empty()&&p!=std::string::npos) only = onlys.substr(p+1); }

  const double F_CK_HZ = 3.2e9;   // gear-1 mclk = nCK = DDR5-6400 CK
  const double LINE_B  = 64.0;    // one CAS = one 64 B line (BL16 x 32b subchannel)

  std::string dirs = ctx->commandArgsPlusMatch("logdir");
  std::string dir = "logs";
  { auto p=dirs.find('='); if (!dirs.empty()&&p!=std::string::npos) dir = dirs.substr(p+1); }
  std::string sumpath = dir + "/metrics_summary.txt";
  FILE* sum = fopen(sumpath.c_str(), "w");

  printf("RMC mc_top scheduler performance harness (DUT refresh-free; refresh modeled in C)\n");
  printf("N_RANKS=%d  N_BANK=%d  N_BG=%d  reqs/pattern=%d  DDR5-6400 real timing; tREFI=%ld tRFC1=%ld\n\n",
         nranks, N_BANK, N_BG, N, T_REFI, T_RFC1);

  auto hdr = [&](FILE* f){
    fprintf(f, "%-11s %8s %6s %6s %6s %6s  %7s %7s %6s %5s %4s %4s %5s  %6s |%6s %8s %7s %6s\n",
            "pattern","cycles","ACT","RD","WR","PRE","CAbusy%","CAS/cyc","rhit%","turn","bnk","bg","done",
            "latavg","refr","rawGB/s","adjGB/s","factor");
  };
  hdr(stdout); if (sum) hdr(sum);

  Harness H(top, nranks);

  for (const auto& P : PATTERNS) {
    if (!only.empty() && only != P.name) continue;
    bool done = H.run(P, N, dir);
    const char* status = done ? "yes" : (H.stalled ? "STALL" : "part");
    Metrics& m = H.m;

    long cas  = m.nRD + m.nWR;
    long busy = 2*(m.nACT + m.nRD + m.nWR) + 1*(m.nPRE + m.nREF);
    double ca_busy = m.cycles ? 100.0*busy/m.cycles : 0;
    double cas_cyc = m.cycles ? (double)cas/m.cycles : 0;
    double rowhit  = cas ? 100.0*std::max(0L, cas - m.nACT)/(double)cas : 0;
    double latavg  = m.lat_n ? m.lat_sum/m.lat_n : 0;
    double raw_gbps = cas_cyc * LINE_B * F_CK_HZ / 1e9;

    // C-level refresh model: one refresh per elapsed tREFI, each costs tRFC1 bus-busy cycles.
    long refr      = m.cycles / T_REFI;
    long penalty   = refr * T_RFC1;
    long adj_cyc   = m.cycles + penalty;
    double factor   = adj_cyc ? (double)m.cycles / adj_cyc : 1.0;
    double adj_gbps = raw_gbps * factor;

    auto row = [&](FILE* f){
      fprintf(f, "%-11s %8ld %6ld %6ld %6ld %6ld  %7.1f %7.4f %6.1f %5ld %4zu %4zu %5s  %6.1f |%6ld %8.2f %7.2f %6.3f\n",
              P.name, m.cycles, m.nACT, m.nRD, m.nWR, m.nPRE, ca_busy, cas_cyc, rowhit,
              m.turnarounds, m.banks_active.size(), m.bgs_active.size(), status,
              latavg, refr, raw_gbps, adj_gbps, factor);
    };
    row(stdout); if (sum) row(sum);
  }

  auto note = [&](FILE* f){
    fprintf(f, "\nnotes:\n");
    fprintf(f, "  * SCHEDULER COMMAND-PATH metrics only (rmc_mc_top has no data path / no data SRAM).\n");
    fprintf(f, "  * DUT is run REFRESH-FREE: t_refi maxed in the wrapper so the WIP RTL maint engine\n");
    fprintf(f, "    never fires (it deadlocks at the first tREFI). Refresh is modeled in C instead.\n");
    fprintf(f, "  * runs are segmented (<t_refi per DUT session) + accumulated, so ANY length is\n");
    fprintf(f, "    stall-free; reset bubbles between segments are not counted. 'done'=all CAS issued.\n");
    fprintf(f, "  * cycles = raw refresh-free active mclk cycles. CAbusy%% = 100*(2*(ACT+RD+WR)+PRE)/cycles.\n");
    fprintf(f, "  * rhit%% = 100*(CAS-ACT)/CAS (column accesses that reused an open row).\n");
    fprintf(f, "  * latavg = accept->first-CAS to the same (rank,bank), nCK (FIFO-per-bank approx).\n");
    fprintf(f, "  * rawGB/s = CAS/cyc * 64B * 3.2GHz (gear-1 mclk=nCK), aggregate over the shared CA bus,\n");
    fprintf(f, "    command-path-derived, NOT measured bytes. Per-rank peak (CAS every tCCD_S=8)=25.6;\n");
    fprintf(f, "    shared-bus aggregate peak = N_RANKS*25.6 GB/s.\n");
    fprintf(f, "  * REFRESH-ADJUSTED: refr = cycles / tREFI(%ld); penalty = refr * tRFC1(%ld); the CA bus\n", T_REFI, T_RFC1);
    fprintf(f, "    is unavailable during each tRFC, so adjGB/s = rawGB/s * cycles/(cycles+penalty).\n");
    fprintf(f, "    factor = cycles/(cycles+penalty) (~0.895 for this bin = 1 - tRFC1/tREFI), computed\n");
    fprintf(f, "    from the counter, not hardcoded.\n");
    fprintf(f, "  * 'normal' profile: 2:1 read:write (per stream); 70%% sequential row-hits within the\n");
    fprintf(f, "    open 4KB page, 30%% new random bank+row (miss); uniform bank/BG spread on misses.\n");
    fprintf(f, "  * RTL refresh/maint is WIP and left unchanged; see PLAN.md for the deadlock finding.\n");
  };
  note(stdout); if (sum) note(sum);
  if (sum) fclose(sum);

  printf("\nlogs: %s/trace_<pattern>.csv  summary: %s\n", dir.c_str(), sumpath.c_str());
  top->final();
  delete top; delete ctx;
  return 0;
}
