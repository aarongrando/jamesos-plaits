// Order, pair and assign registers for one straight run of R3 instructions.
//
// A beam search over sets of issued instructions. Every state carries the
// contents of all 16 registers, so each result is a valid allocation, and a
// model of the R3 pipeline fitted to whole-voice readings on an FM-1. The
// caller supplies the dependencies and checks the result on its own.
// Ties are broken by position, so the same input gives the same output on
// every host. Build without floating-point contraction.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum {
  K_FP, K_FMAC, K_FDIV, K_F2I, K_I2F, K_FMM, K_ALU, K_ALU4, K_C6, K_SAT,
  K_IMUL, K_IMUL64, K_MAC, K_SH64, K_IDIV, K_LOAD, K_STORE, K_RMW, K_BR,
  K_CNT, K_IF, NK
};
// Pipeline constants after the NK issue costs, in cycles.
enum {
  P_LV = NK,  // load to value
  P_LA,       // load to value used as an address
  P_LP,       // memory port busy after a load
  P_SP,       // and after a store
  P_AA,       // integer result to address
  P_I2FL,     // extra latency of a conversion to float,
  P_SATL,     // minimum, maximum and saturation,
  P_IMULL,    // product,
  P_IM64L,    // 64-bit product,
  P_MACL,     // short product
  P_SH64L,    // and pair shift
  P_MU,       // multiplier busy
  P_FPS,      // extra issue time of a store beside a float operation,
  P_ALD,      // a load beside an integer operation
  P_ALS,      // and a store beside one
  P_PO,       // start of the memory half of a pair
  P_G,        // float result pushes back pending addresses
  P_SD,       // store data needed this much later
  P_FA,       // float result to address
  P_FOV,      // port time hidden behind a float operation
  P_CV,       // value to branch condition
  P_CVL,      // loaded value to branch condition
  P_LF,       // load followed by a float operation,
  P_LI,       // an integer operation
  P_LC,       // or a branch
  P_SI,       // integer and load pair followed by an integer operation
  P_XC,       // unpaired float operation followed by a branch
  NP
};
enum { MAXN = 512, WORDS = 8, MAXU = 6, MAXD = 4 };
typedef uint64_t Set[WORDS];

typedef struct {
  int32_t kind, first, second, last;  // may open or close a pair; branch
  int32_t nu, u[MAXU], address[MAXU];
  int32_t nd, d[MAXD], step[MAXD], tied[MAXD];  // tied to a used value
  int32_t low;            // operands that must be r0-r7 as second half
  int32_t carry, carries;  // reader of this carry; reads one itself
  int32_t size2, size4, two, swap;  // short form with two operands
} Op;
typedef struct { int32_t in, out, allow, orig, low; } Value;
typedef struct {
  double t, port, mul, left, key, value[16], address[16];
  Set done;
  uint64_t hash;
  uint32_t loaded;
  int32_t previous, size, carry, parent, a, b;
  int16_t reg[16];
  int8_t da[MAXD], db[MAXD];
} State;
typedef struct {
  const double *q;
  const Op *op;
  const Value *value;
  Set *users, *after;
  double *work, ahead;
  int32_t words, fixed[16][32], count[16];
} Run;
typedef struct { double key; int32_t index; } Rank;

int32_t op_bytes(void) { return sizeof(Op); }
int32_t value_bytes(void) { return sizeof(Value); }
int32_t parameters(void) { return NP; }

static int has(const uint64_t *s, int i) { return s[i >> 6] >> (i & 63) & 1; }
static void add(uint64_t *s, int i) { s[i >> 6] |= 1ull << (i & 63); }
static int single(uint32_t x) { return x && !(x & (x - 1)); }
static int lowest(uint32_t x) {
  int n = 0;
  while (!(x & 1)) { x >>= 1; ++n; }
  return n;
}
static int is_float(int k) { return k <= K_FDIV || k == K_FMM; }
static int find(const State *s, int v) {
  for (int r = 0; r < 16; ++r) if (s->reg[r] == v) return r;
  return -1;
}

// Issue time, end and memory port of a packet with registers ua and ub.
static double issue(const double *q, const State *s, const Op *a,
                    const int *ua, const Op *b, const int *ub, double *start,
                    double *port, double *mul, int *previous) {
  double i = s->t;
  int branch = a->kind == K_BR || a->kind == K_CNT || a->kind == K_IF;
  for (int j = 0; j < a->nu; ++j) {
    int r = ua[j];
    double z;
    if (r < 0) continue;
    if (a->address[j]) {
      z = s->address[r];
    } else {
      z = s->value[r] - (a->kind == K_STORE ? q[P_SD] : 0);
      if (branch && s->value[r] > 0)
        z += (s->loaded >> r & 1) ? q[P_CVL] : q[P_CV];
    }
    if (z > i) i = z;
  }
  for (int j = 0; b && j < b->nu; ++j) {
    int r = ub[j];
    if (r < 0) continue;
    double z = b->address[j] ? s->address[r] : s->value[r] - q[P_SD];
    if (z > i) i = z;
  }
  int memory = a->kind == K_LOAD || a->kind == K_STORE || a->kind == K_RMW;
  if (memory || b) {
    double z = s->port - (b ? q[P_PO] : 0);
    if (z > i) i = z;
  }
  int product = a->kind == K_IMUL || a->kind == K_IMUL64 || a->kind == K_MAC;
  if (product && s->mul > i) i = s->mul;
  int fp = is_float(a->kind);
  if (s->previous == 1) {
    if (fp) i += q[P_LF];
    else if (branch) i += q[P_LC];
    else if (!memory && !b) i += q[P_LI];
  } else if (s->previous == 2 && !fp && !branch && !memory && !b) {
    i += q[P_SI];
  } else if (s->previous == 3 && branch) {
    i += q[P_XC];
  }
  double cost = q[a->kind];
  if (b) {
    if (b->kind == K_LOAD) cost += fp ? 0 : q[P_ALD];
    else cost += fp ? q[P_FPS] : q[P_ALS];
  }
  double end = i + cost, p = s->port;
  if (a->kind == K_LOAD) p = i + q[P_LP];
  else if (memory) p = i + q[P_SP];
  if (b) p = i + q[P_PO] + (b->kind == K_LOAD ? q[P_LP] : q[P_SP]);
  if (fp && p - end > 0 && p - end <= q[P_FOV]) p = end;
  *start = i;
  *port = p;
  *mul = product ? i + q[P_MU] : s->mul;
  *previous = a->kind == K_LOAD ? 1 :
      b ? (b->kind == K_LOAD && !fp ? 2 : 0) : fp ? 3 : 0;
  return end;
}

// Times at which the results of an issued packet can be used.
static void commit(const double *q, State *s, const Op *a, const int *da,
                   const Op *b, const int *db, double i, double end) {
  double v, z;
  if (is_float(a->kind))
    for (int r = 0; r < 16; ++r)
      if (s->address[r] > end + 1e-6) s->address[r] += q[P_G];
  switch (a->kind) {
    case K_LOAD: v = i + q[P_LV]; z = i + q[P_LA]; break;
    case K_F2I: v = end; z = v + q[P_AA]; break;
    case K_I2F: v = end + q[P_I2FL]; z = v + q[P_AA]; break;
    case K_SAT: v = end + q[P_SATL]; z = v + q[P_AA]; break;
    case K_IMUL: v = end + q[P_IMULL]; z = v + q[P_AA]; break;
    case K_IMUL64: v = end + q[P_IM64L]; z = v + q[P_AA]; break;
    case K_MAC: v = end + q[P_MACL]; z = v + q[P_AA]; break;
    case K_SH64: v = end + q[P_SH64L]; z = v + q[P_AA]; break;
    case K_FP: case K_FMAC: case K_FDIV: case K_FMM:
      v = i + q[a->kind]; z = v + q[P_FA]; break;
    default: v = end; z = (b ? i + q[a->kind] : end) + q[P_AA];
  }
  for (int j = 0; j < a->nd; ++j) {
    int r = da[j];
    s->value[r] = a->step[j] ? i + 1 : v;
    s->address[r] = a->step[j] ? i + 1 : z;
    s->loaded &= ~(1u << r);
    if (a->kind == K_LOAD && !a->step[j]) s->loaded |= 1u << r;
  }
  for (int j = 0; b && j < b->nd; ++j) {
    int r = db[j];
    s->value[r] = b->step[j] ? i + 1 : i + q[P_PO] + q[P_LV];
    s->address[r] = b->step[j] ? i + 1 : i + q[P_PO] + q[P_LA];
    s->loaded &= ~(1u << r);
    if (!b->step[j]) s->loaded |= 1u << r;
  }
}

static int dies(const Run *c, const State *s, int v, int a, int b) {
  if (c->value[v].out >= 0) return 0;
  for (int w = 0; w < c->words; ++w) {
    uint64_t z = c->users[v][w] & ~s->done[w];
    if (a >> 6 == w) z &= ~(1ull << (a & 63));
    if (b >= 0 && b >> 6 == w) z &= ~(1ull << (b & 63));
    if (z) return 0;
  }
  return 1;
}

// A free register for a result. One that a later result must end up in is
// skipped while this value would still be needed by code that must follow it.
static int pick(const Run *c, const State *s, int v, uint32_t open, int low,
                int a, int b) {
  const Value *x = c->value + v;
  open &= x->allow;
  if (low) open &= 0xff;
  if (!open) return -1;
  if (single(x->allow)) return lowest(open);
  int best = -1;
  double least = 1e9;
  for (int r = 0; r < 16; ++r) {
    if (!(open >> r & 1)) continue;
    double z = 0;
    int ok = 1;
    for (int k = 0; ok && k < c->count[r]; ++k) {
      int o = c->fixed[r][k];
      if (has(s->done, o) || o == a || o == b) continue;
      for (int w = 0; w < c->words; ++w)
        if (c->users[v][w] & ~s->done[w] & c->after[o][w]) ok = 0;
      z += .6;
    }
    if (!ok) continue;
    if (r != x->orig) z += .35;
    if (x->low) z += r > 7 ? 1.5 : 0;
    else z += r < 8 ? .8 : 0;
    if (z < least) { least = z; best = r; }
  }
  return best;
}

static int bytes(const Op *a, const int *u, const int *d) {
  int high = 0;
  if (a->size2 == a->size4) return a->size2;
  for (int j = 0; j < a->nu; ++j) high |= u[j] > 7;
  for (int j = 0; j < a->nd; ++j) high |= d[j] > 7;
  if (!high) return a->size2;
  if (a->two >= 0 && a->nd &&
      (d[0] == u[a->two] || (a->swap >= 0 && d[0] == u[a->swap])))
    return a->size2;
  return a->size4;
}

// Issue a, with b beside it unless negative, from s into o.
static int step(const Run *c, const State *s, int a, int b, State *o,
                double byte) {
  const Op *A = c->op + a, *B = b >= 0 ? c->op + b : 0;
  int ua[MAXU], ub[MAXU], da[MAXD] = {-1, -1, -1, -1};
  int db[MAXD] = {-1, -1, -1, -1};
  for (int j = 0; j < A->nu; ++j)
    if ((ua[j] = find(s, A->u[j])) < 0) return 0;
  for (int j = 0; B && j < B->nu; ++j) {
    if ((ub[j] = find(s, B->u[j])) < 0) return 0;
    if ((B->low >> j & 1) && ub[j] > 7) return 0;
  }
  uint32_t open = 0;
  int16_t reg[16];
  memcpy(reg, s->reg, sizeof reg);
  for (int r = 0; r < 16; ++r) if (reg[r] < 0) open |= 1u << r;
  for (int j = 0; j < A->nu; ++j)
    if (reg[ua[j]] == A->u[j] && dies(c, s, A->u[j], a, b)) {
      open |= 1u << ua[j];
      reg[ua[j]] = -1;
    }
  for (int j = 0; B && j < B->nu; ++j)
    if (reg[ub[j]] == B->u[j] && dies(c, s, B->u[j], a, b)) {
      open |= 1u << ub[j];
      reg[ub[j]] = -1;
    }
  for (int half = 0; half < 2; ++half) {
    const Op *x = half ? B : A;
    int *d = half ? db : da;
    for (int j = 0; x && j < x->nd; ++j) {
      if (x->tied[j] < 0) continue;
      int r = find(s, x->tied[j]);
      if (r < 0 || !(open >> r & 1) ||
          !(c->value[x->d[j]].allow >> r & 1) ||
          (half && (x->low >> (8 + j) & 1) && r > 7))
        return 0;
      d[j] = r;
      open &= ~(1u << r);
    }
  }
  for (int half = 1; half >= 0; --half) {
    const Op *x = half ? B : A;
    int *d = half ? db : da;
    for (int j = 0; x && j < x->nd; ++j) {
      if (x->tied[j] >= 0) continue;
      int r = pick(c, s, x->d[j], open, half && (x->low >> (8 + j) & 1), a, b);
      if (r < 0) return 0;
      d[j] = r;
      open &= ~(1u << r);
    }
  }
  double start, port, mul;
  int previous;
  double end = issue(c->q, s, A, ua, B, ub, &start, &port, &mul, &previous);
  *o = *s;
  commit(c->q, o, A, da, B, db, start, end);
  for (int half = 0; half < 2; ++half) {
    const Op *x = half ? B : A;
    int *d = half ? db : da;
    for (int j = 0; x && j < x->nd; ++j) {
      int v = x->d[j], used = c->value[v].out >= 0;
      for (int w = 0; w < c->words; ++w) used |= c->users[v][w] != 0;
      reg[d[j]] = used ? v : -1;
    }
  }
  memcpy(o->reg, reg, sizeof reg);
  o->t = end;
  o->port = port;
  o->mul = mul;
  o->previous = previous;
  add(o->done, a);
  if (B) add(o->done, b);
  o->size += bytes(A, ua, da) + (B ? 2 : 0);
  o->carry = A->carry >= 0 ? A->carry : A->carries ? -1 : s->carry;
  o->a = a;
  o->b = b;
  for (int j = 0; j < MAXD; ++j) { o->da[j] = da[j]; o->db[j] = db[j]; }
  o->left = s->left - c->work[a] - (B ? c->work[b] : 0);
  o->key = end + c->ahead * o->left + byte * o->size;
  return 1;
}

static int by_key(const void *x, const void *y) {
  const Rank *a = x, *b = y;
  return a->key < b->key ? -1 : a->key > b->key ? 1 :
      a->index < b->index ? -1 : 1;
}

// Keep the best states, at most two register layouts of each issued set.
static int prune(State **level, int n, int width) {
  Rank *rank = malloc(n * sizeof *rank);
  State *old = *level, *kept = malloc(width * 6 * sizeof *kept);
  int slots = 1, k = 0;
  while (slots < 4 * width) slots *= 2;
  int32_t *seen = malloc(slots * sizeof *seen);
  for (int i = 0; i < slots; ++i) seen[i] = -1;
  for (int i = 0; i < n; ++i) { rank[i].key = old[i].key; rank[i].index = i; }
  qsort(rank, n, sizeof *rank, by_key);
  for (int i = 0; i < n && k < width; ++i) {
    const State *s = old + rank[i].index;
    int y = (int)(s->hash & (slots - 1)), same = 0;
    for (; seen[y] >= 0; y = (y + 1) & (slots - 1)) {
      if (kept[seen[y]].hash != s->hash) continue;
      if (!memcmp(kept[seen[y]].reg, s->reg, sizeof s->reg)) same = 2;
      ++same;
    }
    if (same >= 2) continue;
    seen[y] = k;
    kept[k++] = *s;
  }
  free(seen);
  free(rank);
  free(old);
  *level = kept;
  return k;
}

// need: n rows of WORDS words, the instructions each one must follow.
// Returns the packets, first and second instruction or -1, or 0 on failure.
int32_t search(int32_t n, const Op *op, int32_t nv, const Value *value,
               const uint64_t *need, const double *q, const double *in_value,
               const double *in_address, double port, int32_t previous,
               int32_t width, int32_t window, double byte, double leave,
               double ahead, double memory, int32_t *order, int32_t *regs) {
  Run c = {0};
  int limit = width * 6, packets = 0;
  double all = 0;
  c.q = q;
  c.op = op;
  c.value = value;
  c.words = (n + 63) / 64;
  c.ahead = ahead;
  c.users = calloc(nv + 1, sizeof(Set));
  c.after = calloc(n + 1, sizeof(Set));
  c.work = calloc(n + 1, sizeof(double));
  for (int i = 0; i < n; ++i) {
    int k = op[i].kind;
    c.work[i] = (k == K_LOAD || k == K_STORE) && op[i].second ? memory : q[k];
    all += c.work[i];
    for (int j = 0; j < op[i].nu; ++j) add(c.users[op[i].u[j]], i);
    for (int j = 0; j < op[i].nd; ++j) {
      const Value *v = value + op[i].d[j];
      if (!single(v->allow)) continue;
      int r = lowest(v->allow);
      if (c.count[r] < 32) c.fixed[r][c.count[r]++] = i;
    }
  }
  for (int i = n - 1; i >= 0; --i)
    for (int j = i + 1; j < n; ++j)
      if (has(need + j * WORDS, i)) {
        add(c.after[i], j);
        for (int w = 0; w < c.words; ++w) c.after[i][w] |= c.after[j][w];
      }
  uint64_t mark[MAXN], x = 88172645463325252ull;
  for (int i = 0; i < MAXN; ++i) {
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    mark[i] = x;
  }
  State **level = calloc(n + 1, sizeof *level);
  int *count = calloc(n + 1, sizeof *count);
  State *z = level[0] = calloc(limit, sizeof(State)), next;
  count[0] = 1;
  z->carry = z->parent = -1;
  z->port = port;
  z->previous = previous;
  z->left = all;
  for (int r = 0; r < 16; ++r) {
    z->reg[r] = -1;
    z->value[r] = in_value[r];
    z->address[r] = in_address[r];
  }
  for (int v = 0; v < nv; ++v) {
    if (value[v].in < 0) continue;
    int used = value[v].out >= 0;
    for (int w = 0; w < c.words; ++w) used |= c.users[v][w] != 0;
    if (used) z->reg[value[v].in] = v;
  }
  for (int l = 0; l < n; ++l) {
    if (l && count[l]) count[l] = prune(&level[l], count[l], width);
    for (int i = 0; i < count[l]; ++i) {
      const State *s = level[l] + i;
      int ready[MAXN], m = 0, first = 0;
      while (first < n && has(s->done, first)) ++first;
      for (int k = first; k < n && k < first + window; ++k) {
        int ok = !has(s->done, k) && !(op[k].last && l < n - 1);
        for (int w = 0; ok && w < c.words; ++w)
          ok = !(need[k * WORDS + w] & ~s->done[w]);
        if (ok) ready[m++] = k;
      }
      for (int j = 0; j < m; ++j) {
        int a = ready[j];
        // Nothing may come between a carry and its reader.
        if (s->carry >= 0 && a != s->carry) continue;
        for (int k = -1; k < m; ++k) {
          int b = k < 0 ? -1 : ready[k];
          if (b == a || (b >= 0 && !(op[a].first && op[b].second))) continue;
          if (!step(&c, s, a, b, &next, byte)) continue;
          int to = l + (b >= 0 ? 2 : 1);
          next.parent = i;
          next.hash = s->hash ^ mark[a] ^ (b >= 0 ? mark[b] : 0);
          if (to == n) {
            double late = 0;
            for (int r = 0; r < 16; ++r)
              if (next.reg[r] >= 0 && next.value[r] - next.t > late)
                late = next.value[r] - next.t;
            next.key = next.t + leave * late + byte * next.size;
          }
          if (!level[to]) level[to] = malloc(limit * sizeof(State));
          if (count[to] == limit)
            count[to] = prune(&level[to], limit, limit / 2);
          level[to][count[to]++] = next;
          // The array of this level is never the one being extended.
        }
      }
    }
  }
  if (count[n]) {
    int i = 0, l = n;
    for (int j = 1; j < count[n]; ++j)
      if (level[n][j].key < level[n][i].key) i = j;
    while (l > 0) {
      const State *s = level[l] + i;
      order[2 * packets] = s->a;
      order[2 * packets++ + 1] = s->b;
      for (int j = 0; j < MAXD; ++j) {
        regs[s->a * MAXD + j] = s->da[j];
        if (s->b >= 0) regs[s->b * MAXD + j] = s->db[j];
      }
      l -= s->b >= 0 ? 2 : 1;
      i = s->parent;
    }
    for (int j = 0; j < packets / 2; ++j)
      for (int k = 0; k < 2; ++k) {
        int t = order[2 * j + k], *e = order + 2 * (packets - 1 - j) + k;
        order[2 * j + k] = *e;
        *e = t;
      }
  }
  for (int l = 0; l <= n; ++l) free(level[l]);
  free(level);
  free(count);
  free(c.users);
  free(c.after);
  free(c.work);
  return packets;
}

// Cost of packets as written. Here u and d hold register numbers. The state
// arrays are updated to the times left when the last packet has issued.
double price(int32_t packets, const int32_t *order, const Op *op,
             const double *q, double *value, double *address, double *port,
             int32_t *previous, double leave, uint32_t live) {
  State s = {0};
  double late = 0;
  s.port = *port;
  s.previous = *previous;
  memcpy(s.value, value, sizeof s.value);
  memcpy(s.address, address, sizeof s.address);
  for (int i = 0; i < packets; ++i) {
    const Op *a = op + order[2 * i];
    const Op *b = order[2 * i + 1] < 0 ? 0 : op + order[2 * i + 1];
    double start, end, busy, mul;
    int last;
    end = issue(q, &s, a, a->u, b, b ? b->u : 0, &start, &busy, &mul, &last);
    commit(q, &s, a, a->d, b, b ? b->d : 0, start, end);
    s.t = end;
    s.port = busy;
    s.mul = mul;
    s.previous = last;
  }
  for (int r = 0; r < 16; ++r) {
    double v = s.value[r] - s.t, z = s.address[r] - s.t;
    if ((live >> r & 1) && v > late) late = v;
    value[r] = v > 0 ? v : 0;
    address[r] = z > 0 ? z : 0;
  }
  *port = s.port > s.t ? s.port - s.t : 0;
  *previous = s.previous;
  return s.t + leave * late;
}
