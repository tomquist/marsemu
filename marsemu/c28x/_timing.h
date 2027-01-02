/* Stalls of the pipeline and the load measure: a mirror of timing.py
   (Pipeline, Load), which has the sources of the numbers. */

#define PROTECT 3
#define FLASH_LO 0x3D7800u
#define FLASH_HI 0x3F8000u
#define OTP_TOP 0x3E8000u
#define PASSWORDS 0x3F7FF8u
#define PASSWORD_WAIT 16
#define USE_ARP 0x8000u
#define PIPE_SHIFT(t) ((t)->pipe ? 2 : 1)

static void t_reset(Core *c) {
    Timing *t = &c->tm;
    int page = t->page, rnd = t->random, otp = t->otp, pipe = t->pipe;
    memset(t, 0, sizeof *t);
    t->page = page; t->random = rnd; t->otp = otp; t->pipe = pipe;
    t->pf1_next = -1;
    t->next = 0xFFFFFFFFu;     /* (lim = 0) */
    t->row = 0xFFFFFFFFu;
    c->load.depth = 0;
}

static inline int64_t later(int64_t a, int64_t b) { return a > b ? a : b; }

static inline int fl_wait(Timing *t, uint32_t a) {
    if (a < OTP_TOP) return t->otp;
    if (t->page == t->random || a >> 7 == t->row) return t->page;      /* (equal: no row to remember) */
    t->row = a >> 7;
    return t->random;
}

static void fl_start(Core *c, uint32_t pc, int size) {
    Timing *t = &c->tm;
    int sh = PIPE_SHIFT(t);
    uint32_t b = pc >> sh;
    int64_t at = c->cycles += fl_wait(t, pc);
    t->fl_cur = b;
    t->fl_t[b & 3] = at;
    for (uint32_t i = b + 1; i < b + 4; i++) {
        at += fl_wait(t, i << sh) + 1;
        t->fl_t[i & 3] = at;
    }
    if (size == 2 && (pc & 1) && (pc + 1) >> sh == b) c->cycles++;
}

static void ar_wait(Core *c, uint32_t use) {
    Timing *t = &c->tm;
    if (use & USE_ARP) use |= 1u << c->arp;
    use &= t->ar_mask;
    int64_t at = c->cycles;
    for (; use; use &= use - 1) at = later(at, t->ar_t[__builtin_ctz(use)]);
    c->cycles = at;
}

/* The instruction at pc goes on past t->lim: the end of the flash block (or of the region without one) the code is
   in, 0 after a discontinuity. */
static __attribute__((noinline)) void fetch(Core *c, const Entry *e, uint32_t pc) {
    Timing *t = &c->tm;
    uint32_t end = pc + e->size;
    int flash = pc - FLASH_LO < FLASH_HI - FLASH_LO;
    if (!t->lim) {
        t->fl_on = flash;
        if (flash) fl_start(c, pc, e->size);
        else if (e->size == 2 && (pc & 1)) c->cycles++;
    }
    if (!flash) { t->lim = pc < FLASH_LO ? FLASH_LO : 0xFFFFFFFFu; return; }
    int sh = PIPE_SHIFT(t);
    uint32_t b = (end - 1) >> sh;
    t->lim = (b + 1) << sh;
    if (b != t->fl_cur) {
        t->fl_cur = b;
        int64_t at = c->cycles = later(c->cycles, t->fl_t[b & 3]);
        t->fl_t[(b + 3) & 3] = later(t->fl_t[(b + 2) & 3], at) + fl_wait(t, (b + 3) << sh) + 1;
    }
}

static inline void issue(Core *c, const Entry *e, uint32_t pc) {
    Timing *t = &c->tm;
    if (pc + e->size > t->lim) fetch(c, e, pc);
    if (c->cycles < t->ar_until) ar_wait(c, e->use);
}

static inline void ar_wrote(Core *c, uint32_t w, uint32_t cyc) {
    Timing *t = &c->tm;
    int64_t at = c->cycles + cyc + PROTECT;
    if (c->cycles >= t->ar_until) t->ar_mask = 0;
    t->ar_mask |= w;
    t->ar_until = at;
    for (; w; w &= w - 1) t->ar_t[__builtin_ctz(w)] = at;
}

static void flash_data(Core *c, uint32_t a) {
    Timing *t = &c->tm;
    int64_t now = c->cycles, first = INT64_MAX;
    int w = a >= PASSWORDS ? PASSWORD_WAIT : fl_wait(t, a);
    if (t->fl_on) {
        for (int i = 0; i < 4; i++) if (t->fl_t[i] > now && t->fl_t[i] < first) first = t->fl_t[i];
        if (first != INT64_MAX) {
            now = first;
            for (int i = 0; i < 4; i++) if (t->fl_t[i] > now) t->fl_t[i] += w + 1;
        }
    }
    c->cycles = now + w;
}

static void w_conflict(Core *c, uint32_t a, uint32_t n) {
    Timing *t = &c->tm;
    int64_t at = c->cycles;
    for (int i = 0; i < 4; i++) {
        int64_t hit = -(int64_t)((a < t->w[i].a + t->w[i].n) & (t->w[i].a < a + n));
        at = later(at, t->w[i].t & hit);
    }
    c->cycles = at;
}

static inline void t_read(Core *c, uint32_t a, uint32_t n, int program) {
    Timing *t = &c->tm;
    if (a >= FLASH_LO) { if (a < FLASH_HI) flash_data(c, a); return; }
    if (a - 0x4000 < 0x4000 && c->ptype[a >> 6] == PT_IO) {
        c->cycles = later(c->cycles, t->pf_until);
        if (a >= 0x6000) c->cycles += 2;
    } else if (c->cycles < t->w_until && !program) w_conflict(c, a, n);
}

static inline void t_write(Core *c, uint32_t a, uint32_t n) {
    Timing *t = &c->tm;
    if (a >= 0x4000 && a < 0x8000 && c->ptype[a >> 6] == PT_IO) {
        if (a - 0x6000 < 0x400 || a - 0x6A00 < 0x600) {
            if (c->cycles == t->pf1_next) c->cycles++;
            t->pf1_next = c->cycles + 1;
        }
        t->pf_until = c->cycles + 1 + PROTECT;
        return;
    }
    t->w_until = c->cycles + 1 + PROTECT;
    uint32_t i = t->w_i++ & 3;
    t->w[i].a = a; t->w[i].n = n; t->w[i].t = t->w_until;
}

/* accesses of an executing instruction; prd/pwr: program space */
static inline uint32_t xrd16(Core *c, uint32_t a) { a &= M22; t_read(c, a, 1, 0); return rd16(c, a); }
static inline uint32_t xrd32(Core *c, uint32_t a) { a &= 0x3FFFFE; t_read(c, a, 2, 0); return rd32(c, a); }
static inline void xwr16(Core *c, uint32_t a, uint32_t v) { a &= M22; t_write(c, a, 1); wr16(c, a, v); }
static inline void xwr32(Core *c, uint32_t a, uint32_t v) { a &= 0x3FFFFE; t_write(c, a, 2); wr32(c, a, v); }
static inline uint32_t prd16(Core *c, uint32_t a) { a &= M22; t_read(c, a, 1, 1); return rd16(c, a); }

/* ------------------------------------------------------------- load */
static void load_enter(Core *c, int k, uint32_t vec) {
    Load *l = &c->load;
    int i = 0;
    while (i < l->n && l->h[i].vec != vec) i++;
    if (i == l->n) {
        if (l->n == LOAD_HANDLERS) { i = LOAD_HANDLERS - 1; }       /* (more handlers than any vector table has) */
        else { memset(&l->h[i], 0, sizeof l->h[i]); l->h[i].vec = vec; l->h[i].k = k; l->n++; }
    }
    if (l->depth == LOAD_DEPTH) { memmove(l->st, l->st + 1, sizeof l->st - sizeof l->st[0]); l->depth--; }
    l->st[l->depth].i = i; l->st[l->depth].t = l->st[l->depth].since = c->cycles; l->st[l->depth].inner = 0;
    l->depth++;
}

static void load_leave(Core *c, int last) {
    Load *l = &c->load;
    if (!l->depth) return;
    int i = l->st[--l->depth].i;
    int64_t took = c->cycles + last - l->st[l->depth].t, own = c->cycles + last - l->st[l->depth].since;
    l->h[i].count++;
    l->h[i].own += own - l->st[l->depth].inner;
    if (took > l->h[i].longest) l->h[i].longest = took;
    if (l->depth) l->st[l->depth - 1].inner += own;
}

static void load_clear(Core *c, int64_t now) {
    Load *l = &c->load;
    int n = 0;
    for (int i = 0; i < l->n; i++) {
        int on = 0;
        for (int d = 0; d < l->depth; d++) if (l->st[d].i == i) { l->st[d].i = n; on = 1; }
        if (!on) continue;
        uint32_t vec = l->h[i].vec;
        int k = l->h[i].k;
        memset(&l->h[n], 0, sizeof l->h[n]);
        l->h[n].vec = vec; l->h[n++].k = k;
    }
    l->n = n;
    for (int d = 0; d < l->depth; d++) { l->st[d].since = now; l->st[d].inner = 0; }
}
