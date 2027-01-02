/* Counts the cycles that instructions take, and finds those that a Cortex-M4 faults on and
 * Unicorn executes.
 *
 * Unicorn calls on_insn (a UC_HOOK_CODE callback) before every instruction, in
 * place of its own instruction counter: a second hook would cost more than the
 * checks, as Unicorn then walks a list at each instruction.  guard.py hands the
 * address of on_insn and a `struct guard` to uc_hook_add.
 *
 * Unicorn cannot stop inside an IT block (it runs one like a single instruction),
 * and calls the hook only for the instructions whose condition holds.  A fault
 * there is prepared for instead: the registers are kept, this load or store and
 * the later ones of the block get an address where nothing is mapped, a later MSR
 * gets the value that its register has, and guard.py puts the registers back when
 * the CPU has stopped, at the end of the block at the latest.
 *
 * Cycles: Cortex-M4 TRM (100166_0001_04), tables 3-1 and 7-1 and section 3.3.3, and Cortex-M0
 * TRM (DDI 0432C), table 3-1, called "table" below.  docs/internals.md, "Instruction times", says
 * what they leave open and what is taken for it.  What an instruction needs whatever its operands
 * are is worked out once, when it runs for the first time (struct insn).
 */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <stdint.h>
#include <string.h>

/* what an instruction may be (insn.kind), and which checks are on (armed) */
enum {
    MULTI = 1,          /* loads or stores several words, or a VFP register: always word aligned */
    SINGLE = 2,         /* loads or stores a word or halfword */
    DIVIDE = 4,
    FP = 8,             /* may be a floating-point instruction */
    CONTROL = 16,       /* MSR; armed: call privilege() when it may give that up */
    EXCLUSIVE = 32,     /* LDREX, STREX and their halfword forms, or TBH */
    WATCH = 64,         /* at a watched address */
    /* armed only */
    FP_OFF = 0x100,     /* no access to the FPU */
    LAZY = 0x200,       /* the frame's FP part is still to be stored */
    TRAP = 0x400,       /* CCR.UNALIGN_TRP */
    REFUSED = 0x800,    /* hit only: a peripheral refused the access, see on_refused */
};

/* how the time of an instruction is found */
enum {
    PLAIN,              /* insn.cycles */
    ITBLOCK,
    STACK,              /* loads and stores with SP, which are taken for RAM */
    MEMORY,             /* one load or store of up to a word */
    LITERAL,            /* a load at a distance from the PC */
    SEVERAL,            /* loads and stores of cycles - 1 words */
    TABLE,              /* TBB TBH */
    BARRIER,
    DIVISION,
    FPU,
};

enum { NONE = 0xff };   /* no register */

/* insn.flags */
enum {
    KNOWN = 1,          /* the rest is filled in */
    PAIRED = 2,         /* insn.pair, too */
    OTHER_UNIT = 4,     /* (part of) it is in another unit of the flash than the instruction before it */
    STORE = 8,
    SLOW = 16,          /* not for the short way in on_insn */
    SINGLY = 32,        /* LDR, STR, LDREX, STREX: pipelined behind a load */
};

/* what is known about the instruction at an address */
struct insn {
    uint8_t flags, kind, how;
    uint8_t cycles;     /* without wait states, and if the one before it does not matter */
    int8_t pair;        /* more or less if it follows the one before it */
    uint8_t size;
    uint8_t refill;     /* if it branches: cycles to refill the pipeline (P in the table) */
    uint8_t result;     /* the register that it computes */
    uint8_t loaded;     /* the register that it loads, single loads only */
    uint8_t base, index, shift;         /* the address: R[base] + offset + (R[index] << shift) */
    uint8_t align;      /* 1 for halfwords, 3 for words */
    int16_t offset;
};

/* what memory costs when code runs from it */
enum { FLASH, SYSTEM_BUS, NO_WAIT };

struct region {
    uint32_t base, size;
    const uint8_t *host;
    struct insn *insns;         /* one per halfword, or NULL: worked out each time */
    uint32_t speed;
};

/* A cache of the flash: "lines" lines in sets of "ways", each of 1 << shift bytes, filled in parts of
 * 1 << part bytes.  The least recently used line of a set is replaced. */
#define LINES 512
struct cache {
    uint32_t on, lines, ways, shift, part, tick;
    uint32_t used[LINES], tag[LINES];           /* tag: line number + 1 */
    uint8_t valid[LINES];                       /* parts that are there */
    uint16_t where[0x8000];                     /* by line number: slot + 1 */
};

struct guard {
    uint64_t now, limit;        /* the CPU's cycles so far, and when to stop */
    uint64_t insns;             /* instructions so far, */
    uint64_t from;              /* and when the CPU was started: it does at least one */
    uint64_t bus_free;          /* when the store in the write buffer is done */
    uint32_t next;              /* the address behind the last instruction */
    uint32_t armed;
    const struct insn *last;    /* the last instruction */
    const uint32_t *env;        /* R0 to R15 in Unicorn's memory, or NULL: see registers() */
    uint32_t hit;               /* the check that stopped the CPU before the instruction, or 0 */
    uint32_t addr;              /* the address of the data */
    uint32_t skip;              /* let the instruction at this address through once (even address; else 1) */
    struct region mem[4];       /* where code can be */
    uint32_t watch[16], watches;        /* addresses that visit() is called for */
    uint32_t pc;                /* of the instruction with the hit */
    uint32_t saved;             /* the registers were kept, as the CPU may stop later */
    uint32_t regs[16];          /* R0-R12, SP, LR, xPSR with the ITSTATE of the instruction */
    uint32_t fp[34];            /* S0-S31, FPSCR, CONTROL */
    uint32_t it_at, it_state;   /* address and ITSTATE of an instruction of the last IT block */
    int (*visit)(uint32_t pc);  /* returns whether the CPU is to stop before the instruction */
    void (*privilege)(void);
    int (*stop)(void *uc);      /* uc_emu_stop */
    int (*reg_read)(void *uc, int regid, void *value);  /* uc_reg_read */
    int (*reg_write)(void *uc, int regid, const void *value);   /* uc_reg_write */
    int32_t r0, sp, lr, xpsr, s0, fpscr, control;       /* register numbers */
    int32_t special[21];        /* the same by the SYSm of an MSR, 0: none, or in regs[] */
    /* -- time */
    uint32_t expired;           /* stopped at the limit */
    uint32_t m0;                /* a Cortex-M0 */
    struct insn fleeting[2];    /* the last two instructions of memory without entries */
    uint32_t wait;              /* flash: wait states */
    uint32_t unit;              /* it is read in units of 1 << unit bytes */
    uint32_t prefetch, ahead;   /* on; how many units it reads ahead */
    uint32_t data_buffer;       /* the unit read last for data is kept */
    uint32_t data_unit;         /* its number + 1 */
    uint32_t pre_unit;          /* the prefetched unit */
    uint64_t pre_ready;         /* when it is there */
    uint32_t apb[2];            /* HCLK / PCLK1 and PCLK2 */
    uint32_t bridge;            /* AHB cycles that the bridge to a slower APB adds */
    uint64_t fp_free;           /* when the division or square root is done */
    uint64_t fp_insn;           /* number of the last FP arithmetic instruction, */
    uint32_t fp_result;         /* and the S register with its result */
    uint32_t lazy;              /* an exception frame has room for the FP registers, which are still to be stored */
    struct cache icache, dcache;
};

static uint8_t classify(uint32_t hw)
{
    uint32_t op = hw >> 11, rn = hw & 15, sp_pc = rn == 13 || rn == 15;

    if (op < 0x1d) {
        switch (hw >> 9) {
        case 0x28: case 0x29: case 0x2c: case 0x2d: case 0x2f:  /* STR STRH LDR LDRH LDRSH, register offset */
            return SINGLE;
        }
        if (op == 0x0c || op == 0x0d || op == 0x10 || op == 0x11)       /* STR LDR STRH LDRH, immediate */
            return SINGLE;
        return op == 0x18 || op == 0x19 ? MULTI : 0;                    /* STM LDM */
    }
    if ((hw & 0xfe40) == 0xe800)                /* LDM STM: with SP always aligned */
        return sp_pc || !(((hw >> 7) ^ (hw >> 8)) & 1) ? 0 : MULTI;
    if ((hw & 0xfe40) == 0xe840)
        return hw & 0x120 ? (sp_pc ? 0 : MULTI) : EXCLUSIVE;            /* LDRD STRD : LDREX.. TBB */
    if ((hw & 0xec00) == 0xec00)
        return FP | ((hw & 0xfe00) == 0xec00 && (hw & 0xffe0) != 0xec40 && !sp_pc ? MULTI : 0);
    if ((hw & 0xffd0) == 0xfb90)
        return DIVIDE;
    if ((hw & 0xfff0) == 0xf380)
        return CONTROL;
    if ((hw & 0xfe00) == 0xf800 && (hw & 0x60) && (hw & 0x60) != 0x60)  /* STRH STR LDRH LDRSH LDR, 32 bits */
        return SINGLE;
    return 0;
}

static int reg_id(const struct guard *g, uint32_t n)
{
    return n < 13 ? g->r0 + (int32_t)n : n == 13 ? g->sp : g->lr;
}

static uint32_t reg(void *uc, const struct guard *g, uint32_t n)
{
    uint32_t v = 0;
    if (g->env)
        return g->env[n];
    g->reg_read(uc, reg_id(g, n), &v);
    return v;
}

/* the ITSTATE of the instruction at pc, 0 outside an IT block */
static uint32_t in_block(const struct guard *g, uint32_t pc)
{
    uint32_t at = g->it_at, st = g->it_state;
    const struct region *r = g->mem;

    if (pc - at >= 16)
        return 0;
    while (pc - r->base >= r->size)
        if (++r == g->mem + 4)
            return 0;
    for (; st & 15; st = st & 7 ? (st & 0xe0) | (st << 1 & 0x1f) : 0) {
        if (at == pc)
            return st;
        if (at - r->base >= r->size)
            return 0;
        at += r->host[at - r->base + 1] >= 0xe8 ? 4 : 2;
    }
    return 0;
}

static void keep(void *uc, struct guard *g, uint32_t it)
{
    uint32_t i;

    for (i = 0; i < 15; i++)
        g->regs[i] = reg(uc, g, i);
    g->reg_read(uc, g->xpsr, &g->regs[15]);
    g->regs[15] = (g->regs[15] & ~0x0600fc00u) | (it & 0xfc) << 8 | (it & 3) << 25;
    for (i = 0; i < 32; i++)
        g->reg_read(uc, g->s0 + (int32_t)i, &g->fp[i]);
    g->reg_read(uc, g->fpscr, &g->fp[32]);
    g->reg_read(uc, g->control, &g->fp[33]);
    g->saved = 1;
}

/* have the instruction, if it is a load or store, use an address where nothing is mapped,
 * and if it is an MSR, change nothing */
static void divert(void *uc, const struct guard *g, uint32_t hw, uint32_t hw2)
{
    static const uint32_t nowhere = 0xf1000000, zero = 0;
    uint32_t op = hw >> 11, base = 15, index = 15, v = 0;

    if ((hw & 0xfff0) == 0xf380) {
        if ((hw2 & 0xff) < 21 && g->special[hw2 & 0xff]) {
            g->reg_read(uc, g->special[hw2 & 0xff], &v);
            g->reg_write(uc, reg_id(g, hw & 15), &v);
        }
        return;
    }
    if (op == 0x0a || op == 0x0b)
        base = hw >> 3 & 7, index = hw >> 6 & 7;
    else if (op >= 0x0c && op <= 0x11)
        base = hw >> 3 & 7;
    else if (op == 0x12 || op == 0x13 || (hw & 0xf600) == 0xb400)       /* with SP, PUSH, POP */
        base = 13;
    else if (op == 0x18 || op == 0x19)
        base = hw >> 8 & 7;
    else if ((hw & 0xfe00) == 0xe800 || (hw & 0xfe00) == 0xf800 || (hw & 0xfe00) == 0xec00) {
        base = hw & 15;
        if ((hw & 0xfff0) == 0xe8d0 || ((hw & 0xfe80) == 0xf800 && !(hw2 & 0x800)))
            index = hw2 & 15;
    }
    if (base == 15)                     /* no memory access, or a literal */
        return;
    if (index != 15)
        g->reg_write(uc, reg_id(g, index), &zero);
    g->reg_write(uc, reg_id(g, base), &nowhere);
}

/* A peripheral refuses the access of the instruction at pc, which is being executed.  The CPU
 * stops after it at the earliest, so what it loads is taken back like after a fault in an IT block. */
static void on_refused(void *uc, struct guard *g, uint32_t pc)
{
    if (g->saved)
        return;
    keep(uc, g, in_block(g, pc));
    g->hit = REFUSED;
    g->limit = 0;
    g->pc = pc;
    g->stop(uc);
}

/* -- what is known about an instruction ---------------------------------------------------- */
static void know16(struct insn *e, uint32_t hw, uint32_t m0)
{
    uint32_t op = hw >> 11, n = __builtin_popcount(hw & 0x1ff), i = hw >> 6 & 31;
    uint32_t direct = m0 ? 2 : 1, computed = 2, loaded = 3;     /* P: see docs */

    if (op < 8) {                               /* shift, add, subtract, move, compare */
        if (op != 5)
            e->result = op < 4 ? hw & 7 : hw >> 8 & 7;
    } else if (op == 8 && i < 16) {             /* MULS: 1 cycle on a Cortex-M0, too, see docs */
        if (i != 8 && i != 10 && i != 11)       /* TST CMP CMN */
            e->result = hw & 7;
    } else if (op == 8) {                       /* ADD CMP MOV BX BLX */
        if (i >= 28 || (i >> 2 != 5 && (hw & 0x87) == 0x87))
            e->refill = computed;
        else if (i >> 2 != 5)
            e->result = (hw & 7) | (hw >> 4 & 8);
    } else if (op == 9) {
        e->how = LITERAL;
        e->cycles = 2;
        e->loaded = hw >> 8 & 7;
        e->base = 15;
        e->offset = 4 * (hw & 0xff);
        e->align = 3;
    } else if (op <= 0x11) {
        e->how = MEMORY;
        e->cycles = 2;
        e->base = hw >> 3 & 7;
        if (op < 0x0c) {
            static const uint8_t aligns[8] = {3, 1, 0, 0, 3, 1, 0, 1};
            e->align = aligns[hw >> 9 & 7];
            e->index = hw >> 6 & 7;
            i = (hw >> 9 & 7) < 3;
        } else {
            e->align = op < 0x0e ? 3 : op < 0x10 ? 0 : 1;
            e->offset = (hw >> 6 & 31) * (e->align + 1);
            i = !(op & 1);
            if (i && !m0)                       /* "always one cycle" (M4 TRM, 3.3.3) */
                e->cycles = 1;
        }
        if (i)
            e->flags |= STORE;
        else
            e->loaded = hw & 7;
    } else if (op <= 0x13) {
        e->how = STACK;
        e->cycles = !m0 && op == 0x12 ? 1 : 2;
        e->base = 13;
        if (op == 0x13)
            e->loaded = hw >> 8 & 7;
    } else if (op <= 0x15) {                    /* ADR, ADD Rd, SP */
        e->result = hw >> 8 & 7;
    } else if (op <= 0x17) {
        if ((hw & 0xff00) == 0xb000) {          /* ADD SUB SP */
            e->result = 13;
        } else if ((hw & 0xff00) == 0xb200 || (hw & 0xff00) == 0xba00) {        /* extend, reverse */
            e->result = hw & 7;
        } else if ((hw & 0xf500) == 0xb100) {   /* CBZ CBNZ */
            e->refill = direct;
        } else if ((hw & 0xf600) == 0xb400) {
            e->how = STACK;
            e->cycles = 1 + n;
            e->base = 13;
            if ((hw & 0xff00) == 0xbd00)
                e->refill = loaded;
        } else if ((hw & 0xff00) == 0xbf00 && hw & 15) {
            e->how = ITBLOCK;
        } else if (m0 && (hw & 0xffef) == 0xbf20) {             /* WFE WFI */
            e->cycles = 2;
        }
    } else if (op <= 0x19) {
        e->how = SEVERAL;
        e->cycles = 1 + __builtin_popcount(hw & 0xff);
        e->base = hw >> 8 & 7;
        if (op == 0x18)
            e->flags |= STORE;
    } else if (op == 0x1c || (hw & 0x0f00) < 0x0e00) {          /* B */
        e->refill = direct;
    }
}

static void know32(struct insn *e, uint32_t hw, uint32_t hw2, uint32_t m0)
{
    uint32_t rn = hw & 15;

    if (!(hw & 0x10))
        e->flags |= STORE;                      /* counts for loads and stores only */
    e->base = rn;
    if ((hw & 0xfe40) == 0xe800) {              /* LDM STM */
        e->how = rn == 13 ? STACK : SEVERAL;
        e->cycles = 1 + __builtin_popcount(hw2);
        if (hw & 0x10 && hw2 & 0x8000)
            e->refill = 3;
    } else if ((hw & 0xfe40) == 0xe840 && hw & 0x120) {         /* LDRD STRD */
        e->how = SEVERAL;
        e->cycles = 3;
        if (hw & 0x100)
            e->offset = hw & 0x80 ? (int)(4 * (hw2 & 0xff)) : -(int)(4 * (hw2 & 0xff));
    } else if ((hw & 0xfe40) == 0xe840 && hw & 0x80 && (hw2 & 0xffe0) == 0xf000) {
        e->how = TABLE;                         /* "at least six cycles" (M4 TRM, 3.3.3) */
        e->cycles = e->refill = 3;
        e->index = hw2 & 15;
        e->shift = hw2 >> 4 & 1;
    } else if ((hw & 0xfe40) == 0xe840) {       /* LDREX STREX: as LDR */
        e->how = SEVERAL;
        e->flags |= SINGLY;
        e->cycles = 2;
        if (hw & 0x10)
            e->loaded = hw2 >> 12;
    } else if ((hw & 0xec00) == 0xec00) {
        e->how = FPU;
        if ((hw & 0xfe00) != 0xec00 || (hw & 0xffe0) == 0xec40)
            e->base = NONE;                     /* no memory access */
    } else if ((hw & 0xfe00) == 0xf800) {
        if (hw & 0x10 && hw2 >> 12 == 15 && !(hw & 0x40))
            return;                             /* a memory hint */
        e->how = MEMORY;
        e->cycles = 2;
        e->align = hw & 0x40 ? 3 : hw & 0x20 ? 1 : 0;
        if (rn == 15) {
            e->how = LITERAL;
            e->offset = hw & 0x80 ? (int)(hw2 & 0xfff) : -(int)(hw2 & 0xfff);
        } else if (hw & 0x80) {
            e->offset = hw2 & 0xfff;
        } else if (!(hw2 & 0x800)) {
            e->index = hw2 & 15;
            e->shift = hw2 >> 4 & 3;
        } else if (hw2 & 0x400) {               /* else post-indexed */
            e->offset = hw2 & 0x200 ? (int)(hw2 & 0xff) : -(int)(hw2 & 0xff);
        }
        if (!(hw & 0x10)) {
            if (e->index == NONE)
                e->cycles = 1;
        } else if (hw2 >> 12 == 15) {
            e->refill = 3;                      /* to the PC */
        } else {
            e->loaded = hw2 >> 12;
        }
    } else if ((hw & 0xffd0) == 0xfb90) {
        e->how = DIVISION;
        e->result = hw2 >> 8 & 15;
    } else if ((hw & 0xf800) == 0xf000 && hw2 & 0x8000) {
        if (hw2 & 0x5000 || (hw & 0x0380) != 0x0380) {          /* B BL */
            e->refill = m0 ? 2 : 1;
            e->cycles = m0 && hw2 & 0x4000 ? 2 : 1;
        } else if ((hw & 0xfff0) == 0xf3b0) {
            if (m0)
                e->cycles = 4;
            else if ((hw2 & 0xf0) != 0x20) {    /* DSB DMB ISB: 1 + B; else CLREX */
                e->how = BARRIER;
                e->cycles = (hw2 & 0xf0) == 0x60 ? 4 : 1;
            }
        } else if ((hw & 0xfff0) != 0xf3a0) {   /* else hints */
            e->cycles = m0 ? 4 : 2;             /* MSR MRS: 1 or 2 (table) */
        }
    } else if ((hw2 & 0x0f00) != 0x0f00) {      /* data processing; else TST, CMP ... */
        e->result = hw2 >> 8 & 15;
    }
}

static void know(const struct guard *g, struct insn *e, const struct region *r, uint32_t pc, uint32_t hw, uint32_t hw2)
{
    uint32_t off = pc - r->base, i;

    memset(e, 0, sizeof *e);
    e->kind = classify(hw);
    e->cycles = 1;
    e->size = hw >= 0xe800 ? 4 : 2;
    e->result = e->loaded = e->base = e->index = NONE;
    if (hw >= 0xe800)
        know32(e, hw, hw2, g->m0);
    else
        know16(e, hw, g->m0);
    if (e->how == MEMORY || e->how == LITERAL || (e->how == STACK && e->size == 2 && hw >> 13 == 4))
        e->flags |= SINGLY;
    if (e->how != PLAIN && e->how != MEMORY && e->how != STACK)
        e->flags |= SLOW;
    if (!r->insns || (off - 1) >> g->unit != (off + e->size - 1) >> g->unit)
        e->flags |= OTHER_UNIT;
    for (i = 0; i < g->watches; i++)
        if (g->watch[i] - g->mem[0].base == off)        /* the flash's other address shares the entry */
            e->kind |= WATCH;
    e->flags |= KNOWN;
}

/* One cycle less for a single load or store right behind a load, one more for any whose address was computed by
 * the instruction before (M4 TRM, 3.3.3).  An IT is folded onto a 16-bit instruction before it (table). */
static int pairing(const struct guard *g, const struct insn *e, const struct insn *last)
{
    if (e->how == ITBLOCK)
        return last->size == 2 ? -1 : 0;
    if (g->m0 || e->how == PLAIN || e->how == BARRIER || e->how == DIVISION)
        return 0;
    if (last->loaded != NONE)
        return e->flags & SINGLY && e->cycles > 1 && last->loaded != e->base && last->loaded != e->index ? -1 : 0;
    return last->result != NONE && (last->result == e->base || last->result == e->index);
}

/* -- memory ---------------------------------------------------------------------------------- */
/* whether the cache has the part of the flash at this offset */
static int cached(struct cache *c, uint32_t off)
{
    uint32_t slot;

    if (!c->on || !(slot = c->where[off >> c->shift & 0x7fff]))
        return 0;
    c->used[--slot] = ++c->tick;
    return c->valid[slot] >> (off >> c->part & ((1u << (c->shift - c->part)) - 1)) & 1;
}

/* it was read from the flash: the cache keeps it */
static void cache(struct cache *c, uint32_t off)
{
    uint32_t line = off >> c->shift & 0x7fff, slot = c->where[line], i, first;

    if (!c->on)
        return;
    if (!slot--) {
        first = line % (c->lines / c->ways) * c->ways;
        for (slot = first, i = first + 1; i < first + c->ways; i++)
            if (c->used[i] < c->used[slot])
                slot = i;
        if (c->tag[slot])
            c->where[c->tag[slot] - 1] = 0;
        c->where[line] = slot + 1;
        c->tag[slot] = line + 1;
        c->used[slot] = ++c->tick;
        c->valid[slot] = 0;
    }
    c->valid[slot] |= 1 << (off >> c->part & ((1u << (c->shift - c->part)) - 1));
}

/* code is fetched from another unit of the flash than before */
static inline void fetch(struct guard *g, uint32_t off)
{
    uint32_t unit = off >> g->unit, sequential = g->prefetch && unit == g->pre_unit, period = g->wait + 1;

    if (!g->wait)
        return;
    if (!cached(&g->icache, off)) {
        if (!sequential) {
            g->now += g->wait;
            cache(&g->icache, off);
        } else if (g->pre_ready > g->now) {
            g->now = g->pre_ready;
        }
    }
    if (g->prefetch) {                  /* the next one is read from now on, or was already, as far as there was room */
        if (!sequential)
            g->pre_ready = g->now;
        else if (g->pre_ready + (g->ahead - 1) * period < g->now)
            g->pre_ready = g->now - (g->ahead - 1) * period;
        g->pre_ready += period;
        g->pre_unit = unit + 1;
    }
}

/* Code is fetched from the SRAM over the system bus, where a word takes two cycles
 * (M4 TRM, 2.3.1 "Pipelined instruction fetches"). */
static void fetch_slowly(struct guard *g, uint32_t pc)
{
    uint32_t unit = pc >> 2 | 0x80000000;

    if (g->pre_unit != unit)
        g->now++;
    else if (g->pre_ready > g->now)
        g->now = g->pre_ready;
    g->pre_ready = g->now + 2;
    g->pre_unit = unit + 1;
}

/* an access to n words at addr, which takes "cycles" without wait states */
static void data(struct guard *g, uint32_t addr, uint32_t n, int store, uint32_t cycles)
{
    uint32_t off, div, i, unit, waits, busy, modify = 0;
    uint64_t t;

    if (g->bus_free > g->now)                   /* the write buffer has one entry (M4 TRM, 3.5) */
        g->now = g->bus_free;
    t = g->now;
    g->now += cycles;
    if (addr >> 29 == 1 || addr >> 29 > 2)      /* SRAM; the core's own registers; external memory: not modelled */
        return;
    if (addr >> 29 == 0) {
        off = addr >= g->mem[0].base ? addr - g->mem[0].base : addr;
        if (store || !g->wait || off >= g->mem[0].size || (addr < g->mem[0].base && g->mem[2].speed != FLASH))
            return;
        for (i = 0, waits = 0; i < n; i++, off += 4) {
            unit = (off >> g->unit) + 1;
            if (g->data_buffer && unit == g->data_unit)
                continue;
            g->data_unit = unit;
            if (cached(&g->dcache, off))
                continue;
            cache(&g->dcache, off);
            waits += g->wait;
        }
        if (waits && g->pre_ready > t)          /* the flash is read for one thing at a time */
            g->pre_ready += waits + 1;
        g->now += waits;
        return;
    }
    if ((addr & 0x1e000000) == 0x02000000) {    /* bit-band alias: a store reads and writes (M4 TRM, 3.7.1) */
        addr = addr >> 5 & 0xfffff;
        modify = !!store;
    }
    addr &= 0x1fffffff;
    if (addr >= 0x18000)                        /* on the AHB */
        return;
    /* A transfer on an APB: from the next edge of its clock on two of its cycles, and what the bridge adds if the
     * AHB is faster.  The instruction's own cycles have one per word for the bus already. */
    div = g->apb[addr >= 0x10000];
    busy = (div - (t + 1) % div) % div + 2 * div * (n + modify) + (div > 1 ? g->bridge : 0);
    if (!store || g->m0) {
        g->now += busy - n;
    } else {                                    /* the last word waits in the write buffer */
        g->bus_free = t + 1 + busy;
        g->now += (n - 1) * (2 * div - 1);
    }
}

/* -- execution ------------------------------------------------------------------------------- */
static uint32_t address(void *uc, const struct guard *g, const struct insn *e, uint32_t pc)
{
    uint32_t addr = (e->base == 15 ? (pc + 4) & ~3u : e->base == NONE ? 0 : reg(uc, g, e->base)) + e->offset;

    return e->index == NONE ? addr : addr + (reg(uc, g, e->index) << e->shift);
}

/* between 2 and 12 cycles, by the bits of the quotient (table; how exactly is not documented) */
static uint32_t divide(void *uc, const struct guard *g, uint32_t hw, uint32_t hw2)
{
    uint32_t n = reg(uc, g, hw & 15), d = reg(uc, g, hw2 & 15);

    if (!(hw & 0x20)) {                         /* SDIV */
        n = (int32_t)n < 0 ? -n : n;
        d = (int32_t)d < 0 ? -d : d;
    }
    if (!d || n < d)
        return 2;
    return 2 + (10 * (__builtin_clz(d) - __builtin_clz(n) + 1) + 31) / 32;
}

/* table 7-1 of the M4 TRM and its notes */
static void fpu(void *uc, struct guard *g, uint32_t pc, uint32_t hw, uint32_t hw2)
{
    uint32_t d = (hw2 >> 11 & 30) | (hw >> 6 & 1), n = (hw << 1 & 30) | (hw2 >> 7 & 1),
             m = (hw2 << 1 & 30) | (hw2 >> 5 & 1), last, one, cycles = 1, result = NONE, uses = 0;

    if ((hw2 & 0x0e00) != 0x0a00) {
        g->now++;
        return;
    }
    if (g->fp_free > g->now)
        g->now = g->fp_free;
    if (g->lazy) {                              /* 29 - 12 cycles: see docs */
        g->lazy = 0;
        g->now += 17;
    }
    last = g->fp_insn + 1 == g->insns ? g->fp_result : NONE;
    if ((hw & 0xfe00) == 0xec00) {
        if ((hw & 0xffe0) == 0xec40) {          /* VMOV of two registers */
            g->now += 2 + (hw & 0x10 && last != NONE && last - m < 2);
            return;
        }
        one = (hw & 0x120) == 0x100;            /* VLDR VSTR; else several */
        cycles = one ? 1 + (hw2 >> 8 & 1) : hw2 & 0xff;
        if (!(hw & 0x10) && last != NONE && last - (hw2 & 0x100 ? d & ~1u : d) < cycles)
            g->now++;
        n = (hw & 15) == 15 ? (pc + 4) & ~3u : reg(uc, g, hw & 15);
        if (one)
            n += hw & 0x80 ? 4 * (hw2 & 0xff) : -4 * (hw2 & 0xff);
        data(g, n, cycles, !(hw & 0x10), 1 + cycles);
        return;
    }
    if (hw2 & 0x10) {                           /* to and from core registers */
        g->now += !(hw & 0xe0) && !(hw2 & 0x100) ? 2 + (hw & 0x10 && last == n) : 1;
        return;
    }
    switch ((hw >> 5 & 4) | (hw >> 4 & 3)) {
    case 0: case 1: case 5: case 6:             /* VMLA VNMLA VFNMA VFMA: the addend is used a cycle later */
        cycles = 3;
        /* fall through */
    case 2: case 3:                             /* VMUL VADD VSUB */
        uses = last == n || last == m;
        result = d;
        break;
    case 4:                                     /* VDIV: integer instructions go on meanwhile */
        uses = last == n || last == m;
        result = d;
        g->fp_free = g->now + uses + 14;
        break;
    default:
        uses = hw2 & 0x40 && (last == m || ((hw & 14) == 4 && last == d));
        if ((hw & 15) == 1 && (hw2 & 0xc0) == 0xc0) {           /* VSQRT */
            result = d;
            g->fp_free = g->now + uses + 14;
        } else if (hw2 & 0x40 && ((hw & 15) == 2 || (hw & 15) == 3 || (hw & 15) >= 7))            /* VCVT */
            result = d;
    }
    g->now += cycles + uses;
    g->fp_insn = g->insns;
    g->fp_result = result;
}

/* the last instruction, if the CPU came to the next one by other ways: that is still to be fetched */
static const struct insn nothing = {.result = NONE, .loaded = NONE, .size = 4};
/* or was where nothing is known about its instructions */
static const struct insn outside = {.result = NONE, .loaded = NONE, .size = 4, .refill = 1};

/* the instruction at pc is executed; addr, if known: of its data */
static void execute(void *uc, struct guard *g, struct insn *e, uint32_t pc, const uint8_t *p, int follows,
                    uint32_t known, uint32_t addr)
{
    uint32_t hw = p[0] | p[1] << 8, cycles = e->cycles;

    g->insns++;
    if (follows && g->last != &nothing && g->last != &outside) {
        if (!(e->flags & PAIRED)) {
            e->pair = pairing(g, e, g->last);
            e->flags |= PAIRED;
        }
        cycles += e->pair;
    }
    g->next = pc + e->size;
    g->last = e;
    switch (e->how) {
    case ITBLOCK:
        g->it_at = pc + 2;
        g->it_state = hw & 0xff;
        /* fall through */
    case PLAIN:
        g->now += cycles;
        break;
    case STACK:
        data(g, 0x20000000, 1, 0, cycles);
        break;
    case MEMORY:
    case LITERAL:
        if (!known)
            addr = address(uc, g, e, pc);
        if (!(e->flags & STORE) && addr & e->align)             /* in two or three parts (M4 TRM, 3.3.3) */
            cycles += e->align == 3 && addr & 1 ? 2 : 1;
        data(g, addr, 1, e->flags & STORE, cycles);
        break;
    case SEVERAL:
        data(g, address(uc, g, e, pc), e->cycles - 1, e->flags & STORE, cycles);
        break;
    case TABLE:
        data(g, address(uc, g, e, pc), 1, 0, cycles);
        break;
    case BARRIER:
        if (g->bus_free > g->now)
            g->now = g->bus_free;
        g->now += cycles;
        break;
    case DIVISION:
        g->now += divide(uc, g, hw, p[2] | p[3] << 8);
        break;
    case FPU:
        g->now += cycles - e->cycles;
        fpu(uc, g, pc, hw, p[2] | p[3] << 8);
        break;
    }
}

/* the cycles of the branch to pc, where an instruction of this size is: P goes up to 3, "depending on the
 * alignment and width of the target instruction" (table) */
static inline uint32_t refills(const struct guard *g, uint32_t pc, uint32_t size)
{
    uint32_t p = g->last->refill;

    return p && p < 3 && !g->m0 && pc & 2 && size == 4 ? p + 1 : p;
}

/* The CPU is at pc, which is not behind the last instruction: that was a branch, or it is in an IT block
 * and the instructions between are those whose condition does not hold, which take a cycle each.  */
static void jumped(struct guard *g, const struct region *r, uint32_t pc)
{
    uint32_t at = g->next, st;
    const struct region *b = g->mem;

    if (pc - at <= 16 && (st = in_block(g, at))) {
        while (at - b->base >= b->size)
            b++;
        for (; st & 15 && at != pc && at - b->base < b->size; st = st & 7 ? (st & 0xe0) | (st << 1 & 0x1f) : 0) {
            at += b->host[at - b->base + 1] >= 0xe8 ? 4 : 2;
            g->now++;
            g->insns++;
        }
    }
    if (at != pc)
        g->now += refills(g, pc, r && r->host[pc - r->base + 1] >= 0xe8 ? 4 : 2);
    g->next = pc;
}

/* The checks that are on for the instruction: returns the one that it does not pass, or 0. */
static uint32_t check(void *uc, struct guard *g, const struct insn *e, uint32_t pc, uint32_t hw, uint32_t hw2,
                      uint32_t *address_of_data, uint32_t *known)
{
    uint32_t kind = e->kind & ~(uint32_t)WATCH, base = hw & 15, addr = 0, align = 3, offset = 0, hit = 0;

    if (!(kind & g->armed))
        return 0;
    if (kind & FP) {
        if ((hw2 & 0x0e00) != 0x0a00)           /* another coprocessor */
            return 0;
        if (g->armed & FP_OFF)
            hit = FP;
        else if (kind & g->armed & MULTI && (addr = reg(uc, g, base)) & 3) {
            hit = MULTI;
            offset = (hw & 0x120) == 0x100;     /* VLDR VSTR */
        }
    } else if (kind == MULTI) {
        if (e->size == 2)
            base = hw >> 8 & 7;
        if ((addr = reg(uc, g, base)) & 3)
            hit = MULTI;
        offset = (hw & 0xff40) == 0xe940;       /* LDRD STRD but for the post-indexed ones */
    } else if (kind == DIVIDE) {
        if (!reg(uc, g, hw2 & 15))
            hit = DIVIDE;
    } else if (kind == CONTROL) {
        if ((hw2 & 0xffff) == 0x8814 && reg(uc, g, base) & 1)
            g->privilege();                     /* before it is done: the rest of an IT block counts too */
    } else if (kind == EXCLUSIVE) {
        if (hw & 0x80) {                        /* halfword and byte forms, TBB and TBH */
            if ((hw2 & 0xffe0) == 0xf000) {
                if (!(hw2 & 0x10) || !(g->armed & TRAP) || base == 15)
                    return 0;
                addr = reg(uc, g, base) + 2 * reg(uc, g, hw2 & 15);
            } else if ((hw2 & 0xf0) == 0x50) {
                addr = reg(uc, g, base);
            } else {
                return 0;
            }
            align = 1;
        } else {
            addr = reg(uc, g, base) + 4 * (hw2 & 0xff);
        }
        if (addr & align)
            hit = EXCLUSIVE;
    } else if (kind == SINGLE) {
        if (e->how == PLAIN)
            return 0;                           /* a memory hint */
        *address_of_data = addr = address(uc, g, e, pc);
        *known = 1;
        if (addr & e->align && (g->armed & TRAP || (addr >> 29 == 2) || addr >> 29 >= 5))
            hit = SINGLE;
    }
    if (hit && g->skip == pc) {
        g->skip = 1;
        return 0;
    }
    if (!hit) {
        if (kind & FP && g->armed & LAZY)
            g->armed &= ~(uint32_t)(LAZY | FP); /* it is stored now: guard.py does so in advance */
        return 0;
    }
    if (offset)
        addr += hw & 0x80 ? 4 * (hw2 & 0xff) : -4 * (hw2 & 0xff);
    *address_of_data = addr;
    return hit;
}

static __attribute__((noinline)) void any_insn(void *uc, struct guard *g, uint32_t pc, uint32_t size)
{
    uint32_t hw, hw2 = 0, addr = 0, known = 0, hit, it, i, was = g->next, off, end;
    const uint8_t *p;
    const struct region *r = g->mem;
    struct insn *e;
    int follows = pc == g->next;

    if (g->hit) {                               /* in the IT block that ends here, or goes on */
        if (!in_block(g, pc))
            g->stop(uc);
        else if (g->saved) {
            for (; pc - r->base >= r->size; r++)
                ;
            p = r->host + (pc - r->base);
            divert(uc, g, p[0] | p[1] << 8, size == 4 ? p[2] | p[3] << 8 : 0);
        }
        return;
    }
    while (pc - r->base >= r->size)
        if (++r == g->mem + 4) {
            r = NULL;
            break;
        }
    if (!follows)
        jumped(g, r, pc);
    if (g->now >= g->limit && g->insns != g->from) {
        g->stop(uc);
        g->expired = 1;
        if (!in_block(g, pc)) {
            if (!follows) {                     /* see "nothing" */
                g->last = &nothing;
            }
            return;
        }
    }
    if (!r) {                                   /* external memory: its time is not modelled */
        g->insns++;
        g->now += 2;
        g->next = pc + size;
        g->last = &outside;
        return;
    }
    off = pc - r->base;
    p = r->host + off;
    hw = p[0] | p[1] << 8;
    if (hw >= 0xe800)
        hw2 = p[2] | p[3] << 8;
    if (r->insns) {
        e = &r->insns[off >> 1];
        if (!(e->flags & KNOWN))
            know(g, e, r, pc, hw, hw2);
    } else {
        e = &g->fleeting[g->last == &g->fleeting[0]];
        know(g, e, r, pc, hw, hw2);
    }
    end = pc + e->size - 2;
    if (g->last == &nothing) {
        follows = 0;
        if (r->speed == FLASH)
            fetch(g, off);
        else if (r->speed == SYSTEM_BUS)
            fetch_slowly(g, pc);
        was = pc + 1;
    }
    if (r->speed == FLASH) {
        i = (was - 1 - r->base) >> g->unit;
        if (off >> g->unit != i)
            fetch(g, off);
        if ((end - r->base) >> g->unit != off >> g->unit)
            fetch(g, end - r->base);
    } else if (r->speed == SYSTEM_BUS) {
        if (pc >> 2 != (was - 1) >> 2)
            fetch_slowly(g, pc);
        if (end >> 2 != pc >> 2)
            fetch_slowly(g, end);
    }
    if (e->kind & g->armed) {
        if (e->kind & WATCH)
            for (i = 0; i < g->watches; i++)
                if (g->watch[i] == pc && g->visit(pc))
                    goto later;
        if (!(e->flags & KNOWN))                /* visit() has changed something nearby */
            know(g, e, r, pc, hw, hw2);
        hit = check(uc, g, e, pc, hw, hw2, &addr, &known);
        if (hit) {
            g->hit = hit;
            g->limit = 0;                       /* on_insn leaves the next one to any_insn */
            g->addr = addr;
            g->pc = pc;
            it = in_block(g, pc);
            if (!it) {
                g->stop(uc);                    /* the instruction is not executed */
                goto later;
            }
            if (hit != SINGLE || g->armed & TRAP) {
                keep(uc, g, it);
                divert(uc, g, hw, hw2);
                goto later;
            }
        }
    }
    execute(uc, g, e, pc, p, follows, known, addr);
    return;
later:                                          /* it was fetched, but comes again */
    if (!follows)
        g->last = &outside;
}

/* Most instructions take this way, which does the same as any_insn for what is most frequent */
static void on_insn(void *uc, uint64_t address, uint32_t size, void *user_data)
{
    struct guard *g = user_data;
    const struct region *r = g->mem;
    uint32_t pc = (uint32_t)address, off = pc - r->base, next = g->next, cycles, refill = 0, addr, unit;
    const struct insn *e;

    if (off >= r->size)
        goto any;
    e = &r->insns[off >> 1];
    cycles = e->cycles;
    if (pc == next) {
        if ((e->flags & (KNOWN | PAIRED | SLOW)) != (KNOWN | PAIRED) || g->last == &nothing
            || g->last == &outside)
            goto any;
        cycles += e->pair;
    } else {
        if ((e->flags & (KNOWN | SLOW)) != KNOWN || pc - next <= 16 || g->last == &nothing)
            goto any;
        refill = refills(g, pc, e->size);
    }
    if (g->now + refill >= g->limit)
        goto any;
    if (e->how == PLAIN) {
        if (e->kind & g->armed)
            goto any;
    } else {
        if (e->kind & g->armed & ~(uint32_t)SINGLE || g->bus_free > g->now)
            goto any;
        if (e->how == MEMORY) {
            if (!g->env)
                goto any;
            addr = g->env[e->base] + e->offset;
            if (e->index != NONE)
                addr += g->env[e->index] << e->shift;
            if (addr >> 29 != 1 || addr & e->align)
                goto any;
        }
    }
    g->now += refill;
    if (pc != next || e->flags & OTHER_UNIT) {
        unit = off >> g->unit;
        if (unit != (next - 1 - r->base) >> g->unit)
            fetch(g, off);
        off += e->size - 2;
        if (unit != off >> g->unit)
            fetch(g, off);
    }
    g->now += cycles;
    g->insns++;
    g->next = pc + e->size;
    g->last = e;
    return;
any:
    any_insn(uc, g, pc, size);
}

/* Unicorn keeps the registers in memory and passes its address to its own functions.  Takes the place of one of
 * them, whose address is in *slot, for a moment to find it: reading them there is much faster than uc_reg_read. */
static void *env_seen;

static int spy(void *env, int mode, unsigned regid, void *value, size_t *size)
{
    (void)mode, (void)regid, (void)value, (void)size;
    env_seen = env;
    return 0;
}

static void *registers(void *uc, void **slot, int (*reg_read)(void *, int, void *), int regid)
{
    void *was = *slot;
    uint32_t v[4];

    env_seen = NULL;
    *slot = (void *)spy;
    reg_read(uc, regid, v);
    *slot = was;
    return env_seen;
}

/* empties the caches: 1 the instructions', 2 the data's */
static void flush(struct guard *g, uint32_t which)
{
    struct cache *c;

    for (c = &g->icache; which; which >>= 1, c = &g->dcache)
        if (which & 1) {
            c->tick = 0;
            memset(c->used, 0, sizeof c->used);
            memset(c->tag, 0, sizeof c->tag);
            memset(c->where, 0, sizeof c->where);
        }
}

static struct PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_guard", "Instruction times and checks for Unicorn.", -1, NULL, NULL, NULL, NULL, NULL
};

PyMODINIT_FUNC PyInit__guard(void)
{
    PyObject *m = PyModule_Create(&module);
    if (m && (PyModule_AddObject(m, "ON_INSN", PyLong_FromVoidPtr((void *)on_insn)) < 0 ||
              PyModule_AddObject(m, "ON_REFUSED", PyLong_FromVoidPtr((void *)on_refused)) < 0 ||
              PyModule_AddObject(m, "REGISTERS", PyLong_FromVoidPtr((void *)registers)) < 0 ||
              PyModule_AddObject(m, "FLUSH", PyLong_FromVoidPtr((void *)flush)) < 0 ||
              PyModule_AddObject(m, "NOTHING", PyLong_FromVoidPtr((void *)&nothing)) < 0 ||
              PyModule_AddObject(m, "STATE_SIZE", PyLong_FromSize_t(sizeof(struct guard))) < 0 ||
              PyModule_AddObject(m, "INSN_SIZE", PyLong_FromSize_t(sizeof(struct insn))) < 0)) {
        Py_DECREF(m);
        return NULL;
    }
    return m;
}
