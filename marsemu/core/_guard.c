/* Finds instructions that a Cortex-M4 faults on and Unicorn executes.
 *
 * Unicorn calls on_insn (a UC_HOOK_CODE callback) before every instruction, in
 * place of its own instruction counter: a second hook would cost more than the
 * checks, as Unicorn then walks a list at each instruction.  guard.py hands the
 * address of on_insn and a `struct guard` to uc_hook_add.
 */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <stdint.h>
#include <string.h>

/* what an instruction may be (kind[]), and which checks are on (armed) */
enum {
    MULTI = 1,          /* loads or stores several words, or a VFP register: always word aligned */
    SINGLE = 2,         /* loads or stores a word or halfword */
    DIVIDE = 4,
    FP = 8,             /* may be a floating-point instruction */
    CONTROL = 16,       /* MSR; armed: tell when it gives up the privilege */
    EXCLUSIVE = 32,     /* LDREX, STREX and their halfword forms, or TBH */
    WATCH = 64,         /* the first halfword of a watched address */
    /* armed only */
    FP_OFF = 0x100,     /* no access to the FPU */
    LAZY = 0x200,       /* the frame's FP part is still to be stored */
    TRAP = 0x400,       /* CCR.UNALIGN_TRP */
};

struct region {
    uint32_t base, size;
    const uint8_t *host;
};

struct guard {
    uint64_t done, limit;       /* instructions since the start, and when to stop */
    uint32_t armed;
    uint32_t hit;               /* the check that stopped the CPU before the instruction, or 0 */
    uint32_t addr;              /* the address of the data */
    uint32_t skip;              /* let the instruction at this address through once (even address; else 1) */
    struct region mem[3];       /* where code can be */
    uint32_t watch[16], watches;        /* addresses that visit() is called for */
    void (*visit)(uint32_t pc);
    int (*stop)(void *uc);      /* uc_emu_stop */
    int (*reg_read)(void *uc, int regid, void *value);  /* uc_reg_read */
    int32_t r0, sp, lr, xpsr;   /* register numbers */
    uint8_t kind[0x10000];      /* by an instruction's first halfword */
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

static int passes(uint32_t cond, uint32_t psr)
{
    int n = psr >> 31, z = psr >> 30 & 1, c = psr >> 29 & 1, v = psr >> 28 & 1, r;

    switch (cond >> 1) {
    case 0: r = z; break;
    case 1: r = c; break;
    case 2: r = n; break;
    case 3: r = v; break;
    case 4: r = c && !z; break;
    case 5: r = n == v; break;
    case 6: r = n == v && !z; break;
    default: return 1;
    }
    return r ^ (cond & 1);
}

static uint32_t reg(void *uc, const struct guard *g, uint32_t n)
{
    uint32_t v = 0;
    g->reg_read(uc, n < 13 ? g->r0 + (int32_t)n : n == 13 ? g->sp : g->lr, &v);
    return v;
}

static void on_insn(void *uc, uint64_t address, uint32_t size, void *user_data)
{
    struct guard *g = user_data;
    uint32_t pc = (uint32_t)address, hw, hw2 = 0, kind, base, addr, off, hit = 0, align, psr = 0, i;
    const uint8_t *p;
    const struct region *r = g->mem;

    if (++g->done > g->limit) {
        g->stop(uc);
        return;
    }
    while (pc - r->base >= r->size)
        if (++r == g->mem + 3)
            return;
    p = r->host + (pc - r->base);
    hw = p[0] | p[1] << 8;
    kind = g->kind[hw];
    if (!(kind & g->armed))
        return;
    if (kind & WATCH) {
        kind &= ~(uint32_t)WATCH;
        for (i = 0; i < g->watches; i++)
            if (g->watch[i] == pc)
                g->visit(pc);
        if (!(kind & g->armed))
            return;
    }
    if (size == 4)
        hw2 = p[2] | p[3] << 8;
    base = hw & 15;
    addr = 0;
    align = 3;

    if (kind & FP) {
        if ((hw2 & 0x0e00) != 0x0a00)           /* another coprocessor */
            return;
        if (g->armed & FP_OFF)
            hit = FP;
        else if (kind & g->armed & MULTI && (addr = reg(uc, g, base)) & 3)
            hit = MULTI;
    } else if (kind == MULTI) {
        if (size == 2)
            base = hw >> 8 & 7;
        if ((addr = reg(uc, g, base)) & 3)
            hit = MULTI;
    } else if (kind == DIVIDE) {
        if (!reg(uc, g, hw2 & 15))
            hit = DIVIDE;
    } else if (kind == CONTROL) {
        if ((hw2 & 0xffff) == 0x8814 && reg(uc, g, base) & 1)
            hit = CONTROL;
    } else if (kind == EXCLUSIVE) {
        if (hw & 0x80) {                        /* halfword and byte forms, TBB and TBH */
            if ((hw2 & 0xffe0) == 0xf000) {
                if (!(hw2 & 0x10) || !(g->armed & TRAP) || base == 15)
                    return;
                addr = reg(uc, g, base) + 2 * reg(uc, g, hw2 & 15);
            } else if ((hw2 & 0xf0) == 0x50) {
                addr = reg(uc, g, base);
            } else {
                return;
            }
            align = 1;
        } else {
            addr = reg(uc, g, base) + 4 * (hw2 & 0xff);
        }
        if (addr & align)
            hit = EXCLUSIVE;
    } else if (kind == SINGLE) {
        if (size == 2) {
            base = reg(uc, g, hw >> 3 & 7);
            if (hw >> 12 == 5) {
                off = reg(uc, g, hw >> 6 & 7);
                align = (hw >> 9 & 3) == 0 ? 3 : 1;
            } else {
                align = hw >> 12 == 6 ? 3 : 1;
                off = (hw >> 6 & 31) * (align + 1);
            }
            addr = base + off;
        } else {
            align = hw & 0x40 ? 3 : 1;
            if (align == 1 && hw & 0x10 && hw2 >> 12 == 15)
                return;                         /* a memory hint */
            base = base == 15 ? (pc + 4) & ~3u : reg(uc, g, base);
            if ((hw & 15) == 15)
                addr = hw & 0x80 ? base + (hw2 & 0xfff) : base - (hw2 & 0xfff);
            else if (hw & 0x80)
                addr = base + (hw2 & 0xfff);
            else if (!(hw2 & 0x800))
                addr = base + (reg(uc, g, hw2 & 15) << (hw2 >> 4 & 3));
            else if (!(hw2 & 0x400))
                addr = base;                    /* post-indexed */
            else
                addr = hw2 & 0x200 ? base + (hw2 & 0xff) : base - (hw2 & 0xff);
        }
        if (addr & align && (g->armed & TRAP || (addr >> 29 == 2) || addr >> 29 >= 5))
            hit = SINGLE;
    }
    if (!hit && !(kind & FP && g->armed & LAZY))
        return;
    g->reg_read(uc, g->xpsr, &psr);
    off = (psr >> 8 & 0xfc) | (psr >> 25 & 3);  /* ITSTATE */
    if (off & 15 && !passes(off >> 4, psr))
        return;
    if (!hit) {
        g->armed &= ~(uint32_t)(LAZY | FP);     /* it is stored now: guard.py does so in advance */
        return;
    }
    if (g->skip == pc) {
        g->skip = 1;
        return;
    }
    g->done--;
    g->hit = hit;
    g->addr = addr;
    g->stop(uc);                                /* the instruction is not executed */
}

static void prepare(struct guard *g)
{
    uint32_t hw;

    for (hw = 0; hw < 0x10000; hw++)
        g->kind[hw] = classify(hw);
}

static struct PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_guard", "Instruction checks for Unicorn.", -1, NULL, NULL, NULL, NULL, NULL
};

PyMODINIT_FUNC PyInit__guard(void)
{
    PyObject *m = PyModule_Create(&module);
    if (m && (PyModule_AddObject(m, "ON_INSN", PyLong_FromVoidPtr((void *)on_insn)) < 0 ||
              PyModule_AddObject(m, "PREPARE", PyLong_FromVoidPtr((void *)prepare)) < 0)) {
        Py_DECREF(m);
        return NULL;
    }
    return m;
}
