/* Counts what the emulated CPU executes, one basic block at a time.
 *
 * Unicorn's own instruction count calls a helper for every instruction, which
 * is half of the emulation's time.  This is a UC_HOOK_BLOCK callback that does
 * without Python: machine.py hands its address and a `struct budget` to
 * uc_hook_add.
 */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <stdint.h>

struct budget {
    uint64_t done;              /* 32-bit words of code executed */
    uint64_t limit;             /* stop before the first block that starts at or after this */
    int (*stop)(void *uc);      /* uc_emu_stop */
    int (*reg_read)(void *uc, int regid, void *value);  /* uc_reg_read */
    int32_t cpsr;               /* its register number for CPSR */
    uint32_t masked;            /* CPSR bits (I, F) that hold a pending interrupt back */
};

static void on_block(void *uc, uint64_t address, uint32_t size, void *user_data)
{
    struct budget *b = user_data;
    (void)address;
    if (b->masked) {
        /* A write to the CPSR ends a block, so the interrupt is taken right
         * where the code unmasks it, even if it masks it again at once. */
        uint32_t cpsr = 0;
        b->reg_read(uc, b->cpsr, &cpsr);
        if (b->masked & ~cpsr)
            b->limit = 0;
    }
    if (b->done >= b->limit)
        b->stop(uc);            /* the block itself is not executed */
    else
        b->done += (size + 3) / 4;
}

static struct PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_blocks", "Block counter for Unicorn.", -1, NULL, NULL, NULL, NULL, NULL
};

PyMODINIT_FUNC PyInit__blocks(void)
{
    PyObject *m = PyModule_Create(&module);
    if (m && PyModule_AddObject(m, "ON_BLOCK", PyLong_FromVoidPtr((void *)on_block)) < 0) {
        Py_DECREF(m);
        return NULL;
    }
    return m;
}
