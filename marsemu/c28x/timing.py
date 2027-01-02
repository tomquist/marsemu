"""How long C28x instructions take: the cycle counts of SPRU430F and the
stalls of the pipeline, per decoded instruction.

The CPU issues an instruction (its D2 phase) at the clock's cycle count and
the next one ``cost`` cycles later.  What delays an issue or an access on top:

* the fetch after a discontinuity: a 32-bit instruction at an odd address
  takes one fetch more (SPRU430F 4.3.2), flash its wait states;
* flash read slower than the code runs (SPRUI10A 1.1.3: 64 bits per access,
  prefetched into two buffers when FOPT.ENPIPE is set);
* pipeline protection (SPRU430F 4.4): an address register that an earlier
  instruction writes in its E phase is not there in D2 for three cycles, a
  word written in W not in R1 for three;
* the wait states of the peripheral frames (SPRS584, table 7-7) and their
  write-followed-by-read protection (SPRUI10A 1.5.4).

The native core does the same from the numbers :func:`timing` hands it.
"""
from __future__ import annotations

from typing import Dict, NamedTuple

#: cycles of one execution (SPRU430F chapter 6; branches: not taken), where it is not 1.  For
#: an instruction that can be repeated, N+k is k here: N repeats add N.
CYCLES: Dict[str, int] = {
    "ABORTI": 2, "AND_IER": 2, "AND_IFR": 2, "OR_IER": 2, "OR_IFR": 2,
    "B": 4, "SB": 4, "BF": 4, "SBF_EQ": 4, "SBF_NEQ": 4, "SBF_TC": 4, "SBF_NTC": 4, "BANZ": 2, "BAR": 2,
    "CLRC_M0M1MAP": 5, "CLRC_OBJMODE": 5, "SETC_M0M1MAP": 5, "SETC_OBJMODE": 5,
    "DMAC": 2, "IMACL": 2, "QMACL": 2, "MAC_PMA": 2, "MAC_XAR7": 2, "XMAC": 2, "XMACD": 2,
    "IN": 2, "OUT": 4, "UOUT": 2, "MOV_ABS_LOC": 2, "MOV_LOC_ABS": 2, "PREAD": 2, "PWRITE": 5,
    "XPREAD_PMA": 2, "XPREAD_AL": 4, "XPWRITE_AL": 4,
    "EALLOW": 4, "EDIS": 4, "ESTOP0": 4, "IDLE": 5, "IMPYL_ACC": 2, "QMPYL_ACC": 2,
    "FFC": 4, "LB": 4, "LB_XAR7": 4, "LC": 4, "LC_XAR7": 4, "LCR": 4, "LCR_XARN": 4, "LRETR": 4,
    "LRET": 8, "LRETE": 8, "IRET": 8, "TRAP": 8, "INTR": 8, "INTR_NMI": 8, "INTR_EMU": 8,
    "LOOPZ": 5, "LOOPNZ": 5, "MOV_IER_LOC": 5,
    "NORM_ACC_IND": 4, "NORM_ACC_INC": 4, "NORM_ACC_DEC": 4, "NORM_ACC_0INC": 4, "NORM_ACC_0DEC": 4,
    "NORM_XARN": 4,
    "POP_DBGIER": 5, "POP_DP_ST1": 5, "POP_IFR": 5, "POP_ST1": 5, "POP_RPC": 3, "POP_LOC": 2, "PUSH_LOC": 2,
    "RPT_LOC": 4, "XB_AL": 7, "XCALL_AL": 7, "XB_PMA_COND": 4, "XCALL_PMA_COND": 4, "XB_PMA_ARP": 4,
    "XCALL_PMA_ARP": 4, "XRETC": 4,
    "XBANZ": 2, "XBANZ_INC": 2, "XBANZ_DEC": 2, "XBANZ_0INC": 2, "XBANZ_0DEC": 2, "XBANZ_ARP": 2,
    "XBANZ_INC_ARP": 2, "XBANZ_DEC_ARP": 2, "XBANZ_0INC_ARP": 2, "XBANZ_0DEC_ARP": 2,
}
#: cycles when the branch is taken, where that differs
TAKEN: Dict[str, int] = {
    "B": 7, "SB": 7, "XB_PMA_COND": 7, "XCALL_PMA_COND": 7, "XRETC": 7, "BANZ": 4, "BAR": 4,
    **{k: 4 for k in CYCLES if k.startswith("XBANZ")},
}
#: an interrupt through the PIE: vector fetch and context save (SPRUI10A 1.6); from the CPU's own
#: vector table as TRAP and INTR take
INTERRUPT_PIE, INTERRUPT = 9, 8
#: cycles between the end of a write (E or W phase) and the use of what it wrote in D2 or R1
PROTECT = 3
#: words of code: flash (with the OTP below it)
FLASH_LO, FLASH_HI, OTP_END = 0x3D7800, 0x3F8000, 0x3E8000
#: the flash's password words always take 16 wait states (SPRS584, table 7-7)
PASSWORDS, PASSWORD_WAIT = 0x3F7FF8, 16

# address registers, as bits: XAR0-7, DP, SP; ARP: the register ARP points to
DP, SP, ARP = 1 << 8, 1 << 9, 1 << 15
XAR7 = 1 << 7


def _loc_use(L: int) -> int:
    """Address registers a loc16/loc32 field reads or changes in D2 (SPRU430F table 5-1); 0 for a register operand."""
    mode, sub, n = L >> 6, L >> 3 & 7, L & 7
    if mode == 0:
        return DP
    if mode == 1:
        return SP
    if mode == 3 or sub in (0, 1):
        return 1 << n
    if sub == 2:
        return 1 << n | 1
    if sub == 3:
        return 1 << n | 2
    if sub in (4, 5):
        return 0
    if sub == 6:
        return ARP
    if n in (5, 6):
        return SP
    if n == 7:
        return 1 << 6 | 1 << 1
    return ARP | 1 if n in (3, 4) else ARP


#: loc is the first operand but is only read
_READ_ONLY = ("CMP_LOC_IMM", "TBIT_IMM", "TBIT_T", "PUSH_LOC", "RPT_LOC", "LOOPZ", "LOOPNZ", "NOP", "SQRA", "SQRS")


def writes_loc(key: str, syntax: str) -> bool:
    ops = syntax.partition(" ")[2]
    return ops.startswith(("{L16}", "{L32}")) and key not in _READ_ONLY


def _d2(key: str, f: dict) -> int:
    """Address registers an instruction uses in D2 besides those of its loc field."""
    n = f.get("n", 0)
    if key.startswith(("PUSH", "POP")) or key in ("ADDB_SP", "SUBB_SP", "ASP", "NASP", "LC", "LCR", "LRETR", "LRET",
                                                  "LRETE", "IRET", "TRAP", "XRETC") or key.startswith(("INTR", "XCALL")):
        return SP
    if key == "LC_XAR7":
        return SP | XAR7
    if key == "LCR_XARN":
        return SP | 1 << n
    if key in ("ADDB_XAR", "SUBB_XAR", "MOVB_XARN", "MOV_XARN_PC", "BANZ"):
        return 1 << n
    if key == "BAR":
        return 1 << n | 1 << f.get("m", 0)
    if key.startswith("MOVL_XAR") and key.endswith("_IMM") or key in ("MOVB_AR6", "MOVB_AR7", "MOVB_XAR6", "MOVB_XAR7"):
        return 1 << int(key.removesuffix("_IMM")[-1])
    if key in ("LB_XAR7", "FFC", "PREAD", "PWRITE", "MAC_XAR7", "IMACL", "QMACL", "DMAC"):
        return XAR7
    if key in ("MOV_DP_IMM", "MOVW_DP", "MOVZ_DP"):
        return DP
    if key in ("ADRK", "SBRK", "XB_PMA_ARP") or key.startswith("XBANZ"):
        return ARP | (1 if "_0" in key else 0)
    return 0


def _e(key: str, f: dict, syntax: str) -> int:
    """Address registers an instruction writes in its E phase."""
    if key == "MOVZ_ARN":
        return 1 << f["n"]
    if key in ("MOVZ_AR6", "MOVZ_AR7"):
        return 1 << int(key[-1])
    if key in ("MOV_AR6_LOC", "MOV_AR7_LOC") or key.startswith("MOVL_XAR") and key.endswith("_LOC"):
        return 1 << int(key[-5])
    if key in ("POP_AR1_AR0", "POP_AR1H_AR0H"):
        return 0x03
    if key == "POP_AR3_AR2":
        return 0x0C
    if key == "POP_AR5_AR4":
        return 0x30
    if key == "POP_DP":
        return DP
    if "L" in f and writes_loc(key, syntax):
        L = f["L"]
        if L >> 3 == 0x14:
            return 1 << (L & 7)
        if L == 0xAD:
            return SP
    return 0


class Timing(NamedTuple):
    cycles: int     # one execution (of a branch: not taken)
    taken: int      # when it goes somewhere else
    use: int        # address registers used or changed in D2
    wr: int         # address registers written in E


def timing(key: str, f: dict, syntax: str) -> Timing:
    """The timing of an instruction with fields ``f``."""
    cyc = CYCLES.get(key, 1)
    if key in ("SETC", "CLRC") and f["C"] & 0x30:       # INTM, DBGM
        cyc = 2
    use = _d2(key, f)
    if "L" in f and key != "NOP" or key == "NOP" and f.get("L"):
        use |= _loc_use(f["L"])
    wr = _e(key, f, syntax)
    # (one whose next instruction waits for it anyway has no conflict left)
    return Timing(cyc, TAKEN.get(key, cyc if cyc >= 4 else cyc + 3), use, wr if cyc < 4 else 0)


#: an instruction word the CPU does not know traps like TRAP (SPRU430F 3.6)
ILLEGAL = Timing(8, 8, SP, 0)
PLAIN = Timing(1, 4, 0, 0)


class Pipeline:
    """The stalls: what is under way at the clock's cycle count.  All times are absolute cycles."""

    def __init__(self, cpu):
        self.cpu = cpu
        self.clock = cpu.clock
        #: flash wait states: paged, random, OTP; FOPT.ENPIPE
        self.page, self.random, self.otp, self.pipe = 15, 15, 31, 0
        self.reset()

    def reset(self) -> None:
        self.ar_until = 0
        self.ar_mask = 0
        self.ar_t = [0] * 10
        self.w_until = 0
        self.w_i = 0
        self.w = [(0, 0, 0)] * 4            # (address, words, when it can be read again)
        self.pf_until = 0
        self.pf1_next = -1
        self.next = -1                      # where the code goes on without a discontinuity
        self.fl_on = False
        self.fl_cur = 0
        self.fl_t = [0] * 4                 # when each block of the prefetch is there, by block number & 3
        self.row = -1

    def set_flash(self, page: int, random: int, otp: int, pipe: int) -> None:
        self.page, self.random, self.otp, self.pipe = page, random, otp, pipe

    def _wait(self, a: int) -> int:
        """Wait states of a flash or OTP access: paged within the 2048-bit row of the last one."""
        if a < OTP_END:
            return self.otp
        row = a >> 7
        if self.page == self.random or row == self.row:     # (equal: no row to remember)
            return self.page
        self.row = row
        return self.random

    # -------------------------------------------------------------- fetching
    def issue(self, pc: int, size: int, use: int) -> None:
        """Hold the instruction at ``pc`` until it is fetched and the address registers it uses are there."""
        clk = self.clock
        flash = FLASH_LO <= pc < FLASH_HI
        if pc != self.next:
            self.fl_on = flash
            if flash:
                sh = 2 if self.pipe else 1
                b = pc >> sh
                # (the zero-wait fetch is part of the branch's own cycles)
                t = clk.cycles = clk.cycles + self._wait(pc)
                self.fl_cur = b
                self.fl_t[b & 3] = t
                for i in range(b + 1, b + 4):
                    t += self._wait(i << sh) + 1
                    self.fl_t[i & 3] = t
                if size == 2 and pc & 1 and (pc + 1) >> sh == b:
                    clk.cycles += 1
            elif size == 2 and pc & 1:
                clk.cycles += 1
        self.next = pc + size
        if flash:
            sh = 2 if self.pipe else 1
            b = (pc + size - 1) >> sh
            if b != self.fl_cur:
                self.fl_cur = b
                fl = self.fl_t
                if fl[b & 3] > clk.cycles:
                    clk.cycles = fl[b & 3]
                # room for one block more: two in the buffers, two in the instruction queue
                t = max(fl[(b + 2) & 3], clk.cycles)
                fl[(b + 3) & 3] = t + self._wait((b + 3) << sh) + 1
        if clk.cycles < self.ar_until:
            if use & ARP:
                use |= 1 << self.cpu.arp
            use &= self.ar_mask
            for i in range(10):
                if use >> i & 1 and self.ar_t[i] > clk.cycles:
                    clk.cycles = self.ar_t[i]

    def wrote(self, regs: int, cycles: int) -> None:
        """The instruction issued now (``cycles`` long) writes address registers in E."""
        t = self.clock.cycles + cycles + PROTECT
        if self.clock.cycles >= self.ar_until:
            self.ar_mask = 0
        self.ar_mask |= regs
        self.ar_until = t
        for i in range(10):
            if regs >> i & 1:
                self.ar_t[i] = t

    # ---------------------------------------------------------- data accesses
    def _flash_data(self, a: int) -> None:
        """A data read from flash: it waits for the prefetch under way and holds up the rest of it."""
        clk = self.clock
        now = clk.cycles
        w = PASSWORD_WAIT if a >= PASSWORDS else self._wait(a)
        if self.fl_on:
            fl = self.fl_t
            busy = [t for t in fl if t > now]
            if busy:
                now = min(busy)
                for i in range(4):
                    if fl[i] > now:
                        fl[i] += w + 1
        clk.cycles = now + w

    def _conflict(self, a: int, n: int) -> None:
        for wa, wn, t in self.w:
            if a < wa + wn and wa < a + n and t > self.clock.cycles:
                self.clock.cycles = t

    def read(self, a: int, n: int, io: bool, program: bool) -> None:
        """An instruction reads ``n`` words at ``a`` (``io``: a peripheral)."""
        clk = self.clock
        if a >= FLASH_LO:
            if a < FLASH_HI:
                self._flash_data(a)
            return
        if io and a >= 0x4000:
            if clk.cycles < self.pf_until:
                clk.cycles = self.pf_until
            if a >= 0x6000:
                clk.cycles += 2
        elif clk.cycles < self.w_until and not program:
            self._conflict(a, n)

    def write(self, a: int, n: int, io: bool) -> None:
        clk = self.clock
        if io and a >= 0x4000:
            if 0x6000 <= a < 0x6400 or 0x6A00 <= a < 0x7000:        # peripheral frame 1
                if clk.cycles == self.pf1_next:
                    clk.cycles += 1
                self.pf1_next = clk.cycles + 1
            self.pf_until = clk.cycles + 1 + PROTECT
            return
        self.w_until = t = clk.cycles + 1 + PROTECT
        self.w[self.w_i & 3] = (a, n, t)
        self.w_i += 1


class Load:
    """How long the interrupt handlers take: from the cycle the CPU takes the
    interrupt to the end of the IRET.  ``handlers``: handler address ->
    [CPU interrupt, count, own cycles (without handlers that interrupted it),
    longest from entry to return]."""

    def __init__(self, clock):
        self.clock = clock
        self.handlers: Dict[int, list] = {}
        #: [handler, entered at, the same or the last clear, cycles of handlers inside since then]
        self.stack: list = []

    def clear(self) -> None:
        on = {f[0] for f in self.stack}
        self.handlers = {vec: [h[0], 0, 0, 0] for vec, h in self.handlers.items() if vec in on}
        for f in self.stack:
            f[2:] = self.clock.cycles, 0

    def enter(self, k: int, vec: int) -> None:
        self.handlers.setdefault(vec, [k, 0, 0, 0])
        self.stack.append([vec, self.clock.cycles, self.clock.cycles, 0])
        del self.stack[:-16]

    def leave(self, last: int) -> None:
        """An IRET (``last`` cycles) begins."""
        if not self.stack:
            return
        vec, t, since, inner = self.stack.pop()
        end = self.clock.cycles + last
        h = self.handlers[vec]
        h[1] += 1
        h[2] += end - since - inner
        h[3] = max(h[3], end - t)
        if self.stack:
            self.stack[-1][3] += end - since
