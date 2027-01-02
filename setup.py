"""Optional native parts: accelerators for the TI C2000 (C28x + CLA) devices and the
instruction count of the FC41D's chip, and the instruction times and checks of the Cortex-M4.

Everything is configured in pyproject.toml; this file only declares the C
extensions.  They are optional: without a C compiler the install succeeds, the
C2000 devices run on the (much slower) pure-Python executor and the FC41D's
own firmware at about half the speed, and the Cortex-M4 takes the same time for every
instruction and does not trap divisions by zero and unaligned accesses.
"""
from setuptools import Extension, setup

setup(ext_modules=[Extension("marsemu.c28x._c28x", ["marsemu/c28x/_c28x.c"], optional=True,
                             depends=["marsemu/c28x/_c28x_exec.h", "marsemu/c28x/_c28x_keys.h",
                                      "marsemu/c28x/_cla.h", "marsemu/c28x/_timing.h", "marsemu/c28x/_f2803x.h",
                                      "marsemu/c28x/_f2803x_api.h"],
                             extra_compile_args=["-O3"]),
                   Extension("marsemu.bk7231n._blocks", ["marsemu/bk7231n/_blocks.c"], optional=True),
                   Extension("marsemu.core._guard", ["marsemu/core/_guard.c"], optional=True)])
