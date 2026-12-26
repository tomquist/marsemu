"""Optional native accelerators: the TI C2000 (C28x + CLA) devices, and the
instruction count of the FC41D's chip.

Everything is configured in pyproject.toml; this file only declares the C
extensions.  They are optional: without a C compiler the install succeeds, the
C2000 devices run on the (much slower) pure-Python executor and the FC41D's
own firmware at about half the speed.
"""
from setuptools import Extension, setup

setup(ext_modules=[Extension("marsemu.c28x._c28x", ["marsemu/c28x/_c28x.c"], optional=True,
                             depends=["marsemu/c28x/_c28x_exec.h", "marsemu/c28x/_c28x_keys.h",
                                      "marsemu/c28x/_cla.h", "marsemu/c28x/_f2803x.h",
                                      "marsemu/c28x/_f2803x_api.h"],
                             extra_compile_args=["-O3"]),
                   Extension("marsemu.bk7231n._blocks", ["marsemu/bk7231n/_blocks.c"], optional=True)])
