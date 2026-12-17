# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Deterministic interpreter cost: host instructions per emulated instruction, counted by valgrind's
callgrind on the bench loop (100k iterations, 700k emulated instructions). Needs valgrind."""
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
N_EMU = 700004

src = open(os.path.join(HERE, "bench.py")).read().replace("ldr r1, =10000000", "ldr r1, =100000")
with tempfile.TemporaryDirectory() as d:
    script = os.path.join(d, "b.py")
    with open(script, "w") as f:
        f.write("import sys\nsys.path.insert(0, %r)\n" % HERE + src.replace(
            "sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))", ""))
    out = os.path.join(d, "cg")
    subprocess.run(["valgrind", "--tool=callgrind", "--callgrind-out-file=" + out, sys.executable, "-I", script],
                   capture_output=True, check=True)
    ann = subprocess.run(["callgrind_annotate", "--inclusive=yes", out], capture_output=True, text=True).stdout
# inclusive cost of the emulator part: the largest inclusive count among the library's run functions
best = 0
for line in ann.splitlines():
    m = re.match(r"\s*([\d,]+) .*(ct_run|exec_run|cpu_step)\b", line)
    if m and "=>" not in line:
        best = max(best, int(m.group(1).replace(",", "")))
print("%.1f host instructions per emulated instruction" % (best / N_EMU))
