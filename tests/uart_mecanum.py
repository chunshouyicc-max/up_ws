"""Compile the BR wheel solver unmodified. Validate UART units, axes and wheel order."""
import ctypes as c
import math
from pathlib import Path
import subprocess
import sys
import tempfile

from br_bringup.wire import frame, Receiver

root = Path(sys.argv[1]).expanduser()
source = root/'User/Control/Chassis/mecanum.c'
# Regression fixture from BR 1ffffd3, not measured dimensions.
cases = [
    ((0., 0., 0.), (0., 0., 0., 0.)),
    ((.1, 0., 0.), (100., 100., 100., 100.)),
    ((0., .1, 0.), (-100., 100., 100., -100.)),
    ((0., 0., 1.), (-374., 374., -374., 374.)),
    ((.25, -.1, .2), (275.2, 224.8, 75.2, 424.8)),
]
with tempfile.TemporaryDirectory() as tmp:
    lib = Path(tmp)/'mecanum.so'
    subprocess.run(['cc', '-shared', '-fPIC', '-o', str(lib), str(source)], check=True)
    solve = c.CDLL(str(lib)).Mecanum_Solve
    solve.argtypes = [c.c_float]*5 + [c.POINTER(c.c_float)]
    solve.restype = None
    rx = Receiver()
    for seq, (cmd, expected) in enumerate(cases, 1):
        rx.feed(frame(seq, *cmd, enabled=any(cmd)), .02*seq)
        x, y, w = rx.current(.02*seq)
        wheels = (c.c_float*4)()
        solve(x, y, w/1000., 340., 408., wheels)
        assert all(math.isclose(a, b, abs_tol=.001) for a, b in zip(wheels, expected)), list(wheels)
        print('PASS', cmd, '->', [round(v, 2) for v in wheels], 'mm/s')
