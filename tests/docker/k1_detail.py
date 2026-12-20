"""Show the steps around the first differing direction of on vs zero.

Runs inside the test image: tests/k1.sh detail [PROGRAM=skp].  For one
program of the platform stage, the "on" and "zero" runs are decoded and
the steps around the first place where their directions differ are
printed (clock, direction, and the step time difference on - zero).
"""
import os
import re
import shutil
import sys
import tempfile

sys.path.insert(0, "/pc/tests/docker")
import k1_platform as kp
work = tempfile.mkdtemp(prefix="k1-dbg-")
root = kp.tree(work)
stock_cfg, plug_cfg = kp.configs(work)
t = (sys.argv[1:] or ["skp"])[0]
text = open(os.path.join(kp.TESTS, "t_%s.gcode" % t)).read()
g = {"on": text, "zero": re.sub(r"MAGS=([\d.,]+)", lambda m: "MAGS=" + ",".join(["0"] * len(m.group(1).split(","))), text)}
full = {}
for s in ("on", "zero"):
    path = os.path.join(work, "%s_%s.gcode" % (t, s)); open(path, "w").write(g[s])
    assert kp.run(root, plug_cfg, path, os.path.join(work, "%s_%s" % (t, s)))
    full[s] = kp.decode(root, os.path.join(work, "%s_%s" % (t, s)))
us = 1e6 / kp.steps.clock_freq(os.path.join(kp.DICTS, kp.DICT["mcu"] + ".dict"))
for pin in ("PB8", "PC2"):
    on, zero = full["on"][pin], full["zero"][pin]
    dc = [d for _, d in on]; dz = [d for _, d in zero]
    k = next((i for i, (a, b) in enumerate(zip(dc, dz)) if a != b), None)
    print(pin, "steps on %d zero %d, first differing direction at" % (len(on), len(zero)), k)
    sx, sz = kp.stretches(dc), kp.stretches(dz)
    diffs = [(i, b - a, d - c) for i, ((a, b), (c, d)) in
             enumerate(zip(sx, sz)) if (b - a) != (d - c)]
    print("   direction changes on %d, zero %d; stretches that differ "
          "(index, steps on, steps zero): %s" % (
              len(sx), len(sz), diffs[:12]))
    pairs = kp.pair_stretches(dc, dz, sx, sz)
    print("   %d stretches paired" % (len(pairs or ())))
    for i, j in (pairs or ()):
        a, b = sx[i], sz[j]
        if a[1] - a[0] <= kp.TINY or b[1] - b[0] <= kp.TINY:
            continue
        px, py = kp.align([c for c, _ in on], [c for c, _ in zero],
                          [((a[0], a[1]), (b[0], b[1]))])
        dt = [(x - y) * us for x, y in zip(px, py)]
        print("   on %2d (%6d steps, dir %d) ~ zero %2d (%6d): dt mean %8.1f "
              "min %8.1f max %8.1f us" % (
                  i, a[1] - a[0], dc[a[0]], j, b[1] - b[0], sum(dt) / len(dt),
                  min(dt), max(dt)))
    if k is None: continue
    a = max(0, k - 8)
    for i in range(a, min(k + 8, len(on), len(zero))):
        mark = "  <-- dir differs" if dc[i] != dz[i] else ""
        print("   %7d on %8d %d   zero %8d %d   dt %7.1f us%s" % (i, on[i][0] % 100000000, dc[i], zero[i][0] % 100000000, dz[i], (on[i][0] - zero[i][0]) * us, mark))
shutil.rmtree(work, ignore_errors=True)
