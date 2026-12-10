#!/usr/bin/env python
"""Angular error of the optimal view directions of the approximated fields (quadratic 'app' =
ICRA19 field, GP 'gp_app' = later version) w.r.t. the exact point-cloud result, per metric."""
import os
import sys
import numpy as np

d = sys.argv[1]
for m in ['trace', 'det', 'mineig']:
    ex = np.loadtxt(os.path.join(d, 'optim_view_%s_exact.txt' % m))
    out = []
    for a in ['app', 'gp_app']:
        ap = np.loadtxt(os.path.join(d, 'optim_view_%s_%s.txt' % (m, a)))
        exn = ex / np.linalg.norm(ex, axis=1)[:, None]
        apn = ap / np.linalg.norm(ap, axis=1)[:, None]
        ang = np.degrees(np.arccos(np.clip(np.sum(exn * apn, axis=1), -1, 1)))
        out.append('%s: median %.1f deg, mean %.1f deg, <30deg %.0f%%' %
                   (a, np.median(ang), np.mean(ang), 100.0 * np.mean(ang < 30)))
    print('[optim_orient] %-6s n=%d  %s' % (m, ex.shape[0], ' | '.join(out)))
