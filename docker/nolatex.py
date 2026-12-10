#!/usr/bin/env python
"""Run an upstream act_map analysis script headless and without LaTeX.

The upstream scripts call rc('text', usetex=True) and plt.show(); LaTeX is not installed in the
image (it would add >1 GB), so this wrapper forces the Agg backend, drops usetex and turns
plt.show() into a no-op, then executes the target script unchanged.
Usage: nolatex.py <script.py> [args...]
"""
import os
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

_orig_rc = matplotlib.rc


def _rc(group, **kwargs):
    if group == 'text':
        kwargs.pop('usetex', None)
        if not kwargs:
            return
    if group == 'font':
        kwargs.pop('serif', None)
        kwargs.pop('family', None)
    return _orig_rc(group, **kwargs)


matplotlib.rc = _rc
plt.rc = _rc
plt.show = lambda *a, **k: None

script = os.path.abspath(sys.argv[1])
sys.argv = sys.argv[1:]
sys.path.insert(0, os.path.dirname(script))
g = {'__name__': '__main__', '__file__': script}
execfile(script, g)
