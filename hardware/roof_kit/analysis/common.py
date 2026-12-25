"""Shared helpers: spec loading, frames, plot style, results output."""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
FIG = HERE / 'figures'
RES = HERE / 'results'
FIG.mkdir(exist_ok=True)
RES.mkdir(exist_ok=True)

G = 9.80665
SIGMA = 5.670374e-8

# Categorical colours in fixed order, plus text and chrome colours.
BLUE, ORANGE, AQUA, YELLOW, PINK, GREEN, VIOLET, RED = (
    '#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647')
INK, INK2, GRID, AXIS, PALE = '#191919', '#666666', '#e7e7e7', '#c2c2c2', '#f1f1f1'
BLUES = ['#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac', '#0e3d7e']

plt.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Inter', 'Source Sans 3', 'Noto Sans', 'Liberation Sans', 'DejaVu Sans'],
    'font.size': 10, 'axes.titlesize': 11.5, 'axes.titleweight': 'medium', 'axes.titlelocation': 'left',
    'axes.titlepad': 10, 'axes.labelsize': 10, 'xtick.labelsize': 9.5, 'ytick.labelsize': 9.5,
    'legend.fontsize': 9.5, 'legend.frameon': False,
    'axes.edgecolor': AXIS, 'axes.linewidth': 0.8, 'axes.labelcolor': INK2, 'text.color': INK,
    'xtick.color': INK2, 'ytick.color': INK2, 'xtick.major.size': 0, 'ytick.major.size': 0,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID,
    'grid.linewidth': 0.7, 'axes.axisbelow': True, 'lines.linewidth': 2.0, 'lines.solid_capstyle': 'round',
    'figure.facecolor': 'white', 'savefig.facecolor': 'white', 'figure.constrained_layout.use': True,
})


def load_spec():
    with open(ROOT / 'spec' / 'spec.yaml') as f:
        return yaml.safe_load(f)


def kit_height(spec):
    """Height of the kit origin (crossbar top) above the ground, m."""
    v = spec['frame']['reference_vehicle']
    return (v['height_roof'] + v['crossbar_top_above_roof']) / 1000.0


def clean(o):
    """Make numpy types and long floats fit for JSON."""
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return clean(o.tolist())
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (int, np.integer)):
        return int(o)
    if isinstance(o, (float, np.floating)):
        if not math.isfinite(o):
            return None
        return float(f'{float(o):.6g}')
    return o


def write_results(name, data):
    p = RES / f'{name}.json'
    p.write_text(json.dumps(clean(data), indent=1) + '\n')
    return p


def save(fig, name):
    p = FIG / f'{name}.png'
    fig.savefig(p, dpi=200)
    plt.close(fig)
    return p


def refline(ax, value, label, axis='y', where=0.01, ha='left', va='bottom', color=INK2, **kw):
    """Dashed reference line with its name on it."""
    if axis == 'y':
        ax.axhline(value, color=color, lw=1.4, ls=(0, (6, 4)), zorder=1.5)
        ax.text(where, value, label, transform=ax.get_yaxis_transform(), ha=ha, va=va, fontsize=9, color=INK2, **kw)
    else:
        ax.axvline(value, color=color, lw=1.4, ls=(0, (6, 4)), zorder=1.5)
        ax.text(value, where, label, transform=ax.get_xaxis_transform(), ha=ha, va=va, fontsize=9, color=INK2, **kw)


def endlabel(ax, x, y, text, dx=5, dy=0, **kw):
    ax.annotate(text, (x, y), xytext=(dx, dy), textcoords='offset points', va='center', fontsize=9.5, color=INK, **kw)
