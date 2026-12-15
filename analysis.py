"""
Processing and plotting of the current measurements in the pre-project report
"Development and Evaluation of Mechanical Weed-Treatment Tools for Future UAV
Integration" (NTNU, 2026).

All tables and figures in the results chapter that are based on measured data
are produced by this script:

    Spinner, 3D-printer filament strands   Table 8, Table 9, Figures 24-26
    Spinner, red clover                    Table 10, Table 11, Figures 27-28
    Earth auger                            Table 12, Figure 29
    Gantry                                 Tables 13-15, Figures 32-34
    UAV estimates (Discussion)             Equations 18-24

Data
----
The current was logged with a UNI-T UT161D multimeter (20 A input) and the
UT161E PC software, which exports one CSV file per run with the columns
    No., Date/Time, Function, Range, Value, Unit
The timestamps have a resolution of 1 s, with 6-7 readings per second.

Expected folder layout (relative to this file):
    data/spinner/   {1-5}mm_{40-80}prosent.csv, 5mm_80prosent_knekk_igjen.csv
    data/clover/    1mm_{40,50,60,70}prosent_klover.csv, 1mm_70prosent_klover_2.csv
    data/auger/     {15,20,25,30,50}prosent_plante*.csv
    data/gantry/    {80,100}prosent_{x,y}akse_nr{1-3}.csv,
                    100prosent_begge_akser_nr{1-3}.csv

Output is written to figures/ (PDF + PNG) and tables/ (CSV).

Usage
-----
    pip install numpy pandas matplotlib
    python analysis.py
"""

from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

# --------------------------------------------------------------------------
# Paths and constants
# --------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"
DIR_SPINNER = DATA / "spinner"
DIR_CLOVER = DATA / "clover"
DIR_AUGER = DATA / "auger"
DIR_GANTRY = DATA / "gantry"
FIG = ROOT / "figures"
TAB = ROOT / "tables"

U_SPINNER = 14.0  # V, supply voltage for spinner and auger
U_GANTRY = 12.0   # V, supply voltage for the gantry

THICKNESSES = [1, 2, 3, 4, 5]           # mm
SPINNER_SPEEDS = [40, 50, 60, 70, 80]   # % of maximum
ON_THRESHOLD = 0.05   # A above idle: motor is regarded as running
PEAK_ABS = 0.05       # A above steady state ...
PEAK_PCT = 5.0        # ... and at least 5 % above, for a distinct peak
PRE = 1.0             # s shown before motor start in time plots

# --------------------------------------------------------------------------
# Plot style (matches the LaTeX document: STIX font, 16 cm text width)
# --------------------------------------------------------------------------
plt.rcParams.update({
    "font.family": "STIXGeneral", "mathtext.fontset": "stix",
    "font.size": 10, "axes.titlesize": 10, "axes.labelsize": 10,
    "legend.fontsize": 9, "xtick.labelsize": 9, "ytick.labelsize": 9,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.edgecolor": "#555555", "axes.linewidth": 0.6,
    "xtick.color": "#555555", "ytick.color": "#555555",
    "xtick.major.width": 0.6, "ytick.major.width": 0.6,
})
CM = 1 / 2.54
# Blue scale = blade thickness, orange scale = speed (used throughout the report)
C_THICK = {1: "#84b9f3", 2: "#519ced", 3: "#257de0", 4: "#1b64be", 5: "#0e3d7e"}
C_SPEED = {40: "#f2a07c", 50: "#e97c48", 60: "#d55c13", 70: "#b34400", 80: "#8a3400"}
C_AUGER = {15: "#f2a07c", 20: "#e97c48", 25: "#d55c13", 30: "#b34400", 50: "#8a3400"}
C_GANTRY = {80: "#d55c13", 100: "#8a3400"}
MARKERS = {1: "o", 2: "s", 3: "^", 4: "D", 5: "v"}
RUN_STYLES = {1: "-", 2: (0, (5, 2)), 3: (0, (1.2, 1.5))}


def grid_y(ax):
    ax.grid(axis="y", color="#e6e6e6", lw=0.6)
    ax.set_axisbelow(True)


def save(fig, name):
    FIG.mkdir(exist_ok=True)
    fig.savefig(FIG / f"{name}.pdf")
    fig.savefig(FIG / f"{name}.png", dpi=200)
    plt.close(fig)
    print(f"  figures/{name}.pdf/.png")


def save_table(df, name):
    TAB.mkdir(exist_ok=True)
    df.to_csv(TAB / f"{name}.csv", index=False)
    print(f"  tables/{name}.csv")


# --------------------------------------------------------------------------
# Reading the multimeter logs
# --------------------------------------------------------------------------
def read_log(path):
    """Return timestamps (s from first row) and current (A).

    The first row of every log is always 0.000 A and is removed.
    """
    df = pd.read_csv(path)
    t = pd.to_datetime(df["Date/Time"])
    sec = (t - t.iloc[0]).dt.total_seconds().values
    return sec, df["Value"].values.astype(float)


def time_uniform(sec):
    """Spread all readings evenly over the total logging time.

    Used for the spinner, clover and auger runs (short, steady sample rate).
    """
    n = len(sec)
    dur = sec[-1] - sec[0] + 1
    return np.arange(n) * dur / n


def time_per_second(sec):
    """Spread the readings evenly within each whole second.

    Used for the gantry runs, so the time axis follows the clock over long runs.
    """
    x = np.empty(len(sec))
    for s0 in np.unique(sec):
        idx = np.where(sec == s0)[0]
        x[idx] = s0 + np.arange(len(idx)) / len(idx)
    return x


def load(path, timebase=time_uniform):
    sec, v = read_log(path)
    x = timebase(sec)
    return x[1:], v[1:]


def spinner_file(th, p):
    """File name for a spinner run. The 5 mm shaft broke at 80 % speed."""
    if th == 5 and p == 80:
        return "5mm_80prosent_knekk_igjen.csv", True
    return f"{th}mm_{p}prosent.csv", False


def from_start(x, v, start_mask=None):
    """Shift time so that 0 is motor start, and keep PRE s before it."""
    idle = np.median(v[:5])
    mask = v > idle + ON_THRESHOLD if start_mask is None else start_mask(v, idle)
    t = x - x[np.argmax(mask)]
    keep = t >= -PRE
    return t[keep], v[keep]


# --------------------------------------------------------------------------
# Steady state and peak (spinner and clover)
# --------------------------------------------------------------------------
def steady_and_peak(x, v):
    """Steady-state current and highest current during steady operation.

    1. The motor is running when the current is > 0.05 A above idle.
    2. Start-up is over when the current has first reached the running level
       (median of all running readings) and then fallen back to at most 3 %
       above it (overshoot finished).
    3. Steady operation ends when the current falls below 90 % of the level.
    4. Steady state = median current during steady operation.
       Peak = highest current during steady operation.
    5. The peak is "distinct" (resistance from the plant) if it is at least
       0.05 A AND 5 % above the steady-state current.
    """
    idle = np.median(v[:5])
    on = np.where(v > idle + ON_THRESHOLD)[0]
    t0, t1 = x[on[0]], x[on[-1]]
    active = (x >= t0) & (x <= t1) & (v > idle + ON_THRESHOLD)
    level = np.median(v[active])

    i_up = np.argmax((x >= t0) & (v >= level))
    settled = np.where((np.arange(len(v)) > i_up) & (v <= 1.03 * level))[0]
    ts = x[settled[0]]
    end = np.where((x > ts) & (v < 0.9 * level))[0]
    te = x[end[0]] if len(end) else t1
    run = (x >= ts) & (x < te)

    steady = np.median(v[run])
    i_pk = np.where(run)[0][np.argmax(v[run])]
    peak = v[i_pk]
    rise = 100 * (peak - steady) / steady
    distinct = (peak - steady >= PEAK_ABS) and (rise >= PEAK_PCT)
    return dict(steady=steady, peak=peak, rise_pct=rise, distinct=distinct,
                t_settled=ts - t0, t_end=te - t0, t_peak=x[i_pk] - t0)


# ==========================================================================
# 1. Spinner with 3D-printer filament strands (Tables 8-9, Figures 24-26)
# ==========================================================================
def spinner_stats():
    rows = []
    for th in THICKNESSES:
        for p in SPINNER_SPEEDS:
            f, broke = spinner_file(th, p)
            x, v = load(DIR_SPINNER / f)
            rows.append(dict(thick=th, speed=p, broke=broke, **steady_and_peak(x, v)))
    df = pd.DataFrame(rows)
    save_table(df.round(4), "spinner_steady_peak_all_runs")

    ok = df[~df.broke]
    steady = ok.pivot(index="thick", columns="speed", values="steady")
    summary = steady.agg(["mean", "std"])
    t8 = pd.concat([steady, summary]).round(2).reset_index().rename(columns={"index": "thick"})
    save_table(t8, "table08_spinner_steady")

    t9 = ok.assign(cell=lambda d: d.apply(
        lambda r: f"{r.peak:.2f} (+{r.rise_pct:.0f} %)" + ("" if r.distinct else " a"), axis=1))
    t9 = t9.pivot(index="thick", columns="speed", values="cell").reset_index()
    save_table(t9, "table09_spinner_peak")
    return df


def spinner_series(fname):
    x, v = load(DIR_SPINNER / fname)
    return from_start(x, v)


def fig_spinner_grid(group_by):
    """Figure 24 (group_by='speed') and Figure 25 (group_by='thickness')."""
    fig, axes = plt.subplots(2, 3, figsize=(16 * CM, 11 * CM), sharex=True, sharey=True)
    axes = axes.ravel()
    panels = SPINNER_SPEEDS if group_by == "speed" else THICKNESSES
    lines = THICKNESSES if group_by == "speed" else SPINNER_SPEEDS
    colors = C_THICK if group_by == "speed" else C_SPEED

    for ax, panel in zip(axes, panels):
        for line in lines:
            p, th = (panel, line) if group_by == "speed" else (line, panel)
            f, broke = spinner_file(th, p)
            t, v = spinner_series(f)
            ax.plot(t, v, "--" if broke else "-", color=colors[line], lw=1.4)
        title = f"{panel} % speed" if group_by == "speed" else f"{panel} mm blade"
        ax.set_title(title, loc="left", fontweight="bold")
        grid_y(ax)
        ax.set_ylim(0, 2.6)
        ax.set_yticks([0, 0.5, 1.0, 1.5, 2.0, 2.5])
        ax.set_xlim(-PRE, 12)
        ax.set_xticks([0, 4, 8, 12])
    for ax in axes[2:5]:
        ax.set_xlabel("Time from motor start (s)")
        ax.tick_params(labelbottom=True)
    for ax in (axes[0], axes[3]):
        ax.set_ylabel("Current (A)")

    if group_by == "speed":
        handles = [plt.Line2D([], [], color=C_THICK[t], lw=1.8, label=f"{t} mm") for t in THICKNESSES]
        handles.append(plt.Line2D([], [], color=C_THICK[5], lw=1.8, ls="--",
                                  label="5 mm, shaft broke\n(80 % only)"))
        title, name = "Blade thickness", "current_spinner_per_speed"
    else:
        handles = [plt.Line2D([], [], color=C_SPEED[p], lw=1.8, label=f"{p} %") for p in SPINNER_SPEEDS]
        handles.append(plt.Line2D([], [], color=C_SPEED[80], lw=1.8, ls="--",
                                  label="80 %, shaft broke\n(5 mm only)"))
        title, name = "Speed", "current_spinner_per_thickness"
    axes[5].axis("off")
    axes[5].legend(handles=handles, title=title, loc="center", frameon=False,
                   title_fontproperties={"weight": "bold", "size": 10})
    fig.tight_layout(h_pad=1.2, w_pad=1.0)
    save(fig, name)


def fig_box_steady_peak(df):
    """Figure 26: boxplot of steady-state and peak current per speed."""
    d = df[~df.broke]
    box = {"steady": "#f2f2f2", "peak": "#e4dcf3"}
    edge = {"steady": "#8a8a8a", "peak": "#6b4fa1"}
    gap, dx, w = 1.35, 0.21, 0.34
    jitter = {1: -0.10, 2: -0.05, 3: 0.0, 4: 0.05, 5: 0.10}

    fig, ax = plt.subplots(figsize=(16 * CM, 9 * CM))
    for i, p in enumerate(SPINNER_SPEEDS):
        sub = d[d.speed == p]
        for kind, x0 in [("steady", i * gap - dx), ("peak", i * gap + dx)]:
            ax.boxplot([sub[kind].values], positions=[x0], widths=w, whis=(0, 100),
                       patch_artist=True, manage_ticks=False, zorder=1,
                       medianprops=dict(color=edge[kind], lw=1.8),
                       boxprops=dict(facecolor=box[kind], edgecolor=edge[kind], lw=1.1),
                       whiskerprops=dict(color=edge[kind], lw=1.0),
                       capprops=dict(color=edge[kind], lw=1.0))
            for _, r in sub.iterrows():
                th = int(r.thick)
                filled = kind == "steady" or bool(r.distinct)
                ax.plot(x0 + jitter[th], r[kind], marker=MARKERS[th], ms=5, ls="none", zorder=3,
                        mfc=C_THICK[th] if filled else "white",
                        mec="white" if filled else C_THICK[th],
                        mew=0.6 if filled else 1.0)
    ax.set_xticks([i * gap for i in range(5)])
    ax.set_xticklabels([f"{p} %" for p in SPINNER_SPEEDS])
    ax.set_xlim(-0.7, 4 * gap + 0.7)
    ax.set_xlabel("Speed (% of maximum)")
    ax.set_ylabel("Current (A)")
    ax.set_ylim(0, 2.3)
    ax.set_yticks([0, 0.5, 1.0, 1.5, 2.0])
    grid_y(ax)
    h_box = [Patch(facecolor=box[k], edgecolor=edge[k], lw=1.1, label=lab)
             for k, lab in [("steady", "Steady state"), ("peak", "Peak")]]
    h_th = [plt.Line2D([], [], marker=MARKERS[t], color=C_THICK[t], ls="none", ms=6,
                       mec="white", mew=0.6, label=f"{t} mm") for t in THICKNESSES]
    h_open = [plt.Line2D([], [], marker="o", color="#555555", ls="none", ms=6, mfc="white",
                         mec="#555555", mew=1.0, label="No distinct peak")]
    leg = ax.legend(handles=h_box, frameon=False, loc="upper left")
    ax.add_artist(leg)
    ax.legend(handles=h_th + h_open, title="Blade thickness", frameon=False, loc="upper left",
              bbox_to_anchor=(0.0, 0.84), title_fontproperties={"weight": "bold", "size": 10})
    fig.tight_layout()
    save(fig, "box_steady_peak")


# ==========================================================================
# 2. Spinner (1 mm) on red clover (Tables 10-11, Figures 27-28)
# ==========================================================================
CLOVER_RUNS = [(40, 1, "1mm_40prosent_klover.csv"),
               (50, 1, "1mm_50prosent_klover.csv"),
               (60, 1, "1mm_60prosent_klover.csv"),
               (70, 1, "1mm_70prosent_klover.csv"),
               (70, 2, "1mm_70prosent_klover_2.csv")]


def clover_stats(spinner):
    rows = []
    for p, run, f in CLOVER_RUNS:
        x, v = load(DIR_CLOVER / f)
        rows.append(dict(speed=p, run=run, **steady_and_peak(x, v)))
    clover = pd.DataFrame(rows)
    save_table(clover.round(4), "clover_steady_peak_all_runs")

    pla = spinner[(spinner.thick == 1)].set_index("speed")
    # 70 %: steady state = mean of the two runs, peak = highest of the two runs
    cl = clover.groupby("speed").agg(steady=("steady", "mean"), peak=("peak", "max"))
    cl["rise_pct"] = 100 * (cl.peak - cl.steady) / cl.steady
    t10 = pd.DataFrame({"material": ["PLA strands", "Red clover"]})
    t11 = t10.copy()
    for p in SPINNER_SPEEDS:
        t10[p] = [round(pla.loc[p, "steady"], 2), round(cl.steady.get(p, np.nan), 2)]
        t11[p] = [f"{pla.loc[p, 'peak']:.2f} (+{pla.loc[p, 'rise_pct']:.0f} %)",
                  f"{cl.peak[p]:.2f} (+{cl.rise_pct[p]:.0f} %)" if p in cl.index else "-"]
    save_table(t10, "table10_clover_steady")
    save_table(t11, "table11_clover_peak")
    return clover, cl, pla


def fig_clover_current():
    """Figure 27: current draw of the 1 mm spinner on red clover."""
    fig, ax = plt.subplots(figsize=(16 * CM, 9 * CM))
    for p, run, f in CLOVER_RUNS:
        x, v = load(DIR_CLOVER / f)
        t, v = from_start(x, v)
        label = f"{p} %" if p != 70 else f"70 %, run {run}"
        ax.plot(t, v, "--" if run == 2 else "-", color=C_SPEED[p], lw=1.5, label=label)
    ax.set_xlim(-PRE, 13)
    ax.set_ylim(0, 1.8)
    ax.set_yticks([0, 0.5, 1.0, 1.5])
    ax.set_xlabel("Time from motor start (s)")
    ax.set_ylabel("Current (A)")
    grid_y(ax)
    ax.legend(title="Speed", frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.0),
              ncol=5, columnspacing=1.2, handlelength=2.2,
              title_fontproperties={"weight": "bold", "size": 10})
    fig.tight_layout()
    save(fig, "current_clover_1mm")


def fig_clover_vs_pla(cl, pla):
    """Figure 28: peak current with PLA strands and red clover, with mean per speed."""
    fig, ax = plt.subplots(figsize=(16 * CM, 8 * CM))
    for i, p in enumerate(SPINNER_SPEEDS):
        vals = [pla.loc[p, "peak"]] + ([cl.peak[p]] if p in cl.index else [])
        mean = np.mean(vals)
        ax.fill_between([i - 0.25, i + 0.25], min(vals), max(vals), color=C_THICK[1],
                        alpha=0.3, lw=0, zorder=1)
        ax.plot([i - 0.25, i + 0.25], [mean, mean], color=C_THICK[3], lw=1.6, zorder=2)
        ax.text(i + 0.29, mean, f"{mean:.2f}", va="center", fontsize=8, color="#555555")
        ax.plot(i - 0.08, pla.loc[p, "peak"], "o", ms=6, color=C_THICK[3], mec="white",
                mew=0.6, zorder=3)
        if p in cl.index:
            ax.plot(i + 0.08, cl.peak[p], "o", ms=6, mfc="white", mec=C_THICK[3],
                    mew=1.2, zorder=3)
    ax.set_xticks(range(5))
    ax.set_xticklabels([f"{p} %" for p in SPINNER_SPEEDS])
    ax.set_xlim(-0.5, 4.6)
    ax.set_xlabel("Speed (% of maximum)")
    ax.set_ylabel("Peak current (A)")
    ax.set_ylim(0.5, 1.8)
    grid_y(ax)
    handles = [plt.Line2D([], [], marker="o", ls="none", ms=6, color=C_THICK[3], mec="white",
                          label="PLA strands"),
               plt.Line2D([], [], marker="o", ls="none", ms=6, mfc="white", mec=C_THICK[3],
                          mew=1.2, label="Red clover"),
               plt.Line2D([], [], color=C_THICK[3], lw=1.6, label="Mean")]
    ax.legend(handles=handles, frameon=False, loc="upper left")
    ax.text(4, 1.60, "No clover run\nat 80 %", ha="center", va="top", fontsize=8, color="#777777")
    fig.tight_layout()
    save(fig, "peak_clover_vs_pla")


# ==========================================================================
# 3. Earth auger (Table 12, Figure 29)
# ==========================================================================
AUGER_RUNS = [(15, "15prosent_plante_v2.csv"), (20, "20prosent_plante.csv"),
              (25, "25prosent_plante.csv"), (30, "30prosent_plante.csv"),
              (50, "50prosent_plante.csv")]
AUGER_ON = 0.006   # A above idle; the auger draws little current in free air


def sustained(mask, k=4):
    """First index where mask is true for k consecutive readings."""
    r = np.convolve(mask, np.ones(k, int), "valid") == k
    return int(np.argmax(r)) if r.any() else None


def auger_stats():
    """Free air level and current in soil.

    - Motor start: first of four consecutive readings > 0.006 A above idle.
    - Free air: median of the readings 0.5-1.5 s after start.
    - In soil: from the first of four consecutive readings at least 20 %
      (and 0.03 A) above the free-air level, to the last reading above it.
    """
    rows = []
    for p, f in AUGER_RUNS:
        x, v = load(DIR_AUGER / f)
        idle = np.median(v[:5])
        t0 = x[sustained(v > idle + AUGER_ON)]
        air = np.median(v[(x >= t0 + 0.5) & (x < t0 + 1.5)])
        thr = air + max(0.03, 0.2 * air)
        t_soil = x[sustained((x >= t0 + 1.0) & (v > thr))]
        t_end = x[np.where(v > thr)[0][-1]]
        w = v[(x >= t_soil) & (x <= t_end)]
        med = np.median(w)
        rows.append(dict(speed=p, free_air_mdn=air, soil_mdn=med, soil_mean=w.mean(),
                         soil_sd=w.std(ddof=1), peak=w.max(),
                         peak_rise_pct=100 * (w.max() - med) / med,
                         soil_duration_s=t_end - t_soil, n=len(w)))
    df = pd.DataFrame(rows)
    save_table(df.round(3), "table12_auger")
    return df


def fig_auger():
    """Figure 29: auger current, (a) all speeds and (b) 15-30 % enlarged."""
    def start_mask(v, idle):
        above = v > idle + AUGER_ON
        out = np.zeros(len(v), bool)
        out[sustained(above)] = True
        return out

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(16 * CM, 8 * CM))
    for p, f in AUGER_RUNS:
        x, v = load(DIR_AUGER / f)
        t, v = from_start(x, v, start_mask)
        a1.plot(t, v, color=C_AUGER[p], lw=1.4, label=f"{p} %")
        if p != 50:
            a2.plot(t, v, color=C_AUGER[p], lw=1.4)
    for ax in (a1, a2):
        ax.set_xlim(-PRE, 23)
        ax.set_xticks([0, 5, 10, 15, 20])
        ax.set_xlabel("Time from motor start (s)")
        grid_y(ax)
    a1.set_ylim(0, 2.8)
    a1.set_yticks([0, 0.5, 1.0, 1.5, 2.0, 2.5])
    a1.set_ylabel("Current (A)")
    a1.set_title("(a) All speeds", loc="left", fontweight="bold")
    a2.set_ylim(0, 0.6)
    a2.set_yticks(np.arange(0, 0.61, 0.1))
    a2.set_title("(b) 15–30 %, enlarged", loc="left", fontweight="bold")
    fig.legend(*a1.get_legend_handles_labels(), title="Speed", frameon=False,
               loc="upper center", bbox_to_anchor=(0.5, 1.0), ncol=5,
               title_fontproperties={"weight": "bold", "size": 10})
    fig.tight_layout(rect=(0, 0, 1, 0.86), w_pad=2.0)
    save(fig, "current_auger")


# ==========================================================================
# 4. Gantry (Tables 13-15, Figures 32-34)
# ==========================================================================
GANTRY_SPEEDS = [80, 100]
RUNS = [1, 2, 3]
BAND = 0.05   # A: a reading belongs to a current level if within +-0.05 A of it


def gantry_load(fname):
    return load(DIR_GANTRY / fname, timebase=time_per_second)


def gantry_active(v):
    """Indices from the first to the last reading with the motors moving."""
    idle = np.median(v[:5])
    on = np.where(v > idle + ON_THRESHOLD)[0]
    return on[0], on[-1]


def gantry_programs():
    """Table 13 (mean, peak, duration, energy) and Table 14 (current per stepper)."""
    rows = []
    for axis in ("x", "y"):
        for p in GANTRY_SPEEDS:
            for k in RUNS:
                x, v = gantry_load(f"{p}prosent_{axis}akse_nr{k}.csv")
                i0, i1 = gantry_active(v)
                w = v[i0:i1 + 1]
                dur = x[i1] - x[i0]

                # Sort readings by current level (Table 14)
                if axis == "x":
                    # X-stepper runs the long moves (low level, < 0.5 A);
                    # Y-steppers run the short steps (high level, 0.5-1.3 A)
                    l_x = np.median(w[w < 0.5])
                    l_y = np.median(w[(w >= 0.5) & (w < 1.3)])
                    xm, ym, ws = np.abs(w - l_x) <= BAND, np.abs(w - l_y) <= BAND, w
                else:
                    # Y-steppers run the long moves; start and end ramps removed
                    l_y = np.median(w)
                    inband = np.where(np.abs(w - l_y) <= BAND)[0]
                    ws = w[inband[0]:inband[-1] + 1]
                    ym = np.abs(ws - l_y) <= BAND
                    xm = ws < l_y - 0.1   # short X-steps: dips below the Y-level
                tr = ~(xm | ym)

                rows.append(dict(program=f"{axis.upper()}-direction", speed=p, run=k,
                                 duration_s=dur, mean_A=w.mean(), peak_A=w.max(),
                                 energy_J=U_GANTRY * w.mean() * dur,
                                 x_running_A=ws[xm].mean(), y_running_A=ws[ym].mean(),
                                 transitions_A=ws[tr].mean()))
    runs = pd.DataFrame(rows)
    save_table(runs.round(4), "gantry_all_runs")

    g = runs.groupby(["program", "speed"])
    t13 = g.agg(mean_A=("mean_A", "mean"), mean_sd=("mean_A", "std"),
                peak_A=("peak_A", "mean"), peak_sd=("peak_A", "std"),
                duration_s=("duration_s", "mean"),
                energy_J=("energy_J", "mean"), energy_sd=("energy_J", "std")).reset_index()
    save_table(t13.round(3), "table13_gantry_programs")

    t14 = g.agg(x_running_A=("x_running_A", "mean"), x_sd=("x_running_A", "std"),
                y_running_A=("y_running_A", "mean"), y_sd=("y_running_A", "std"),
                transitions_A=("transitions_A", "mean"),
                tr_sd=("transitions_A", "std")).reset_index()
    save_table(t14.round(3), "table14_gantry_per_stepper")
    return t13


def gantry_both_axes():
    """Table 15: both axes moving simultaneously at 100 % speed.

    Steady state = median of the readings within +-0.05 A of the running level.
    Start peak = highest reading before the steady state is reached.
    Stop peak = highest reading after the steady state ends.
    """
    rows = []
    for k in RUNS:
        x, v = gantry_load(f"100prosent_begge_akser_nr{k}.csv")
        i0, i1 = gantry_active(v)
        w = v[i0:i1 + 1]
        level = np.median(w)
        inband = np.where(np.abs(w - level) <= BAND)[0]
        a, b = inband[0], inband[-1]
        rows.append(dict(run=k, steady_A=np.median(w[a:b + 1]),
                         start_peak_A=w[:a + 1].max(), stop_peak_A=w[b:].max()))
    runs = pd.DataFrame(rows)
    t15 = pd.DataFrame({
        "quantity": ["Steady state (A)", "Start peak (A)", "Stop peak (A)"],
        "mean": runs[["steady_A", "start_peak_A", "stop_peak_A"]].mean().values,
        "sd": runs[["steady_A", "start_peak_A", "stop_peak_A"]].std().values,
        "min": runs[["steady_A", "start_peak_A", "stop_peak_A"]].min().values,
        "max": runs[["steady_A", "start_peak_A", "stop_peak_A"]].max().values})
    save_table(runs.round(3), "gantry_both_axes_all_runs")
    save_table(t15.round(3), "table15_gantry_both_axes")


def gantry_series(fname, pre):
    x, v = gantry_load(fname)
    idle = np.median(v[:5])
    t = x - x[np.argmax(v > idle + ON_THRESHOLD)]
    keep = t >= -pre
    return t[keep], v[keep]


def run_legend(fig):
    handles = [plt.Line2D([], [], color="#555555", lw=1.2, ls=RUN_STYLES[k], label=f"Run {k}")
               for k in RUNS]
    fig.legend(handles=handles, frameon=False, loc="upper center",
               bbox_to_anchor=(0.5, 1.0), ncol=3)


def fig_gantry_program(axis):
    """Figure 32 (axis='x') and Figure 33 (axis='y')."""
    xmax, ticks = (52, range(0, 51, 10)) if axis == "x" else (110, range(0, 101, 20))
    fig, axes = plt.subplots(1, 2, figsize=(16 * CM, 7.5 * CM), sharey=True)
    for ax, p in zip(axes, GANTRY_SPEEDS):
        for k in RUNS:
            t, v = gantry_series(f"{p}prosent_{axis}akse_nr{k}.csv", PRE)
            ax.plot(t, v, color=C_GANTRY[p], lw=1.0, ls=RUN_STYLES[k])
        ax.set_title(f"{axis.upper()}-axis, {p} % speed", loc="left", fontweight="bold")
        ax.set_xlim(-PRE, xmax)
        ax.set_xticks(list(ticks))
        ax.set_ylim(0, 2.0)
        ax.set_yticks([0, 0.5, 1.0, 1.5, 2.0])
        grid_y(ax)
        ax.set_xlabel("Time from first movement (s)")
    axes[0].set_ylabel("Current (A)")
    run_legend(fig)
    fig.tight_layout(rect=(0, 0, 1, 0.9), w_pad=1.5)
    save(fig, f"current_gantry_{axis}")


def fig_gantry_both():
    """Figure 34: both axes moving simultaneously at 100 % speed."""
    pre = 0.5
    fig, ax = plt.subplots(figsize=(16 * CM, 7.5 * CM))
    for k in RUNS:
        t, v = gantry_series(f"100prosent_begge_akser_nr{k}.csv", pre)
        ax.plot(t, v, color=C_GANTRY[100], lw=1.2, ls=RUN_STYLES[k])
    ax.set_title("X- and Y-axes simultaneously, 100 % speed", loc="left", fontweight="bold")
    ax.set_xlim(-pre, 4.5)
    ax.set_ylim(0, 2.5)
    ax.set_yticks([0, 0.5, 1.0, 1.5, 2.0, 2.5])
    grid_y(ax)
    ax.set_xlabel("Time from first movement (s)")
    ax.set_ylabel("Current (A)")
    run_legend(fig)
    fig.tight_layout(rect=(0, 0, 1, 0.9), w_pad=1.5)
    save(fig, "current_gantry_both")


# ==========================================================================
# 5. Energy estimates for a UAV (Discussion, Equations 18-24)
# ==========================================================================
def uav_estimates(cl, pla, t13):
    area = 0.210 * 0.220                                     # m^2, gantry work area
    t = t13.query("program == 'X-direction' and speed == 100").duration_s.iloc[0]
    p_upper = U_SPINNER * cl.peak[40]                                      # Eq. 18
    p_real = U_SPINNER * (pla.loc[40, "steady"] + cl.steady[40]) / 2       # Eq. 19
    e_bat = 41 * 52                                          # Wh, DJI DB2160, Eq. 23
    print("\nUAV estimates (1 mm spinner, 40 % speed)")
    print(f"  Area A = {area:.4f} m^2, time t = {t:.1f} s")
    for name, p in [("upper", p_upper), ("real", p_real)]:
        e_area = p * t / area                                # J/m^2, Eq. 20-22
        wh_m2 = e_area / 3600
        print(f"  P_{name} = {p:.1f} W -> E/A = {e_area / 1000:.1f} kJ/m^2 = {wh_m2:.1f} Wh/m^2"
              f" = {wh_m2 * 10:.0f} kWh/ha -> A_battery = {e_bat / wh_m2:.0f} m^2 (Eq. 24)")
    print(f"  E_battery = {e_bat} Wh")


# ==========================================================================
def main():
    print("Spinner, PLA strands")
    spinner = spinner_stats()
    fig_spinner_grid("speed")
    fig_spinner_grid("thickness")
    fig_box_steady_peak(spinner)

    print("Spinner, red clover")
    _, cl, pla = clover_stats(spinner)
    fig_clover_current()
    fig_clover_vs_pla(cl, pla)

    print("Earth auger")
    auger_stats()
    fig_auger()

    print("Gantry")
    t13 = gantry_programs()
    gantry_both_axes()
    fig_gantry_program("x")
    fig_gantry_program("y")
    fig_gantry_both()

    uav_estimates(cl, pla, t13)


if __name__ == "__main__":
    main()
