"""Aggregate all phases into result CSVs (mean / std / failures) and figures.

Run with system python3 (pandas + matplotlib):  python3 reporting/aggregate.py
Inputs  runs/phase1/eval/summary.csv, runs/phase2/results/*.csv, runs/phase2/yolo_gate.csv,
        runs/phase3/closed_loop.jsonl, runs/phase4/*.csv
Outputs results/*.csv, results/figures/*.png
"""
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
RUNS, OUT = HERE / 'runs', HERE / 'results'
FIG = OUT / 'figures'
# Validated categorical slots 1-5 (dataviz reference palette, light surface), fixed arm order.
ARM_COLORS = {'A': '#257de0', 'B': '#f47230', 'D (ViT-S)': '#00b894', 'D (ViT-L)': '#f2a600', 'E': '#ee7fac'}
ARMS = list(ARM_COLORS)
SCEN = ['tall', 'low_car', 'cones', 'corridor', 'lobby', 'lighting', 'occlusion', 'reflective']
TEXT, GRID = '#191919', '#e6e6e6'


def arm_label(row):
    if row['arm'] == 'D':
        return 'D (ViT-L)' if row.get('moge') == 'vitl' else 'D (ViT-S)'
    return row['arm']


def style(ax, title, ylabel):
    ax.set_title(title, loc='left', fontsize=11, color=TEXT)
    ax.set_ylabel(ylabel, color=TEXT)
    ax.grid(axis='y', color=GRID, linewidth=.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.spines['left'].set_color('#bbbbbb')
    ax.spines['bottom'].set_color('#bbbbbb')
    ax.tick_params(colors=TEXT)


def grouped(df, value, title, ylabel, fname, ylim=None, fmt='{:.0%}', arms=ARMS):
    """Bars: scenario groups x arm series; mean with std whisker; value labels for relief."""
    fig, ax = plt.subplots(figsize=(12, 4.2), dpi=150)
    present = [a for a in arms if a in set(df['arm_label'])]
    width = .8 / max(len(present), 1)
    x = np.arange(len(SCEN))
    for i, arm in enumerate(present):
        sub = df[df['arm_label'] == arm].groupby('scenario')[value]
        m = sub.mean().reindex(SCEN)
        sd = sub.std().reindex(SCEN).fillna(0)
        pos = x - .4 + width * (i + .5)
        ax.bar(pos, m.fillna(0), width * .9, color=ARM_COLORS[arm], label=arm, zorder=2,
               yerr=sd, error_kw=dict(ecolor='#555555', lw=.8, capsize=0))
        for p, v in zip(pos, m):
            ax.text(p, (0 if np.isnan(v) else v) + (ylim[1] * .015 if ylim else .01), 'n/a' if np.isnan(v) else fmt.format(v),
                    ha='center', va='bottom', fontsize=6.2, color=TEXT, rotation=90)
    ax.set_xticks(x)
    ax.set_xticklabels(SCEN)
    if ylim:
        ax.set_ylim(*ylim)
    style(ax, title, ylabel)
    ax.legend(ncol=len(present), frameon=False, loc='upper left', bbox_to_anchor=(0, -.1), fontsize=8)
    fig.tight_layout()
    fig.savefig(FIG / fname)
    plt.close(fig)


def phase2():
    files = sorted((RUNS / 'phase2/results').glob('phase2_*.csv'))
    df = pd.concat([pd.read_csv(f) for f in files], ignore_index=True)
    df['arm_label'] = df.apply(arm_label, axis=1)
    df = df.drop_duplicates(subset=['scenario', 'seed', 'arm_label', 'mode', 'yolo_thr'])
    df.to_csv(OUT / 'phase2_all_runs.csv', index=False)
    num = ['bay_found', 'bay_correct', 'bay_length_err_m', 'bay_center_err_m', 'bay_depth_err_m', 'detection_rate',
           'false_cell_rate', 'position_rmse_m', 'map_precision', 'map_recall', 'ate_m', 'rpe_1m_m', 'rpe_1m_yaw_deg',
           'fusion_ms', 'anchor_ok_rate', 'anchor_heldout_p50']
    d = df[df['status'] == 'executed'].copy()
    for c in num:
        d[c] = pd.to_numeric(d[c], errors='coerce')
    d['bay_correct'] = d['bay_correct'].fillna(False).astype(float)
    d['bay_found'] = d['bay_found'].astype(str).eq('True').astype(float)
    d['bay_overestimated'] = (d['bay_length_err_m'] > .10).astype(float)
    agg = d.groupby(['mode', 'yolo_thr', 'scenario', 'arm_label'])[num + ['bay_overestimated']].agg(['mean', 'std'])
    agg.columns = [f'{a}_{b}' for a, b in agg.columns]
    agg['runs'] = d.groupby(['mode', 'yolo_thr', 'scenario', 'arm_label']).size()
    agg.reset_index().to_csv(OUT / 'phase2_summary_by_scenario.csv', index=False)
    fails = df[df['status'] != 'executed'][['scenario', 'seed', 'arm_label', 'mode', 'status', 'reason']]
    nobay = d[d['bay_found'] == 0][['scenario', 'seed', 'arm_label', 'mode', 'reason']]
    pd.concat([fails, nobay.assign(status='no_bay')]).to_csv(OUT / 'phase2_failures.csv', index=False)
    for mode in ('geometry', 'field'):
        m = d[(d['mode'] == mode) & (d['yolo_thr'] == .65)]
        if m.empty:
            continue
        # Failed (no Cartographer pose) runs count as 0 for success-type rates.
        f = df[(df['mode'] == mode) & (df['yolo_thr'] == .65) & (df['status'] == 'failed')]
        m = pd.concat([m, f.assign(bay_correct=0., bay_found=0., detection_rate=np.nan)], ignore_index=True)
        grouped(m, 'bay_correct', f'Phase 2 ({mode} mode): correct bay detection rate, 3 seeds',
                'share of runs', f'p2_{mode}_bay_correct.png', (0, 1.15))
        grouped(m, 'detection_rate', f'Phase 2 ({mode} mode): obstacle detection rate in the final map',
                'share of obstacles', f'p2_{mode}_obstacle_detection.png', (0, 1.15))
    m = d[(d['mode'] == 'geometry') & (d['yolo_thr'] == .65)]
    if not m.empty:
        grouped(m, 'false_cell_rate', 'Phase 2: false occupied cells near the bay (lower is better)',
                'share of free cells', 'p2_false_cells.png', None, '{:.1%}')
        grouped(m[m['bay_found'] == 1], 'bay_length_err_m', 'Phase 2: bay length error when a bay is reported (+ = longer than real)',
                'metres', 'p2_bay_length_error.png', None, '{:+.2f}')
        grouped(m, 'ate_m', 'Phase 2: Cartographer ATE (A-D share the 0.687 m run; E uses 0.30 m)', 'metres',
                'p2_ate.png', None, '{:.2f}', arms=['A', 'E'])
    return d


def phase3():
    path = RUNS / 'phase3/closed_loop.jsonl'
    if not path.exists():
        return None
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    df = pd.DataFrame(rows)
    name = df['file'].str.extract(r'phase2/(?P<scenario>.+)_(?P<seed>\d+)/arm_(?P<arm>[A-E])(?:_(?P<moge>vit[sl]))?_(?P<mode>field|geometry)_thr(?P<thr>[\d.]+)\.npz')
    df = pd.concat([name, df], axis=1)
    df['arm_label'] = df.apply(arm_label, axis=1)
    df['success'] = (df['outcome'] == 'parked').astype(float)
    df['collision'] = df['outcome'].eq('collision').astype(float)
    df.to_csv(OUT / 'phase3_all_runs.csv', index=False)
    g = df.groupby(['mode', 'scenario', 'arm_label'])
    s = g.agg(runs=('success', 'size'), success_rate=('success', 'mean'), collision_rate=('collision', 'mean'),
              min_true_clearance_mean_m=('true_min_clearance_m', 'mean'), min_true_clearance_std_m=('true_min_clearance_m', 'std'),
              plan_s_mean=('plan_s', 'mean'))
    s['outcomes'] = g['outcome'].agg(lambda x: json.dumps(x.value_counts().to_dict()))
    s.reset_index().to_csv(OUT / 'phase3_summary_by_scenario.csv', index=False)
    for mode in ('geometry', 'field'):
        m = df[df['mode'] == mode]
        if m.empty:
            continue
        grouped(m, 'success', f'Phase 3 ({mode} mode): parking success (in true bay, no true collision)',
                'share of runs', f'p3_{mode}_success.png', (0, 1.15))
        grouped(m, 'collision', f'Phase 3 ({mode} mode): collision with true obstacles', 'share of runs',
                f'p3_{mode}_collision.png', (0, 1.15))
    return df


def phase1():
    p = RUNS / 'phase1/eval/summary.csv'
    if not p.exists():
        return
    df = pd.read_csv(p)
    df.to_csv(OUT / 'phase1_offline_real.csv', index=False)


def phase4():
    for f in sorted((RUNS / 'phase4').glob('*.csv')):
        pd.read_csv(f).to_csv(OUT / f'phase4_{f.name}', index=False)
    p = RUNS / 'phase4/sim_vo.csv'
    if not p.exists():
        return
    df = pd.read_csv(p)
    df['rpe_1m_m'] = pd.to_numeric(df['rpe_1m_m'], errors='coerce')
    colors = {'Cartographer 687': '#257de0', 'Cartographer 30': '#ee7fac', 'MoGe-vits ICP': '#00b894', 'MoGe-vitl ICP': '#f2a600'}
    fig, ax = plt.subplots(figsize=(12, 4.2), dpi=150)
    srcs = [s for s in colors if s in set(df['source'])]
    w = .8 / len(srcs)
    x = np.arange(len(SCEN))
    for i, src in enumerate(srcs):
        g = df[df['source'] == src].groupby('scenario')['rpe_1m_m']
        m, sd = g.mean().reindex(SCEN), g.std().reindex(SCEN).fillna(0)
        pos = x - .4 + w * (i + .5)
        ax.bar(pos, m.fillna(0), w * .9, color=colors[src], label=src.replace('687', '(0.687 m)').replace('30', '(0.30 m)'),
               yerr=sd, error_kw=dict(ecolor='#555555', lw=.8), zorder=2)
        for p_, v in zip(pos, m):
            ax.text(p_, (0 if np.isnan(v) else v) + .01, 'no pose' if np.isnan(v) else f'{v:.2f}', ha='center', va='bottom',
                    fontsize=6.2, rotation=90, color=TEXT)
    ax.set_xticks(x)
    ax.set_xticklabels(SCEN)
    style(ax, 'Phase 4: relative pose error over 1 m (lower is better)', 'metres')
    ax.legend(ncol=4, frameon=False, loc='upper left', bbox_to_anchor=(0, -.1), fontsize=8)
    fig.tight_layout()
    fig.savefig(FIG / 'p4_rpe.png')
    plt.close(fig)


def latency():
    rows = []
    for f in sorted((RUNS / 'phase2').glob('*_*/sensors')):
        y = json.loads((f / 'yolo.json').read_text())['meta'] if (f / 'yolo.json').exists() else None
        for tag in ('vits', 'vitl'):
            mf = f / f'moge_{tag}/meta.json'
            if mf.exists() and y:
                m = json.loads(mf.read_text())
                rows.append(dict(run=f.parent.name, model=f'MoGe-2 {tag}', latency_p50_ms=m['latency_ms']['p50'],
                                 latency_p95_ms=m['latency_ms']['p95'], gpu_peak_mib=m['gpu_peak_allocated_mib'],
                                 rss_mib=m['rss_mib'], yolo_p50_ms=y['latency_ms']['p50'], yolo_rss_mib=y['rss_mib']))
    if rows:
        df = pd.DataFrame(rows)
        df.groupby('model').agg(['mean', 'std']).to_csv(OUT / 'resources_latency.csv')


if __name__ == '__main__':
    FIG.mkdir(parents=True, exist_ok=True)
    phase1()
    phase2()
    phase3()
    phase4()
    latency()
    print('wrote', sorted(p.name for p in OUT.rglob('*') if p.is_file()))
