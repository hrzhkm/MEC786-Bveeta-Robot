#!/usr/bin/env python3
"""Turn results/ and maps/ into the tables (results/summary.json) and figures (report/fig).

Needs numpy, scipy, matplotlib, pillow, pyyaml. Wall truth is the museum mesh cut at LiDAR height.
"""
import csv
import json
import math
import os

import matplotlib
import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams.update({'font.size': 8, 'font.family': 'serif', 'figure.dpi': 200,
                     'savefig.bbox': 'tight', 'axes.grid': True, 'grid.alpha': 0.3})
BLUE, ORANGE = '#0b62a4', '#d1600a'
walls = np.load('results/museum_walls_z0.201.npy')
points = np.concatenate([a + (b - a) * np.linspace(0, 1, max(2, int(np.hypot(*(b - a)) / .01)))[:, None]
                         for a, b in walls])
tree = cKDTree(points)
# Clearance also counts obstacles that are lower than the LiDAR beam but still in the way of the robot.
low = np.load('results/museum_obstacles_below_robot_height.npy')
low_tree = cKDTree(np.concatenate([a + (b - a) * np.linspace(0, 1, max(2, int(np.hypot(*(b - a)) / .02)))[:, None]
                                   for a, b in low]))
out = {}


def table(name):
    with open(f'results/{name}.csv') as f:
        return list(csv.DictReader(f))


def stat(values):
    v = np.array(values, float)
    if not len(v):
        return [math.nan, math.nan]
    return [round(float(v.mean()), 4), round(float(v.std(ddof=1)) if len(v) > 1 else 0.0, 4)]


def fit(source, target):
    """Rigid 2-D transform (R, t) that best maps source onto target."""
    a, b = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((source - a).T @ (target - b))
    r = vt.T @ np.diag([1, np.linalg.det(vt.T @ u.T)]) @ u.T
    return r, b - r @ a


# ---------- E2 ----------
out['e2'] = {}
for label in ('original', 'calibrated'):
    for speed in ('0.1', '0.2'):
        if os.path.exists(f'results/e2_{label}_{speed}.csv'):
            rows = table(f'e2_{label}_{speed}')
            out['e2'][f'{label}_{speed}'] = {'n': len(rows), **{k: stat([abs(float(r[k])) for r in rows]) for k in
                                             ('err_x', 'err_y', 'err_pos_m', 'err_yaw_deg', 'duration_s')}}
fig, axes = plt.subplots(1, 2, figsize=(3.5, 1.9), sharey=True)
for ax, label in zip(axes, ('original', 'calibrated')):
    rows = table(f'e2_{label}_0.2_run1_path')
    for source, colour, style, name in (('odom', BLUE, '--', '/odom'), ('truth', ORANGE, '-', 'ground truth')):
        xy = np.array([[float(r['x']), float(r['y'])] for r in rows if r['source'] == source])
        ax.plot(*xy.T, style, color=colour, lw=1.1, label=name)
    ax.set(title={'original': '$L$ = 0.153 m', 'calibrated': '$L$ = 0.179 m'}[label], xlabel='x [m]', aspect='equal', xlim=(-0.9, 2.8), ylim=(-3.1, 0.3))
axes[0].set_ylabel('y [m]')
axes[1].legend(fontsize=6, loc='lower center')
fig.savefig('report/fig/e2_square.pdf')

# ---------- E3 ----------
WALLS = {'W1 central block, north face': ('x', 3.47, -2.6, 3.1), 'W2 display block, west face': ('y', -2.70, -4.3, 0.1),
         'W3 free-standing box, south face': ('x', 0.67, 6.7, 8.7)}
out['e3'] = {}
tracks = {m: np.array([[float(x) for x in r.values()] for r in table(f'e3_{m}_trajectory')])
          for m in ('cartographer', 'slam_toolbox')}
begin, end = max(t[0, 0] for t in tracks.values()), min(t[-1, 0] for t in tracks.values())
out['e3_period_s'] = [round(begin, 1), round(end, 1)]
fig, axes = plt.subplots(1, 2, figsize=(7.1, 3.7), sharey=True)
fig2, ax2 = plt.subplots(figsize=(3.5, 1.9))
for ax, (method, title, colour) in zip(axes, (('cartographer', 'Cartographer', BLUE), ('slam_toolbox', 'slam_toolbox', ORANGE))):
    # maps/museum_slam_toolbox is an earlier replay of the same recording; Nav2 used that one.
    name = 'museum_slam_toolbox_replay2' if method == 'slam_toolbox' else 'museum_cartographer'
    meta = yaml.safe_load(open(f'maps/{name}.yaml'))
    image = np.array(Image.open(f'maps/{name}.pgm'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    v, u = np.nonzero(image < 90)
    cells = np.c_[ox + (u + .5) * res, oy + (image.shape[0] - v - .5) * res]
    # The first guess comes from the trajectory, because the two map frames have different headings.
    r, t = fit(tracks[method][:, 1:3], tracks[method][:, 4:6])
    moved = cells @ r.T + t
    for _ in range(60):  # ICP of the occupied cells on the true walls, ignoring outliers
        d, i = tree.query(moved)
        keep = d < max(0.1, np.percentile(d, 85))
        r, t = fit(cells[keep], points[i[keep]])
        moved = cells @ r.T + t
    d = tree.query(moved)[0]
    info = {'occupied_cells': len(cells), 'free_area_m2': round(float((image > 250).sum() * res ** 2), 1),
            'wall_error_mean_m': round(float(d.mean()), 4), 'wall_error_p95_m': round(float(np.percentile(d, 95)), 4),
            'cells_over_0.1m_percent': round(float(100 * (d > .1).mean()), 2),
            'map_rotation_deg': round(math.degrees(math.atan2(r[1, 0], r[0, 0])), 3),
            'walls': {}}
    for name, (axis, level, lo, hi) in WALLS.items():
        along, across = (0, 1) if axis == 'x' else (1, 0)

        def pick(p, tol):
            return p[(abs(p[:, across] - level) < tol) & (p[:, along] > lo) & (p[:, along] < hi)]
        true, seen = pick(points, 0.04), pick(moved, 0.12)
        length = np.ptp(seen[:, along]) + res
        line = np.polyfit(seen[:, along], seen[:, across], 1)
        rms = np.sqrt(np.mean((seen[:, across] - np.polyval(line, seen[:, along])) ** 2))
        info['walls'][name] = {'true_m': round(float(np.ptp(true[:, along])), 3), 'map_m': round(float(length), 3),
                               'straightness_rms_m': round(float(rms), 4)}
    track = tracks[method]
    track = track[(track[:, 0] >= begin) & (track[:, 0] <= end)]
    est, true = track[:, 1:3], track[:, 4:6]
    r2, t2 = fit(est, true)
    ate = np.hypot(*(est @ r2.T + t2 - true).T)
    info.update(ate_rmse_m=round(float(np.sqrt((ate ** 2).mean())), 4), ate_median_m=round(float(np.median(ate)), 4), ate_max_m=round(float(ate.max()), 4),
                ate_end_m=round(float(ate[-1]), 4), **json.load(open(f'results/e3_{method}_cpu.json')))
    out['e3'][method] = info
    ax.plot(*moved.T, 'k.', ms=1.5, mew=0)
    ax.plot(*true.T, color=colour, lw=.7)
    ax.set(title=title, xlabel='x [m]', aspect='equal', xlim=(-10.5, 10.5), ylim=(-11.5, 12))
    ax2.plot(track[:, 0] - begin, ate, color=colour, lw=.9, label=title)
axes[0].set_ylabel('y [m]')
fig.savefig('report/fig/e3_maps.pdf')
ax2.set(xlabel='time [s]', ylabel='position error [m]')
ax2.legend(fontsize=6)
fig2.savefig('report/fig/e3_ate.pdf')

# ---------- E4 and E5 ----------
# The three 0.25 m runs each used a fresh simulator, so they are stored in separate files.
for kind in ('goals', 'route', 'track'):
    merged = []
    for n in (1, 2, 3):
        if os.path.exists(f'results/e5_run{n}_{kind}.csv'):
            merged += [{**row, 'run': str(n)} for row in table(f'e5_run{n}_{kind}')]
    if merged:
        with open(f'results/e5_inflation025_{kind}.csv', 'w') as f:
            w = csv.DictWriter(f, merged[0].keys())
            w.writeheader()
            w.writerows(merged)
CONFIGS = [(k, n, c) for k, n, c in (('e4_inflation055', '0.55 m', BLUE), ('e5_inflation025', '0.25 m', ORANGE))
           if os.path.exists(f'results/{k}_goals.csv')]
fig, ax = plt.subplots(figsize=(3.5, 3.7))
ax.plot(*np.swapaxes(np.insert(low, 2, np.nan, axis=1).reshape(-1, 2), 0, 1), '-', color='0.65', lw=.5)
ax.plot(*np.swapaxes(np.insert(walls, 2, np.nan, axis=1).reshape(-1, 2), 0, 1), 'k-', lw=.5)
fig2, axes2 = plt.subplots(2, 1, figsize=(3.5, 3.0), sharex=True)
for n, (key, name, colour) in enumerate(CONFIGS):
    rows, route, track = table(key + '_goals'), table(key + '_route'), table(key + '_track')
    for r in rows:  # Nav2's own verdict is not enough: the robot must really be near the goal
        r['nav2'], r['success'] = r['success'], int(r['success'] == '1' and float(r['err_pos_m']) < 0.5)
    good = [r for r in rows if r['success']]
    legs = {}
    for r in track:
        legs.setdefault((r['run'], r['leg']), []).append((float(r['x']), float(r['y'])))
    clear = {k: low_tree.query(np.array(v))[0] for k, v in legs.items()}
    info = {'runs': len({r['run'] for r in rows}), 'goals': len(rows), 'success': len(good),
            'nav2_success': sum(int(r['nav2']) for r in rows),
            'recoveries': sum(int(r['recoveries']) for r in rows), 'per_goal': {}, 'per_run': {}}
    for g in range(1, 11):
        mine = [r for r in good if int(r['goal']) == g]
        info['per_goal'][g] = {**{k: stat([abs(float(r[k])) for r in mine]) for k in
                                  ('time_s', 'path_m', 'planned_m', 'err_pos_m', 'err_yaw_deg')},
                               'success': len(mine), 'n': sum(int(r['goal']) == g for r in rows),
                               'min_clearance_m': stat([c.min() for (_, leg), c in clear.items() if leg == str(g)] or [math.nan])}
    for k in ('time_s', 'path_m'):  # goals 1 to 9 only, so that a failed goal 10 does not distort the sums
        sums = [[float(r[k]) for r in good if r['run'] == run and int(r['goal']) < 10] for run in sorted({r['run'] for r in rows})]
        info['per_run'][k] = stat([sum(v) for v in sums if len(v) == 9])
    info['err_yaw_all'] = stat([abs(float(r['err_yaw_deg'])) for r in good])
    info['err_pos_all'] = stat([r['err_pos_m'] for r in good])
    info['err_pos_max'] = max(float(r['err_pos_m']) for r in good)
    info['min_clearance_m'] = round(float(min(c.min() for c in clear.values())), 3)
    info['mean_leg_min_clearance_m'] = stat([c.min() for c in clear.values()])
    info['route'] = {'n': len(route), 'success': sum(int(r['success']) for r in route),
                     **{k: stat([r[k] for r in route if r['success'] == '1'] or [math.nan]) for k in ('time_s', 'path_m', 'final_err_m')}}
    out[key] = info
    for (run, leg), xy in legs.items():
        if run == ('1' if n == 0 else '2') and leg != 'route':
            ax.plot(*np.array(xy).T, color=colour, lw=1, label=name if leg == '1' else None)
    x = np.arange(1, 11) + .38 * (n - .5)
    for a, k in zip(axes2, ('time_s', 'err_pos_m')):
        m = np.array([info['per_goal'][g][k] for g in range(1, 11)])
        a.bar(x, m[:, 0], .36, yerr=m[:, 1], color=colour, label=name, error_kw={'lw': .7})
for i, r in enumerate(rows[:10], 1):
    ax.plot(float(r['x']), float(r['y']), 'k.', ms=4)
    ax.annotate(str(i), (float(r['x']), float(r['y'])), xytext=(3, 3), textcoords='offset points', fontsize=7)
ax.set(xlabel='x [m]', ylabel='y [m]', aspect='equal', xlim=(-10.2, 10.8), ylim=(-11.2, 12))
ax.legend(fontsize=6, title='inflation radius', title_fontsize=6, loc='lower left')
fig.savefig('report/fig/e4_paths.pdf')
axes2[0].set_ylabel('time to goal [s]')
axes2[1].set(ylabel='final position error [m]', xlabel='goal number', xticks=range(1, 11))
axes2[0].legend(fontsize=6, title='inflation radius', title_fontsize=6)
fig2.savefig('report/fig/e5_compare.pdf')



# ---------- LaTeX tables ----------
def save(name, columns, head, rows, caption):
    body = '\\\\\n'.join(' & '.join(map(str, row)) for row in rows)
    with open(f'report/tables/{name}.tex', 'w') as f:
        f.write(f'\\caption{{{caption}}}\n\\label{{tab:{name}}}\n\\centering\n\\begin{{tabular}}{{{columns}}}\n\\hline\n'
                f'{head}\\\\\n\\hline\n{body}\\\\\n\\hline\n\\end{{tabular}}\n')


def pm(value, digits=2):
    if math.isnan(value[0]):
        return '--'
    return f'${value[0]:.{digits}f}\\pm{value[1]:.{digits}f}$'


save('e2', 'llcccc', '$L$ [m] & Speed & $|e_x|$ [m] & $|e_y|$ [m] & $e_p$ [m] & $|e_\\theta|$ [deg]',
     [['0.1532' if 'orig' in k else '0.1786', k.split('_')[1] + ' m/s', pm(v['err_x'], 3), pm(v['err_y'], 3),
       pm(v['err_pos_m'], 3), pm(v['err_yaw_deg'], 1)] for k, v in out['e2'].items()],
     'Square Test: End-Pose Error of /odom (Mean $\\pm$ SD, $n=3$)')
c, t = out['e3']['cartographer'], out['e3']['slam_toolbox']
rows = [[n, f'{c[k]:{p}}', f'{t[k]:{p}}'] for n, k, p in (
    ('Wall error, mean [m]', 'wall_error_mean_m', '.3f'), ('Wall error, 95th percentile [m]', 'wall_error_p95_m', '.3f'),
    ('Cells more than 0.1 m off [\\%]', 'cells_over_0.1m_percent', '.1f'), ('Trajectory error, RMS [m]', 'ate_rmse_m', '.3f'),
    ('Trajectory error, median [m]', 'ate_median_m', '.3f'), ('Trajectory error, maximum [m]', 'ate_max_m', '.3f'), ('CPU use [\\% of one core]', 'cpu_percent_of_core', '.1f'))]
save('e3', 'lcc', 'Measure & Cartographer & slam\\_toolbox', rows, 'Map Quality and Computing Load')
save('walls', 'lccccc', ' & True & \\multicolumn{2}{c}{Cartographer} & \\multicolumn{2}{c}{slam\\_toolbox}\\\\\n'
     'Wall & [m] & length & RMS & length & RMS',
     [[n.split()[0], f"{c['walls'][n]['true_m']:.2f}", *(f'{m["walls"][n][k]:.{d}f}' for m in (c, t)
       for k, d in (('map_m', 2), ('straightness_rms_m', 3)))] for n in WALLS],
     'Length and Straightness of Three Walls [m]')
a = out['e4_inflation055']
save('e4', 'ccccccc', 'Goal & $(x,y)$ [m] & Success & Time [s] & Path [m] & $e_p$ [m] & $|e_\\theta|$ [deg]',
     [[g, f"$({float(q['x']):.1f},{float(q['y']):.1f})$", f"{v['success']}/{v['n']}", pm(v['time_s'], 1), pm(v['path_m']),
       pm(v['err_pos_m']), pm(v['err_yaw_deg'], 1)] for (g, v), q in zip(a['per_goal'].items(), table('e4_inflation055_goals'))],
     'Navigation to Ten Goals, Inflation Radius 0.55 m (Mean $\\pm$ SD, $n=%d$)' % a['runs'])
b = out['e5_inflation025']
save('e5', 'lcc', 'Measure & 0.55 m & 0.25 m',
     [['Goals reached (true)', *(f"{m['success']}/{m['goals']}" for m in (a, b))],
      ['Success reported by Nav2', *(f"{m['nav2_success']}/{m['goals']}" for m in (a, b))], ['Recoveries', a['recoveries'], b['recoveries']],
      ['Time, goals 1--9 [s]', *(pm(m['per_run']['time_s'], 1) for m in (a, b))],
      ['Path, goals 1--9 [m]', *(pm(m['per_run']['path_m']) for m in (a, b))],
      ['Position error [m]', *(pm(m['err_pos_all'], 3) for m in (a, b))],
      *[[f'Min.\\ clearance, leg to goal {g} [m]', *(pm(m['per_goal'][g]['min_clearance_m']) for m in (a, b))] for g in (3, 4, 5, 10)],
      ['Min.\\ clearance, all legs [m]', *(f"{m['min_clearance_m']:.2f}" for m in (a, b))],
      ['Route success', *(f"{m['route']['success']}/{m['route']['n']}" for m in (a, b))],
      ['Route time [s]', *(pm(m['route']['time_s'], 1) for m in (a, b))],
      ['Route path [m]', *(pm(m['route']['path_m']) for m in (a, b))],
      ['Route final error [m]', *(pm(m['route']['final_err_m'], 3) for m in (a, b))]],
     'Effect of the Inflation Radius (Mean $\\pm$ SD over %d Runs)' % a['runs'])

json.dump(out, open('results/summary.json', 'w'), indent=1)
print(json.dumps(out, indent=1))
