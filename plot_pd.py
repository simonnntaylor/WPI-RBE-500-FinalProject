"""
Plot joint 4 position and reference against time for the Part 3 PD tuning runs.

Record with:
    ros2 topic echo /pd_log --csv > pd_kp30_kd5.csv
Plot with:
    python3 plot_pd.py                                  # plots the three default runs
    python3 plot_pd.py pd_kp1_kd0.csv pd_kp30_kd5.csv   # or any recordings

CSV columns (one row per Float64MultiArray on /pd_log; `ros2 topic echo --csv`
puts the layout's data_offset (always 0) first):
    data_offset, time (s), reference (rad), position (rad), current (mA)

For each run this saves <name>.png and prints the step-response numbers used in the report.
"""

import csv
import re
import sys

import matplotlib.pyplot as plt
import numpy as np

DEFAULT_RUNS = ['pd_kp1_kd0.csv', 'pd_kp30_kd0.csv', 'pd_kp30_kd5.csv']
BEFORE_STEP = 0.5  # seconds of data to show before the step
SETTLE_BAND = 0.05  # rad, band used for settling time / "settled" check


def load(path):
    rows = [list(map(float, r)) for r in csv.reader(open(path)) if len(r) >= 5]
    a = np.array(rows)
    t, ref, pos, cur = a[:, 1], a[:, 2], a[:, 3], a[:, 4]
    return t - t[0], ref, pos, cur


def gains_from_name(path):
    m = re.search(r'kp(\d+(?:\.\d+)?)_kd(\d+(?:\.\d+)?)', path)
    return (m.group(1), m.group(2)) if m else ('?', '?')


def analyse(t, ref, pos):
    # the step is the last time the reference changes
    changes = np.nonzero(np.diff(ref))[0]
    if len(changes) == 0:
        return None
    k = changes[-1] + 1
    q0, qd = pos[k], ref[k]
    seg_t, seg_p = t[k:] - t[k], pos[k:]
    step = qd - q0
    sign = np.sign(step)
    # progress toward the target, 0 at start and 1 at target
    progress = (seg_p - q0) / step
    peak = progress.max()
    final = seg_p[-1]
    reached = np.nonzero(progress >= 0.9)[0]
    rise = None
    if len(reached):
        start = np.nonzero(progress >= 0.1)[0][0]
        rise = seg_t[reached[0]] - seg_t[start]
    return {
        'k': k, 'q0': q0, 'qd': qd, 'step': step,
        'peak_pos': q0 + peak * step, 'overshoot_rad': max(0.0, (peak - 1) * abs(step)),
        'overshoot_pct': max(0.0, (peak - 1) * 100), 'final': final,
        'ss_error': qd - final, 'rise': rise, 'sign': sign,
    }


def main():
    paths = sys.argv[1:] or DEFAULT_RUNS
    for path in paths:
        t, ref, pos, cur = load(path)
        kp, kd = gains_from_name(path)
        r = analyse(t, ref, pos)

        if r is not None:
            t0 = t[r['k']] - BEFORE_STEP
            keep = t >= t0
            t, ref, pos, cur = t[keep] - t0, ref[keep], pos[keep], cur[keep]
            print(f'== {path}  (Kp={kp}, Kd={kd})')
            print(f'  step {r["q0"]:+.3f} -> {r["qd"]:+.3f} rad ({r["step"]:+.3f} rad)')
            print(f'  peak {r["peak_pos"]:+.3f} rad, overshoot {r["overshoot_rad"]:.3f} rad '
                  f'({r["overshoot_pct"]:.0f}%)')
            print(f'  rise time (10-90%) {r["rise"]:.2f} s' if r['rise'] is not None
                  else '  never reached 90% of the step')
            print(f'  final {r["final"]:+.3f} rad, steady-state error {r["ss_error"]:+.3f} rad '
                  f'({np.degrees(r["ss_error"]):+.1f} deg)')

        fig, (ax, ax_c) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                       gridspec_kw={'height_ratios': [3, 1]})
        ax.plot(t, pos, label='measured position')
        ax.plot(t, ref, 'k--', label='reference')
        ax.set_ylabel('joint 4 position (rad)')
        ax.set_title(f'Joint 4 PD step response, Kp = {kp} mA/rad, Kd = {kd} mA·s/rad')
        ax.grid(True)
        ax.legend()
        ax_c.plot(t, cur, color='tab:red')
        ax_c.set_ylabel('current (mA)')
        ax_c.set_xlabel('time (s)')
        ax_c.grid(True)
        fig.tight_layout()
        out = path.rsplit('.', 1)[0] + '.png'
        fig.savefig(out, dpi=130)
        plt.close(fig)
        print(f'  saved {out}')


if __name__ == '__main__':
    main()
