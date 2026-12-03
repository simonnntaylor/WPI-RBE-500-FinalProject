"""
Plot the end effector path recorded during the Part 2.3 straight-line run.

Record with:
    ros2 topic echo /end_effector_pose --csv > straight_line.csv
Plot with:
    python3 plot_straight_line.py                # reads straight_line.csv
    python3 plot_straight_line.py my_run.csv     # or any other recording

CSV columns (one row per PoseStamped message from omx_kinematics forward_kinematics):
    sec, nanosec, frame_id, x, y, z, qx, qy, qz, qw     (positions in mm)
"""

import csv
import sys

import matplotlib.pyplot as plt
import numpy as np

# commanded line (must match straight_line.py and the start pose in the README)
LINE_X = 100.0
LINE_Z = 224.3
LINE_Y_START = -150.0
LINE_Y_END = 150.0
EE_SPEED = 20.0  # mm/s in +y

# robot counts as "moving" once y is this far (mm) from its start / end value; used to trim idle time
MOVING_DIST = 2.0


def load(path):
    t, x, y, z = [], [], [], []
    with open(path) as f:
        for row in csv.reader(f):
            if len(row) < 6:
                continue
            t.append(int(row[0]) + int(row[1]) / 1e9)
            x.append(float(row[3]))
            y.append(float(row[4]))
            z.append(float(row[5]))
    t = np.array(t)
    return t - t[0], np.array(x), np.array(y), np.array(z)


def remove_glitches(t, x, y, z, max_jump=20.0):
    # drop single bad samples: points more than max_jump mm away from both neighbours
    # (a bad joint reading shows up as one message far away, then straight back)
    p = np.stack([x, y, z], axis=1)
    good = np.ones(len(t), dtype=bool)
    for i in range(1, len(t) - 1):
        if (np.linalg.norm(p[i] - p[i - 1]) > max_jump and
                np.linalg.norm(p[i] - p[i + 1]) > max_jump):
            good[i] = False
    print(f'removed {np.sum(~good)} glitch sample(s)')
    return t[good], x[good], y[good], z[good]


def trim_to_motion(t, x, y, z):
    # keep only the part where the arm is sliding along y (plus 1 s each side):
    # starts when y has left its starting value, ends when y reaches its final value
    start = np.argmax(np.abs(y - y[0]) > MOVING_DIST)
    end = np.argmax(np.abs(y - y[-1]) < MOVING_DIST)
    keep = (t >= t[start] - 1.0) & (t <= t[end] + 1.0)
    t, x, y, z = t[keep], x[keep], y[keep], z[keep]
    return t - t[0], x, y, z


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'straight_line.csv'
    t, x, y, z = trim_to_motion(*remove_glitches(*load(path)))

    print(f'{len(t)} samples over {t[-1]:.1f} s')
    print(f'start  (x, y, z) = ({x[0]:.1f}, {y[0]:.1f}, {z[0]:.1f}) mm')
    print(f'end    (x, y, z) = ({x[-1]:.1f}, {y[-1]:.1f}, {z[-1]:.1f}) mm')
    print(f'y travel = {y[-1] - y[0]:.1f} mm')
    print(f'x range = {x.min():.1f} .. {x.max():.1f} mm  (deviation {x.max() - x.min():.1f} mm)')
    print(f'z range = {z.min():.1f} .. {z.max():.1f} mm  (deviation {z.max() - z.min():.1f} mm)')

    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle('Straight-line motion in +y (end effector position)')

    # x, y, z against time
    for ax, data, name, ref in [(axes[0, 0], x, 'x', LINE_X),
                                (axes[0, 1], y, 'y', None),
                                (axes[1, 0], z, 'z', LINE_Z)]:
        ax.plot(t, data, label='measured')
        if ref is not None:
            ax.axhline(ref, color='gray', linestyle='--', label='commanded')
        ax.set_xlabel('time (s)')
        ax.set_ylabel(f'{name} (mm)')
        ax.set_title(f'{name} vs time')
        ax.grid(True)
        ax.legend()

    # top view: the path in the x-y plane
    ax = axes[1, 1]
    ax.plot(y, x, label='measured path')
    ax.plot([LINE_Y_START, LINE_Y_END], [LINE_X, LINE_X], 'k--', label='commanded line')
    ax.plot(y[0], x[0], 'go', label='start')
    ax.plot(y[-1], x[-1], 'ro', label='end')
    ax.set_xlabel('y (mm)')
    ax.set_ylabel('x (mm)')
    ax.set_title('Top view (x-y plane)')
    ax.set_ylim(LINE_X - 50, LINE_X + 50)
    ax.grid(True)
    ax.legend()

    fig.tight_layout()
    out = path.rsplit('.', 1)[0] + '.png'
    fig.savefig(out, dpi=150)
    print(f'saved {out}')
    plt.show()


if __name__ == '__main__':
    main()
