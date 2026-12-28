"""Report of a recorded platoon run: the speeds, the errors e_i and the string stability check.

Record on the base station (ROS_DOMAIN_ID=40) while the platoon runs, into bags/, which git ignores:
    ros2 bag record -e '/platoon/.*' -o ~/ws/src/Error-L2-SS/bags/run01
then, in ~/ws/src/Error-L2-SS with ROS 2 Humble sourced and its Python (/usr/bin/python3 if another python3 comes
first in PATH):
    python3 platooning/analyze_bag.py bags/run01 --m 1

A run starts at a /platoon/start message with data true and ends at the next one with data false, or at the end of
the bag; --run selects one of several runs in a bag. ||e_i|| is the L2 norm of e_i = y_(i-1) - y_i over the run as
vehicle i computed it (/platoon/veh{i}/e_l2). The same norm integrated from the recorded e_i (z of
/platoon/veh{i}/control) is printed next to it, as a check that the recording is complete. The check is the one of
pltn_sim_check.py:
    m = 1 (PF):        ||e_i|| / ||e_(i-1)|| <= 1    for i >= 2
    m >= 2 (TPF, mPF): ||e_i|| / ||e_1||     <= 1/m  for i >= 2
The output y is the speed (scheme passive) or the position (passivity_short). The scheme is read off vehicle 1, whose
e_1 is exactly v_0 - v_1 or p_0 - p_1 of the same control cycle. The figure goes next to the bag (<bag>.png) unless
-o is given.

The speed loop of the thesis, v = g / (tau s + 1) * v_cmd, is also fitted to the recorded v_cmd and v of every
vehicle, for tau and dc_gain in the pltn_params.yaml of that vehicle. The delays of the actuation and of the speed
estimate end up in tau.
"""
import argparse
import math
import os
import re
import sys
from collections import defaultdict

try:
    import numpy as np
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as error:
    sys.exit(f'{error}. Source /opt/ros/humble/setup.bash and run with the Python of ROS 2 Humble (/usr/bin/python3).')

START_TOPIC = '/platoon/start'
VEHICLE_TOPIC = re.compile(r'^/platoon/veh(\d+)/(state|control|e_l2)$')
T, STAMP, X, Y, Z = range(5)   # columns of a message row: bag time, header stamp [s], vector x, y, z (e_l2: x)
SETTLE = 0.5                   # [s] after the stop message: every vehicle has stopped integrating e_i by then
CONTROL_PERIOD = 1 / 40        # [s] of controller_manager

PASSIVE, PASSIVITY_SHORT = 'passive', 'passivity_short'
UNIT = {PASSIVE: 'm/s', PASSIVITY_SHORT: 'm'}

# virtual leader in ink, vehicle i in categorical slot i: the same vehicle has the same color in every panel
INK, INK_2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
VEHICLE_COLORS = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']


def read_bag(path):
    """Message rows per (vehicle, 'state' | 'control' | 'e_l2'), and the start commands as (bag time, data)."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    rows, starts = defaultdict(list), []
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if topic == START_TOPIC:
            starts.append((t_ns * 1e-9, deserialize_message(raw, types[topic]).data))
            continue
        match = VEHICLE_TOPIC.match(topic)
        if match is None:
            continue
        msg = deserialize_message(raw, types[topic])
        if match[2] == 'e_l2':
            rows[int(match[1]), 'e_l2'].append((t_ns * 1e-9, math.nan, msg.data, 0.0, 0.0))
        else:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            rows[int(match[1]), match[2]].append((t_ns * 1e-9, stamp, msg.vector.x, msg.vector.y, msg.vector.z))
    return {key: np.array(value) for key, value in rows.items()}, starts


def find_runs(starts, t_end):
    """(start, stop) bag times of every run. A start during a run is ignored, as the controllers ignore it."""
    runs, t0 = [], None
    for t, start in starts:
        if start and t0 is None:
            t0 = t
        elif not start and t0 is not None:
            runs.append((t0, t))
            t0 = None
    if t0 is not None:
        runs.append((t0, t_end))
    return runs


def between(rows, t_from, t_to):
    return rows[(rows[:, T] >= t_from) & (rows[:, T] <= t_to)]


def running(control):
    """Control cycles in RUN: outside RUN the controller publishes u = e = 0 exactly. e alone is not enough, e_2 of
    TPF or mPF stays 0 when vehicle 2 moves exactly like vehicle 1."""
    return (control[:, X] != 0.0) | (control[:, Z] != 0.0)


def detect_scheme(data, t0, t1):
    """passive if e_1 = v_0 - v_1, passivity_short if e_1 = p_0 - p_1, in every cycle of vehicle 1 in RUN."""
    if not all(key in data for key in ((0, 'state'), (1, 'state'), (1, 'control'))):
        return None
    # vehicle 1 publishes the three with the stamp of the control cycle
    leader, own = ({row[STAMP]: row for row in between(data[key], t0, t1)} for key in ((0, 'state'), (1, 'state')))
    control = between(data[1, 'control'], t0, t1)
    control = {row[STAMP]: row for row in control[running(control)]}
    stamps = [s for s in control if s in leader and s in own]
    if not stamps:
        return None
    e = np.array([control[s][Z] for s in stamps])
    dv = np.array([leader[s][Y] - own[s][Y] for s in stamps])
    dp = np.array([leader[s][X] - own[s][X] for s in stamps])
    is_v, is_p = np.allclose(e, dv, rtol=0, atol=1e-9), np.allclose(e, dp, rtol=0, atol=1e-9)
    return PASSIVE if is_v and not is_p else PASSIVITY_SHORT if is_p and not is_v else None


def vehicle_summary(data, i, t0, t1, t_hold):
    """Norms and diagnostics of vehicle i over the run [t0, t1]."""
    control = between(data[i, 'control'], t0, t_hold)
    # dt from the vehicle's own stamps, as its controller integrates e_i^2
    dt = np.diff(control[:, STAMP], prepend=control[0, STAMP] - CONTROL_PERIOD) if len(control) else np.zeros(0)
    e_l2 = between(data[i, 'e_l2'], t0, t_hold) if (i, 'e_l2') in data else np.zeros((0, 5))
    state = between(data[i, 'state'], t0, t1) if (i, 'state') in data else np.zeros((0, 5))
    return {
        'own': e_l2[-1, X] if len(e_l2) else math.nan,
        'recorded': math.sqrt(float(np.sum(control[:, Z] ** 2 * dt))) if len(control) else math.nan,
        'running': float(np.sum(dt[running(control)])) if len(control) else 0.0,
        'max_e': float(np.max(np.abs(control[:, Z]))) if len(control) else math.nan,
        'max_v_cmd': float(np.max(control[:, Y])) if len(control) else math.nan,
        'max_gap': float(np.max(np.diff(state[:, T]))) if len(state) > 1 else math.nan,
    }


def fit_speed_loop(data, i, t0, t1):
    """tau [s], g and the rms error [m/s] of v = g / (tau s + 1) * v_cmd fitted to vehicle i over the run. The speed
    is simulated from the recorded speed command, held over each control cycle, for every tau of a grid with the
    least-squares g, and the tau with the smallest error is kept. Delays of the actuation and of the speed estimate
    end up in tau."""
    if (i, 'state') not in data:
        return math.nan, math.nan, math.nan
    # vehicle i publishes v and the v_cmd computed from it with the stamp of the control cycle
    speed = {row[STAMP]: row[Y] for row in between(data[i, 'state'], t0, t1)}
    pairs = [(row[STAMP], row[Y], speed[row[STAMP]]) for row in between(data[i, 'control'], t0, t1)
             if row[STAMP] in speed]
    if len(pairs) < 2.0 / CONTROL_PERIOD or max(v_cmd for _, v_cmd, _ in pairs) < 0.1:
        return math.nan, math.nan, math.nan
    stamp, v_cmd, v = np.array(pairs).T
    taus = np.arange(0.01, 2.0, 0.001)
    forced, free = np.zeros_like(taus), np.full_like(taus, v[0])   # responses to v_cmd with g = 1, and to v[0]
    s_ff, s_fr, s_rr = np.zeros_like(taus), np.zeros_like(taus), np.zeros_like(taus)
    for n in range(len(v) - 1):
        a = np.exp(-(stamp[n + 1] - stamp[n]) / taus)
        forced = a * forced + (1.0 - a) * v_cmd[n]
        free = a * free
        rest = v[n + 1] - free
        s_ff += forced * forced
        s_fr += forced * rest
        s_rr += rest * rest
    sse = s_rr - s_fr ** 2 / s_ff
    best = int(np.argmin(sse))
    return float(taus[best]), float(s_fr[best] / s_ff[best]), math.sqrt(max(float(sse[best]), 0.0) / (len(v) - 1))


def string_stability(norms, m):
    """Ratios ||e_i|| / ||e_(i-1)|| (m = 1) or ||e_i|| / ||e_1|| (m >= 2) for i >= 2, their bound, and the ratio as
    text and as an axis label."""
    def ratio(a, b):
        return a / b if b > 0 else math.nan
    if m == 1:
        ratios = {i: ratio(norms[i], norms[i - 1]) for i in norms if i >= 2 and i - 1 in norms}
        return ratios, 1.0, '||e_i|| / ||e_(i-1)||', r'$\Vert e_i \Vert \,/\, \Vert e_{i-1} \Vert$'
    ratios = {i: ratio(norms[i], norms[1]) for i in norms if i >= 2 and 1 in norms}
    return ratios, 1.0 / m, '||e_i|| / ||e_1||', r'$\Vert e_i \Vert \,/\, \Vert e_1 \Vert$'


def style(ax):
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK_2, labelcolor=INK_2)
    ax.xaxis.label.set_color(INK_2)
    ax.yaxis.label.set_color(INK_2)


def plot(data, vehicles, scheme, ratios, bound, ratio_label, t0, t_from, t_to, title, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    def color(i):
        return VEHICLE_COLORS[(i - 1) % len(VEHICLE_COLORS)]

    panels = 3 if ratios else 2
    fig = plt.figure(figsize=(10, 8.5 if ratios else 6))
    grid = fig.add_gridspec(panels, 1, height_ratios=[3, 2, 2][:panels], hspace=0.4, top=0.92)
    ax_v = fig.add_subplot(grid[0])
    ax_e = fig.add_subplot(grid[1], sharex=ax_v)

    if (0, 'state') in data:
        leader = between(data[0, 'state'], t_from, t_to)
        ax_v.plot(leader[:, T] - t0, leader[:, Y], color=INK, linewidth=1.2, linestyle=(0, (4, 2)),
                  label='virtual leader')
    for i in vehicles:
        if (i, 'state') in data:
            state = between(data[i, 'state'], t_from, t_to)
            ax_v.plot(state[:, T] - t0, state[:, Y], color=color(i), linewidth=1.4, label=f'vehicle {i}')
        control = between(data[i, 'control'], t_from, t_to)
        ax_e.plot(control[:, T] - t0, control[:, Z], color=color(i), linewidth=1.4)
    ax_v.set_ylabel('speed [m/s]')
    ax_e.set_ylabel(f'$e_i = y_{{i-1}} - y_i$ [{UNIT[scheme]}]')
    ax_e.set_xlabel('time since the start command [s]')
    ax_v.set_xlim(t_from - t0, t_to - t0)
    legend = ax_v.legend(loc='upper left', bbox_to_anchor=(1.01, 1.0), frameon=False)
    for text in legend.get_texts():
        text.set_color(INK_2)

    if ratios:
        ax_r = fig.add_subplot(grid[2])
        index = sorted(ratios)
        values = [ratios[i] for i in index]
        bars = ax_r.bar(index, values, width=0.55, color=[color(i) for i in index])
        # the box keeps the bound line from running through a label just under it
        ax_r.bar_label(bars, labels=[f'{value:.3f}' for value in values], padding=3, color=INK, fontsize=9,
                       bbox=dict(facecolor='white', edgecolor='none', pad=1.0))
        ax_r.axhline(bound, color=INK_2, linestyle='--', linewidth=1.0)
        ax_r.annotate(f'bound {bound:g}', xy=(1.0, bound), xycoords=('axes fraction', 'data'),
                      xytext=(4, 0), textcoords='offset points', va='center', color=INK_2, fontsize=9)
        ax_r.set_xticks(index)
        ax_r.set_xlabel('vehicle i')
        ax_r.set_ylabel(ratio_label)
        finite = [value for value in values if math.isfinite(value)]
        ax_r.set_ylim(0, 1.2 * max(finite + [bound]))
        style(ax_r)
    for ax in (ax_v, ax_e):
        style(ax)
    fig.suptitle(title, color=INK, x=0.02, y=0.97, ha='left')
    fig.savefig(path, dpi=150, bbox_inches='tight')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog=__doc__.split('\n', 2)[2])
    parser.add_argument('bag', help='bag folder, e.g. bags/run01')
    parser.add_argument('--m', type=int, default=1,
                        help='num_predecessors of the run: 1 = PF, 2 = TPF, ... (default 1)')
    parser.add_argument('--scheme', choices=('auto', PASSIVE, PASSIVITY_SHORT), default='auto',
                        help='output y of the run (default: read off vehicle 1)')
    parser.add_argument('--run', type=int, default=1, help='which run of the bag, counted from 1 (default 1)')
    parser.add_argument('-o', '--output', help='figure path (default: <bag>.png next to the bag)')
    args = parser.parse_args()
    if args.m < 1:
        parser.error('--m must be 1 or more')

    bag = os.path.normpath(args.bag)
    data, starts = read_bag(bag)
    vehicles = sorted(i for i, kind in data if kind == 'control' and i >= 1)
    if not vehicles:
        sys.exit(f'{bag}: no /platoon/veh{{i}}/control topics')
    runs = find_runs(starts, max(float(np.max(rows[:, T])) for rows in data.values()))
    if not runs:
        sys.exit(f'{bag}: no {START_TOPIC} with data true. Start the recorder before the start command '
                 '(ros2 topic pub -w waits for it).')
    if not 1 <= args.run <= len(runs):
        sys.exit(f'{bag} has {len(runs)} run(s), --run must be 1 to {len(runs)}')
    t0, t1 = runs[args.run - 1]
    t_next = runs[args.run][0] if args.run < len(runs) else math.inf
    t_hold = min(t1 + SETTLE, t_next)

    detected = detect_scheme(data, t0, t1)
    if args.scheme == 'auto':
        if detected is None:
            sys.exit('cannot tell the scheme from vehicle 1 (no /platoon/veh0/state or veh1 in the run): give --scheme')
        scheme = detected
    else:
        scheme = args.scheme
        if detected is not None and detected != scheme:
            print(f'warning: vehicle 1 ran {detected}, not {scheme}')

    summary = {i: vehicle_summary(data, i, t0, t1, t_hold) for i in vehicles}
    norms = {i: s['own'] if math.isfinite(s['own']) else s['recorded'] for i, s in summary.items()}
    ratios, bound, ratio_text, ratio_label = string_stability(norms, args.m)

    duration = t1 - t0
    print(f'{bag}: run {args.run} of {len(runs)}, {duration:.1f} s from the start to the stop command')
    print(f'scheme {scheme} (y in {UNIT[scheme]}{", read off vehicle 1" if args.scheme == "auto" else ""}), '
          f'm = {args.m}: check {ratio_text} <= {bound:g} for i >= 2\n')
    print(' vehicle   ||e_i||  recorded     ratio   max|e_i|  running [s]  max v_cmd [m/s]  max rx gap [ms]')
    for i in vehicles:
        s = summary[i]
        ratio = f'{ratios[i]:9.4f}' if i in ratios else f'{"-":>9s}'
        print(f'{i:8d}  {s["own"]:8.4f}  {s["recorded"]:8.4f}  {ratio}  {s["max_e"]:9.3f}  {s["running"]:11.1f}'
              f'  {s["max_v_cmd"]:15.2f}  {s["max_gap"] * 1000:15.0f}')
    if ratios:
        worst = max(ratios.values())
        print(f'\nmax {ratio_text} = {worst:.4f} (<= {bound:g}: {"OK" if worst <= bound else "EXCEEDED"})')

    print('\nspeed loop v = g / (tau s + 1) * v_cmd fitted to the run (tau includes the delays), '
          'for tau and dc_gain in pltn_params.yaml:')
    print(' vehicle   tau [s]       g   rms [m/s]')
    for i in vehicles:
        tau, g, rms = fit_speed_loop(data, i, t0, t1)
        print(f'{i:8d}  {tau:8.3f}  {g:6.3f}  {rms:10.3f}')

    # what makes the numbers above unreliable
    longest = max(s['running'] for s in summary.values())
    for i, s in summary.items():
        if s['running'] < longest - 0.5:
            print(f'note: vehicle {i} ran {s["running"]:.1f} s of {longest:.1f} s, it stopped early '
                  '(predecessor timeout or lost waypoints, see its controller log)')
        if math.isfinite(s['own']) and s['own'] > 0 and abs(s['recorded'] - s['own']) > 0.05 * s['own']:
            print(f'note: the recorded e_{i} gives {s["recorded"]:.4f}, not {s["own"]:.4f}: messages are missing '
                  'in the bag')

    path = args.output or bag + '.png'
    title = f'{os.path.basename(bag)}, run {args.run}: {scheme}, m = {args.m}'
    t_first = min(float(rows[0, T]) for rows in data.values())
    plot(data, vehicles, scheme, ratios, bound, ratio_label, t0, max(t0 - 1.0, t_first), min(t1 + 2.0, t_next),
         title, path)
    print(f'\nfigure: {path}')


if __name__ == '__main__':
    main()
