"""Checks controller/pltn.py without ROS: N vehicles with a first-order speed loop, 40 Hz control and a communication
delay of one control cycle.

    python3 platooning/pltn_sim_check.py

Vehicle: v' = (dc_gain * v_cmd - v) / tau, integrated at 1 kHz. The controller and the reference signals are the pltn.py
that runs on the vehicles.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'controller'))
from controller.pltn import (PASSIVE, PASSIVITY_SHORT, PlatoonParams, VehicleOutput, design_report,  # noqa: E402
                             make_controller)

BASE = dict(scheme=PASSIVE, vehicle_index=1, num_predecessors=1, k=0.5, tau=0.2, dc_gain=1.0, alpha=1.4, beta=2.6,
            kv=math.sqrt(5), ref_scale=0.1, ref_filter_tau=0.2, ref_cruise_speed=2.0, ref_sine_amplitude=0.2,
            ref_sine_omega=3 * math.pi / 5, ref_sine_start=10.0, ref_sine_end=20.0, v_cmd_max=4.0, stop_decel=2.0,
            predecessor_timeout=0.3)
DT, TC, T_END = 0.001, 0.025, 45.0


def run(n_vehicles=5, delay_ticks=1, **overrides):
    """(list of ||e_i|| for i = 1..N, peak speed command, number of saturated cycles)."""
    ctrls = [make_controller(PlatoonParams.from_dict({**BASE, **overrides, 'vehicle_index': i}))
             for i in range(1, n_vehicles + 1)]
    for c in ctrls:
        c.start()
    p, v, v_cmd = [0.0] * n_vehicles, [0.0] * n_vehicles, [0.0] * n_vehicles
    plant = ctrls[0].params
    history = [[VehicleOutput(0.0, 0.0)] * (n_vehicles + 1)]     # [y0, y1, .., yN] of every control cycle
    cmds, v_cmd_peak, saturated = [None] * n_vehicles, 0.0, 0
    every = round(TC / DT)
    for n in range(round(T_END / DT)):
        if n % every == 0:
            # vehicle 1 generates y0, the followers receive the outputs published delay_ticks cycles ago
            cmds[0] = ctrls[0].step(TC, p[0], v[0])
            history.append([cmds[0].leader] + [VehicleOutput(p[i], v[i]) for i in range(n_vehicles)])
            received = history[max(0, len(history) - 1 - delay_ticks)]
            for i in range(1, n_vehicles):
                cmds[i] = ctrls[i].step(TC, p[i], v[i], {j: received[j] for j in range(0, i + 1)})
            for i in range(n_vehicles):
                v_cmd[i] = cmds[i].v_cmd
                saturated += cmds[i].saturated
            v_cmd_peak = max(v_cmd_peak, *v_cmd)
        for i in range(n_vehicles):
            v[i] += DT * (plant.dc_gain * v_cmd[i] - v[i]) / plant.tau
            p[i] += DT * v[i]
    return [c.e_l2 for c in cmds], v_cmd_peak, saturated


def report(title, bound_text, ratios, bound, peak, saturated):
    worst = max(ratios)
    print(f'   {title:32s} max ratio = {worst:.4f}  ({bound_text} {bound:.4f}: {"OK" if worst <= bound else "EXCEEDED"})'
          f'   v_cmd peak = {peak:.2f} m/s, saturated cycles = {saturated}')


if __name__ == '__main__':
    print('== passive (ch. 3): tau = 0.2, alpha = 1.4, beta = 2.6, k = 0.5, N = 5')
    for m in (1, 2, 3):
        prm = PlatoonParams.from_dict({**BASE, 'num_predecessors': m})
        print('  ', *design_report(prm)[1], sep='\n      ')
        for delay in (0, 1):
            e, peak, sat = run(num_predecessors=m, delay_ticks=delay)
            if m == 1:
                ratios, bound, text = [e[i] / e[i - 1] for i in range(1, len(e))], 1.0, '||e_i||/||e_i-1|| <='
            else:
                ratios, bound, text = [e[i] / e[0] for i in range(1, len(e))], 1.0 / m, '||e_i||/||e_1|| <='
            report(f'm = {m}, comm delay {delay} cycle(s):', text, ratios, bound, peak, sat)

    print('\n== passivity-short (ch. 4): tau = 0.2, g = 1, kv = sqrt(5), N = 5')
    for m, gains in ((1, (2.0, 3.5)), (2, (1.0, 3.0))):
        for k in gains:
            prm = PlatoonParams.from_dict({**BASE, 'scheme': PASSIVITY_SHORT, 'num_predecessors': m, 'k': k})
            print('  ', *design_report(prm)[1], sep='\n      ')
            for delay in (0, 1):
                e, peak, sat = run(scheme=PASSIVITY_SHORT, num_predecessors=m, k=k, delay_ticks=delay)
                if m == 1:
                    ratios, bound, text = [e[i] / e[i - 1] for i in range(1, len(e))], 1.0, '||e_i||/||e_i-1|| <='
                else:
                    ratios, bound, text = [e[i] / e[0] for i in range(1, len(e))], 0.5, '||e_i||/||e_1|| <='
                report(f'm = {m}, k = {k}, delay {delay} cycle(s):', text, ratios, bound, peak, sat)
