#!/usr/bin/env python3
# Quick offline check of one motor's step response, no ROS needed.
# 0.5 m/s surge at t=0.1s, stop at t=1.1s. Prints csv, saves a png if you
# pass a filename and have matplotlib.
#
#   python3 tools/step_response.py [out.png]

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from rov_motor_sim.motor_model import MotorBank, MotorParams  # noqa: E402
from rov_motor_sim.motor_sim_node import DEFAULT_DIRECTIONS, DEFAULT_POSITIONS  # noqa: E402
from rov_motor_sim.thruster_allocation import ThrusterAllocator  # noqa: E402

alloc = ThrusterAllocator(DEFAULT_POSITIONS, DEFAULT_DIRECTIONS,
                          [4.0, 6.0, 5.0, 0.1, 0.1, 0.1], [18.0, 21.0, 37.0, 1.5, 1.5, 1.5],
                          3500.0, 3.265e-6, 2.612e-6)
motors = MotorBank(alloc.n, MotorParams(noise_std_rpm=5.0), seed=0)

dt = 0.01
t = np.arange(0, 2.0, dt)
surge_rpm = alloc.allocate([0.5, 0, 0, 0, 0, 0]).rpm[0]
target = np.where((t >= 0.1) & (t < 1.1), surge_rpm, 0.0)
actual, duty, amps = [], [], []
for x in target:
    actual.append(motors.step(np.full(alloc.n, x), dt)[0])
    duty.append(motors.duty[0] * 100)
    amps.append(motors.current[0])

print('t_s,target_rpm,actual_rpm,duty_pct,current_a')
for i in range(0, len(t), 5):
    print(f'{t[i]:.2f},{target[i]:.1f},{actual[i]:.1f},{duty[i]:.1f},{amps[i]:.1f}')

if len(sys.argv) > 1:
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit('no matplotlib, csv only')
    plt.figure(figsize=(7, 3.5))
    plt.plot(t, target, '--', label='target')
    plt.plot(t, actual, label='simulated')
    plt.xlabel('time [s]')
    plt.ylabel('rpm (thruster_fr)')
    plt.legend()
    plt.tight_layout()
    plt.savefig(sys.argv[1], dpi=120)
    print('saved', sys.argv[1])
