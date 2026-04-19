#!/usr/bin/env python3
"""Orbit three Crazyflies (SIL) on a horizontal circle. Prereq: crazyflie launch with backend:=sim."""

from __future__ import annotations

import math

import numpy as np
from crazyflie_py import Crazyswarm

R = 0.32
Z = 0.55
WAYPOINTS_PER_REV = 36
NUM_REVS = 4
SEGMENT_DURATION = 0.5
SEGMENT_SLEEP = 0.45


def main() -> None:
    swarm = Crazyswarm()
    th = swarm.timeHelper
    allcfs = swarm.allcfs
    cfs = list(allcfs.crazyflies)
    if len(cfs) < 1:
        raise SystemExit('No crazyflies found (is crazyflie_server running?)')
    if len(cfs) != 3:
        print(f'Warning: expected 3 CFs in crazyflies.yaml, found {len(cfs)}; orbiting all.', flush=True)

    n = len(cfs)
    allcfs.takeoff(targetHeight=Z, duration=2.0)
    th.sleep(2.5)

    dtheta = (2 * math.pi) / WAYPOINTS_PER_REV
    total_steps = WAYPOINTS_PER_REV * NUM_REVS
    for step in range(total_steps):
        base = step * dtheta
        for i, cf in enumerate(cfs):
            ang = base + (2 * math.pi / n) * i
            goal = np.array([R * math.cos(ang), R * math.sin(ang), Z], dtype=float)
            yaw = math.atan2(goal[1], goal[0]) + math.pi / 2
            cf.goTo(goal, yaw=yaw, duration=SEGMENT_DURATION, relative=False)
        th.sleep(SEGMENT_SLEEP)

    allcfs.land(targetHeight=0.05, duration=2.0)
    th.sleep(2.5)


if __name__ == '__main__':
    main()
