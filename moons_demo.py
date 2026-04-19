#!/usr/bin/env python3
"""
Crazyflies take off first, form up above the Jackal point, then trigger its large orbit.
While the Jackal circles, CFs track the *published* jackal TF (moons — no duplicate trajectory math).

Prereqs:
  1) crazyflie launch with backend:=sim (publishes /clock).
  2) python3 ~/crazyswarm2_sim/jackal_point_orbit.py --ros-args -p use_sim_time:=true

Run this script with sim time so TimeHelper matches /clock (same as Jackal):
  python3 ~/crazyswarm2_sim/moons_demo.py --ros-args -p use_sim_time:=true
"""

from __future__ import annotations

import math
import sys

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.exceptions import ParameterAlreadyDeclaredException
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

# crazyflie_py.Crazyswarm calls rclpy.init() with no args; that drops --ros-args unless we
# forward sys.argv on the *first* init only (second init is illegal in rclpy).
_orig_rclpy_init = rclpy.init


def _moons_rclpy_init(*, args=None, context=None, domain_id=None, signal_handler_options=None):
    if rclpy.ok():
        return
    if args is None:
        args = list(sys.argv)
    return _orig_rclpy_init(
        args=args,
        context=context,
        domain_id=domain_id,
        signal_handler_options=signal_handler_options,
    )


rclpy.init = _moons_rclpy_init
from crazyflie_py import Crazyswarm  # noqa: E402

R_MOON = 0.34
Z_CF = 0.62
JACKAL_HOLD_X = 2.0
JACKAL_HOLD_Y = 0.0
OMEGA_MOON = 0.42
# goTo duration; sleep must be >= duration so commands do not pile up (avoids "flying ahead").
SEG_DUR = 0.7
SEG_SLEEP = 0.72
MOON_DURATION = 55.0


def _wait_service(swarm, cli, wall_timeout: float) -> None:
    t0 = swarm.timeHelper.time()
    while rclpy.ok() and not cli.service_is_ready():
        if swarm.timeHelper.time() - t0 > wall_timeout:
            raise TimeoutError('/jackal_point/start_orbit')
        rclpy.spin_once(swarm.allcfs, timeout_sec=0.05)


def _call_trigger(swarm, cli) -> None:
    fut = cli.call_async(Trigger.Request())
    while rclpy.ok() and not fut.done():
        rclpy.spin_once(swarm.allcfs, timeout_sec=0.05)
    res = fut.result()
    if not res.success:
        raise RuntimeError(res.message)


def _jackal_xy(swarm, tf_buffer: Buffer) -> tuple[float, float]:
    """Jackal pose from TF (same source as RViz)."""
    try:
        tf = tf_buffer.lookup_transform(
            'world',
            'jackal_point',
            Time(),
            timeout=Duration(seconds=0.2),
        )
        return float(tf.transform.translation.x), float(tf.transform.translation.y)
    except Exception as exc:  # noqa: BLE001
        swarm.allcfs.get_logger().warn(f'TF world->jackal_point: {exc}; using hold XY')
        return JACKAL_HOLD_X, JACKAL_HOLD_Y


def main() -> None:
    swarm = Crazyswarm()
    # crazyflie_py calls rclpy.init() without argv; force sim clock to match Jackal + SIL.
    try:
        swarm.allcfs.declare_parameter('use_sim_time', True)
    except ParameterAlreadyDeclaredException:
        swarm.allcfs.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    cli = swarm.allcfs.create_client(Trigger, '/jackal_point/start_orbit')

    tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
    # Same thread as spin_once in TimeHelper.sleep — avoid competing executors.
    TransformListener(tf_buffer, swarm.allcfs, spin_thread=False)

    swarm.allcfs.get_logger().info(
        'Waiting for /jackal_point/start_orbit (run jackal_point_orbit.py in another terminal)...'
    )
    try:
        _wait_service(swarm, cli, 120.0)
    except TimeoutError:
        swarm.allcfs.get_logger().fatal(
            'Timed out waiting for /jackal_point/start_orbit — is jackal_point_orbit.py running?'
        )
        raise SystemExit(1) from None

    th = swarm.timeHelper
    allcfs = swarm.allcfs
    cfs = list(allcfs.crazyflies)
    n = len(cfs)

    allcfs.takeoff(targetHeight=Z_CF, duration=2.5)
    th.sleep(3.0)

    for i, cf in enumerate(cfs):
        ang = (2 * math.pi / n) * i
        gx = JACKAL_HOLD_X + 0.22 * math.cos(ang)
        gy = JACKAL_HOLD_Y + 0.22 * math.sin(ang)
        cf.goTo(np.array([gx, gy, Z_CF]), yaw=ang + math.pi / 2, duration=3.0, relative=False)
    th.sleep(3.5)

    _call_trigger(swarm, cli)

    t_orbit0 = th.time()
    while th.time() - t_orbit0 < MOON_DURATION:
        tau = th.time() - t_orbit0
        jx, jy = _jackal_xy(swarm, tf_buffer)
        for i, cf in enumerate(cfs):
            ang = OMEGA_MOON * tau + (2 * math.pi / n) * i
            px = jx + R_MOON * math.cos(ang)
            py = jy + R_MOON * math.sin(ang)
            goal = np.array([px, py, Z_CF], dtype=float)
            yaw = math.atan2(py - jy, px - jx) + math.pi / 2
            cf.goTo(goal, yaw=yaw, duration=SEG_DUR, relative=False)
        th.sleep(SEG_SLEEP)

    allcfs.land(targetHeight=0.05, duration=2.5)
    th.sleep(3.0)


if __name__ == '__main__':
    main()
