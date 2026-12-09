#!/usr/bin/env python3
"""Simulator only: give the mission node a LiDAR with LDS-01-sized range errors.

ROBOTIS specifies the LDS-01 to +-15 mm at 0.12-0.5 m and +-5.0 % at 0.5-3.5 m.
Gazebo's ray sensor adds noise with a fixed standard deviation and no error
that grows with range. This relay republishes /scan as /scan_error with
  range * (1 + scale)   at 0.5 m and beyond,
  range + near_bias     below 0.5 m,
plus optional extra Gaussian noise. AMCL and Nav2 keep the plain /scan:
a real team builds its map with the same LiDAR, so the map would carry the
same error. Only the mission's B estimate and docking see the error.
"""
import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scale', type=float, default=.05, help='relative error at 0.5 m and beyond')
    ap.add_argument('--near-bias', type=float, default=0., help='metres added below 0.5 m')
    ap.add_argument('--sigma', type=float, default=0., help='extra Gaussian noise (m)')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    rclpy.init()
    node = Node('final_lidar_error')
    rng = np.random.default_rng(args.seed)
    pub = node.create_publisher(LaserScan, '/scan_error', qos_profile_sensor_data)

    def relay(msg):
        r = np.asarray(msg.ranges, float)
        out = np.where(r >= .5, r * (1 + args.scale), r + args.near_bias)
        if args.sigma:
            out = out + rng.normal(0., args.sigma, r.size)
        out = np.where(np.isfinite(r), out, r)  # keep "no return" beams unchanged
        msg.ranges = out.astype(np.float32).tolist()
        pub.publish(msg)

    node.create_subscription(LaserScan, '/scan', relay, qos_profile_sensor_data)
    node.get_logger().info(f'/scan -> /scan_error: scale {args.scale:+.3f} from 0.5 m, '
                           f'near bias {args.near_bias:+.3f} m, extra sigma {args.sigma:.3f} m')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
