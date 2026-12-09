#!/usr/bin/env python3
"""Spawn practice payloads and unmapped obstacles in the selected Gazebo arena."""
import argparse
from math import cos, sin
import os

import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from ire_final_project.scene_objects import practice_entities
from ire_final_project.mission import load_profile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--room', choices=('A', 'B'), required=True)
    parser.add_argument('--arena', choices=('sim', 'classroom', 'classroom_wall', 'field_125840'), default='sim')
    parser.add_argument('--pick-shift', type=float, default=0.)
    parser.add_argument('--swap', action='store_true', help='exchange B candidate positions')
    parser.add_argument('--fresh-world', action='store_true', help='new Gazebo master with no previous attempt')
    parser.add_argument('--obstacles', type=int, nargs=2, choices=(1, 2, 3),
                        help='two unmapped Gazebo obstacle positions')
    args = parser.parse_args()
    if args.arena == 'field_125840' and os.environ.get('ROS_DOMAIN_ID') != '83':
        parser.error('field_125840 fixtures use ROS domain 83')
    if args.obstacles and len(set(args.obstacles)) != 2:
        parser.error('choose two different obstacle positions')
    rclpy.init()
    node = Node('final_sim_objects')

    def call(service, cls, request, optional=False):
        client = node.create_client(cls, service)
        if not client.wait_for_service(timeout_sec=20.):
            raise RuntimeError(f'Gazebo factory unavailable for {service} ({request.name})')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=25.)
        response = future.result()
        if response is None:
            raise RuntimeError(f'Gazebo did not confirm {service} ({request.name}) within 25 seconds')
        if not response.success and not optional:
            raise RuntimeError(f'{service} ({request.name}): {response.status_message}')
        node.destroy_client(client)

    try:
        layout = load_profile(args.arena).get('classroom')
        if args.obstacles and not args.fresh_world:
            for i in set((1, 2, 3)) - set(args.obstacles):
                call('/delete_entity', DeleteEntity, DeleteEntity.Request(name=f'final_obstacle_{i}'), optional=True)
        if args.room == 'B' and not layout:
            call('/delete_entity', DeleteEntity, DeleteEntity.Request(name='Marker7'), optional=True)
        for name, sdf, (x, y, z, yaw) in practice_entities(layout, args.room, args.pick_shift, args.swap,
                                                           args.obstacles or []):
            if not args.fresh_world:
                call('/delete_entity', DeleteEntity, DeleteEntity.Request(name=name), optional=True)
            pose = Pose()
            pose.orientation.z, pose.orientation.w = sin(yaw/2), cos(yaw/2)
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            call('/spawn_entity', SpawnEntity, SpawnEntity.Request(name=name, xml=sdf, initial_pose=pose))
            print(f'{name} at ({x:.3f}, {y:.3f}, {z:.3f})')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
