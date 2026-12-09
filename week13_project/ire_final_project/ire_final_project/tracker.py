"""Use the ROBOTIS Humble detector and allow the arena's printed dictionary."""
import cv2
import rclpy
from turtlebot3_home_service_challenge_aruco.aruco_tracker import ArUcoTracker


def main():
    rclpy.init()
    node = ArUcoTracker()
    family = node.declare_parameter('family', 'DICT_5X5_250').value
    if not family.startswith('DICT_') or not hasattr(cv2.aruco, family):
        raise ValueError(f'unknown OpenCV ArUco family {family}')
    node.marker_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))
    node.get_logger().info(f'family={family}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
