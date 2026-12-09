#!/usr/bin/env python3
"""Live Pi camera window for the demo (black/green HUD), started by pane ② (demo/pi_camera.sh).

Shows the compressed camera stream at 2x, a centre crosshair, ArUco DICT_4X4_50 boxes with their
horizontal offset from the centre, the frame rate and a NO SIGNAL banner when frames stop.
Read-only: it only subscribes, it never commands the robot. q or Esc closes the window.
"""
import argparse
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

GREEN = (65, 255, 0)      # #00ff41 in BGR
DIM = (30, 120, 0)
RED = (60, 60, 255)
WIN = 'IRE // PI CAMERA'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/ktw_sam2_bench/camera/image_raw/compressed')
    ap.add_argument('--scale', type=float, default=2.0)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('ire_camera_view')
    latest = {'msg': None, 'stamp': 0.0, 'times': [], 'count': 0}

    def on_image(msg):
        now = time.monotonic()
        latest['msg'] = msg
        latest['count'] += 1
        latest['stamp'] = now
        latest['times'] = [t for t in latest['times'] if now - t < 2.0] + [now]

    node.create_subscription(CompressedImage, args.topic, on_image, qos_profile_sensor_data)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):          # OpenCV >= 4.7
        detect = cv2.aruco.ArucoDetector(dictionary).detectMarkers
    else:                                            # Ubuntu 22.04 OpenCV 4.5
        detect = lambda img: cv2.aruco.detectMarkers(img, dictionary)
    w0, h0 = int(320 * args.scale), int(240 * args.scale)
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, w0, h0)
    frame = np.zeros((h0, w0, 3), np.uint8)
    shown = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            msg = latest['msg']
            if msg is not None and msg is not shown:
                shown = msg
                img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    corners, ids, _ = detect(img)
                    frame = cv2.resize(img, None, fx=args.scale, fy=args.scale)
                    h, w = frame.shape[:2]
                    if ids is not None:
                        for c, i in zip(corners, ids.flatten()):
                            pts = (c[0] * args.scale).astype(int)
                            cv2.polylines(frame, [pts], True, GREEN, 2)
                            cx = int(pts[:, 0].mean())
                            cv2.putText(frame, f'ID {i}  dx {cx - w // 2:+d}px', (pts[0][0], max(18, pts[0][1] - 8)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, GREEN, 2)
            view = frame.copy()
            h, w = view.shape[:2]
            cv2.line(view, (w // 2, h // 2 - 20), (w // 2, h // 2 + 20), DIM, 1)
            cv2.line(view, (w // 2 - 20, h // 2), (w // 2 + 20, h // 2), DIM, 1)
            age = time.monotonic() - latest['stamp'] if latest['stamp'] else 1e9
            fps = len(latest['times']) / 2.0
            cv2.rectangle(view, (0, 0), (w, 24), (0, 0, 0), -1)
            cv2.putText(view, f'IRE//CAM  {fps:4.1f} Hz  {time.strftime("%H:%M:%S")}', (8, 17),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 1)
            if age > 1.5:
                text = 'NO SIGNAL' if latest['stamp'] == 0 else f'NO SIGNAL  {age:.0f}s'
                cv2.putText(view, text, (w // 2 - 110, h // 2 + 60), cv2.FONT_HERSHEY_SIMPLEX, 0.9, RED, 2)
            cv2.imshow(WIN, view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_AUTOSIZE) < 0:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f"camera_view: {latest['count']} frames from {args.topic}", flush=True)
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
