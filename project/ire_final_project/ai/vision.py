#!/usr/bin/env python3
"""Single-shot vision node (ROS 2 Humble): YOLOv8 exact-COCO-class detection and SAM2 one-click
segmentation -> one pixel on /final/pixel. The mission controller only sends active=true while the
base is STATIONARY in room B; after one publish the local controller takes over (no tracking)."""
import argparse
import json
import os
import sys
from pathlib import Path
os.environ.setdefault('YOLO_OFFLINE', '1')  # never reach the network
import cv2
import numpy as np
import rclpy
import torch
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ultralytics import SAM, YOLO

WIN = 'final_vision'
GREEN, RED = (0, 255, 0), (0, 0, 255)


def load_models(weights_dir):
    """Prefer the course laptop's small YOLO model for the distant B candidates."""
    folder = Path(weights_dir).expanduser()
    detector = folder / 'yolov8s.pt'
    if not detector.is_file():
        detector = folder / 'yolov8n.pt'
    paths = [str(detector), str(folder / 'sam2.1_t.pt')]
    for p in paths:
        if not os.path.isfile(p):
            raise FileNotFoundError(f'missing local weights: {p}')
    return YOLO(paths[0]), SAM(paths[1])


def detect(yolo, bgr, target, device='cpu', conf=0.25):
    """Best detection of exact COCO class `target` in a BGR image -> (u, v, conf, xyxy) or None."""
    ids = [i for i, n in yolo.names.items() if n == target]
    if not ids or bgr is None or bgr.size == 0:
        return None
    r = yolo.predict(bgr, classes=ids, conf=conf, device=device, verbose=False)[0]
    if r.boxes is None or len(r.boxes) == 0:
        return None
    k = int(r.boxes.conf.argmax())
    x1, y1, x2, y2 = (float(t) for t in r.boxes.xyxy[k])
    return (x1 + x2) / 2.0, (y1 + y2) / 2.0, float(r.boxes.conf[k]), (x1, y1, x2, y2)


def body_column(mask):
    # A mug handle moves its bounding-box centre several millimetres off the
    # graspable body. Use the thick interior, in the original camera frame.
    distance = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    _, x = np.where(distance >= .75 * distance.max())
    return float(np.mean(x))


def cup_in_box(bgr, det):
    """Find the body inside a YOLO cup box without requiring a mouse click."""
    h, w = bgr.shape[:2]
    x1, y1, x2, y2 = det[3]
    x = max(0, int(x1) - 6)
    y = max(0, int(y1) - 6)
    crop = bgr[y:min(h, int(y2)+7), x:min(w, int(x2)+7)]
    rect = (int(x1)-x, int(y1)-y, int(x2)-int(x1), int(y2)-int(y1))
    if min(rect[2:]) < 5 or rect[2] * rect[3] >= crop.shape[0] * crop.shape[1]:
        return det
    m = np.zeros(crop.shape[:2], np.uint8)
    cv2.grabCut(crop, m, rect, np.zeros((1, 65)), np.zeros((1, 65)), 3, cv2.GC_INIT_WITH_RECT)
    foreground = (m & 1).astype(np.uint8)
    if foreground.sum() < .15 * rect[2] * rect[3]:
        return det
    return x + body_column(foreground), det[1], det[2], det[3]


def segment(sam, bgr, u, v, device='cpu', max_frac=0.99, box=None):
    """SAM2 mask for one positive click (native px) -> (cx, cy, bool mask HxW) or None if invalid."""
    if bgr is None or bgr.size == 0:
        return None
    h, w = bgr.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None
    prompt = {'bboxes': [list(box)]} if box is not None else {}
    r = sam.predict(bgr, points=[[float(u), float(v)]], labels=[1], device=device, verbose=False, **prompt)[0]
    if r.masks is None or len(r.masks.data) == 0:
        return None
    m = (r.masks.data[0].float().cpu().numpy() > 0.5).astype(np.uint8)
    if m.shape != (h, w):
        m = cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)
    area = int(m.sum())
    if not m[int(v), int(u)] or area >= max_frac * h * w:
        return None
    mo = cv2.moments(m, binaryImage=True)
    if mo['m00'] <= 0:
        return None
    return mo['m10'] / mo['m00'], mo['m01'] / mo['m00'], m.astype(bool)


def close_object(sam, bgr, u, v, device='cpu'):
    """Mask of the B payload for the automatic close-view prompt -> (seg or None, note or None).

    The camera sits below the B box top, so the payload ends at the box edge and
    never reaches the bottom row; the wall behind it and the box face do. On 12-06
    the bottle stood about 7 cm beside the projected prompt and SAM 2 masked the
    cardboard behind it. In that case try a row of prompts and keep the mask above
    the box edge only when it is the single distinct one.
    """
    seg = segment(sam, bgr, u, v, device)
    if seg is not None and not seg[2][-1].any():
        return seg, None
    found = []
    for x in range(16, bgr.shape[1], 32):
        cand = segment(sam, bgr, x, v, device)
        if cand is None or cand[2][-1].any() or cand[2].sum() < 400:
            continue
        if all((cand[2] & f[2]).sum() < .5 * min(cand[2].sum(), f[2].sum()) for f in found):
            found.append(cand)
    spans = [np.flatnonzero(f[2].any(axis=0))[[0, -1]].tolist() for f in found]
    note = f'prompt ({u:.0f},{v:.0f}) masked the background down to the frame bottom; '
    if len(found) == 1:
        return found[0], note + f'using the only mask above the box edge, columns {spans[0]}'
    return None, note + f'{len(found)} masks above the box edge {spans}; not choosing'


def draw_detection(bgr, det, target):
    vis = bgr.copy()
    u, v, c, (x1, y1, x2, y2) = det
    cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), GREEN, 2)
    cv2.circle(vis, (int(round(u)), int(round(v))), 5, RED, -1)
    cv2.putText(vis, f'{target} {c:.2f}', (int(x1), max(15, int(y1) - 5)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 2)
    return vis


def draw_mask(bgr, seg, click):
    vis = bgr.copy()
    cx, cy, m = seg
    vis[m] = (0.5 * vis[m] + 0.5 * np.array(GREEN)).astype(np.uint8)
    cv2.drawMarker(vis, (int(click[0]), int(click[1])), (255, 0, 0), cv2.MARKER_CROSS, 14, 2)
    cv2.circle(vis, (int(round(cx)), int(round(cy))), 5, RED, -1)
    return vis


def to_image_msg(header, bgr):
    msg = Image(header=header, height=bgr.shape[0], width=bgr.shape[1], encoding='bgr8', is_bigendian=0)
    msg.step, msg.data = bgr.shape[1] * 3, np.ascontiguousarray(bgr).tobytes()
    return msg


class VisionNode(Node):
    def __init__(self, args, yolo, sam, device):
        super().__init__('final_vision_node')
        self.args, self.yolo, self.sam, self.dev = args, yolo, sam, device
        self.img_sub, self.view = None, None
        self.reset()
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sensor_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                     reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(String, '/final/vision_request', self.on_request, latched)
        self.create_subscription(Point, '/final/click', lambda p: self.on_click(p.x, p.y), 10)
        self.pix_pub = self.create_publisher(PointStamped, '/final/pixel', 10)
        self.img_pub = self.create_publisher(Image, '/final/vision_image', 10)
        self.get_logger().info(f'ready on device={device}, image topic={args.image_topic}')

    def reset(self):
        """Discard request, frozen frame, clicks and completion state; stop receiving frames."""
        self.drop_sub()
        self.req, self.frozen, self.done, self.box, self.prompt = None, None, False, None, None

    def drop_sub(self):
        if self.img_sub is not None:
            self.destroy_subscription(self.img_sub)
            self.img_sub = None

    def on_request(self, msg):
        self.reset()
        try:
            r = json.loads(msg.data)
            active, target, mode = r.get('active') is True, str(r.get('target', '')).strip(), str(r.get('mode', '')).lower()
        except (ValueError, AttributeError) as e:
            self.get_logger().error(f'bad vision request {msg.data!r}: {e}')
            return
        if not active:
            self.get_logger().info('request inactive: state cleared')
            return
        if mode not in ('yolo', 'sam', 'hybrid') or (mode != 'sam' and target not in self.yolo.names.values()):
            self.get_logger().error(f'unsupported request mode={mode!r} target={target!r}')
            return
        self.min_stamp = int(r.get('min_stamp_ns', 0))
        self.measure_width = r.get('measure_width') is True
        # 12-06 21:12 real: an operator click in the close view whose mask touched the frame side got no
        # reply (25 clicks); report the cut columns as for the automatic close prompt.
        self.close = r.get('close') is True
        prompt = r.get('prompt')
        # The mission's close re-range: segment the next frame at its projected target, no click.
        if (mode in ('sam', 'hybrid') and isinstance(prompt, list) and len(prompt) == 2
                and all(isinstance(x, (int, float)) for x in prompt)):
            self.prompt = (float(prompt[0]), float(prompt[1]))
        self.req = (target, mode)
        # Fresh subscription per request: no frame older than the request is ever used.
        self.img_sub = self.create_subscription(CompressedImage, self.args.image_topic, self.on_image, self.sensor_qos)
        self.get_logger().info(f'active request: mode={mode} target={target!r}')

    def on_image(self, msg):
        if self.req is None or self.done or self.frozen is not None:
            return
        stamp = msg.header.stamp
        if stamp.sec * 1_000_000_000 + stamp.nanosec < self.min_stamp:
            return
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.size == 0:
            self.get_logger().warn('could not decode compressed frame')
            return
        target, mode = self.req
        if mode in ('sam', 'hybrid'):
            self.frozen = (msg.header, bgr)
            self.drop_sub()
            self.view = bgr.copy()
            if self.prompt is not None:
                self.save('B_close_frame.jpg', bgr)
                self.get_logger().info(f'close frame: automatic SAM 2 prompt at {self.prompt}')
                self.on_click(*self.prompt)
                return
            if mode == 'hybrid':
                det = detect(self.yolo, bgr, target, self.dev)
                if det is None:
                    self.get_logger().info(f'YOLO: no {target} detection; select the assigned object for SAM 2')
                else:
                    self.box = det[3]
                    self.view = draw_detection(bgr, det, target)
                    self.get_logger().info(f'YOLO: {target} confidence={det[2]:.3f} box={det[3]}')
            self.save('B_candidates.jpg', self.view)
            self.img_pub.publish(to_image_msg(msg.header, self.view))
            self.get_logger().info(f'frame frozen {bgr.shape[1]}x{bgr.shape[0]}: click the {target!r}')
            return
        det = detect(self.yolo, bgr, target, self.dev)
        if det is None:  # try the next fresh frame
            self.view = bgr
            return
        if target == 'cup':
            det = cup_in_box(bgr, det)
        self.get_logger().info(f'YOLO: {target} confidence={det[2]:.3f} box={det[3]}')
        self.finish(msg.header, det[0], det[1], draw_detection(bgr, det, target))

    def on_click(self, x, y):
        if self.req is None or self.req[1] not in ('sam', 'hybrid') or self.done or self.frozen is None:
            self.get_logger().info('click ignored (no frozen SAM frame awaiting input)')
            return
        header, bgr = self.frozen
        box = self.box
        if box is not None and not (box[0] <= x <= box[2] and box[1] <= y <= box[3]):
            box = None  # the operator can correct a false detection with the allowed click
        if self.prompt is not None:
            seg, note = close_object(self.sam, bgr, x, y, self.dev)
            if note:
                self.get_logger().warn(f'SAM 2 close: {note}')
            if seg is None:  # z = -2: no single payload mask; the mission stops the attempt
                self.finish(header, 0., 0., bgr, -2.)
                return
        else:
            seg = segment(self.sam, bgr, x, y, self.dev, box=box)
        if seg is None:
            self.get_logger().warn(f'click ({x:.0f},{y:.0f}) gave invalid mask; click again')
            return
        width = 0.
        if self.measure_width:
            from ire_final_project.geometry import silhouette_width
            try:
                u, width = silhouette_width(seg[2], self.req[0])
            except ValueError as exc:
                cols = np.flatnonzero(np.asarray(seg[2], bool).any(axis=0))
                if ((self.prompt is not None or getattr(self, 'close', False)) and len(cols)
                        and (cols[0] == 0 or cols[-1] == seg[2].shape[1] - 1)):
                    # Close view cut by the frame edge: report the visible columns with
                    # z = -1 so the mission can turn the lens toward the body and ask again.
                    self.get_logger().warn(f'SAM 2 close mask cut by the frame edge: columns {cols[0]}-{cols[-1]}')
                    self.finish(header, cols[0], cols[-1], draw_mask(bgr, seg, (x, y)), -1.)
                    return
                if self.prompt is not None and self.req[0] == 'cup':
                    # 12-06 20:51 real: close to the cup its rim leaves the top of the frame, no reply
                    # was sent and the mission timed out. Send the body column only (z = -3); the
                    # mission keeps its LiDAR range and uses the column to centre the gripper.
                    u = body_column(seg[2])
                    self.get_logger().warn(f'SAM 2 close cup: {exc}; sending the body column {u:.0f} only')
                    self.finish(header, u, seg[1], draw_mask(bgr, (u, seg[1], seg[2]), (x, y)), -3.)
                    return
                self.get_logger().warn(f'SAM 2 range unavailable: {exc}. Select again or restart from a wider view.')
                return
            seg = u, seg[1], seg[2]
        elif self.req[0] == 'cup':
            seg = body_column(seg[2]), seg[1], seg[2]
        self.get_logger().info(f'SAM 2 click=({x:.0f},{y:.0f}) YOLO box={box is not None} mask area={seg[2].sum()} px')
        self.finish(header, seg[0], seg[1], draw_mask(bgr, seg, (x, y)), width)

    def save(self, filename, bgr):
        if self.args.evidence_dir:
            cv2.imwrite(str(Path(self.args.evidence_dir) / filename), bgr)

    def finish(self, header, u, v, vis, width=0.):
        out = PointStamped(header=header)  # exact source stamp and frame_id
        out.point.x, out.point.y, out.point.z = float(u), float(v), float(width)
        self.pix_pub.publish(out)
        self.img_pub.publish(to_image_msg(header, vis))
        self.view, self.done = vis, True
        self.save('B_YOLO.jpg' if self.req[1] == 'yolo' else
                  ('B_SAM2_close.jpg' if self.prompt is not None else 'B_SAM2.jpg'), vis)
        self.drop_sub()  # one measurement only; no tracking
        self.get_logger().info(f'published pixel u={u:.1f} v={v:.1f}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--image-topic', default='/pi_camera/image_raw/compressed')
    p.add_argument('--headless', action='store_true')
    p.add_argument('--device', default='auto')
    p.add_argument('--weights-dir', default='~/ai_weights')
    p.add_argument('--evidence-dir', help='existing directory for the exact annotated camera images')
    p.add_argument('--display-scale', type=float, default=0.,
                   help='window magnification; 0 enlarges frames narrower than 480 px twice')
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    device = ('cuda:0' if torch.cuda.is_available() else 'cpu') if args.device == 'auto' else args.device
    yolo, sam = load_models(args.weights_dir)  # eager load before ROS startup
    rclpy.init()
    node = VisionNode(args, yolo, sam, device)
    if not args.headless:
        cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
        # A 320x240 frame is small to click. Mouse coordinates are divided back to native pixels.
        shown = {'scale': 1.}
        cv2.setMouseCallback(WIN, lambda e, x, y, *_: node.on_click(x / shown['scale'], y / shown['scale'])
                             if e == cv2.EVENT_LBUTTONDOWN else None)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            if not args.headless:
                if node.view is not None:
                    view = node.view
                    shown['scale'] = args.display_scale or (2. if view.shape[1] < 480 else 1.)
                    if shown['scale'] != 1.:
                        view = cv2.resize(view, None, fx=shown['scale'], fy=shown['scale'],
                                          interpolation=cv2.INTER_NEAREST)
                    cv2.imshow(WIN, view)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if not args.headless:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
