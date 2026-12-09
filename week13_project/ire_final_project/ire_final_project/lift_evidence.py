"""Readback and stationary-camera evidence used only by real B picks."""
import math

import cv2
import numpy as np

from .geometry import horizontal_grasp_joints, measured_grasp_position


def decode_lift_image(data, shape):
    gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE) if len(data) else None
    if gray is None or gray.shape != shape:
        raise RuntimeError('B lift unverified: image does not match calibration')
    return gray


def lower_body_radius(station, target):
    measured = station.get('lift_patch_radius', {}).get(target)
    if measured is None and target == 'bottle':
        measured = station.get('center_to_front', {}).get(target)
    if not isinstance(measured, (int, float)) or not math.isfinite(measured) or measured <= 0.:
        raise ValueError(f'measure B.lift_patch_radius.{target} on the body 9 mm above the support')
    return measured


def lift_evidence_mode(cfg):
    """How a real B lift is accepted.

    'image' (default): a stationary camera must see the object's lower body rise.
    'gripper': no camera evidence. The jaw must stay where it stopped above the
    empty-hand range while the measured arm rises 12 and 40 mm and holds. A payload
    sliding inside the pads without changing the jaw width is not detectable.
    """
    mode = cfg.get('b_lift_evidence') or 'image'
    if mode not in ('image', 'gripper'):
        raise ValueError("b_lift_evidence must be 'image' or 'gripper'")
    return mode


def grip_calibration(cfg, target, closed, opened):
    images = lift_evidence_mode(cfg) == 'image'
    b = cfg['stations']['B']
    calibration = (cfg.get('gripper_empty_closed') or {}).get(target) or {}
    values = [calibration.get(k) for k in ('command', 'min', 'max')]
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in [*values, closed, opened]):
        raise ValueError(f'measure gripper_empty_closed.{target} at the intended safe closing command')
    command, low, high = values
    if (not -.010 <= command < opened <= .019 or abs(command - closed) > 1e-6
            or not -.011 <= low <= high < opened or high + max(.00015, high-low) >= opened):
        raise ValueError('empty-gripper readback interval or matching command is invalid')
    radius, surface = b.get('center_to_front', {}).get(target), b.get('surface_height')
    witness = cfg.get('lift_camera') if images else None
    if witness and (not isinstance(witness, dict) or not all(isinstance(witness.get(k), str) and witness[k].strip()
                                                             for k in ('camera_info', 'rgb_frame'))):
        raise ValueError('lift_camera requires camera_info and its calibrated RGB frame (x forward, y left, z up)')
    pitch = witness.get('pitch', 0.) if witness else cfg.get('camera_pitch')
    yaw = witness.get('yaw', 0.) if witness else cfg.get('camera_yaw') or 0.
    if (not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (radius, surface, yaw, pitch))
            or min(radius, surface) <= 0.):
        raise ValueError('measure B target radius, support height and camera_pitch before a real B pick')
    if images:
        lower_body_radius(b, target)
    # Require more separation than repeat spread or several physical encoder counts.
    return high + max(.00015, high-low)


def check_hand(q, jaw, blocked, opened):
    if not np.isfinite([*q, jaw]).all() or not blocked < jaw < opened - .00015:
        raise RuntimeError(f'B grip unverified: jaw {jaw:.5f} m, empty-hand limit {blocked:.5f} m '
                           f'and open command {opened:.5f} m')
    return measured_grasp_position(q)


def check_rise(start, q, target, commanded_joints=None, tolerance=None):
    """tolerance (real kit only): {joint, lateral, shortfall} allows the loaded arm to sag
    below the request (12-06 17:20: joint2 0.044 rad under a full bottle); overshoot stays 4 mm."""
    tol = {'joint': .045, 'lateral': .006, 'shortfall': .004, **(tolerance or {})}
    measured = measured_grasp_position(q)
    delta, requested = measured - start, target - start
    if commanded_joints is None:
        commanded_joints = horizontal_grasp_joints(target)
    joint_error = np.max(abs(np.asarray(q) - commanded_joints))
    if (joint_error > tol['joint'] or np.linalg.norm(delta[:2]) > tol['lateral']
            or not requested[2] - tol['shortfall'] <= delta[2] <= requested[2] + .004):
        raise RuntimeError(f'B lift unverified: measured rise {delta[2]*1000:.1f} mm, '
                           f'requested {requested[2]*1000:.1f} mm, '
                           f'largest arm joint error {joint_error:.3f} rad')
    return delta


def body_patch_pixels(center, surface, radius, camera, info, yaw, pitch, displacement):
    """Project two patches on the selected object's lower front, below the finger pads."""
    left = np.array([-math.sin(yaw), math.cos(yaw), 0.])
    forward = np.array([math.cos(yaw)*math.cos(pitch), math.sin(yaw)*math.cos(pitch), math.sin(pitch)])
    up = np.cross(forward, left)
    direction = center[:2] - camera[:2, 3]
    distance = np.linalg.norm(direction)
    if distance <= radius:
        raise RuntimeError('B lift unverified: object is outside camera projection geometry')
    direction /= distance
    lateral = np.array([-direction[1], direction[0]])
    patches = []
    for offset in (-.30*radius, .30*radius):
        xy = center[:2] - np.sqrt(radius**2-offset**2)*direction + offset*lateral
        patches.append([*xy, surface + .009])
    world = np.vstack([patches, np.asarray(patches) + displacement])
    nominal = (world-camera[:3, 3]) @ camera[:3, :3]
    optical = np.column_stack([-nominal @ left, -nominal @ up, nominal @ forward])
    if np.min(optical[:, 2]) <= 0:
        raise RuntimeError('B lift unverified: lower object surface is behind the camera')
    uv = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), np.array(info.k).reshape(3,3),
                           np.asarray(info.d))[0].reshape(-1, 2)
    # A 6 mm wide patch stays above the support, below the horizontal finger pads.
    half = int(np.clip(round(info.k[0] * .003 / np.max(optical[:, 2])), 3, 14))
    return uv[:2], uv[2:], half


def check_patch_bounds(shape, uv, dest, half, stage):
    h, w = shape
    if not np.isfinite(np.vstack((uv, dest))).all():
        raise RuntimeError('B lift unverified: invalid projection')
    if np.linalg.norm(uv[1]-uv[0]) <= 2*half+2:
        raise RuntimeError('B lift unverified: the two target patches overlap')
    for x, y in np.rint(np.vstack((uv, dest))).astype(int):
        if min(x, y) <= half+2 or x+half+2 >= w or y+half+2 >= h:
            raise RuntimeError(f'B lift unverified: lower body cropped at {stage}, centre ({x},{y}), '
                               f'patch half-width {half} px, image {w}x{h}')


def check_visible_patches(image, uv, dest, half):
    check_patch_bounds(image.shape, uv, dest, half, 'lift')
    for x, y in np.rint(uv).astype(int):
        patch = image[y-half:y+half+1, x-half:x+half+1]
        if patch.std() < 6.:
            raise RuntimeError('B lift unverified: insufficient lower-body texture')


def check_patches_after_closing(before, closed, uv, half):
    """Confirm that the original object features remain visible with the hand in place."""
    for x, y in np.rint(uv).astype(int):
        patch = before[y-half:y+half+1, x-half:x+half+1]
        area = closed[y-half-2:y+half+3, x-half-2:x+half+3]
        score = cv2.matchTemplate(area, patch, cv2.TM_CCOEFF_NORMED).max()
        if score < .82:
            raise RuntimeError('B lift unverified: the hand obscured or displaced a selected lower-body patch')


def check_object_rise(before, after, uv, dest, half):
    """Require two distinctive patches to follow the measured hand, with the support stationary."""
    if before.shape != after.shape:
        raise RuntimeError('B lift unverified: camera dimensions changed')
    check_visible_patches(before, uv, dest, half)
    # Background below the object must have stayed put. A camera movement must
    # not turn a static bottle into an apparent lift.
    top = round(max(uv[:, 1])) + 3*half
    bg0, bg1 = before[top:], after[top:]
    if bg0.shape[0] < 16 or min(bg0.std(), bg1.std()) < 4.:
        raise RuntimeError('B lift unverified: no textured support reference below the object')
    win = cv2.createHanningWindow((bg0.shape[1], bg0.shape[0]), cv2.CV_32F)
    motion, strength = cv2.phaseCorrelate(bg0.astype(np.float32), bg1.astype(np.float32), win)
    if strength < .35 or np.hypot(*motion) > 2.5:
        raise RuntimeError('B lift unverified: stationary background not confirmed')
    shifts = []
    for origin, expected in zip(uv, dest):
        x, y = np.rint(origin).astype(int)
        px, py = np.rint(expected).astype(int)
        rise = y - py
        if rise < 7:
            raise RuntimeError('B lift unverified: expected image motion is too small')
        patch = before[y-half:y+half+1, x-half:x+half+1]
        result = cv2.matchTemplate(after, patch, cv2.TM_CCOEFF_NORMED)
        # Coordinates in result are top-left corners, not centres.
        tol = max(3, round(.20*rise))
        def window(cx, cy, radius):
            xx, yy = cx-half, cy-half
            x0, y0 = max(0, xx-radius), max(0, yy-radius)
            a = result[y0:yy+radius+1, x0:xx+radius+1]
            _, score, _, loc = cv2.minMaxLoc(a)
            return score, np.array([x0 + loc[0] + half, y0 + loc[1] + half])
        moving, found = window(px, py, tol)
        static, _ = window(x, y, 2)
        if moving < .82 or moving-static < .12:
            raise RuntimeError(f'B lift unverified: lower-body patch motion ambiguous '
                               f'(raised {moving:.2f}, stationary {static:.2f})')
        shifts.append(found - [x, y])
    if np.linalg.norm(shifts[0]-shifts[1]) > max(4., .18*np.linalg.norm(shifts[0])):
        raise RuntimeError('B lift unverified: lower-body features did not move together')
    return np.mean(shifts, axis=0)
