"""Geometry in metres. Camera rays use the ROBOTIS camera_rgb_frame axes."""
from math import acos, asin, atan2, cos, hypot, sin

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    out[:3, 3] = [t.x, t.y, t.z]
    return out


def point(transform, xyz):
    return transform[:3, :3] @ xyz + transform[:3, 3]


def marker_normal(transform):
    # OpenCV marker +z points out of the printed face, towards the camera.
    inward = -transform[:2, 2]
    if np.linalg.norm(inward) < 0.5:
        raise ValueError('marker face is not vertical')
    return inward / np.linalg.norm(inward)


def shelf_normal(points, marker_xy, approach):
    """Fit the front face next to a flush tag, including one on a shelf edge."""
    left = np.array([-approach[1], approach[0]])
    delta = points - marker_xy
    x, y = delta @ left, delta @ approach
    nearby = (abs(x) < .30) & (abs(y) < .050)
    x, y = x[nearby], y[nearby]
    best = None
    for i in range(0, len(x), 2):
        for j in range(i + 1, len(x), 2):
            if abs(x[j] - x[i]) < .11:
                continue
            slope = (y[j] - y[i]) / (x[j] - x[i])
            if abs(slope) > .35:
                continue
            support = abs(y - y[i] - slope * (x - x[i])) < .013
            if best is None or support.sum() > best.sum():
                best = support
    if best is None or best.sum() < 8:
        return None
    slope, offset = np.polyfit(x[best], y[best], 1)
    if abs(offset) > .035 or abs(slope) > .35:
        return None
    normal = approach - slope * left
    return normal / np.linalg.norm(normal)


def face_line(points, xy, inward, half_width=.12, half_depth=.08, tolerance=.012, min_support=8):
    """Fit the flat face that crosses `inward` near xy (any one 2D frame).

    Only points within half_width across and half_depth along `inward` of xy
    are used. The face with the most support wins, so a narrow object in front
    of a wide wall does not move the line. Returns the inward normal, the
    face point on the `inward` line through xy, and the supporting points.
    """
    inward = np.asarray(inward, float) / np.linalg.norm(inward)
    left = np.array([-inward[1], inward[0]])
    delta = np.asarray(points) - xy
    x, y = delta @ left, delta @ inward
    keep = (abs(x) < half_width) & (abs(y) < half_depth)
    x, y = x[keep], y[keep]
    best = None
    for i in range(len(x)):
        for j in range(i + 1, len(x), 2):
            if abs(x[j] - x[i]) < .04:
                continue
            slope = (y[j] - y[i]) / (x[j] - x[i])
            if abs(slope) > .25:
                continue
            support = abs(y - y[i] - slope * (x - x[i])) < tolerance
            if best is None or support.sum() > best.sum():
                best = support
    if best is None or best.sum() < min_support:
        return None
    slope, offset = np.polyfit(x[best], y[best], 1)
    # A sampled pair can admit a stray corner return that tilts the fit. Select
    # again within a robust spread (MAD) of the fitted line, not the wide tolerance.
    for _ in range(3):
        residual = y - slope * x - offset
        spread = 1.4826 * np.median(abs(residual[best] - np.median(residual[best])))
        best = abs(residual) < min(tolerance, max(3 * spread, .004))
        # A return from another surface that happens to lie on the line stands
        # alone; a face gives neighbours on at least one side.
        lateral = np.sort(x[best])
        gaps = np.diff(lateral)
        if len(gaps):
            reach = max(.05, 3 * np.median(gaps))
            near = np.r_[np.inf, gaps]
            alone = np.minimum(near, np.r_[gaps, np.inf]) > reach
            best &= ~np.isin(x, lateral[alone])
        if best.sum() < min_support:
            return None
        slope, offset = np.polyfit(x[best], y[best], 1)
    if abs(slope) > .25:
        return None
    normal = inward - slope * left
    return dict(normal=normal / np.linalg.norm(normal), point=xy + offset * inward,
                inliers=np.asarray(points)[keep][best], residual=float(np.std(y[best] - slope * x[best] - offset)))


def distance_field(occupied, resolution, upsample=5):
    """Metres from each fine cell to the nearest occupied map cell boundary."""
    import cv2
    fine = np.kron(occupied.astype(np.uint8), np.ones((upsample, upsample), np.uint8))
    field = cv2.distanceTransform(np.where(fine > 0, 0, 255).astype(np.uint8), cv2.DIST_L2, 5)
    return field.astype(np.float32) * (resolution / upsample), resolution / upsample


def objects_bearing(points, base_xy, target_xy, half_width=.30, wall_gap=.04, depth_span=.30, min_points=3):
    """Bearing (left positive, about the base->target line) of the middle of the items in front of a wall.

    points are map-frame returns. Near target_xy, within +-half_width across the line of sight,
    the back wall is the 80th-percentile depth; returns 4-30 cm in front of it are the items
    standing on the low box. Returns (aim, lo, hi, count) or None.
    """
    base_xy, target_xy = np.asarray(base_xy, float), np.asarray(target_xy, float)
    sight = target_xy - base_xy
    reach = float(np.linalg.norm(sight))
    if reach < .2:
        return None
    forward = sight / reach
    left = np.array([-forward[1], forward[0]])
    rel = np.asarray(points, float)[:, :2] - base_xy
    depth, lateral = rel @ forward, rel @ left
    window = (abs(lateral) < half_width) & (abs(depth - reach) < .40)
    if window.sum() < 2 * min_points:
        return None
    wall = float(np.percentile(depth[window], 80))
    items = window & (depth < wall - wall_gap) & (depth > wall - depth_span)
    if items.sum() < min_points:
        return None
    bearing = np.arctan2(lateral[items], depth[items])
    lo, hi = float(bearing.min()), float(bearing.max())
    return (lo + hi) / 2, lo, hi, int(items.sum())


def item_row_face(points, origin, ray, normal, half_width=.30, wall_gap=.04, depth_span=.30, min_points=3):
    """Face line of the items standing on the low B box, from the LiDAR returns beside a camera ray.

    normal points from the robot into the wall. Within +-half_width of the ray, the wall is the
    80th-percentile depth; returns 4-30 cm in front of it are the items (the opaque cup gives a
    clean arc, the clear bottle a few). Returns (point on the face line, depth from origin, count) or None.
    """
    normal = np.asarray(normal, float)[:2]
    normal = normal / np.linalg.norm(normal)
    side = np.array([-normal[1], normal[0]])
    direction = np.asarray(ray, float)[:2]
    if direction @ normal <= .2 * np.linalg.norm(direction):
        return None
    slope = (direction @ side) / (direction @ normal)
    rel = np.asarray(points, float)[:, :2] - np.asarray(origin, float)[:2]
    depth, lateral = rel @ normal, rel @ side
    window = (abs(lateral - depth * slope) < half_width) & (depth > .2) & (depth < 3.)
    if window.sum() < 2 * min_points:
        return None
    wall = float(np.percentile(depth[window], 80))
    items = window & (depth < wall - wall_gap) & (depth > wall - depth_span)
    if items.sum() < min_points:
        return None
    face = float(np.median(depth[items]))
    return np.asarray(origin, float)[:2] + face * normal, face, int(items.sum())


def match_scan(field, cell, origin, points, pose, reach=(.15, .08), cap=.08):
    """Refine a map pose (x, y, yaw) of the LiDAR by fitting its points to the map.

    points are in the LiDAR frame. The search covers +-reach[0] m and
    +-reach[1] rad around pose, first coarsely, then finely. Returns the pose,
    the share of points within 4 cm of a mapped wall before and after, and
    whether the best pose is inside the search window.
    """
    from scipy.ndimage import map_coordinates

    def cost(poses):
        out = np.empty(len(poses))
        for k in range(0, len(poses), 512):
            chunk = poses[k:k + 512]
            c, s = np.cos(chunk[:, 2]), np.sin(chunk[:, 2])
            wx = chunk[:, None, 0] + c[:, None] * points[:, 0] - s[:, None] * points[:, 1]
            wy = chunk[:, None, 1] + s[:, None] * points[:, 0] + c[:, None] * points[:, 1]
            d = map_coordinates(field, [(wy - origin[1]) / cell - .5, (wx - origin[0]) / cell - .5],
                                order=1, mode='constant', cval=cap)
            out[k:k + 512] = np.minimum(d, cap).__pow__(2).sum(axis=1)
        return out

    def grid(center, half, steps):
        axes = [np.linspace(c - h, c + h, n) for c, h, n in zip(center, half, steps)]
        return np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)

    pose = np.asarray(pose, float)
    best = pose
    # Coarse yaw spacing stays <= 0.01 rad so the +-0.007 rad fine stage leaves no gap (17 at 0.08).
    yaw_steps = int(max(17, np.ceil(2 * reach[1] / .01) + 1))
    for half, steps in (((reach[0], reach[0], reach[1]), (13, 13, yaw_steps)), ((.016, .016, .007), (9, 9, 9)),
                        ((.003, .003, .0015), (7, 7, 7))):
        candidates = grid(best, half, steps)
        best = candidates[np.argmin(cost(candidates))]

    def share(p):
        c, s = np.cos(p[2]), np.sin(p[2])
        wx, wy = p[0] + c * points[:, 0] - s * points[:, 1], p[1] + s * points[:, 0] + c * points[:, 1]
        d = map_coordinates(field, [(wy - origin[1]) / cell - .5, (wx - origin[0]) / cell - .5],
                            order=1, mode='constant', cval=cap)
        return float(np.mean(d < .04))
    delta = best - pose
    inside = abs(delta[0]) < .9 * reach[0] and abs(delta[1]) < .9 * reach[0] and abs(delta[2]) < .9 * reach[1]
    return best, share(pose), share(best), inside


def scan_points(scan, base_from_scan):
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    xs, ys = ranges[valid] * np.cos(angles[valid]), ranges[valid] * np.sin(angles[valid])
    return (base_from_scan[:2, :2] @ np.array([xs, ys])).T + base_from_scan[:2, 3]


def edge_ghosts(points, target, radius, *, origin=(0., 0.), tolerance=.025, margin=.035):
    """Mask of returns short of a clear round target inside its silhouette.

    On 12-06 the LDS-01 read 3-8 cm short of the clear PET bottle at the beams
    that graze its edge, while the beams through its middle reached the wall
    behind it. A return inside the target's bearing cone and more than
    `tolerance` short of its near surface counts only while the beams in that
    cone that reach the surface or beyond outnumber it at least two to one;
    a solid object in front of the target blocks those beams and stays.
    Bearings and ranges are taken from `origin`, the LiDAR centre in the points'
    frame: a ghost lies along its beam, and near the robot the base-centre bearing
    differs by several degrees (12-06 13:27: 29-31 deg beams, 0.115-0.315 m).
    """
    origin = np.asarray(origin, float)[:2]
    points = np.asarray(points, float).reshape(-1, 2) - origin
    target = np.asarray(target, float)[:2] - origin
    none = np.zeros(len(points), bool)
    reach = hypot(target[0], target[1])
    if reach <= radius + .02:
        return none
    off = np.arctan2(points[:, 1], points[:, 0]) - atan2(target[1], target[0])
    inside = np.abs(np.arctan2(np.sin(off), np.cos(off))) < asin(radius / reach) + margin
    short = inside & (np.hypot(points[:, 0], points[:, 1]) < reach - radius - tolerance)
    if np.count_nonzero(inside & ~short) < 2 * np.count_nonzero(short):
        return none
    return short


def pixel_ray(uv, info, frame_from_camera, camera_yaw=0., camera_pitch=0.):
    """Origin and direction of an image pixel's ray in the frame of frame_from_camera.

    camera_yaw is the measured mounting yaw of the real camera (left positive)
    that the robot description does not contain.
    """
    u, v = uv
    if not (0 <= u < info.width and 0 <= v < info.height):
        raise ValueError('pixel outside camera image')
    import cv2
    k = np.array(info.k).reshape(3, 3)
    px, py = cv2.undistortPoints(np.float64([[[u, v]]]), k, np.asarray(info.d))[0, 0]
    c, s = cos(camera_yaw), sin(camera_yaw)
    cp, sp = cos(camera_pitch), sin(camera_pitch)  # positive raises the optical axis
    forward = cp + sp * py
    local = np.array([c * forward + s * px, s * forward - c * px, sp - cp * py])
    return frame_from_camera[:3, 3].copy(), frame_from_camera[:3, :3] @ local


def ray_on_face(origin, ray, face_point, normal, depth_offset):
    """Point on the ray whose horizontal position is depth_offset behind the face line."""
    scale = ((face_point - origin[:2]) @ normal + depth_offset) / (ray[:2] @ normal)
    intersection = origin + scale * ray
    if scale <= 0 or not np.isfinite(intersection).all():
        raise ValueError('invalid camera/shelf intersection')
    return intersection


def silhouette_width(mask, target):
    """Centre column and apparent diameter of the visible bottle body / paper cup rim."""
    mask = np.asarray(mask, dtype=bool)
    rows = np.flatnonzero(mask.any(axis=1))
    if len(rows) < 8 or mask[:, [0, -1]].any():
        raise ValueError('show both sides of the selected object in the camera')
    if target == 'cup' and rows[0] == 0:
        raise ValueError('the full cup rim must be visible')
    left = mask[rows].argmax(axis=1)
    right = mask.shape[1] - 1 - mask[rows, ::-1].argmax(axis=1)
    span = right - left + 1
    # A narrow cap (bottle) and a tapered base (cup) cannot supply the
    # physical diameter. Use contiguous, near-widest rows across the silhouette.
    solid = mask[rows].sum(axis=1) >= .9 * span
    if target == 'cup':
        solid &= rows <= rows[0] + .35 * (rows[-1] - rows[0])
    if solid.sum() < 4:
        raise ValueError('too few complete rows across the selected object')
    width = float(np.percentile(span[solid], 90))
    broad = solid & (abs(span - width) <= max(2., .04 * width))
    if broad.sum() < 3 or width < 5:
        raise ValueError('object diameter is unresolved in the selected mask')
    return float(np.median((left[broad] + right[broad]) / 2)), float(np.median(span[broad]))


def silhouette_range(uv, width, diameter, info, camera, yaw, pitch=0.):
    """Horizontal camera-to-cylinder axis interval from its two tangent rays."""
    minimum, maximum = diameter
    if not (0 < minimum <= maximum and np.isfinite(maximum) and np.isfinite(width) and width > 4):
        raise ValueError('invalid measured diameter limits or SAM mask width')
    u, v = uv
    distances = []
    for size, pixels in ((minimum, width + 2), (maximum, width - 2)):
        directions = [pixel_ray((u + sign * pixels / 2, v), info, camera, yaw, pitch)[1][:2]
                      for sign in (-1, 1)]
        a, b = directions
        angle = atan2(abs(a[0]*b[1] - a[1]*b[0]), a @ b)
        if angle <= 0:
            raise ValueError('no angular extent for selected object')
        distances.append(float(size / (2 * sin(angle / 2))))
    return tuple(distances)


def in_silhouette_range(position, origin, bounds):
    return bounds is None or bounds[0] <= np.linalg.norm(position[:2] - origin[:2]) <= bounds[1]


def scan_target_on_ray(points, origin, ray, prior, radius, *, fit_lateral=False, background_gap=.075, background_max=.30):
    """Range the selected round object where a low support exposes it to the lidar."""
    forward = ray[:2] / np.linalg.norm(ray[:2])
    side = np.array([-forward[1], forward[0]])
    delta = points - origin[:2]
    depth, lateral = delta @ forward, delta @ side
    expected = (prior[:2] - origin[:2]) @ forward
    # Reject the background and the other item. A selected foreground surface
    # has a limited width and background returns farther away beside it.
    window = (abs(depth - expected) < .12) & (depth > 0.)
    body = window & (abs(lateral) < .80 * radius)
    if body.sum() < 2:
        return None
    distances = depth[body] + np.sqrt(radius**2 - lateral[body]**2)
    flank = (abs(lateral) > radius + .012) & (abs(lateral) < radius + .10)
    for nearest in np.sort(distances):
        support = abs(distances - nearest) < .014
        if support.sum() < 2:
            continue
        across = lateral[body][support]
        if across.min() > 0. or across.max() < 0.:
            continue
        centre = float(np.median(distances[support]))
        edge = flank & (abs(depth - (centre - radius)) < .020)
        if np.any(edge & (lateral < 0.)) and np.any(edge & (lateral > 0.)):
            continue  # a broad front panel spans the selected bearing
        # The Gazebo backing wall is about 12 cm behind the item. Its own
        # 5 cm grid step also returns a narrow face when the item is absent.
        # A box flush with the wall puts it nearer (background_gap).
        if np.count_nonzero(flank & (depth > centre + background_gap) & (depth < centre + background_max)) < 3:
            continue
        ray_length = np.linalg.norm(ray[:2])
        result = origin + (centre / ray_length) * ray
        if not fit_lateral:
            return result

        # Fit the near hemisphere only when both shoulders have been sampled.
        # Sparse or one-sided returns still measure range on the selected ray.
        arc = (abs(np.hypot(depth - centre, lateral) - radius) < .012) & (depth < centre + .002)
        arc_depth, arc_side = depth[arc] - centre, lateral[arc]
        if len(arc_side) < 8 or np.ptp(arc_side) < 1.45 * radius:
            return result
        circle = least_squares(
            lambda offset: np.hypot(arc_depth - offset[0], arc_side - offset[1]) - radius,
            [0., 0.], loss='soft_l1', f_scale=.0025)
        along, across = circle.x
        if (circle.success and max(abs(along), abs(across)) < .012 and
                np.percentile(abs(circle.fun), 75) < .006 and
                arc_side.min() < across - .65 * radius and arc_side.max() > across + .65 * radius):
            result = origin + ((centre + along) / ray_length) * ray
            result[:2] += across * side
        return result
    return None


def scan_round_near(points, origin, ray, prior, radius, *, half_width=.10, depth_window=.10,
                    background_gap=.035, background_max=.30, min_points=4, gap=.025):
    """Find an opaque round object's LiDAR arc beside the prior target, not only on its ray.

    12-06 21:32 real cup: the far target sat about 7 cm right of the cup; scan_target_on_ray
    only looks 2.5 cm either side of the click ray, so the cup was never seen and the gripper
    closed beside it. Returns (centre_xy, lateral shift, depth shift, point count) or None.
    """
    forward = ray[:2] / np.linalg.norm(ray[:2])
    side = np.array([-forward[1], forward[0]])
    delta = np.asarray(points, float)[:, :2] - origin[:2]
    depth, lateral = delta @ forward, delta @ side
    expected = (prior[:2] - origin[:2]) @ forward
    prior_side = (prior[:2] - origin[:2]) @ side
    window = (abs(depth - expected) < depth_window) & (abs(lateral - prior_side) < half_width + radius) & (depth > 0.)
    index = np.flatnonzero(window)
    if len(index) < min_points:
        return None
    index = index[np.argsort(lateral[index])]
    breaks = np.flatnonzero(np.hypot(np.diff(depth[index]), np.diff(lateral[index])) > gap) + 1
    best = None
    for group in np.split(index, breaks):
        if len(group) < min_points:
            continue
        d, s = depth[group], lateral[group]
        if np.ptp(s) < .9 * radius or np.ptp(s) > 2 * radius + .02:
            continue  # a single return pair, or a broad panel
        start = [np.median(d) + radius, np.median(s)]
        fit = least_squares(lambda c: np.hypot(d - c[0], s - c[1]) - radius, start, loss='soft_l1', f_scale=.003)
        cd, cs = fit.x
        if not fit.success or np.percentile(abs(fit.fun), 75) > .006 or cd < d.min():
            continue
        if abs(cs - prior_side) > half_width or abs(cd - expected) > depth_window:
            continue
        # The object must stand in front of what is beside it on both sides (a wall piece does not).
        flank = (abs(lateral - cs) > radius + .012) & (abs(lateral - cs) < radius + .10)
        deeper = flank & (depth > cd + background_gap) & (depth < cd + background_max)
        if np.count_nonzero(deeper) < 3 or not (np.any(deeper & (lateral < cs)) and np.any(deeper & (lateral > cs))):
            continue
        if best is None or abs(cs - prior_side) < abs(best[1]):
            best = (origin[:2] + cd * forward + cs * side, cs - prior_side, cd - expected, len(group))
    return best


def object_at_pixel(uv, info, base_from_camera, points, depth_offset, camera_yaw=0., camera_pitch=0.):
    """Intersect the selected image ray with the local shelf plane from LiDAR."""
    origin, ray = pixel_ray(uv, info, base_from_camera, camera_yaw, camera_pitch)
    direction = ray[:2] / np.linalg.norm(ray[:2])
    delta = points - origin[:2]
    along = delta @ direction
    across = delta @ np.array([-direction[1], direction[0]])
    candidates = points[(along > 0.12) & (along < 1.8) & (abs(across) < 0.22)]
    # Sample pairs on opposite sides of the image ray. This rejects single
    # object returns and prefers a continuous shelf face behind the target.
    best = None
    for i in range(0, len(candidates), 2):
        for k in range(i + 1, len(candidates), 3):
            d = candidates[k] - candidates[i]
            span = np.linalg.norm(d)
            if span < 0.09:
                continue
            normal = np.array([-d[1], d[0]]) / span
            if abs(normal @ direction) < 0.7:
                continue
            support = abs((candidates - candidates[i]) @ normal) < 0.014
            if best is None or support.sum() > best.sum():
                best = support
    if best is None or best.sum() < 6:
        raise ValueError('no supported shelf line around the selected object')
    line = candidates[best]
    center = line.mean(axis=0)
    _, _, vt = np.linalg.svd(line - center, full_matrices=False)
    normal = vt[-1]
    if normal @ direction < 0:
        normal = -normal
    intersection = ray_on_face(origin, ray, center, normal, depth_offset)
    lateral = (line - intersection[:2]) @ vt[0]
    if lateral.min() > 0.015 or lateral.max() < -0.015:
        raise ValueError('selected pixel lies outside the observed shelf')
    return intersection, normal


def horizontal_grasp_joints(xyz):
    """Inverse kinematics for the horizontal OMX gripper, in base_footprint.

    Joint origins and limits are from turtlebot3_manipulation_description.
    The goal is computed anew for each observed object; MoveIt plans and
    collision-checks the trajectory to it.
    """
    x, y, z = xyz
    yaw = atan2(y, x + 0.080)
    wrist_r = hypot(x + 0.080, y) - 0.126
    wrist_z = z - 0.1775
    first, second = hypot(0.024, 0.128), 0.124
    alpha = atan2(0.128, 0.024)
    cosine = (wrist_r**2 + wrist_z**2 - first**2 - second**2) / (2 * first * second)
    if not -1 <= cosine <= 1:
        raise ValueError(f'outside horizontal gripper reach: {xyz}')
    elbow = -acos(cosine)
    shoulder = atan2(wrist_z, wrist_r) - atan2(second * sin(elbow), first + second * cos(elbow))
    j2, j3 = alpha - shoulder, -elbow - alpha
    joints = [yaw, j2, j3, -j2 - j3]
    limits = np.pi * np.array([[-.9, .9], [-.57, .5], [-.3, .44], [-.57, .65]])
    if np.any(joints < limits[:, 0]) or np.any(joints > limits[:, 1]):
        raise ValueError(f'outside OMX joint limits: goal={xyz}, joints={joints}')
    return joints


def measured_grasp_position(joints):
    """OMX tool centre in base_footprint from measured joint1–4 (metres)."""
    yaw, shoulder, elbow, wrist = joints
    forearm, tool = shoulder + elbow, shoulder + elbow + wrist
    radial = .024*cos(shoulder) + .128*sin(shoulder) + .124*cos(forearm) + .126*cos(tool)
    height = .1775 - .024*sin(shoulder) + .128*cos(shoulder) - .124*sin(forearm) - .126*sin(tool)
    return np.array([-.080 + radial*cos(yaw), radial*sin(yaw), height])
