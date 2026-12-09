"""Read one explicitly selected B fixture marker in a calibrated bench image."""
import cv2
import numpy as np


class BenchMarker:
    def __init__(self, family, marker_id, size, info, camera_yaw, camera_pitch=0.):
        if not isinstance(family, str) or not family.startswith('DICT_') or not hasattr(cv2.aruco, family):
            raise ValueError(f'unknown ArUco dictionary {family}')
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))
        if not 0 <= marker_id < self.dictionary.bytesList.shape[0]:
            raise ValueError(f'marker ID {marker_id} is outside {family}')
        self.marker_id = marker_id
        self.params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create')
                       else cv2.aruco.DetectorParameters())
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # The 5 px OpenCV default includes adjacent bit edges on the 16:01 B frame.
        self.params.cornerRefinementWinSize = 3
        if not np.isfinite(size) or size <= 0:
            raise ValueError('measure the black square facing the bench camera')
        h = size / 2
        self.square = np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])
        self.k, self.d = np.asarray(info.k, float).reshape(3, 3), np.asarray(info.d, float)
        self.shape = info.height, info.width
        # Optical (right, down, forward) to camera_rgb_frame (forward, left, up),
        # then Rz(yaw) @ Ry(-pitch); positive mount residuals point left and up.
        cy, sy = np.cos(camera_yaw), np.sin(camera_yaw)
        cp, sp = np.cos(camera_pitch), np.sin(camera_pitch)
        self.camera_from_optical = np.array([[sy, cy * sp, cy * cp],
                                             [-cy, sy * sp, sy * cp],
                                             [0., -cp, sp]])

    def read(self, gray):
        if gray is None or gray.shape != self.shape:
            raise ValueError('bench image and camera_info resolutions differ')
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        matches = [] if ids is None else np.flatnonzero(ids.ravel() == self.marker_id)
        if len(matches) > 1:
            raise ValueError(f'bench image contains two copies of ID {self.marker_id}; isolate the B box')
        if len(matches) == 0:
            return None
        observed = corners[matches[0]].reshape(4, 2)
        _, rotations, centres, errors = cv2.solvePnPGeneric(
            self.square, observed, self.k, self.d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not len(centres) or not np.isfinite(errors).all() or errors.flat[0] > .75:
            return None
        centre = centres[0].ravel()
        if not np.isfinite(centre).all() or centre[2] <= 0:
            return None
        inward = -cv2.Rodrigues(rotations[0])[0][:, 2]
        # A small square seen head on gives two nearly equal reprojection errors.
        # Average close solutions only; opposing yaw estimates cannot steer a turn.
        if len(centres) > 1 and errors.flat[1] - errors.flat[0] < .30:
            second = -cv2.Rodrigues(rotations[1])[0][:, 2]
            yaws = np.arctan2([inward[0], second[0]], [inward[2], second[2]])
            if abs(np.arctan2(np.sin(yaws[0] - yaws[1]), np.cos(yaws[0] - yaws[1]))) > .16:
                return None
            inward = (inward + second) / 2
        if not np.isfinite(inward).all() or inward[2] < .7:
            return None
        return self.camera_from_optical @ centre, self.camera_from_optical @ inward
