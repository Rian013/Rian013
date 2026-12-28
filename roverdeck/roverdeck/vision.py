"""AprilTag 36h11 observations and planar constant-velocity filter."""
import cv2
import numpy as np

TAGS = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
TAG = cv2.aruco.drawMarker(TAGS, 7, 160)
PARAMS = cv2.aruco.DetectorParameters_create()
PARAMS.adaptiveThreshWinSizeMax = 13


def detect(frame, pos, focal=280.):
    corners, ids, _ = cv2.aruco.detectMarkers(frame, TAGS, parameters=PARAMS)
    if ids is None or list(ids.flat).count(7) != 1:
        return None
    center = corners[list(ids.flat).index(7)].reshape(4, 2).mean(axis=0)
    h, w = frame.shape[:2]
    return pos[:2] + (center - [(w-1)/2, (h-1)/2])*[1,-1]*(pos[2]+.85)/focal


class Tracker:
    def __init__(self, measurement_std=.025):
        self.r = np.eye(2)*measurement_std**2
        self.last = None

    def update(self, t, z):
        if self.last is None:
            self.x = np.r_[z, 0., 0.]
            self.p = np.diag([*self.r.diagonal(), 1., 1.])
        else:
            dt = t-self.last
            if dt <= 0:
                raise ValueError('Nonmonotonic camera time')
            f = np.eye(4)
            f[:2, 2:] = np.eye(2)*dt
            g = np.vstack([np.eye(2)*dt**2/2, np.eye(2)*dt])
            self.x = f@self.x
            p = f@self.p@f.T + g@g.T*1.2**2
            k = np.linalg.solve(p[:2,:2]+self.r, p[:2,:]).T
            self.x += k@(z-self.x[:2])
            a = np.eye(4)
            a[:,:2] -= k
            self.p = a@p@a.T + k@self.r@k.T
        self.last = t
        return self.x[:2], self.x[2:]
