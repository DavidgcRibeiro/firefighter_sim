import math

FIRE_RANGE = 18.0    # alcance para ver chamas (m)
SMOKE_RANGE = 30.0   # alcance para ver fumo (m)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    """Devolve (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class CameraModel:
    """Camara a olhar em frente, inclinada pitch_deg para baixo."""

    def __init__(self, pitch_deg=45.0, hfov_deg=80.0, vfov_deg=60.0):
        self.pitch = math.radians(pitch_deg)
        self.hh = math.radians(hfov_deg) / 2.0
        self.hv = math.radians(vfov_deg) / 2.0

    def axes(self, yaw):
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        forward = (cy * cp, sy * cp, -sp)
        right = (sy, -cy, 0.0)
        up = (cy * sp, sy * sp, cp)
        return forward, right, up

    def to_cam(self, cam_pos, yaw, p):
        f, r, u = self.axes(yaw)
        d = (p[0] - cam_pos[0], p[1] - cam_pos[1], p[2] - cam_pos[2])
        dot = lambda a, b: a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
        return dot(d, f), dot(d, r), dot(d, u), math.sqrt(dot(d, d))

    def visible(self, cam_pos, yaw, p, max_range):
        x, y, z, dist = self.to_cam(cam_pos, yaw, p)
        if x <= 0.2 or dist > max_range:
            return False
        return abs(y / x) <= math.tan(self.hh) and abs(z / x) <= math.tan(self.hv)

    def frustum_corners(self, cam_pos, yaw, far=25.0):
        f, r, u = self.axes(yaw)
        th, tv = math.tan(self.hh), math.tan(self.hv)
        out = []
        for sx, sy in ((-1, 1), (1, 1), (1, -1), (-1, -1)):
            d = [f[i] + sx * th * r[i] + sy * tv * u[i] for i in range(3)]
            t = far if d[2] > -1e-3 else min(-cam_pos[2] / d[2], far)
            out.append(tuple(cam_pos[i] + t * d[i] for i in range(3)))
        return out
