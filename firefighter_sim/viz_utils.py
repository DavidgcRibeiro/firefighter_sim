import math
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker


def make_marker(frame_id, stamp, ns, marker_id, marker_type):
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.ns = ns
    m.id = marker_id
    m.type = marker_type
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def set_color(m, r, g, b, a=1.0):
    m.color.r, m.color.g, m.color.b, m.color.a = float(r), float(g), float(b), float(a)


def set_pos(m, x, y, z):
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)


def set_scale(m, x, y, z):
    m.scale.x, m.scale.y, m.scale.z = float(x), float(y), float(z)


def _pt(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def _col(c):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3]))


def add_cone(pts, cols, cx, cy, z0, radius, height, base, tip=None,
             segs=14, lean=(0.0, 0.0)):
    """Acrescenta um cone (triangulos) com gradiente de cor base -> ponta."""
    tip = tip or base
    apex = _pt(cx + lean[0], cy + lean[1], z0 + height)
    centre = _pt(cx, cy, z0)
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        p0 = _pt(cx + radius * math.cos(a0), cy + radius * math.sin(a0), z0)
        p1 = _pt(cx + radius * math.cos(a1), cy + radius * math.sin(a1), z0)
        pts += [p0, p1, apex]
        cols += [_col(base), _col(base), _col(tip)]
        pts += [p1, p0, centre]
        cols += [_col(base)] * 3


def triangle_marker(frame_id, stamp, ns, marker_id, pts, cols):
    m = make_marker(frame_id, stamp, ns, marker_id, Marker.TRIANGLE_LIST)
    set_scale(m, 1.0, 1.0, 1.0)
    set_color(m, 1.0, 1.0, 1.0, 1.0)
    m.points = pts
    m.colors = cols
    return m
