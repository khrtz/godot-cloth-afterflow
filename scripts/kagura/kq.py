"""Quaternion and transform helpers for the KAGURA scripts (numpy, Godot's (x, y, z, w) order).

Rotations act on column vectors; ``qmul(a, b)`` applies b first, like Godot's ``a * b``.
"""

import numpy as np


def qmul(a, b):
    ax, ay, az, aw = np.moveaxis(np.asarray(a, dtype=np.float64), -1, 0)
    bx, by, bz, bw = np.moveaxis(np.asarray(b, dtype=np.float64), -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], axis=-1)


def qinv(q):
    q = np.asarray(q, dtype=np.float64)
    return q * np.array([-1.0, -1.0, -1.0, 1.0])


def qrot(q, v):
    q = np.asarray(q, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    u = q[..., :3]
    w = q[..., 3:4]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def qnorm(q):
    q = np.asarray(q, dtype=np.float64)
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def qaxis_angle(axis, angle):
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis, axis=-1, keepdims=True)
    h = np.asarray(angle, dtype=np.float64)[..., None] * 0.5
    return np.concatenate([axis * np.sin(h), np.cos(h)], axis=-1)


def qangle(q):
    """Rotation angle (radians, 0..pi) of unit quaternions."""
    w = np.clip(np.abs(np.asarray(q)[..., 3]), 0.0, 1.0)
    return 2.0 * np.arccos(w)


def qfrom_to(a, b):
    """Shortest rotation taking direction a to direction b."""
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    c = np.cross(a, b)
    d = float(np.dot(a, b))
    if d < -0.999999:
        perp = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(perp) < 1e-6:
            perp = np.cross(a, [0.0, 1.0, 0.0])
        return qaxis_angle(perp, np.pi)
    q = np.array([c[0], c[1], c[2], 1.0 + d])
    return q / np.linalg.norm(q)


def twist_angle(q, axis):
    """Signed twist (radians) of q about the unit axis (swing-twist decomposition)."""
    q = np.asarray(q, dtype=np.float64)
    p = q[..., :3] @ np.asarray(axis, dtype=np.float64)
    a = 2.0 * np.arctan2(p, q[..., 3])
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def xf(a):
    """[x, y, z, qx, qy, qz, qw] -> (position, quaternion)."""
    a = np.asarray(a, dtype=np.float64)
    return a[..., :3], a[..., 3:7]


def to_matrix(p, q):
    """4x4 matrices from positions (..., 3) and quaternions (..., 4)."""
    q = np.asarray(q, dtype=np.float64)
    x, y, z, w = np.moveaxis(q, -1, 0)
    m = np.zeros(q.shape[:-1] + (4, 4))
    m[..., 0, 0] = 1 - 2 * (y * y + z * z)
    m[..., 0, 1] = 2 * (x * y - z * w)
    m[..., 0, 2] = 2 * (x * z + y * w)
    m[..., 1, 0] = 2 * (x * y + z * w)
    m[..., 1, 1] = 1 - 2 * (x * x + z * z)
    m[..., 1, 2] = 2 * (y * z - x * w)
    m[..., 2, 0] = 2 * (x * z - y * w)
    m[..., 2, 1] = 2 * (y * z + x * w)
    m[..., 2, 2] = 1 - 2 * (x * x + y * y)
    m[..., :3, 3] = p
    m[..., 3, 3] = 1.0
    return m
