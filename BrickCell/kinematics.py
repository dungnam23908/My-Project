"""Standard DH, world-frame poses and bounded numerical DLS. Distances in mm."""

import math

import numpy as np

LIMIT_DEG = np.array(
    [[-180, 180], [-90, 46], [-181, 181], [-360, 360], [-125, 125], [-360, 360]],
    dtype=float,
)
LIMIT = np.deg2rad(LIMIT_DEG)
# (a, d, alpha, theta offset). Angles in this table are degrees.
DH = [
    (300, 670, 90, 0),
    (1075, 0, 0, 90),
    (0, 0, 90, 0),
    (0, 1280, -90, 0),
    (0, 0, 90, 0),
    (0, 215, 0, 0),
]
TOOL_MM = 140.0
WEIGHT = 400.0  # mm/rad for balanced translation/orientation residuals
HOME = np.deg2rad([0, -12, 4, -180, 82, 180])
PICK = np.array([1540.0, -710.0, 655.0])
PLACE = np.array([1290.0, 1030.0, 755.0])
UFRAME = np.array([1150.0, -900.0, 480.0])  # world-aligned station frame


def translated(x=0.0, y=0.0, z=0.0):
    t = np.eye(4)
    t[:3, 3] = [x, y, z]
    return t


def chain(q):
    frames = [np.eye(4)]
    for angle, (a, d, twist, offset) in zip(q, DH):
        c, s = (
            math.cos(angle + math.radians(offset)),
            math.sin(angle + math.radians(offset)),
        )
        ca, sa = math.cos(math.radians(twist)), math.sin(math.radians(twist))
        link = np.array(
            [
                [c, -s * ca, s * sa, a * c],
                [s, c * ca, -c * sa, a * s],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        frames.append(frames[-1] @ link)
    frames.append(frames[-1] @ translated(z=TOOL_MM))
    return frames


def fk(q):
    return chain(q)[-1]


def transform(pose):
    """World-from-TCP for [x,y,z,W,P,R], Rz(R) Ry(P) Rx(W)."""
    x, y, z, w, p, r = pose
    cw, cp, cr = np.cos(np.deg2rad([w, p, r]))
    sw, sp, sr = np.sin(np.deg2rad([w, p, r]))
    t = translated(x, y, z)
    t[:3, :3] = [
        [cr * cp, cr * sp * sw - sr * cw, cr * sp * cw + sr * sw],
        [sr * cp, sr * sp * sw + cr * cw, sr * sp * cw - cr * sw],
        [-sp, cp * sw, cp * cw],
    ]
    return t


def pose(t):
    a = t[:3, :3]
    p = math.atan2(-a[2, 0], math.hypot(a[0, 0], a[1, 0]))
    if abs(math.cos(p)) > 1e-7:
        w, r = math.atan2(a[2, 1], a[2, 2]), math.atan2(a[1, 0], a[0, 0])
    else:
        w, r = 0.0, math.atan2(-a[0, 1], a[1, 1])
    return np.r_[t[:3, 3], np.rad2deg([w, p, r])]


def log_rotation(a):
    v = np.array([a[2, 1] - a[1, 2], a[0, 2] - a[2, 0], a[1, 0] - a[0, 1]]) / 2
    sine = np.linalg.norm(v)
    angle = math.atan2(sine, np.clip((np.trace(a) - 1) / 2, -1.0, 1.0))
    if angle < 1e-8:
        return v
    if math.pi - angle < 1e-5:
        _, vectors = np.linalg.eigh((a + a.T) / 2)
        axis = vectors[:, -1]
        return axis * (angle if axis @ v >= 0 else -angle)
    return v * (angle / sine)


def exp_rotation(v):
    x, y, z = v
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = np.linalg.norm(v)
    if angle < 1e-8:
        return np.eye(3) + k
    return (
        np.eye(3)
        + k * (math.sin(angle) / angle)
        + k @ k * ((1 - math.cos(angle)) / angle**2)
    )


def residual(goal, actual):
    return np.r_[
        goal[:3, 3] - actual[:3, 3],
        WEIGHT * log_rotation(goal[:3, :3] @ actual[:3, :3].T),
    ]


def jacobian(q, actual=None):
    """Forward-difference spatial Jacobian, scaled to mm per radian."""
    actual = fk(q) if actual is None else actual
    eps = 1e-5
    return np.column_stack([residual(fk(q + d), actual) / eps for d in np.eye(6) * eps])


def solve(goal, seed, iterations=80):
    q = np.clip(np.asarray(seed, dtype=float), *LIMIT.T)
    for _ in range(iterations):
        actual = fk(q)
        e = residual(goal, actual)
        if np.linalg.norm(e[:3]) < 0.15 and np.linalg.norm(e[3:]) / WEIGHT < 0.0006:
            return q
        j = jacobian(q, actual)
        step = j.T @ np.linalg.solve(j @ j.T + 3.0**2 * np.eye(6), e)
        step *= min(1.0, 0.22 / max(abs(step).max(), 1e-12))
        # Line search prevents a clipped step from increasing the residual.
        for scale in (1.0, 0.5, 0.25, 0.125):
            trial = np.clip(q + scale * step, *LIMIT.T)
            if np.linalg.norm(residual(goal, fk(trial))) < np.linalg.norm(e) - 1e-8:
                q = trial
                break
        else:
            break
    raise ValueError(
        "IK could not reach this pose from this posture within the joint limits."
    )


def defaults():
    names = [
        "Home",
        "Pick_Approach",
        "Pick",
        "Lift",
        "Transit",
        "Place_Approach",
        "Place",
        "Retreat",
    ]
    coords = [
        PICK + [0, 0, 360],
        PICK,
        PICK + [0, 0, 450],
        [1700, 100, 1440],
        PLACE + [0, 0, 360],
        PLACE,
        PLACE + [0, 0, 450],
    ]
    joints = [HOME.copy()]
    for xyz in coords:
        joints.append(solve(transform([*xyz, 180, 0, 0]), joints[-1]))
    return names, joints
