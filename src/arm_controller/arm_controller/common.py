"""Shared constants and helpers for the arm command tools.

Joint names, limits and the topic MUST match
  arm_description/urdf/arm.urdf.xacro  and  arm_simulation/config/controllers.yaml
(tools/verify_project.py checks this automatically).
"""
import math

TOPIC = '/arm_controller/joint_trajectory'

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']

# (lower, upper) in radians - identical to the URDF <limit> tags.
JOINT_LIMITS = {
    'joint1': (-1.3963, 1.3963),   # +-80 deg = physical servo safe range 10..170 deg
    'joint2': (-1.2, 0.5),
    'joint3': (-1.5, 0.2),
    'joint4': (-1.5, 0.2),
}

# Predefined positions [joint1, joint2, joint3, joint4] in radians.
PRESETS = {
    'Home':          [0.0, 0.0, 0.0, 0.0],
    'Reach forward': [0.0, -0.4, 0.2, 0.0],
    'Look left':     [1.0, -0.3, 0.2, 0.0],
    'Look right':    [-1.0, -0.3, 0.2, 0.0],
    'Assignment example': [1.0, 0.5, 0.0, 0.0],   # Section 4.1: joint1=1.0, joint2=0.5 rad
    'Stow (folded)': [0.0, 0.4, -1.4, 0.2],
    'Wave A':        [0.6, -0.6, 0.2, 0.2],
    'Wave B':        [-0.6, 0.3, -0.3, -0.6],
}


def clamp_to_limits(positions, joint_names=JOINT_NAMES):
    """Clamp each position (rad) to the joint limit of the same-index joint."""
    out = []
    for name, value in zip(joint_names, positions):
        lo, hi = JOINT_LIMITS[name]
        out.append(min(max(float(value), lo), hi))
    return out


def deg_to_rad(values):
    return [math.radians(v) for v in values]


def rad_to_deg(values):
    return [math.degrees(v) for v in values]


def split_duration(duration_s):
    """Seconds (float) -> (sec, nanosec) for builtin_interfaces/Duration, minimum 0.05 s."""
    duration_s = max(float(duration_s), 0.05)
    sec = int(duration_s)
    nanosec = int(round((duration_s - sec) * 1e9))
    if nanosec >= 1_000_000_000:          # rounding guard, e.g. 1.9999999999
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return sec, nanosec


def validate_joint_names(joint_names):
    unknown = [n for n in joint_names if n not in JOINT_LIMITS]
    if unknown or len(set(joint_names)) != len(joint_names) or not joint_names:
        raise ValueError(f'invalid joint_names {list(joint_names)}; allowed: {JOINT_NAMES}')


def make_trajectory(positions, duration_s, joint_names=JOINT_NAMES):
    """Build a single-point trajectory_msgs/JointTrajectory.

    positions   : list of radians, one per joint name (clamped to the URDF limits)
    duration_s  : time_from_start of the point (seconds, > 0)
    joint_names : any subset of joint1..joint4 (the controller accepts partial goals)
    header.stamp is left at zero = "start immediately" for every subscriber.
    velocities / accelerations / effort are left empty (assignment Section 4.1).
    """
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    validate_joint_names(joint_names)
    if len(positions) != len(joint_names):
        raise ValueError(f'{len(joint_names)} joint names but {len(positions)} positions')
    sec, nanosec = split_duration(duration_s)

    msg = JointTrajectory()
    msg.joint_names = list(joint_names)
    point = JointTrajectoryPoint()
    point.positions = clamp_to_limits(positions, joint_names)
    point.time_from_start = Duration(sec=sec, nanosec=nanosec)
    msg.points = [point]
    return msg
