"""FRD cube pose -> the field values of a PX4 VehicleOdometry.

Pure Python (no rclpy, no px4_msgs), so the mapping is unit-tested without ROS;
``node`` copies the returned values onto a ``px4_msgs.msg.VehicleOdometry``.

The bridge's ``ips_frd`` frame is FRD: x forward, y right, z down, metres. PX4's
local frame is NED, the same axes with x taken as north, so position and
velocity are copied unchanged (``pose_frame`` and ``velocity_frame`` NED, 1).
Where "north" points is then up to EKF2: with the magnetometer on it is
magnetic north and the IPS board's forward axis is assumed to point there; once
EKF2 fuses vision yaw instead, north is simply the IPS forward axis.

The bridge's quaternion (x, y, z, w) rotates the cube body, already relabelled
to FRD (x front face, y right face, z bottom face), into that world. That is
exactly PX4's ``q``: body FRD -> reference NED, Hamiltonian, only stored as
(w, x, y, z). So orientation is a reorder plus a normalisation, no rotation.

What is sent (see px4_msgs/msg/VehicleOdometry.msg):

- ``timestamp``, ``timestamp_sample``: the given time in microseconds;
- ``pose_frame`` NED (1), ``position`` the FRD position as is;
- ``q`` (w, x, y, z) of the given orientation, normalised, with
  ``orientation_variance`` ``ORIENTATION_VARIANCE``; ``q[0]`` NaN (EKF2 ignores
  it) and the variance NaN when no orientation is given or it is not a usable
  quaternion (norm 0 or not finite);
- ``velocity_frame`` NED (1), ``velocity`` the given FRD velocity with
  ``velocity_variance`` ``VELOCITY_VARIANCE``, or both NaN when none is given;
- ``angular_velocity`` and ``position_variance`` NaN, ``reset_counter`` 0,
  ``quality`` 0.
"""

import math

NAN = math.nan
POSE_FRAME_NED = 1  # VehicleOdometry.POSE_FRAME_NED
VELOCITY_FRAME_NED = 1  # VehicleOdometry.VELOCITY_FRAME_NED

# Orientation variance per axis, rad^2: 0.01 is a 0.1 rad (about 6 deg) 1-sigma,
# a conservative stand-in until the IPS attitude noise is measured. EKF2 uses it
# for the vision yaw (bounded below by EKF2_EVA_NOISE unless EKF2_EV_NOISE_MD
# says to use the parameters only).
ORIENTATION_VARIANCE = 0.01
# Velocity variance per axis, (m/s)^2: 0.01 is a 0.1 m/s 1-sigma for the
# tracker's kf velocity, again a placeholder until measured (EKF2_EVV_NOISE is
# the floor).
VELOCITY_VARIANCE = 0.01
# A velocity sample older than this (seconds since reception) is not sent: the
# bridge publishes velocity and pose from the same frame, so at the IPS rate a
# fresh one is always a few tens of milliseconds old.
VELOCITY_MAX_AGE_S = 0.2


def px4_quaternion(q_xyzw):
    """Bridge quaternion (x, y, z, w) -> PX4 ``q`` [w, x, y, z], normalised.

    None if the norm is 0 or any component is not finite.
    """
    x, y, z, w = (float(c) for c in q_xyzw)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(n) or n == 0.0:
        return None
    return [w / n, x / n, y / n, z / n]


def fresh_velocity(enabled, velocity, age_s, max_age_s=VELOCITY_MAX_AGE_S):
    """``velocity`` if sending is enabled and the sample is newer than ``max_age_s``, else None.

    ``velocity`` None or ``age_s`` None mean no sample yet.
    """
    if not enabled or velocity is None or age_s is None:
        return None
    return velocity if 0.0 <= age_s < max_age_s else None


def odometry_fields(position_frd, timestamp_us, orientation_xyzw=None, velocity_frd=None):
    """VehicleOdometry field name -> value for one FRD pose.

    ``position_frd`` in metres; ``orientation_xyzw`` the bridge quaternion, or
    None to send none (``q[0]`` NaN); ``velocity_frd`` in m/s, or None to send
    none (NaN).
    """
    nan3 = [NAN] * 3
    q = px4_quaternion(orientation_xyzw) if orientation_xyzw is not None else None
    if velocity_frd is not None:
        velocity = [float(c) for c in velocity_frd]
        velocity_variance = [VELOCITY_VARIANCE] * 3
    else:
        velocity, velocity_variance = list(nan3), list(nan3)
    return {
        "timestamp": int(timestamp_us),
        "timestamp_sample": int(timestamp_us),
        "pose_frame": POSE_FRAME_NED,
        "position": [float(c) for c in position_frd],
        "q": q if q is not None else [NAN, 0.0, 0.0, 0.0],
        "velocity_frame": VELOCITY_FRAME_NED,
        "velocity": velocity,
        "angular_velocity": list(nan3),
        "position_variance": list(nan3),
        "orientation_variance": [ORIENTATION_VARIANCE] * 3 if q is not None else list(nan3),
        "velocity_variance": velocity_variance,
        "reset_counter": 0,
        "quality": 0,
    }
