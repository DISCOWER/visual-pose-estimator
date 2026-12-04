"""
frames.py
---------
PX4 (NED world / FRD body) -> ROS map (ENU world / FLU body) conversion for
px4_msgs/VehicleOdometry. Used by the back ends, range_bearing and
tf_broadcaster.

    position: [x_n, y_e, z_d]      -> [y_e, x_n, -z_d]
    quaternion (PX4 order w,x,y,z) -> ENU quaternion via the fixed NED->ENU
                                      rotation, then normalised
"""

import numpy as np
from scipy.spatial.transform import Rotation as R_sci


def px4_position_ned_to_enu(position) -> np.ndarray:
    """NED position [x, y, z] -> ENU position [x, y, z]."""
    return np.array([
        float(position[1]),
        float(position[0]),
        float(-position[2]),
    ])


def px4_quat_ned_to_enu_wxyz(q) -> np.ndarray:
    """PX4 quaternion [w, x, y, z] (NED) -> normalised ENU quaternion [w, x, y, z]."""
    q_enu = (1.0 / np.sqrt(2)) * np.array([
        float(q[0]) + float(q[3]),
        float(q[1]) + float(q[2]),
        float(q[1]) - float(q[2]),
        float(q[0]) - float(q[3]),
    ])
    q_enu /= np.linalg.norm(q_enu)
    return q_enu


def px4_odometry_to_enu(msg):
    """
    VehicleOdometry -> (t_W, R_W) in the ENU map frame.

    t_W: (3,) chaser position, R_W: (3, 3) chaser attitude matrix.
    """
    t_W = px4_position_ned_to_enu(msg.position)
    q_enu = px4_quat_ned_to_enu_wxyz(msg.q)
    # scipy expects [x, y, z, w]
    R_W = R_sci.from_quat([q_enu[1], q_enu[2], q_enu[3], q_enu[0]]).as_matrix()
    return t_W, R_W


def px4_body_rates_frd_to_flu(w) -> np.ndarray:
    """Body angular velocity FRD [x, y, z] -> FLU [x, -y, -z]."""
    return np.array([
        float(w[0]),
        float(-w[1]),
        float(-w[2]),
    ])
