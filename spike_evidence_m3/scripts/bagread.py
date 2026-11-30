"""Read a few topics of a sqlite3 rosbag2 into numpy arrays (spike helper)."""
import math

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

LAT0, LON0 = 53.0758, 8.8072
A, E2 = 6378137.0, 6.69437999014e-3


def ll_to_enu(lat, lon, lat0=LAT0, lon0=LON0):
    """Local tangent plane (small area) ENU metres of lat/lon around lat0/lon0."""
    lat = np.asarray(lat, float)
    lon = np.asarray(lon, float)
    phi = math.radians(lat0)
    s = 1.0 - E2 * math.sin(phi) ** 2
    m = A * (1 - E2) / s ** 1.5
    n = A / math.sqrt(s)
    return np.radians(lon - lon0) * n * math.cos(phi), np.radians(lat - lat0) * m


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while r.has_next():
        name, data, t_rec = r.read_next()
        out[name].append(deserialize_message(data, get_message(types[name])))
    return out


def odom_arr(msgs):
    """t, x, y, yaw, vx, vy, wz"""
    return np.array([[stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y,
                      yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x,
                      m.twist.twist.linear.y, m.twist.twist.angular.z] for m in msgs])


def pose_arr(msgs):
    """t, x, y, yaw"""
    return np.array([[stamp(m.header), m.pose.position.x, m.pose.position.y,
                      yaw_of(m.pose.orientation)] for m in msgs])


def fix_arr(msgs):
    """t, east, north, alt, var_e"""
    a = np.array([[stamp(m.header), m.latitude, m.longitude, m.altitude,
                   m.position_covariance[0]] for m in msgs])
    e, n = ll_to_enu(a[:, 1], a[:, 2])
    return np.column_stack([a[:, 0], e, n, a[:, 3], a[:, 4]])


def imu_arr(msgs):
    """t, wz, yaw"""
    return np.array([[stamp(m.header), m.angular_velocity.z, yaw_of(m.orientation)] for m in msgs])


def interp_pose(gt, t):
    """GT x, y, yaw at times t (yaw unwrapped for interpolation)."""
    yaw = np.unwrap(gt[:, 3])
    x = np.interp(t, gt[:, 0], gt[:, 1])
    y = np.interp(t, gt[:, 0], gt[:, 2])
    w = np.interp(t, gt[:, 0], yaw)
    return x, y, np.arctan2(np.sin(w), np.cos(w))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))
