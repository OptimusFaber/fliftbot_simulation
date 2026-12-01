"""Legacy dock and upper 2D lidar mounts, in the rear axle frame (metres)."""
import math
from .robot_geometry import UP_LIDAR_X_FORKS_DOWN_M

CAMERA_POSE_BODY = {
    # Measured lower lidars, forks down, relative to rear ICR.
    'left': (1.630, 0.370, 0.117, math.pi / 4.0),
    'right': (1.630, -0.370, 0.117, -math.pi / 4.0),
    # Measured DePHAN centre with forks down.
    'up': (UP_LIDAR_X_FORKS_DOWN_M, 0.301, 2.104, 0.0),
}
