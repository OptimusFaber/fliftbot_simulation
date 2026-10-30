"""Legacy dock and upper 2D lidar mounts, in the rear axle frame (metres)."""
import math
from .robot_geometry import UP_LIDAR_X_FORKS_DOWN_M

CAMERA_POSE_BODY = {
    'left': (1.71, 0.385, 0.135, math.pi / 4.0),
    'right': (1.71, -0.385, 0.135, -math.pi / 4.0),
    'up': (UP_LIDAR_X_FORKS_DOWN_M, 0.0, 1.645, 0.0),
}
