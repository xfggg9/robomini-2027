"""现实路径麦轮运动算法（不依赖 ROS/GPIO 的纯算法内核）。"""

from .controller import BodyLimits, ChassisController
from .field import FieldLimits
from .hal import DryRunDriver, L298NChannel, WheelDriver
from .kinematics import WHEEL_NAMES, ChassisGeometry, MecanumModel, WheelCommand
from .motor import MotorConfig
from .odometry import Odometry, Pose2D, wrap_angle

__all__ = [
    "BodyLimits", "ChassisController", "ChassisGeometry", "DryRunDriver",
    "FieldLimits", "L298NChannel", "MecanumModel", "MotorConfig",
    "Odometry", "Pose2D", "WHEEL_NAMES", "WheelCommand", "WheelDriver", "wrap_angle",
]
