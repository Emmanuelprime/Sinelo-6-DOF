"""
Robot Arm Communication Module
Author: Emmanuel Prime <emmanuelprime2@gmail.com>

A modular Python package for controlling the 6-DOF robot arm
via serial communication.
"""

from .connection import RobotArmConnection
from .commands import RobotArmCommands
from .state import RobotArmState
from .exceptions import RobotArmError, ConnectionError, CommandError

__version__ = "2.0.0"
__all__ = [
    "RobotArmConnection",
    "RobotArmCommands", 
    "RobotArmState",
    "RobotArmError",
    "ConnectionError",
    "CommandError"
]