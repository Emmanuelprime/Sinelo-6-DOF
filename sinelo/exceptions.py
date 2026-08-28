"""
Custom exceptions for robot arm communication
"""

class RobotArmError(Exception):
    """Base exception for robot arm errors"""
    pass

class ConnectionError(RobotArmError):
    """Serial connection errors"""
    pass

class CommandError(RobotArmError):
    """Command execution errors"""
    pass

class TimeoutError(RobotArmError):
    """Timeout waiting for response"""
    pass

class SafetyError(RobotArmError):
    """Safety-related errors (E-stop, overcurrent, etc.)"""
    pass