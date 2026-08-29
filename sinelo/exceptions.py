"""
Sinelo Runtime Exceptions
"""

class SineloError(Exception):
    """Base exception for Sinelo runtime"""
    pass

class ConnectionError(SineloError):
    """Serial connection errors"""
    pass

class CommandError(SineloError):
    """Command execution errors"""
    pass

class TimeoutError(SineloError):
    """Timeout waiting for response"""
    pass

class SafetyError(SineloError):
    """Safety-related errors (E-stop, overcurrent, etc.)"""
    pass

class StateError(SineloError):
    """Invalid state errors"""
    pass