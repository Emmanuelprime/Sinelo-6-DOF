"""
Sinelo Runtime - Complete control system for Sinelo 6-DOF Robot Arm

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
Version: 1.0.0
"""

from .runtime import SineloRuntime
from .state import SineloState, ArmState, EstopState
from .exceptions import (
    SineloError, 
    ConnectionError, 
    CommandError,
    TimeoutError, 
    SafetyError, 
    StateError
)
from .commands import SineloCommands
from .events import SineloEvents
from .parser import SineloParser

__version__ = "1.0.0"
__all__ = [
    'SineloRuntime',
    'SineloState',
    'ArmState',
    'EstopState',
    'SineloCommands',
    'SineloEvents',
    'SineloParser',
    'SineloError',
    'ConnectionError',
    'CommandError',
    'TimeoutError',
    'SafetyError',
    'StateError'
]