"""
Sinelo State Management
"""

from dataclasses import dataclass, field
from typing import List, Dict, Optional
from enum import IntEnum
import time


class ArmState(IntEnum):
    """Sinelo arm states (matches ESP32 firmware)"""
    INIT = 0
    IDLE = 1
    MOVING_SINGLE = 2
    MOVING_INTERPOLATED = 3
    MOVING_S_CURVE = 4
    HOMING = 5
    ESTOP = 6
    ERROR = 7
    CALIBRATION = 8
    RECOVERY = 9


class EstopState(IntEnum):
    """Emergency stop states"""
    IDLE = 0
    TRIGGERED = 1
    HOLDING = 2
    RECOVERY = 3


@dataclass
class SineloState:
    """Complete state snapshot of Sinelo arm"""
    
    # Joint positions (6 DOF)
    positions: List[int] = field(default_factory=lambda: [0, 0, 0, 0, 0, 0])
    
    # Arm state
    arm_state: ArmState = ArmState.IDLE
    estop_state: EstopState = EstopState.IDLE
    
    # Movement status
    is_moving: bool = False
    is_estopped: bool = False
    is_error: bool = False
    
    # Connection status
    connected: bool = False
    uptime: float = 0.0
    
    # Safety data
    current_draw: float = 0.0
    temperature: float = 0.0
    
    # Command queue
    queue_size: int = 0
    
    # Timestamp
    timestamp: float = 0.0
    
    def to_dict(self) -> Dict:
        """Convert to dictionary."""
        return {
            'positions': self.positions,
            'arm_state': self.arm_state.name,
            'arm_state_value': self.arm_state.value,
            'estop_state': self.estop_state.name,
            'is_moving': self.is_moving,
            'is_estopped': self.is_estopped,
            'is_error': self.is_error,
            'connected': self.connected,
            'uptime': self.uptime,
            'current_draw': self.current_draw,
            'temperature': self.temperature,
            'queue_size': self.queue_size,
            'timestamp': self.timestamp
        }
    
    def get_joint(self, joint: str) -> int:
        """Get specific joint position."""
        joint_map = {
            'base': 0, 'shoulder': 1, 'elbow': 2,
            'wrist': 3, 'twist': 4, 'gripper': 5
        }
        if joint in joint_map:
            return self.positions[joint_map[joint]]
        raise ValueError(f"Invalid joint: {joint}")
    
    def __str__(self) -> str:
        return (f"SineloState(positions={self.positions}, "
                f"arm_state={self.arm_state.name}, "
                f"is_moving={self.is_moving})")