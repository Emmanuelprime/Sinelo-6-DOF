"""
State management for robot arm
"""

from enum import Enum
from typing import Dict, Optional, List
from .connection import RobotArmConnection
from .commands import RobotArmCommands
import time


class ArmState(Enum):
    """Robot arm states"""
    INIT = "INIT"
    IDLE = "IDLE"
    MOVING_SINGLE = "MOVING_SINGLE"
    MOVING_INTERPOLATED = "MOVING_INTERPOLATED"
    MOVING_S_CURVE = "MOVING_S_CURVE"
    HOMING = "HOMING"
    ESTOP = "ESTOP"
    ERROR = "ERROR"
    CALIBRATION = "CALIBRATION"
    RECOVERY = "RECOVERY"


class EstopState(Enum):
    """Emergency stop states"""
    IDLE = "IDLE"
    TRIGGERED = "TRIGGERED"
    HOLDING = "HOLDING"
    RECOVERY = "RECOVERY"


class RobotArmState:
    """
    Tracks and manages robot arm state.
    """
    
    def __init__(self, connection: RobotArmConnection):
        """
        Initialize state manager.
        
        Args:
            connection: RobotArmConnection instance
        """
        self.conn = connection
        self.commands = RobotArmCommands(connection)
        
        self.arm_state = ArmState.IDLE
        self.estop_state = EstopState.IDLE
        self.positions = [0] * 6
        self.targets = [0] * 6
        self.speed = 30
        self.is_moving = False
        self.is_estopped = False
        self.errors = []
        
        # Setup callback for async updates
        connection.callback = self._handle_async_message
    
    def _handle_async_message(self, msg_type: str, data: str):
        """Handle asynchronous messages from firmware."""
        if msg_type == 'status':
            self._update_state(data)
        elif msg_type == 'position':
            self._update_positions(data)
        elif msg_type == 'error':
            self._handle_error(data)
    
    def _update_state(self, data: str):
        """Update state from status message."""
        parts = data.split(',')
        if len(parts) >= 2:
            # State is second field (after event)
            state_name = parts[1].strip()
            try:
                self.arm_state = ArmState(state_name)
            except ValueError:
                pass
            
            # Update positions if available
            if len(parts) >= 8:
                self.positions = [int(p) for p in parts[2:8]]
    
    def _update_positions(self, data: str):
        """Update positions from position message."""
        positions = data.split(',')
        if len(positions) == 6:
            self.positions = [int(p) for p in positions]
    
    def _handle_error(self, data: str):
        """Handle error messages."""
        self.errors.append({
            'timestamp': time.time(),
            'message': data
        })
        
        if 'ESTOP' in data or 'EMERGENCY' in data:
            self.is_estopped = True
            self.arm_state = ArmState.ESTOP
    
    def update(self) -> bool:
        """Update state from firmware."""
        try:
            status = self.commands.get_status()
            if 'state' in status:
                try:
                    self.arm_state = ArmState(status['state'])
                except ValueError:
                    pass
            if 'positions' in status:
                self.positions = status['positions']
            return True
        except:
            return False
    
    def is_ready(self) -> bool:
        """Check if arm is ready to accept commands."""
        return self.arm_state == ArmState.IDLE and not self.is_estopped
    
    def is_safe(self) -> bool:
        """Check if system is in safe state."""
        return (
            self.arm_state not in [ArmState.ESTOP, ArmState.ERROR] and
            not self.is_estopped
        )
    
    def get_state_info(self) -> Dict:
        """Get comprehensive state information."""
        return {
            'arm_state': self.arm_state.value,
            'estop_state': self.estop_state.value,
            'positions': self.positions,
            'targets': self.targets,
            'speed': self.speed,
            'is_moving': self.is_moving,
            'is_estopped': self.is_estopped,
            'errors': self.errors[-5:]  # Last 5 errors
        }
    
    def clear_errors(self):
        """Clear error history."""
        self.errors = []