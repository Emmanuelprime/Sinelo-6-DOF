"""
Sinelo Response Parser
Parses responses from ESP32 firmware
"""

import re
import time
from typing import Optional, Dict, List, Tuple
from .state import SineloState, ArmState, EstopState


class SineloParser:
    """
    Parse responses from Sinelo ESP32 firmware.
    
    Response formats:
        P90,130,180,180,180,80           - Position update
        S,READY,1,90,130,180,180,180,80  - Status event
        E,ERROR_MSG,12345                - Error
        ESTOP,2,1,1,90,130,...           - E-stop status
        START                             - Movement started
        MOVE_COMPLETE                     - Movement complete
    """
    
    @staticmethod
    def parse_position(line: str) -> Optional[List[int]]:
        """
        Parse position update: P90,130,180,180,180,80
        
        Returns:
            List of 6 joint positions or None
        """
        if not line.startswith('P'):
            return None
        
        try:
            positions_str = line[1:].strip()
            parts = positions_str.split(',')
            if len(parts) == 6:
                return [int(p.strip()) for p in parts]
        except (ValueError, IndexError):
            pass
        return None
    
    @staticmethod
    def parse_status(line: str) -> Optional[Dict]:
        """
        Parse status: S,READY,1,90,130,180,180,180,80
        
        Returns:
            Dict with event, state, positions
        """
        if not line.startswith('S,'):
            return None
        
        try:
            parts = line[2:].strip().split(',')
            if len(parts) >= 2:
                result = {
                    'event': parts[0],
                    'state': parts[1] if len(parts) > 1 else 'UNKNOWN',
                }
                
                # Parse positions if available (6 joints)
                if len(parts) >= 8:
                    try:
                        result['positions'] = [int(p) for p in parts[2:8]]
                    except ValueError:
                        result['positions'] = []
                
                return result
        except (ValueError, IndexError):
            pass
        return None
    
    @staticmethod
    def parse_error(line: str) -> Optional[Tuple[str, int]]:
        """
        Parse error: E,ERROR_MSG,12345
        
        Returns:
            Tuple of (error_message, timestamp)
        """
        if not line.startswith('E,'):
            return None
        
        try:
            parts = line[2:].strip().split(',')
            if len(parts) >= 2:
                error = parts[0]
                timestamp = int(parts[1]) if len(parts) > 1 else 0
                return (error, timestamp)
        except (ValueError, IndexError):
            pass
        return None
    
    @staticmethod
    def parse_estop(line: str) -> Optional[Dict]:
        """
        Parse E-stop status: ESTOP,2,1,1,90,130,...
        
        Returns:
            Dict with estop_state, triggered, holding, positions
        """
        if not line.startswith('ESTOP,'):
            return None
        
        try:
            parts = line[6:].strip().split(',')
            if len(parts) >= 4:
                result = {
                    'estop_state': int(parts[0]) if parts[0] else 0,
                    'triggered': parts[1] == '1' if len(parts) > 1 else False,
                    'holding': parts[2] == '1' if len(parts) > 2 else False,
                }
                
                # Parse positions (6 joints)
                if len(parts) >= 10:
                    try:
                        result['positions'] = [int(p) for p in parts[3:9]]
                    except ValueError:
                        result['positions'] = []
                
                return result
        except (ValueError, IndexError):
            pass
        return None
    
    @staticmethod
    def is_move_complete(line: str) -> bool:
        """Check if line indicates movement complete."""
        return 'MOVE_COMPLETE' in line
    
    @staticmethod
    def is_start(line: str) -> bool:
        """Check if line indicates movement started."""
        return 'START' in line
    
    @staticmethod
    def update_state_from_response(state: SineloState, line: str) -> SineloState:
        """Update state object from response line."""
        
        # Check for position update
        positions = SineloParser.parse_position(line)
        if positions:
            state.positions = positions
            state.timestamp = time.time()
            return state
        
        # Check for status update
        status = SineloParser.parse_status(line)
        if status:
            try:
                state.arm_state = ArmState(int(status['state']))
            except (ValueError, TypeError):
                pass
            
            if 'positions' in status and status['positions']:
                state.positions = status['positions']
            
            state.is_moving = state.arm_state in [
                ArmState.MOVING_SINGLE,
                ArmState.MOVING_INTERPOLATED,
                ArmState.MOVING_S_CURVE,
                ArmState.HOMING
            ]
            
            state.timestamp = time.time()
            return state
        
        # Check for error
        error = SineloParser.parse_error(line)
        if error:
            state.is_error = True
            state.timestamp = time.time()
            return state
        
        # Check for E-stop
        estop = SineloParser.parse_estop(line)
        if estop:
            state.is_estopped = estop['triggered']
            state.estop_state = EstopState(estop['estop_state'])
            if 'positions' in estop:
                state.positions = estop['positions']
            state.timestamp = time.time()
            return state
        
        # Check for movement events
        if SineloParser.is_move_complete(line):
            state.is_moving = False
            state.arm_state = ArmState.IDLE
            state.timestamp = time.time()
            return state
        
        if SineloParser.is_start(line):
            state.is_moving = True
            state.timestamp = time.time()
            return state
        
        return state