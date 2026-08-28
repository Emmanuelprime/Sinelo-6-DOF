"""
High-level commands for robot arm control
"""

import time
from typing import List, Dict, Optional
from queue import Queue, Empty  # <-- ADD THIS IMPORT

from .connection import RobotArmConnection
from .exceptions import CommandError, SafetyError, TimeoutError


class RobotArmCommands:
    """
    High-level command interface for the robot arm.
    """
    
    # Joint names
    JOINTS = ['base', 'shoulder', 'elbow', 'wrist', 'twist', 'gripper']
    JOINT_LETTERS = ['b', 's', 'e', 'w', 't', 'g']
    
    def __init__(self, connection: RobotArmConnection):
        """
        Initialize with a connection.
        
        Args:
            connection: RobotArmConnection instance
        """
        self.conn = connection
        self._positions = [0] * 6
        self._state = 'IDLE'
        self._response_buffer = []  # Buffer for responses
    
    def move_joint(self, joint: str, angle: int, speed: Optional[int] = None, 
                   wait: bool = True) -> bool:
        """
        Move a single joint.
        
        Args:
            joint: Joint name ('base', 'shoulder', etc.)
            angle: Target angle (0-180)
            speed: Speed override (5-200 ms/step)
            wait: Wait for movement to complete
            
        Returns:
            True if successful
        """
        joint_idx = self._get_joint_index(joint)
        letter = self.JOINT_LETTERS[joint_idx]
        
        if speed:
            self.set_speed(speed)
        
        cmd = f"{letter}{angle}"
        
        # Clear any old responses
        self._response_buffer.clear()
        
        # Send command
        self.conn.send_command(cmd, wait_response=False)
        
        if wait:
            # Wait for movement to complete
            self._wait_for_move_complete()
        
        return True
    
    def move_joints(self, targets: Dict[str, int], speed: Optional[int] = None,
                    wait: bool = True) -> bool:
        """
        Move multiple joints sequentially.
        
        Args:
            targets: Dict of {joint_name: angle}
            speed: Speed override
            wait: Wait for movement to complete
            
        Returns:
            True if successful
        """
        if speed:
            self.set_speed(speed)
        
        # Build command
        parts = []
        for joint, angle in targets.items():
            idx = self._get_joint_index(joint)
            letter = self.JOINT_LETTERS[idx]
            parts.append(f"{letter}{angle}")
        
        cmd = ','.join(parts)
        
        # Clear old responses
        self._response_buffer.clear()
        
        self.conn.send_command(cmd, wait_response=False)
        
        if wait:
            self._wait_for_move_complete()
        
        return True
    
    def move_all(self, angles: List[int], speed: Optional[int] = None,
                 wait: bool = True) -> bool:
        """
        Move all joints with interpolation.
        
        Args:
            angles: List of 6 angles [base, shoulder, elbow, wrist, twist, gripper]
            speed: Speed override
            wait: Wait for movement to complete
            
        Returns:
            True if successful
        """
        if len(angles) != 6:
            raise ValueError("Must provide exactly 6 angles")
        
        if speed:
            self.set_speed(speed)
        
        parts = [f"{letter}{angle}" for letter, angle in zip(self.JOINT_LETTERS, angles)]
        cmd = ','.join(parts)
        
        # Clear old responses
        self._response_buffer.clear()
        
        self.conn.send_command(cmd, wait_response=False)
        
        if wait:
            self._wait_for_move_complete()
        
        return True
    
    def home(self, speed: Optional[int] = None) -> bool:
        """
        Home all joints.
        
        Args:
            speed: Speed override
            
        Returns:
            True if successful
        """
        if speed:
            self.set_speed(speed)
        
        self._response_buffer.clear()
        self.conn.send_command('h', wait_response=False)
        self._wait_for_move_complete()
        
        return True
    
    def stop(self, emergency: bool = False) -> bool:
        """
        Stop movement.
        
        Args:
            emergency: True for emergency stop, False for graceful stop
            
        Returns:
            True if successful
        """
        cmd = 'e' if emergency else 's'
        self.conn.send_command(cmd, wait_response=False)
        return True
    
    def reset(self) -> bool:
        """Reset from error/estop state."""
        self.conn.send_command('r', wait_response=False)
        # Wait for reset to complete
        time.sleep(1)
        return True
    
    def get_positions(self) -> List[int]:
        """
        Get current joint positions.
        
        Returns:
            List of 6 angles
        """
        # Clear old responses
        self._response_buffer.clear()
        
        response = self.conn.send_command('x', wait_response=True)
        if response:
            if response.startswith('E,'):
                raise CommandError(f"Error getting positions: {response}")
            if response.startswith('P'):
                positions = response[1:].split(',')
                if len(positions) == 6:
                    self._positions = [int(p) for p in positions]
        return self._positions
    
    def set_speed(self, speed: int) -> bool:
        """
        Set movement speed.
        
        Args:
            speed: 5-200 ms between steps
            
        Returns:
            True if successful
        """
        speed = max(5, min(200, speed))
        self.conn.send_command(f'v{speed}', wait_response=False)
        return True
    
    def get_status(self) -> Dict:
        """
        Get system status.
        
        Returns:
            Dict with status information
        """
        response = self.conn.send_command('status')
        return self._parse_status(response)
    
    def wait_for_stop(self, timeout: float = 30.0) -> bool:
        """
        Wait for all movement to stop.
        
        Args:
            timeout: Maximum wait time in seconds
            
        Returns:
            True if stopped, False if timeout
        """
        # Check if E-stop active
        try:
            status = self.get_status()
            if status.get('state') in ['ESTOP', 'ERROR']:
                raise SafetyError("System in E-stop or error state")
        except:
            pass
        
        # Monitor positions for changes
        last_pos = self.get_positions()
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            current_pos = self.get_positions()
            if current_pos == last_pos:
                return True
            last_pos = current_pos
            time.sleep(0.1)
        
        return False
    
    def _get_joint_index(self, joint_name: str) -> int:
        """Convert joint name to index."""
        joint_name = joint_name.lower()
        if joint_name not in self.JOINTS:
            raise ValueError(f"Invalid joint: {joint_name}")
        return self.JOINTS.index(joint_name)
    
    def _wait_for_move_complete(self, timeout: float = 30.0) -> bool:
        """
        Wait for movement complete status.
        
        Reads responses until "MOVE_COMPLETE" is seen or timeout.
        """
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            try:
                response = None
                
                # First check if we have any pending responses in the queue
                try:
                    response = self.conn._response_queue.get(timeout=0.05)
                except Empty:
                    # No response in queue, try direct read
                    with self.conn._lock:
                        if self.conn.serial and self.conn.serial.in_waiting > 0:
                            response = self.conn.serial.readline().decode().strip()
                
                if response:
                    if self.conn._debug:
                        print(f"Debug: Received: {response}")
                    
                    # Check for movement complete
                    if 'MOVE_COMPLETE' in response:
                        return True
                    
                    # Check for START (movement started)
                    if 'START' in response:
                        # Movement started, continue waiting
                        continue
                    
                    # Check for errors
                    if response.startswith('E,'):
                        raise CommandError(f"Error during movement: {response}")
                    
                    # Check for E-stop
                    if 'EMERGENCY_STOP' in response or 'ESTOP' in response:
                        raise SafetyError("Emergency stop triggered during movement")
                    
                    # Update positions if received
                    if response.startswith('P'):
                        parts = response[1:].split(',')
                        if len(parts) == 6:
                            self._positions = [int(p) for p in parts]
                
                # Small delay to prevent CPU spin
                time.sleep(0.01)
                
            except Empty:
                # No response yet, continue waiting
                continue
            except Exception as e:
                if self.conn._debug:
                    print(f"Debug: Error in wait: {e}")
                continue
        
        raise TimeoutError(f"Move did not complete within {timeout}s")
    
    def _parse_status(self, response: str) -> Dict:
        """Parse status response."""
        if not response:
            return {'error': 'No response'}
        
        if response.startswith('E,'):
            return {'error': response[2:]}
        
        if not response.startswith('S,'):
            return {'error': f'Invalid status response: {response}'}
        
        parts = response[2:].split(',')
        if len(parts) < 2:
            return {'error': 'Incomplete status data'}
        
        result = {
            'event': parts[0],
            'state': parts[1] if len(parts) > 1 else 'UNKNOWN',
        }
        
        if len(parts) >= 8:
            try:
                result['positions'] = [int(p) for p in parts[2:8]]
            except ValueError:
                result['positions'] = []
        
        if len(parts) > 8:
            result['timestamp'] = parts[8]
        
        return result