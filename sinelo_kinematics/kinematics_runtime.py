# sinelo_kinematics/kinematics_runtime.py

"""
Kinematics Runtime - Integrates kinematics with Sinelo runtime

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
"""

import numpy as np
from typing import List, Tuple, Optional

from sinelo import SineloRuntime
from .forward_kinematics import SineloKinematics
from .trajectory import TrajectoryGenerator


class KinematicsRuntime:
    """
    Extends SineloRuntime with kinematics capabilities.
    
    Allows moving the arm in Cartesian space:
    - move_to_position: Move to (x, y, z) position
    - move_relative: Move relative to current position
    - move_to_grasp: Move to grasp position with approach
    """
    
    def __init__(self, port: str = 'COM19'):
        """
        Initialize kinematics runtime.
        
        Args:
            port: Serial port for arm connection
        """
        self.runtime = SineloRuntime(port=port)
        self.kinematics = SineloKinematics()
        self.trajectory = TrajectoryGenerator()
        
        # Current state
        self.current_pos = None
        self.current_angles = None
    
    def connect(self):
        """Connect to the arm."""
        self.runtime.start()
        self._update_state()
    
    def disconnect(self):
        """Disconnect from the arm."""
        self.runtime.stop()
    
    def move_to_position(self, target_pos: List[float],
                        speed: int = 30,
                        wait: bool = True) -> bool:
        """
        Move arm to a Cartesian position.
        
        Args:
            target_pos: [x, y, z] target position in cm
            speed: Movement speed (5-200 ms/step)
            wait: Wait for completion
            
        Returns:
            True if successful
        """
        target = np.array(target_pos)
        
        # Check reachability
        if not self.kinematics.is_reachable(target):
            print(f"Target position {target_pos} is unreachable!")
            return False
        
        # Get current joint angles (in degrees)
        current_angles_deg = self.runtime.get_positions()
        current_angles_deg = current_angles_deg[:4]  # Only first 4 joints
        
        # Convert to radians
        current_angles_rad = self.kinematics.joint_angles_to_radians(current_angles_deg)
        
        # Solve IK
        target_angles_rad = self.kinematics.inverse_kinematics(
            target,
            initial_guess=current_angles_rad
        )
        
        if target_angles_rad is None:
            print("IK failed for target position!")
            return False
        
        # Convert back to degrees
        target_angles_deg = self.kinematics.joint_angles_to_degrees(target_angles_rad)
        
        # Generate trajectory (20 waypoints)
        trajectory = self.trajectory.joint_space_trajectory(
            current_angles_deg,
            target_angles_deg,
            num_points=20,
            method='s_curve'
        )
        
        # Execute trajectory
        for angles in trajectory:
            # Combine with wrist and gripper (keep current values)
            full_angles = list(angles) + [180, 80]  # Wrist at 180, Gripper at 80
            self.runtime.move_all(full_angles, speed=speed)
            
            if wait:
                try:
                    self.runtime._wait_for_completion(timeout=10.0)
                except:
                    pass
        
        # Update state
        self._update_state()
        
        return True
    
    def move_relative(self, delta_pos: List[float],
                     speed: int = 30) -> bool:
        """
        Move relative to current position.
        
        Args:
            delta_pos: [dx, dy, dz] in cm
            speed: Movement speed
            
        Returns:
            True if successful
        """
        if self.current_pos is None:
            self._update_state()
        
        target_pos = self.current_pos + np.array(delta_pos)
        return self.move_to_position(target_pos.tolist(), speed)
    
    def move_to_grasp(self, target_pos: List[float],
                     approach_distance: float = 10.0,
                     speed: int = 30) -> bool:
        """
        Move to grasp position with approach.
        
        Args:
            target_pos: [x, y, z] target position in cm
            approach_distance: Distance to approach from above
            speed: Movement speed
            
        Returns:
            True if successful
        """
        # Calculate approach position (above target)
        approach_pos = np.array(target_pos) + np.array([0, 0, approach_distance])
        
        # Move to approach position
        print(f"Moving to approach position: {approach_pos}")
        if not self.move_to_position(approach_pos.tolist(), speed=speed):
            return False
        
        # Move down to target
        print(f"Moving to target position: {target_pos}")
        self.runtime.set_speed(speed // 2)  # Slower for grasping
        if not self.move_to_position(target_pos, speed=speed // 2):
            return False
        
        return True
    
    def pick_up(self, target_pos: List[float],
                grasp_angle: float = 45,
                speed: int = 30) -> bool:
        """
        Pick up an object at target position.
        
        Args:
            target_pos: [x, y, z] target position in cm
            grasp_angle: Gripper angle (30-80)
            speed: Movement speed
            
        Returns:
            True if successful
        """
        # Move to grasp position
        if not self.move_to_grasp(target_pos, speed=speed):
            return False
        
        # Close gripper
        print(f"Closing gripper to {grasp_angle}°")
        self.runtime.move_joint('gripper', grasp_angle)
        try:
            self.runtime._wait_for_completion(timeout=5.0)
        except:
            pass
        
        # Lift up
        lift_pos = np.array(target_pos) + np.array([0, 0, 10])
        print(f"Lifting to: {lift_pos}")
        self.move_to_position(lift_pos.tolist(), speed=speed)
        
        return True
    
    def place(self, target_pos: List[float],
              speed: int = 30) -> bool:
        """
        Place object at target position.
        
        Args:
            target_pos: [x, y, z] target position in cm
            speed: Movement speed
            
        Returns:
            True if successful
        """
        # Move to place position
        if not self.move_to_grasp(target_pos, speed=speed):
            return False
        
        # Open gripper
        print("Opening gripper")
        self.runtime.move_joint('gripper', 80)
        try:
            self.runtime._wait_for_completion(timeout=5.0)
        except:
            pass
        
        # Lift up
        lift_pos = np.array(target_pos) + np.array([0, 0, 10])
        print(f"Lifting to: {lift_pos}")
        self.move_to_position(lift_pos.tolist(), speed=speed)
        
        return True
    
    def home(self, speed: int = 30) -> bool:
        """Home the arm."""
        print("Homing arm...")
        self.runtime.home()
        try:
            self.runtime._wait_for_completion(timeout=30.0)
        except:
            pass
        self._update_state()
        return True
    
    def get_position(self) -> np.ndarray:
        """Get current end-effector position."""
        self._update_state()
        return self.current_pos
    
    def get_joint_angles(self) -> List[float]:
        """Get current joint angles in degrees."""
        self._update_state()
        return self.current_angles
    
    def _update_state(self):
        """Update current position and angles."""
        try:
            angles_deg = self.runtime.get_positions()
            self.current_angles = angles_deg[:4]
            
            # Convert to radians
            angles_rad = self.kinematics.joint_angles_to_radians(angles_deg[:4])
            
            # Forward kinematics
            pos, _ = self.kinematics.forward_kinematics(angles_rad)
            self.current_pos = pos
        except:
            pass