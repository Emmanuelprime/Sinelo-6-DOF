"""
Trajectory Generation for Sinelo Robot Arm

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
"""

import numpy as np
from typing import List, Tuple, Optional


class TrajectoryGenerator:
    """
    Generate smooth trajectories for robot arm.
    """
    
    @staticmethod
    def linear_interpolation(start: np.ndarray, end: np.ndarray,
                            num_points: int) -> np.ndarray:
        """Linear interpolation between two points."""
        t = np.linspace(0, 1, num_points)
        return start + (end - start) * t[:, np.newaxis]
    
    @staticmethod
    def s_curve(start: np.ndarray, end: np.ndarray,
                num_points: int) -> np.ndarray:
        """
        S-curve trajectory (smooth acceleration).
        
        Uses cubic polynomial: s(t) = 3t² - 2t³
        """
        t = np.linspace(0, 1, num_points)
        s = 3 * t**2 - 2 * t**3
        return start + (end - start) * s[:, np.newaxis]
    
    @staticmethod
    def trapezoidal_velocity(start: np.ndarray, end: np.ndarray,
                             num_points: int) -> np.ndarray:
        """
        Trapezoidal velocity profile.
        
        Phases: Acceleration → Constant velocity → Deceleration
        """
        t = np.linspace(0, 1, num_points)
        
        # Acceleration phase: 0 to 1/3
        # Constant phase: 1/3 to 2/3
        # Deceleration phase: 2/3 to 1
        s = np.zeros_like(t)
        
        for i, ti in enumerate(t):
            if ti < 0.33:
                # Acceleration: quadratic
                s[i] = 4.5 * ti**2
            elif ti < 0.66:
                # Constant velocity: linear
                s[i] = 3 * ti - 0.5
            else:
                # Deceleration: quadratic
                s[i] = -4.5 * ti**2 + 9 * ti - 3.5
        
        return start + (end - start) * s[:, np.newaxis]
    
    @staticmethod
    def joint_space_trajectory(start_angles: List[float],
                              end_angles: List[float],
                              num_points: int,
                              method: str = 's_curve') -> np.ndarray:
        """
        Generate trajectory in joint space.
        
        Args:
            start_angles: Starting joint angles in degrees
            end_angles: Ending joint angles in degrees
            num_points: Number of waypoints
            method: 'linear', 's_curve', or 'trapezoidal'
            
        Returns:
            Array of joint angle trajectories
        """
        start = np.array(start_angles)
        end = np.array(end_angles)
        
        if method == 'linear':
            return TrajectoryGenerator.linear_interpolation(start, end, num_points)
        elif method == 'trapezoidal':
            return TrajectoryGenerator.trapezoidal_velocity(start, end, num_points)
        else:  # s_curve
            return TrajectoryGenerator.s_curve(start, end, num_points)
    
    @staticmethod
    def cartesian_trajectory(start_pos: List[float],
                            end_pos: List[float],
                            kinematics,
                            num_points: int,
                            method: str = 's_curve') -> Tuple[List[List[float]], List[np.ndarray]]:
        """
        Generate trajectory in Cartesian space.
        
        Args:
            start_pos: Starting [x, y, z] position
            end_pos: Ending [x, y, z] position
            kinematics: Kinematics object for IK
            num_points: Number of waypoints
            method: 'linear', 's_curve', or 'trapezoidal'
            
        Returns:
            joint_trajectory: List of joint angle sets
            cartesian_trajectory: List of Cartesian positions
        """
        start = np.array(start_pos)
        end = np.array(end_pos)
        
        # Generate Cartesian waypoints
        if method == 'linear':
            cartesian_waypoints = TrajectoryGenerator.linear_interpolation(start, end, num_points)
        elif method == 'trapezoidal':
            cartesian_waypoints = TrajectoryGenerator.trapezoidal_velocity(start, end, num_points)
        else:  # s_curve
            cartesian_waypoints = TrajectoryGenerator.s_curve(start, end, num_points)
        
        # Convert each waypoint to joint angles
        joint_trajectory = []
        valid_waypoints = []
        
        for i, point in enumerate(cartesian_waypoints):
            # Use previous joint angles as initial guess
            if i == 0:
                # Start from current position
                initial_guess = None
            else:
                initial_guess = joint_trajectory[-1]
            
            # Solve IK
            angles = kinematics.inverse_kinematics(
                point,
                initial_guess=initial_guess
            )
            
            if angles is not None:
                joint_trajectory.append(angles)
                valid_waypoints.append(point)
            else:
                # If IK fails, skip this point
                continue
        
        return joint_trajectory, valid_waypoints