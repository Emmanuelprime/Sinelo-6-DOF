"""
Workspace Analysis for Sinelo Robot Arm

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
"""

import numpy as np
from typing import List, Tuple, Optional


class WorkspaceAnalyzer:
    """
    Analyze and visualize the robot's workspace.
    """
    
    def __init__(self, kinematics):
        """
        Initialize with kinematics object.
        
        Args:
            kinematics: SineloKinematics instance
        """
        self.kinematics = kinematics
    
    def get_reachable_volume(self, resolution: int = 20) -> Tuple[np.ndarray, np.ndarray]:
        """
        Sample reachable volume.
        
        Returns:
            positions: Array of reachable positions
            reachable: Boolean array indicating reachability
        """
        # Create grid in spherical coordinates
        r_range = np.linspace(0, 60, resolution)
        theta_range = np.linspace(0, 2*np.pi, resolution)
        phi_range = np.linspace(0, np.pi, resolution // 2)
        
        reachable_points = []
        unreachable_points = []
        
        for r in r_range:
            for theta in theta_range:
                for phi in phi_range:
                    # Convert to Cartesian
                    x = r * np.sin(phi) * np.cos(theta)
                    y = r * np.sin(phi) * np.sin(theta)
                    z = r * np.cos(phi)
                    
                    pos = np.array([x, y, z])
                    
                    if self.kinematics.is_reachable(pos):
                        reachable_points.append(pos)
                    else:
                        unreachable_points.append(pos)
        
        return np.array(reachable_points), np.array(unreachable_points)
    
    def get_horizontal_workspace(self, z: float = 0, resolution: int = 50) -> np.ndarray:
        """
        Get workspace slice at a given height.
        
        Args:
            z: Height in cm
            resolution: Grid resolution
            
        Returns:
            2D array of reachable positions [x, y]
        """
        x_range = np.linspace(-40, 40, resolution)
        y_range = np.linspace(-40, 40, resolution)
        
        reachable = []
        
        for x in x_range:
            for y in y_range:
                pos = np.array([x, y, z])
                if self.kinematics.is_reachable(pos):
                    reachable.append([x, y])
        
        return np.array(reachable)
    
    def get_vertical_workspace(self, x: float = 0, y: float = 0, 
                              resolution: int = 50) -> np.ndarray:
        """
        Get workspace slice at a given x,y position.
        
        Returns:
            2D array of reachable positions [x, z]
        """
        x_range = np.linspace(-30, 30, resolution)
        z_range = np.linspace(-10, 40, resolution)
        
        reachable = []
        
        for x_pos in x_range:
            for z_pos in z_range:
                pos = np.array([x_pos, y, z_pos])
                if self.kinematics.is_reachable(pos):
                    reachable.append([x_pos, z_pos])
        
        return np.array(reachable)
    
    def compute_workspace_volume(self, samples: int = 10000) -> float:
        """
        Estimate workspace volume using Monte Carlo sampling.
        
        Args:
            samples: Number of random samples
            
        Returns:
            Volume in cm³
        """
        # Bounding box
        x_range = (-30, 30)
        y_range = (-30, 30)
        z_range = (-10, 40)
        
        volume = (x_range[1] - x_range[0]) * \
                 (y_range[1] - y_range[0]) * \
                 (z_range[1] - z_range[0])
        
        reachable_count = 0
        
        for _ in range(samples):
            x = np.random.uniform(x_range[0], x_range[1])
            y = np.random.uniform(y_range[0], y_range[1])
            z = np.random.uniform(z_range[0], z_range[1])
            
            pos = np.array([x, y, z])
            
            if self.kinematics.is_reachable(pos):
                reachable_count += 1
        
        return volume * (reachable_count / samples)