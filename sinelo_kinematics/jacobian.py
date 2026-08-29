import numpy as np
from numpy import cos, sin
from .forward_kinematics import ForwardKinematics

class Jacobian:
    """
    Jacobian computation for a robotic manipulator.
    Provides both numerical and analytical Jacobian calculations.
    """
    
    def __init__(self, fk_solver, dh_params=None):
        self.fk = fk_solver
        
        if dh_params is None:
            self.dh_params = self.fk.get_dh_parameters_copy()
        else:
            self.dh_params = dh_params
        
        self.num_joints = len(self.dh_params)
        self._jacobian = None
        self._joint_positions = None
    
    def compute_numerical(self, joint_angles, delta=1e-6):
        """
        Compute Jacobian numerically using finite differences.
        
        Args:
            joint_angles (list): Joint angles in radians
            delta (float): Step size for numerical differentiation
            
        Returns:
            np.ndarray: 6xN Jacobian matrix (position + orientation)
        """
        joint_angles = np.array(joint_angles)
        n = len(joint_angles)
        
        T_current = self.fk.compute_transformation_for_angles(joint_angles)
        pos_current = T_current[:3, 3]
        rot_current = T_current[:3, :3]
        
        # Initialize Jacobian (6xN)
        J = np.zeros((6, n))
        
        for i in range(n):
            angles_plus = joint_angles.copy()
            angles_plus[i] += delta
            
            # Get new pose
            T_plus = self.fk.compute_transformation_for_angles(angles_plus)
            pos_plus = T_plus[:3, 3]
            rot_plus = T_plus[:3, :3]
            
            J[:3, i] = (pos_plus - pos_current) / delta
            
            # Orientation derivative (angular velocity)
            # Using rotation matrix derivative
            R_diff = rot_plus @ rot_current.T
            # Convert rotation matrix to axis-angle representation
            # For small delta, this approximates the angular velocity
            theta = np.arccos(np.clip((np.trace(R_diff) - 1) / 2, -1, 1))
            if abs(theta) > 1e-10:
                axis = np.array([
                    R_diff[2, 1] - R_diff[1, 2],
                    R_diff[0, 2] - R_diff[2, 0],
                    R_diff[1, 0] - R_diff[0, 1]
                ]) / (2 * sin(theta))
                J[3:, i] = axis * theta / delta
            else:
                J[3:, i] = np.zeros(3)
        
        self._jacobian = J
        return J
    
    def compute_analytical(self, joint_angles):
        """
        Compute Jacobian analytically using DH parameters.
        Uses geometric method (cross product of joint axes).
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            np.ndarray: 6xN Jacobian matrix (position + orientation)
        """
        joint_angles = np.array(joint_angles)
        n = len(joint_angles)

        dh_copy = self._create_dh_with_angles(joint_angles)
        transforms = self.fk.compute_all_transformations_from_params(dh_copy)

        positions = []
        for H in transforms:
            positions.append(H[:3, 3])
        positions = np.array(positions)

        p_ee = positions[-1]

        J = np.zeros((6, n))
        
        for i in range(n):
            R_i = transforms[i][:3, :3]

            z_i = R_i[:3, 2]

            p_i = positions[i]
            J[:3, i] = np.cross(z_i, p_ee - p_i)

            J[3:, i] = z_i
        
        self._jacobian = J
        self._joint_positions = positions
        return J
    
    def _create_dh_with_angles(self, joint_angles):
        """
        Create DH parameters with updated joint angles.
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            list: DH parameters with updated theta values
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")
        
        dh_copy = self.fk.get_dh_parameters_copy()
        for i, theta in enumerate(joint_angles):
            dh_copy[i][0] = theta
        
        return dh_copy
    
    def compute_position_jacobian(self, joint_angles):
        """
        Compute only the position part of the Jacobian (3xN).
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            np.ndarray: 3xN Jacobian matrix (translational velocities only)
        """
        J_full = self.compute_analytical(joint_angles)
        return J_full[:3, :]
    
    def compute_orientation_jacobian(self, joint_angles):
        """
        Compute only the orientation part of the Jacobian (3xN).
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            np.ndarray: 3xN Jacobian matrix (angular velocities only)
        """
        J_full = self.compute_analytical(joint_angles)
        return J_full[3:, :]
    
    def compute_velocity(self, joint_angles, joint_velocities):
        """
        Compute end effector velocity given joint velocities.
        
        Args:
            joint_angles (list): Joint angles in radians
            joint_velocities (list): Joint velocities in rad/s
            
        Returns:
            tuple: (linear_velocity, angular_velocity)
                linear_velocity: [vx, vy, vz]
                angular_velocity: [wx, wy, wz]
        """
        J = self.compute_analytical(joint_angles)
        velocity = J @ np.array(joint_velocities)
        return velocity[:3], velocity[3:]
    
    def compute_manipulability(self, joint_angles):
        """
        Compute Yoshikawa's manipulability measure.
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            float: Manipulability measure (higher = more dexterous)
        """
        J = self.compute_position_jacobian(joint_angles)
        return np.sqrt(np.linalg.det(J @ J.T))
    
    def compute_condition_number(self, joint_angles):
        """
        Compute the condition number of the Jacobian.
        Lower condition number = more isotropic (better dexterity).
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            float: Condition number
        """
        J = self.compute_position_jacobian(joint_angles)
        return np.linalg.cond(J)
    
    def is_singular(self, joint_angles, tolerance=1e-6):
        """
        Check if the manipulator is in a singular configuration.
        
        Args:
            joint_angles (list): Joint angles in radians
            tolerance (float): Threshold for singularity detection
            
        Returns:
            bool: True if singular, False otherwise
        """
        J = self.compute_position_jacobian(joint_angles)
        # Check if rank is less than number of joints
        rank = np.linalg.matrix_rank(J, tolerance)
        return rank < min(J.shape)
    
    def compute_geometric_jacobian(self, joint_angles):
        """
        Compute the geometric Jacobian (body Jacobian).
        Useful for force/torque control.
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            np.ndarray: 6xN geometric Jacobian
        """
        # Get transformation from base to end effector
        T_total = self.fk.compute_transformation_for_angles(joint_angles)
        R_total = T_total[:3, :3]
        
        # Get standard Jacobian
        J_standard = self.compute_analytical(joint_angles)
        
        # Convert to body Jacobian
        J_body = np.zeros_like(J_standard)
        J_body[:3, :] = R_total.T @ J_standard[:3, :]
        J_body[3:, :] = R_total.T @ J_standard[3:, :]
        
        return J_body
    
    def compute_spatial_jacobian(self, joint_angles):
        """
        Compute the spatial Jacobian.
        
        Args:
            joint_angles (list): Joint angles in radians
            
        Returns:
            np.ndarray: 6xN spatial Jacobian
        """
        # Spatial Jacobian is the same as standard Jacobian
        # but expressed in the base frame
        return self.compute_analytical(joint_angles)
    
    def compute_gradient_descent_step(self, joint_angles, target_position, step_size=0.1):
        """
        Compute a gradient descent step for IK.
        
        Args:
            joint_angles (list): Current joint angles in radians
            target_position (tuple): Desired (x, y, z) position
            step_size (float): Learning rate
            
        Returns:
            np.ndarray: New joint angles
        """
        joint_angles = np.array(joint_angles)
        target = np.array(target_position)
        
        # Get current position
        current_pos = np.array(self.fk.compute_forward_kinematics_for_angles(joint_angles))
        
        # Position error
        error = target - current_pos
        
        # Jacobian pseudoinverse
        J = self.compute_position_jacobian(joint_angles)
        J_pinv = np.linalg.pinv(J)
        
        # Update joint angles
        delta_q = step_size * J_pinv @ error
        new_angles = joint_angles + delta_q
        
        return new_angles
    
    def compute_damped_least_squares_step(self, joint_angles, target_position, damping=0.01):
        """
        Compute a damped least squares step (more stable near singularities).
        
        Args:
            joint_angles (list): Current joint angles in radians
            target_position (tuple): Desired (x, y, z) position
            damping (float): Damping factor
            
        Returns:
            np.ndarray: New joint angles
        """
        joint_angles = np.array(joint_angles)
        target = np.array(target_position)
        
        # Get current position
        current_pos = np.array(self.fk.compute_forward_kinematics_for_angles(joint_angles))
        
        # Position error
        error = target - current_pos
        
        # Damped least squares
        J = self.compute_position_jacobian(joint_angles)
        JTJ = J.T @ J
        damping_matrix = damping * np.eye(self.num_joints)
        J_dls = np.linalg.pinv(JTJ + damping_matrix) @ J.T
        
        # Update joint angles
        delta_q = J_dls @ error
        new_angles = joint_angles + delta_q
        
        return new_angles
    
    def get_jacobian(self):
        """Get the last computed Jacobian."""
        return self._jacobian
    
    def get_joint_positions(self):
        """Get the last computed joint positions."""
        return self._joint_positions
    
    def reset_cache(self):
        """Reset cached computations."""
        self._jacobian = None
        self._joint_positions = None
    
    def __str__(self):
        """String representation."""
        if self._jacobian is not None:
            return f"Jacobian (shape: {self._jacobian.shape})"
        else:
            return "Jacobian (not computed)"