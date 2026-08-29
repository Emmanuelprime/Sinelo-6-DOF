import math
import numpy as np

class ForwardKinematics:
    
    def __init__(self, dh_params=None):
        if dh_params is None:
            T1 = math.radians(0)
            T2 = math.radians(0)
            T3 = math.radians(0)
            T4 = math.radians(0)
            
            self.a1 = 16.4
            self.a2 = 10.5
            self.a3 = 14.8
            self.a4 = 18.0
            
            # DH parameters: [theta_offset, alpha, r, d]
            # theta_offset is the fixed offset added to the joint angle
            self.dh_params = [
                [T1, math.radians(90), 0, self.a1],           # Joint 1: θ₁
                [T2, math.radians(180), self.a2, 0],          # Joint 2: θ₂
                [T3 + math.radians(90), 0, -self.a3, 0],      # Joint 3: θ₃ + 90°
                [T4 + math.radians(90), 0, self.a4, 0],       # Joint 4: θ₄ + 90°
            ]
            
            # Store theta offsets separately for clarity
            self.theta_offsets = [
                0,                    # Joint 1: θ₁
                0,                    # Joint 2: θ₂
                math.radians(90),     # Joint 3: θ₃ + 90°
                math.radians(90),     # Joint 4: θ₄ + 90°
            ]
        else:
            self.dh_params = dh_params
            self.theta_offsets = [params[0] for params in dh_params]
            # Extract link lengths
            self.a1 = dh_params[0][2]
            self.a2 = dh_params[1][2]
            self.a3 = abs(dh_params[2][2])
            self.a4 = dh_params[3][2]
        
        self.num_joints = len(self.dh_params)
        self._transformation_matrices = None
        self._end_effector_position = None
        self._jacobian = None
 
    @staticmethod
    def dh_matrix(theta, alpha, r, d):
        """
        Denavit-Hartenberg transformation matrix.
        
        Args:
            theta: Joint angle (radians)
            alpha: Link twist (radians)
            r: Link length
            d: Link offset
            
        Returns:
            4x4 homogeneous transformation matrix
        """
        return np.array([
            [math.cos(theta), -math.sin(theta)*math.cos(alpha), 
             math.sin(theta)*math.sin(alpha), r*math.cos(theta)],
            [math.sin(theta), math.cos(theta)*math.cos(alpha), 
             -math.cos(theta)*math.sin(alpha), r*math.sin(theta)],
            [0, math.sin(alpha), math.cos(alpha), d],
            [0, 0, 0, 1]
        ])
    
    @staticmethod
    def compute_forward_kinematics_from_params(dh_params):
        """
        Compute FK from DH parameters.
        
        Args:
            dh_params: List of [theta, alpha, r, d] for each joint
            
        Returns:
            (x, y, z) position
        """
        H = np.eye(4)
        for params in dh_params:
            H = np.dot(H, ForwardKinematics.dh_matrix(*params))
        return H[0, 3], H[1, 3], H[2, 3]
    
    @staticmethod
    def compute_transformation_from_params(dh_params):
        """
        Compute the final transformation matrix from DH parameters.
        
        Args:
            dh_params: List of [theta, alpha, r, d] for each joint
            
        Returns:
            4x4 homogeneous transformation matrix
        """
        H = np.eye(4)
        for params in dh_params:
            H = np.dot(H, ForwardKinematics.dh_matrix(*params))
        return H
    
    @staticmethod
    def compute_all_transformations_from_params(dh_params):
        """
        Compute all transformation matrices from DH parameters.
        
        Args:
            dh_params: List of [theta, alpha, r, d] for each joint
            
        Returns:
            List of 4x4 transformation matrices for each joint
        """
        matrices = []
        H = np.eye(4)
        matrices.append(H.copy())
        
        for params in dh_params:
            H = np.dot(H, ForwardKinematics.dh_matrix(*params))
            matrices.append(H.copy())
        
        return matrices
    
    @staticmethod
    def compute_joint_positions_from_params(dh_params):
        """
        Compute positions of all joints from DH parameters.
        
        Args:
            dh_params: List of [theta, alpha, r, d] for each joint
            
        Returns:
            List of (x, y, z) positions for each joint
        """
        matrices = ForwardKinematics.compute_all_transformations_from_params(dh_params)
        positions = []
        for H in matrices:
            positions.append((H[0, 3], H[1, 3], H[2, 3]))
        return positions
    
    def get_dh_parameters_copy(self):
        """
        Get a deep copy of the current DH parameters.
        
        Returns:
            list: Deep copy of DH parameters
        """
        return [params.copy() for params in self.dh_params]
    
    def get_theta_offsets(self):
        """Get the theta offsets."""
        return self.theta_offsets.copy()
    
    def compute_forward_kinematics_for_angles(self, joint_angles):
        """
        Compute forward kinematics for given joint angles in radians.
        
        IMPORTANT: joint_angles are the actual joint angles.
        The theta offsets (e.g., 90° for joints 3 and 4) are ADDED automatically.
        
        Args:
            joint_angles: List of joint angles in radians [θ₁, θ₂, θ₃, θ₄]
            
        Returns:
            (x, y, z) position of the end effector
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")
        
        dh_copy = self.get_dh_parameters_copy()
        
        # CRITICAL FIX: Add theta offsets to joint angles
        for i, theta in enumerate(joint_angles):
            dh_copy[i][0] = theta + self.theta_offsets[i]
        
        return self.compute_forward_kinematics_from_params(dh_copy)
    
    def compute_forward_kinematics_for_angles_deg(self, joint_angles_deg):
        """
        Compute forward kinematics for given joint angles in degrees.
        
        Args:
            joint_angles_deg: List of joint angles in degrees
            
        Returns:
            (x, y, z) position of the end effector
        """
        joint_angles_rad = [math.radians(angle) for angle in joint_angles_deg]
        return self.compute_forward_kinematics_for_angles(joint_angles_rad)
    
    def compute_transformation_for_angles(self, joint_angles):
        """
        Compute transformation matrix for given joint angles in radians.
        
        Args:
            joint_angles: List of joint angles in radians
            
        Returns:
            4x4 homogeneous transformation matrix
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")
        
        dh_copy = self.get_dh_parameters_copy()
        
        # CRITICAL FIX: Add theta offsets to joint angles
        for i, theta in enumerate(joint_angles):
            dh_copy[i][0] = theta + self.theta_offsets[i]
        
        return self.compute_transformation_from_params(dh_copy)
    
    def compute_joint_positions_for_angles(self, joint_angles):
        """
        Compute positions of all joints for given joint angles in radians.
        
        Args:
            joint_angles: List of joint angles in radians
            
        Returns:
            List of (x, y, z) positions for each joint
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")
        
        dh_copy = self.get_dh_parameters_copy()
        
        # CRITICAL FIX: Add theta offsets to joint angles
        for i, theta in enumerate(joint_angles):
            dh_copy[i][0] = theta + self.theta_offsets[i]
        
        return self.compute_joint_positions_from_params(dh_copy)
    
    def compute_forward_kinematics(self):
        """Compute forward kinematics using stored DH parameters."""
        if self._transformation_matrices is None:
            self.compute_transformation_matrices()
        
        H = np.eye(4)
        for matrix in self._transformation_matrices:
            H = np.dot(H, matrix)
        
        x = H[0, 3]
        y = H[1, 3]
        z = H[2, 3]
        
        self._end_effector_position = (x, y, z)
        return x, y, z
    
    def compute_transformation_matrices(self):
        """Compute all individual transformation matrices."""
        matrices = []
        for params in self.dh_params:
            matrices.append(self.dh_matrix(*params))
        self._transformation_matrices = matrices
        return matrices
    
    def get_end_effector_position(self):
        """Get the end effector position (computes if not already computed)."""
        if self._end_effector_position is None:
            self.compute_forward_kinematics()
        return self._end_effector_position
    
    def get_transformation_matrix(self, joint_index=None):
        """Get a specific transformation matrix or the final transformation."""
        if self._transformation_matrices is None:
            self.compute_transformation_matrices()
        
        if joint_index is not None:
            if 0 <= joint_index < len(self._transformation_matrices):
                return self._transformation_matrices[joint_index]
            else:
                raise IndexError(f"Joint index {joint_index} out of range")
        else:
            H = np.eye(4)
            for matrix in self._transformation_matrices:
                H = np.dot(H, matrix)
            return H
    
    def get_joint_positions(self):
        """Get positions of all joints."""
        if self._transformation_matrices is None:
            self.compute_transformation_matrices()
        
        positions = []
        H = np.eye(4)
        positions.append((H[0, 3], H[1, 3], H[2, 3]))
        
        for matrix in self._transformation_matrices:
            H = np.dot(H, matrix)
            positions.append((H[0, 3], H[1, 3], H[2, 3]))
        
        return positions
    
    def update_joint_angles(self, joint_angles):
        """
        Update the stored DH parameters with new joint angles.
        This MODIFIES the stored parameters (use with caution).
        """
        if len(joint_angles) != self.num_joints:
            raise ValueError(f"Expected {self.num_joints} joint angles, got {len(joint_angles)}")
        
        for i, theta in enumerate(joint_angles):
            self.dh_params[i][0] = theta + self.theta_offsets[i]
        
        self.reset_cache()
    
    def update_joint_angles_deg(self, joint_angles_deg):
        """Update joint angles from degrees."""
        joint_angles_rad = [math.radians(angle) for angle in joint_angles_deg]
        self.update_joint_angles(joint_angles_rad)
    
    def reset_cache(self):
        """Reset cached computations."""
        self._transformation_matrices = None
        self._end_effector_position = None
        self._jacobian = None
    
    def get_joint_limits_rad(self):
        """Get joint limits in radians."""
        return [(0, math.pi)] * self.num_joints
    
    def get_joint_limits_deg(self):
        """Get joint limits in degrees."""
        return [(0, 180)] * self.num_joints
    
    def get_link_lengths(self):
        """Get link lengths."""
        return {
            'a1': self.a1,
            'a2': self.a2,
            'a3': self.a3,
            'a4': self.a4,
        }
    
    def __str__(self):
        """String representation."""
        x, y, z = self.get_end_effector_position()
        return f"ForwardKinematics: End Effector Position = ({x:.2f}, {y:.2f}, {z:.2f})"


if __name__ == "__main__":
    test_cases = [
        ([0, 0, 0, 0], "All zeros (home)"),
        ([0, 90, 0, 0], "Shoulder up"),
        ([0, 0, 90, 0], "Elbow up"),
        ([45, 20.21, 8.91, 24.4], "Mixed angles"),
        ([0, 90, 90, 0], "Shoulder and elbow up"),
    ]

    fk = ForwardKinematics()
    
    print("=" * 60)
    print("FORWARD KINEMATICS TEST")
    print("=" * 60)
    print("\nDH Parameters (theta_offset, alpha, r, d):")
    print("-" * 60)
    for i, params in enumerate(fk.dh_params):
        theta, alpha, r, d = params
        print(f"  Joint {i+1}: θ_offset={math.degrees(theta):.1f}°, "
              f"α={math.degrees(alpha):.1f}°, r={r:.1f}, d={d:.1f}")
    
    print("\nTheta offsets (added to joint angles):")
    print("-" * 60)
    for i, offset in enumerate(fk.theta_offsets):
        print(f"  Joint {i+1}: {math.degrees(offset):.1f}°")
    
    print("\n" + "=" * 60)
    print("TESTING FORWARD KINEMATICS")
    print("=" * 60)
    
    for angles_deg, description in test_cases:
        angles_rad = [math.radians(a) for a in angles_deg]
        
        # Method 1: Using compute_forward_kinematics_for_angles (with offsets)
        pos1 = fk.compute_forward_kinematics_for_angles(angles_rad)
        
        # Method 2: Direct DH computation
        dh_copy = fk.get_dh_parameters_copy()
        for i, theta in enumerate(angles_rad):
            dh_copy[i][0] = theta + fk.theta_offsets[i]
        pos2 = fk.compute_forward_kinematics_from_params(dh_copy)
        
        print(f"\n{description}: Angles = {angles_deg}°")
        print(f"  Method 1 (compute_forward_kinematics_for_angles): ({pos1[0]:.2f}, {pos1[1]:.2f}, {pos1[2]:.2f})")
        print(f"  Method 2 (Direct DH): ({pos2[0]:.2f}, {pos2[1]:.2f}, {pos2[2]:.2f})")
        
        # Verify they match
        if abs(pos1[0] - pos2[0]) < 1e-6 and abs(pos1[1] - pos2[1]) < 1e-6 and abs(pos1[2] - pos2[2]) < 1e-6:
            print("  ✅ Methods match!")
        else:
            print("  ❌ Methods don't match!")
    
    print("\n" + "=" * 60)
    print("VERIFYING DH PARAMETERS")
    print("=" * 60)
    
    # Direct DH computation with stored parameters
    T1, T2, T3 = fk.compute_forward_kinematics_from_params(fk.dh_params)
    print(f"\nDirect DH FK with stored parameters: ({T1:.2f}, {T2:.2f}, {T3:.2f})")
    
    # Using compute_forward_kinematics_for_angles with zero angles
    pos_zero = fk.compute_forward_kinematics_for_angles([0, 0, 0, 0])
    print(f"FK with zero joint angles: ({pos_zero[0]:.2f}, {pos_zero[1]:.2f}, {pos_zero[2]:.2f})")
    
    if abs(T1 - pos_zero[0]) < 1e-6 and abs(T2 - pos_zero[1]) < 1e-6 and abs(T3 - pos_zero[2]) < 1e-6:
        print("✅ Direct DH matches zero-joint FK!")
    else:
        print("❌ Direct DH does NOT match zero-joint FK!")
    
    print("\n" + "=" * 60)
    print("TEST COMPLETE")
    print("=" * 60)