# kinematics/solvers/sqp_solver.py - Complete updated version
import numpy as np
from typing import Tuple, List, Optional, Callable, Dict
from scipy.optimize import minimize, Bounds
from .forward_kinematics import ForwardKinematics
from .jacobian import Jacobian

class SQPSolver:
    """
    Sequential Quadratic Programming (SQP) solver for inverse kinematics.
    Optimized for servo motors with 0-180° range.
    """
    
    def __init__(self, 
                 fk_solver: ForwardKinematics,
                 max_iterations: int = 500,
                 tolerance: float = 1e-6,
                 verbose: bool = False):
        """
        Initialize the SQP solver.
        
        Args:
            fk_solver: Forward kinematics solver instance
            max_iterations: Maximum number of iterations
            tolerance: Convergence tolerance
            verbose: Print progress information
        """
        self.fk = fk_solver
        self.jacobian = Jacobian(fk_solver)
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.verbose = verbose
        
        self._history = []
        self._objective_history = []
        self._constraint_violation_history = []
        self._position_error_history = []
        
        self.dh_params = self.fk.get_dh_parameters_copy()
        self.num_joints = len(self.dh_params)
        
        # Default servo limits: 0 to 180 degrees (0 to pi radians)
        self.default_joint_limits = [(0, np.pi)] * self.num_joints
        
        # Store the best solution found
        self.best_solution = None
        self.best_error = float('inf')
        
        # Default weights optimized for servo control
        self.default_weights = {
            'position': 100.0,      # Very strong position tracking
            'velocity': 0.01,       # Light smoothing
            'manipulability': 0.001, # Small manipulability preference
            'joint_center': 0.001,   # Slight center preference
        }
    
    def _generate_initial_guesses(self, num_guesses: int = 10) -> List[np.ndarray]:
        """
        Generate multiple initial guesses to avoid local minima.
        
        Args:
            num_guesses: Number of random initial guesses to generate
            
        Returns:
            List of initial guess arrays
        """
        guesses = []
        
        # 1. Default: all at 90° (center)
        guesses.append(np.array([np.pi/2] * self.num_joints))
        
        # 2. Random guesses within servo limits
        for _ in range(max(3, num_guesses - 2)):
            # Random angles between 15° and 165° (avoid extreme limits)
            random_angles = np.random.uniform(np.radians(15), np.radians(165), self.num_joints)
            guesses.append(random_angles)
        
        # 3. Smart guesses with varied patterns
        patterns = [
            # Different joint 1 positions
            [np.pi/6, np.pi/2, np.pi/2, np.pi/2],     # Joint 1 at 30°
            [np.pi/3, np.pi/2, np.pi/2, np.pi/2],     # Joint 1 at 60°
            [2*np.pi/3, np.pi/2, np.pi/2, np.pi/2],   # Joint 1 at 120°
            [5*np.pi/6, np.pi/2, np.pi/2, np.pi/2],   # Joint 1 at 150°
            
            # Different joint 2 positions
            [np.pi/2, np.pi/6, np.pi/2, np.pi/2],     # Joint 2 at 30°
            [np.pi/2, np.pi/3, np.pi/2, np.pi/2],     # Joint 2 at 60°
            [np.pi/2, 2*np.pi/3, np.pi/2, np.pi/2],   # Joint 2 at 120°
            [np.pi/2, 5*np.pi/6, np.pi/2, np.pi/2],   # Joint 2 at 150°
            
            # Different joint 3 positions
            [np.pi/2, np.pi/2, np.pi/6, np.pi/2],     # Joint 3 at 30°
            [np.pi/2, np.pi/2, np.pi/3, np.pi/2],     # Joint 3 at 60°
            [np.pi/2, np.pi/2, 2*np.pi/3, np.pi/2],   # Joint 3 at 120°
            [np.pi/2, np.pi/2, 5*np.pi/6, np.pi/2],   # Joint 3 at 150°
            
            # Different joint 4 positions
            [np.pi/2, np.pi/2, np.pi/2, np.pi/6],     # Joint 4 at 30°
            [np.pi/2, np.pi/2, np.pi/2, np.pi/3],     # Joint 4 at 60°
            [np.pi/2, np.pi/2, np.pi/2, 2*np.pi/3],   # Joint 4 at 120°
            [np.pi/2, np.pi/2, np.pi/2, 5*np.pi/6],   # Joint 4 at 150°
        ]
        guesses.extend([np.array(p) for p in patterns])
        
        # 4. Some random combinations
        for _ in range(max(3, num_guesses // 2)):
            combo = np.random.uniform(np.radians(20), np.radians(160), self.num_joints)
            guesses.append(combo)
        
        return guesses
    
    def solve(self,
              target_position: Tuple[float, float, float],
              initial_guess: Optional[List[float]] = None,
              joint_limits: Optional[List[Tuple[float, float]]] = None,
              equality_constraints: Optional[List[Callable]] = None,
              inequality_constraints: Optional[List[Callable]] = None,
              weight_position: float = None,
              weight_velocity: float = None,
              weight_manipulability: float = None,
              weight_joint_center: float = None,
              max_velocity: Optional[float] = None,
              prefer_center: bool = True,
              multi_start: bool = True,
              num_random_starts: int = 10,
              position_threshold: float = 0.05) -> Dict:
        """
        Solve the IK problem using SQP with multi-start capability.
        
        Args:
            target_position: Desired (x, y, z) position
            initial_guess: Initial joint angles (radians)
            joint_limits: List of (min, max) for each joint (radians)
            equality_constraints: List of equality constraint functions
            inequality_constraints: List of inequality constraint functions
            weight_position: Weight for position error (default: 100.0)
            weight_velocity: Weight for velocity minimization (default: 0.01)
            weight_manipulability: Weight for manipulability maximization (default: 0.001)
            weight_joint_center: Weight for joint centering (default: 0.001)
            max_velocity: Maximum joint velocity per iteration
            prefer_center: If True, prefer joint angles near center of range
            multi_start: If True, try multiple initial guesses
            num_random_starts: Number of random initial guesses to try
            position_threshold: Threshold for considering position error acceptable
            
        Returns:
            Dictionary containing solution and optimization info
        """
        # Use default weights if not specified
        if weight_position is None:
            weight_position = self.default_weights['position']
        if weight_velocity is None:
            weight_velocity = self.default_weights['velocity']
        if weight_manipulability is None:
            weight_manipulability = self.default_weights['manipulability']
        if weight_joint_center is None:
            weight_joint_center = self.default_weights['joint_center']
        
        if joint_limits is None:
            joint_limits = self.default_joint_limits
        
        # Convert limits to numpy arrays
        lb = np.array([limit[0] for limit in joint_limits])
        ub = np.array([limit[1] for limit in joint_limits])
        
        # Store target and limits
        self.target = np.array(target_position)
        self.joint_limits = joint_limits
        self.position_threshold = position_threshold
        
        # Reset history
        self._history = []
        self._objective_history = []
        self._constraint_violation_history = []
        self._position_error_history = []
        self.best_solution = None
        self.best_error = float('inf')
        
        # Generate initial guesses
        if initial_guess is not None:
            initial_guesses = [np.array(initial_guess)]
        elif multi_start:
            initial_guesses = self._generate_initial_guesses(num_random_starts)
        else:
            initial_guesses = [np.array([np.pi/2] * self.num_joints)]
        
        # Try each initial guess
        best_result = None
        best_error = float('inf')
        
        for idx, q0 in enumerate(initial_guesses):
            # Clip initial guess to bounds
            q0 = np.clip(q0, lb, ub)
            
            if self.verbose and idx % 5 == 0:
                print(f"\nTrying initial guess {idx + 1}/{len(initial_guesses)}")
            
            # Create optimization objective
            def objective(q):
                return self._compute_objective(
                    q, target_position, weight_position, 
                    weight_velocity, weight_manipulability,
                    weight_joint_center, prefer_center
                )
            
            # Create constraints
            constraints = []
            
            # Add equality constraints
            if equality_constraints:
                for func in equality_constraints:
                    constraints.append({
                        'type': 'eq',
                        'fun': lambda q, f=func: f(q)
                    })
            
            # Add inequality constraints
            if inequality_constraints:
                for func in inequality_constraints:
                    constraints.append({
                        'type': 'ineq',
                        'fun': lambda q, f=func: -f(q)
                    })
            
            # Add velocity constraint if specified
            if max_velocity is not None and len(self._history) > 0:
                prev_q = self._history[-1]
                constraints.append({
                    'type': 'ineq',
                    'fun': lambda q: max_velocity - np.max(np.abs(q - prev_q))
                })
            
            # Run optimization
            try:
                result = minimize(
                    objective,
                    q0,
                    method='SLSQP',
                    bounds=Bounds(lb, ub),
                    constraints=constraints if constraints else None,
                    options={
                        'maxiter': self.max_iterations,
                        'ftol': self.tolerance,
                        'disp': self.verbose
                    }
                )
                
                # Compute final position error
                solution = result.x
                final_position = self.fk.compute_forward_kinematics_for_angles(solution)
                position_error = np.linalg.norm(self.target - np.array(final_position))
                
                # Track best solution
                if position_error < best_error:
                    best_error = position_error
                    best_result = result
                    
                    if self.verbose:
                        print(f"  New best error: {position_error:.6f}")
                    
                    # Early exit if we found a good solution
                    if position_error < position_threshold:
                        if self.verbose:
                            print(f"  Found good solution (error < {position_threshold})")
                        break
                    
            except Exception as e:
                if self.verbose:
                    print(f"  Failed: {e}")
                continue
        
        # If no solution found or best is None, use fallback
        if best_result is None:
            # Use the first initial guess as fallback
            result = minimize(
                objective,
                initial_guesses[0],
                method='SLSQP',
                bounds=Bounds(lb, ub),
                constraints=constraints if constraints else None,
                options={
                    'maxiter': self.max_iterations,
                    'ftol': self.tolerance,
                    'disp': self.verbose
                }
            )
        else:
            result = best_result
        
        # Store final result
        solution = result.x
        self._history.append(solution.copy())
        
        # Compute final objective value
        final_objective = self._compute_objective(
            solution, target_position, weight_position,
            weight_velocity, weight_manipulability,
            weight_joint_center, prefer_center
        )
        
        # Compute final position
        final_position = self.fk.compute_forward_kinematics_for_angles(solution)
        position_error = np.linalg.norm(self.target - np.array(final_position))
        
        # Prepare result dictionary
        result_dict = {
            'solution': solution,
            'solution_deg': [np.degrees(q) for q in solution],
            'objective_value': final_objective,
            'position_error': position_error,
            'iterations': result.nit,
            'success': result.success and position_error < position_threshold,
            'message': result.message,
            'history': np.array(self._history),
            'history_deg': np.degrees(np.array(self._history)),
            'objective_history': np.array(self._objective_history),
            'constraint_violation_history': np.array(self._constraint_violation_history),
            'position_error_history': np.array(self._position_error_history),
            'final_position': final_position,
            'joint_limits_satisfied': self._check_joint_limits(solution, joint_limits),
            'joint_limits': joint_limits,
            'best_error_achieved': best_error,
            'target_reachable': position_error < position_threshold,
            'num_initial_guesses': len(initial_guesses)
        }
        
        self.best_solution = solution
        self.best_error = position_error
        
        return result_dict
    
    def _compute_objective(self, 
                          q: np.ndarray,
                          target_position: Tuple[float, float, float],
                          weight_position: float,
                          weight_velocity: float,
                          weight_manipulability: float,
                          weight_joint_center: float,
                          prefer_center: bool) -> float:
        """
        Compute the objective function value.
        """
        target = np.array(target_position)
        
        # Position error term (with strong weight)
        current_pos = np.array(self.fk.compute_forward_kinematics_for_angles(q))
        position_error = np.linalg.norm(current_pos - target)
        pos_term = weight_position * position_error**2
        
        # Store error history
        self._position_error_history.append(position_error)
        
        # Velocity term (smoothness)
        vel_term = 0
        if weight_velocity > 0 and len(self._history) > 0:
            q_prev = self._history[-1]
            vel_term = weight_velocity * np.linalg.norm(q - q_prev)**2
        
        # Manipulability term (maximize dexterity)
        manip_term = 0
        if weight_manipulability > 0:
            try:
                manipulability = self.jacobian.compute_manipulability(q)
                if not np.isnan(manipulability) and not np.isinf(manipulability) and manipulability > 0:
                    manip_term = -weight_manipulability * manipulability
            except:
                manip_term = 0
        
        # Joint centering term
        center_term = 0
        if weight_joint_center > 0 and prefer_center and hasattr(self, 'joint_limits'):
            center = np.array([(lim[0] + lim[1]) / 2 for lim in self.joint_limits])
            center_term = weight_joint_center * np.linalg.norm(q - center)**2
        
        # Penalize joints at extremes (0° or 180°)
        extreme_penalty = 0
        for i, q_i in enumerate(q):
            if hasattr(self, 'joint_limits'):
                lim_min, lim_max = self.joint_limits[i]
                # Exponential penalty near limits
                margin = 0.05  # 5% margin
                if q_i < lim_min + margin * (lim_max - lim_min):
                    extreme_penalty += 1000 * (lim_min + margin * (lim_max - lim_min) - q_i)**2
                elif q_i > lim_max - margin * (lim_max - lim_min):
                    extreme_penalty += 1000 * (q_i - (lim_max - margin * (lim_max - lim_min)))**2
        
        # Objective value
        objective_value = pos_term + vel_term + manip_term + center_term + extreme_penalty
        self._objective_history.append(objective_value)
        
        return objective_value
    
    def _check_joint_limits(self, q: np.ndarray, 
                           joint_limits: List[Tuple[float, float]]) -> bool:
        """Check if joint angles are within limits."""
        for i, (q_min, q_max) in enumerate(joint_limits):
            if q[i] < q_min - 1e-6 or q[i] > q_max + 1e-6:
                return False
        return True
    
    def solve_with_servo_safety(self,
                               target_position: Tuple[float, float, float],
                               safety_margin_deg: float = 5.0,
                               initial_guess: Optional[List[float]] = None,
                               **kwargs) -> Dict:
        """
        Solve IK with servo safety margins (keeps servos away from hard stops).
        """
        # Apply safety margins to joint limits
        safety_margin_rad = np.radians(safety_margin_deg)
        joint_limits = []
        
        for i in range(self.num_joints):
            if 'joint_limits' in kwargs and kwargs['joint_limits'] is not None:
                min_lim, max_lim = kwargs['joint_limits'][i]
            else:
                min_lim, max_lim = self.default_joint_limits[i]
            
            # Apply safety margin
            min_lim += safety_margin_rad
            max_lim -= safety_margin_rad
            
            # Ensure limits don't cross
            if min_lim >= max_lim:
                center = (min_lim + max_lim) / 2
                min_lim = center - 0.01
                max_lim = center + 0.01
            
            joint_limits.append((min_lim, max_lim))
        
        kwargs.pop('joint_limits', None)
        
        return self.solve(
            target_position,
            initial_guess=initial_guess,
            joint_limits=joint_limits,
            **kwargs
        )
    
    def solve_with_workspace_check(self,
                                  target_position: Tuple[float, float, float],
                                  joint_limits: Optional[List[Tuple[float, float]]] = None,
                                  **kwargs) -> Dict:
        """
        Solve IK with workspace checking - if target is unreachable,
        find the closest reachable position.
        """
        if joint_limits is None:
            joint_limits = self.default_joint_limits
        
        # First try to solve normally
        result = self.solve(target_position, joint_limits=joint_limits, **kwargs)
        
        # If error is too large, find closest reachable position
        if result['position_error'] > 0.5:
            print(f"\n⚠️ Target may be unreachable (error: {result['position_error']:.3f})")
            print("Finding closest reachable position...")
            
            # Find best reachable position
            best = self.find_best_reachable_target(target_position, joint_limits)
            
            print(f"Closest reachable position: ({best['best_position'][0]:.2f}, "
                  f"{best['best_position'][1]:.2f}, {best['best_position'][2]:.2f})")
            print(f"Distance from target: {best['distance']:.3f}")
            
            # Solve for the best reachable position
            result_reachable = self.solve(
                tuple(best['best_position']),
                joint_limits=joint_limits,
                initial_guess=best['best_angles'],
                **kwargs
            )
            
            # Add workspace info to result
            result_reachable['original_target'] = target_position
            result_reachable['target_reachable'] = False
            result_reachable['closest_reachable'] = tuple(best['best_position'])
            result_reachable['distance_to_original'] = best['distance']
            
            return result_reachable
        
        result['target_reachable'] = True
        return result
    
    def find_best_reachable_target(self, 
                                  target_position: Tuple[float, float, float],
                                  joint_limits: Optional[List[Tuple[float, float]]] = None,
                                  num_samples: int = 200) -> Dict:
        """
        Find the closest reachable position to the target by sampling.
        
        Args:
            target_position: Desired target position
            joint_limits: Joint limits
            num_samples: Number of random configurations to sample
            
        Returns:
            Dictionary with best reachable position and corresponding joint angles
        """
        if joint_limits is None:
            joint_limits = self.default_joint_limits
        
        target = np.array(target_position)
        best_pos = None
        best_angles = None
        best_distance = float('inf')
        
        # Sample random configurations
        for i in range(num_samples):
            # Random joint angles
            angles = np.random.uniform(
                [lim[0] for lim in joint_limits],
                [lim[1] for lim in joint_limits],
                self.num_joints
            )
            
            # Compute position
            pos = np.array(self.fk.compute_forward_kinematics_for_angles(angles))
            distance = np.linalg.norm(pos - target)
            
            if distance < best_distance:
                best_distance = distance
                best_pos = pos
                best_angles = angles
        
        return {
            'best_position': best_pos,
            'best_angles': best_angles,
            'best_angles_deg': np.degrees(best_angles),
            'distance': best_distance,
            'target': target
        }
    
    def solve_with_constraints(self,
                              target_position: Tuple[float, float, float],
                              constraints: List[Dict],
                              initial_guess: Optional[List[float]] = None,
                              joint_limits: Optional[List[Tuple[float, float]]] = None,
                              **kwargs) -> Dict:
        """
        Solve IK with custom constraints.
        """
        # Extract custom constraints
        eq_constraints = []
        ineq_constraints = []
        
        for constraint in constraints:
            if constraint.get('type') == 'eq':
                eq_constraints.append(constraint['fun'])
            elif constraint.get('type') == 'ineq':
                ineq_constraints.append(constraint['fun'])
        
        return self.solve(
            target_position,
            initial_guess=initial_guess,
            joint_limits=joint_limits,
            equality_constraints=eq_constraints,
            inequality_constraints=ineq_constraints,
            **kwargs
        )
    
    def solve_with_obstacle_avoidance(self,
                                     target_position: Tuple[float, float, float],
                                     obstacles: List[Dict],
                                     initial_guess: Optional[List[float]] = None,
                                     joint_limits: Optional[List[Tuple[float, float]]] = None,
                                     **kwargs) -> Dict:
        """
        Solve IK with obstacle avoidance constraints.
        """
        def create_obstacle_constraint(obstacle):
            center = np.array(obstacle['center'])
            radius = obstacle['radius']
            margin = obstacle.get('margin', 0.1)
            
            def constraint(q):
                positions = self.fk.compute_joint_positions_for_angles(q)
                positions = np.array(positions)
                min_distance = np.min(np.linalg.norm(positions - center, axis=1))
                return min_distance - (radius + margin)
            
            return constraint
        
        inequality_constraints = [create_obstacle_constraint(obs) for obs in obstacles]
        
        return self.solve(
            target_position,
            initial_guess=initial_guess,
            joint_limits=joint_limits,
            inequality_constraints=inequality_constraints,
            **kwargs
        )
    
    def solve_with_orientation_constraint(self,
                                         target_position: Tuple[float, float, float],
                                         target_orientation: Tuple[float, float, float],
                                         initial_guess: Optional[List[float]] = None,
                                         joint_limits: Optional[List[Tuple[float, float]]] = None,
                                         **kwargs) -> Dict:
        """
        Solve IK with orientation constraints (full 6-DOF).
        """
        target_rpy = np.array(target_orientation)
        
        def orientation_constraint(q):
            T = self.fk.compute_transformation_for_angles(q)
            R = T[:3, :3]
            rpy = self._rotation_matrix_to_rpy(R)
            return rpy - target_rpy
        
        equality_constraints = [orientation_constraint]
        
        return self.solve(
            target_position,
            initial_guess=initial_guess,
            joint_limits=joint_limits,
            equality_constraints=equality_constraints,
            **kwargs
        )
    
    @staticmethod
    def _rotation_matrix_to_rpy(R: np.ndarray) -> np.ndarray:
        """Convert rotation matrix to roll-pitch-yaw angles."""
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], np.sqrt(R[2, 1]**2 + R[2, 2]**2))
        yaw = np.arctan2(R[1, 0], R[0, 0])
        return np.array([roll, pitch, yaw])
    
    def get_optimization_history(self) -> Dict:
        """Get the optimization history."""
        return {
            'q_history': np.array(self._history),
            'q_history_deg': np.degrees(np.array(self._history)),
            'objective_history': np.array(self._objective_history),
            'constraint_violation_history': np.array(self._constraint_violation_history),
            'position_error_history': np.array(self._position_error_history)
        }
    
    def validate_solution(self, solution: np.ndarray, 
                         target_position: Tuple[float, float, float],
                         joint_limits: Optional[List[Tuple[float, float]]] = None,
                         tolerance: float = None) -> Dict:
        """
        Validate a solution against constraints and targets.
        """
        if joint_limits is None:
            joint_limits = self.default_joint_limits
        
        if tolerance is None:
            tolerance = self.tolerance
        
        # Check joint limits
        limits_ok = self._check_joint_limits(solution, joint_limits)
        
        # Check position accuracy
        actual_pos = self.fk.compute_forward_kinematics_for_angles(solution)
        position_error = np.linalg.norm(np.array(target_position) - np.array(actual_pos))
        
        # Check manipulability
        try:
            manipulability = self.jacobian.compute_manipulability(solution)
        except:
            manipulability = 0
        
        return {
            'valid': limits_ok and position_error < tolerance,
            'limits_ok': limits_ok,
            'position_error': position_error,
            'actual_position': actual_pos,
            'manipulability': manipulability,
            'within_tolerance': position_error < tolerance
        }
    
    def plot_convergence(self):
        """Plot the convergence history (requires matplotlib)."""
        try:
            import matplotlib.pyplot as plt
            
            fig, axes = plt.subplots(3, 2, figsize=(14, 10))
            
            # Plot objective function
            if len(self._objective_history) > 0:
                axes[0, 0].plot(self._objective_history)
                axes[0, 0].set_title('Objective Function Value')
                axes[0, 0].set_xlabel('Iteration')
                axes[0, 0].set_ylabel('Objective')
                axes[0, 0].grid(True)
            
            # Plot joint angles
            q_history = np.array(self._history)
            if len(q_history) > 0:
                for i in range(q_history.shape[1]):
                    axes[0, 1].plot(q_history[:, i], label=f'Joint {i+1}')
                axes[0, 1].set_title('Joint Angles (rad)')
                axes[0, 1].set_xlabel('Iteration')
                axes[0, 1].set_ylabel('Angle (rad)')
                axes[0, 1].legend()
                axes[0, 1].grid(True)
            
            # Plot joint angles in degrees
            if len(q_history) > 0:
                q_history_deg = np.degrees(q_history)
                for i in range(q_history_deg.shape[1]):
                    axes[1, 0].plot(q_history_deg[:, i], label=f'Joint {i+1}')
                axes[1, 0].set_title('Joint Angles (deg)')
                axes[1, 0].set_xlabel('Iteration')
                axes[1, 0].set_ylabel('Angle (deg)')
                axes[1, 0].legend()
                axes[1, 0].grid(True)
            
            # Plot position error
            if len(self._position_error_history) > 0:
                axes[1, 1].plot(self._position_error_history)
                axes[1, 1].set_title('Position Error')
                axes[1, 1].set_xlabel('Iteration')
                axes[1, 1].set_ylabel('Error')
                axes[1, 1].grid(True)
            
            # Plot constraint violation
            if len(self._constraint_violation_history) > 0:
                axes[2, 0].plot(self._constraint_violation_history)
                axes[2, 0].set_title('Constraint Violation')
                axes[2, 0].set_xlabel('Iteration')
                axes[2, 0].set_ylabel('Violation')
                axes[2, 0].grid(True)
            
            # Plot joint trajectories
            if len(q_history) > 0:
                linestyles = ['-', '--', '-.', ':']
                for i in range(q_history.shape[1]):
                    axes[2, 1].plot(q_history[:, i], 
                                   label=f'Joint {i+1}', 
                                   linestyle=linestyles[i % len(linestyles)])
                axes[2, 1].set_title('Joint Trajectories')
                axes[2, 1].set_xlabel('Iteration')
                axes[2, 1].set_ylabel('Angle (rad)')
                axes[2, 1].legend()
                axes[2, 1].grid(True)
            
            plt.tight_layout()
            plt.show()
            
        except ImportError:
            print("Matplotlib not available for plotting")

            